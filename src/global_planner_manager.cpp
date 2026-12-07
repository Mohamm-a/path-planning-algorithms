// Global planner manager implementation. Interface:
// core/stages/global_planner_manager.hpp.
//
// A*, D*-Lite and RRT share one clearance definition: every search and every
// smoothed segment uses map::clearance() with GlobalPlannerConfig::
// guide_clearance_m, the TEB footprint radius plus planning margin and one
// half-cell diagonal. TEB uses the same map::clearance() function but enforces
// the full 3-circle footprint, so the guide is feasible for the local planner
// [FROM: user approval, current task].
//
// Unknown cells are traversable by all three planners (optimistic unknown
// planning). Occupied start or goal is a planning outcome: NoPath with a
// specific Reason, not a Fault [FROM: user approval, current task].
//
// No allocation, no clock reads, no hidden state. A* and RRT are stateless
// between calls; D*-Lite keeps its persistent arrays in the caller-owned
// PlannerWorkspace::dstar state.

#include "core/stages/global_planner_manager.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>

namespace core::global_planner {
namespace {

using map::CellState;

constexpr std::size_t kNoCell = std::numeric_limits<std::size_t>::max();

// Clearance for the exact start and goal points. The full guide clearance is a
// cell-centre search radius; the point itself only has to clear the physical
// body plus one half-cell diagonal for map sampling. A start closer than the
// guide radius is therefore still plannable, and TEB can drive away from it
// [FROM: box/A* trace, current task].
real point_check_radius() {
    return static_cast<real>(ROBOT_WIDTH_M) / real(2) +
           real(0.5) * map::kCellResolution_m * std::sqrt(real(2));
}

// Numerical tolerances for decision boundaries [FROM: Phase A approval,
// C1-C3]. They bound binary32 rounding, not geometry: 1e-5 is roughly 80 ULP
// at unit cost, while the smallest real difference between two distinct path
// costs is one clearance step (kDstarClearanceWeight times one cell of
// clearance, order 1.0 cell units). An exact `==` on a summed float cost turns
// a last-bit difference into a fatal Status::NoPath; a tolerance does not.
constexpr real kCostTolerance = real(1e-5F);
constexpr real kClearanceTolerance = real(1e-5F);

// a == b up to rounding. Non-finite costs compare only to themselves.
// Applied to the final consistency check only: the search loop and the path
// extraction stay exact, because a tolerant ordering would change which route
// the planner produces, not just whether a rounding difference is fatal.
bool cost_equal(real a, real b) {
    if (!std::isfinite(a) || !std::isfinite(b)) {
        return a == b;
    }
    const real scale = std::max({real(1), std::fabs(a), std::fabs(b)});
    return std::fabs(a - b) <= kCostTolerance * scale;
}

// Inside the guide radius only when clearly inside it, not one ULP in.
bool inside_radius(real clearance, real radius) {
    return clearance < radius - kClearanceTolerance;
}

// Cost of a diagonal step, in cell units. Orthogonal steps cost 1.
// [FROM: standard 8-connected grid geometry]
constexpr real kDiagonalCost = real(1.4142135623730951);

// D*-Lite-only path shaping: prefer cells with extra wall clearance without
// changing the physical guide-radius check. The 0.45 m target widens the
// D*-Lite path around the wall corner; it is a soft preference, not a collision
// boundary, and does not reject a path that still satisfies the strict 0.30 m
// check [FROM: hardware feedback and user approval, current task].
constexpr real kDstarClearanceTarget = real(0.45F);
constexpr real kDstarClearanceWeight = real(20.0F);

real cached_cell_clearance(const map::GridMap& grid, std::size_t cell,
                           real radius, real* cache, std::size_t capacity);

real dstar_step_cost(const map::GridMap& grid, std::size_t to, bool diagonal,
                     real radius, real* cache) {
    real cost = diagonal ? kDiagonalCost : real(1);
    const real clearance = cached_cell_clearance(
        grid, to, radius, cache, grid.width * grid.height);
    if (clearance < kDstarClearanceTarget) {
        cost += kDstarClearanceWeight *
                (kDstarClearanceTarget - clearance);
    }
    return cost;
}

// Returns true when the grid can be searched: non-empty, storage present,
// and width * height representable.
bool grid_is_usable(const map::GridMap& grid) {
    if (grid.width == 0 || grid.height == 0 || grid.cells == nullptr) {
        return false;
    }
    return grid.width <= std::numeric_limits<std::size_t>::max() / grid.height;
}

// Returns true when every A* scratch array covers cell_count cells.
bool workspace_is_usable(const PlannerWorkspace& ws, std::size_t cell_count) {
    return ws.capacity >= cell_count && ws.g_cost != nullptr &&
           ws.parent != nullptr && ws.closed != nullptr &&
           ws.heap != nullptr && ws.heap_slot != nullptr &&
           ws.clearance_robot != nullptr && ws.clearance_smooth != nullptr &&
           ws.clearance_robot != ws.clearance_smooth;
}

// Returns true when every persistent D*-Lite array covers cell_count cells.
bool dstar_workspace_is_usable(const PlannerWorkspace& ws,
                               std::size_t cell_count) {
    const DStarWorkspace& d = ws.dstar;
    return ws.capacity >= cell_count && ws.parent != nullptr &&
           ws.heap != nullptr && d.capacity >= cell_count && d.g_cost != nullptr &&
           d.rhs != nullptr && d.key1 != nullptr && d.key2 != nullptr &&
           d.heap != nullptr && d.heap_slot != nullptr &&
           d.previous_map != nullptr && d.dirty != nullptr &&
           ws.clearance_robot != nullptr && ws.clearance_smooth != nullptr &&
           ws.clearance_robot != ws.clearance_smooth;
}

// Returns true when the RRT tree/path arrays cover max_nodes.
bool rrt_workspace_is_usable(const PlannerWorkspace& ws, std::size_t max_nodes,
                             std::size_t cell_count) {
    return ws.capacity >= cell_count && ws.heap != nullptr &&
           ws.rrt.capacity >= max_nodes &&
           ws.rrt.nodes != nullptr && ws.rrt.parents != nullptr &&
           ws.rrt.path != nullptr && ws.clearance_robot != nullptr &&
           ws.clearance_smooth != nullptr &&
           ws.clearance_robot != ws.clearance_smooth;
}

// Maps a map-frame point to a cell index. Returns false if the point is
// non-finite or outside the grid.
bool point_to_cell(const map::GridMap& grid, Point2D p, std::size_t& ix,
                   std::size_t& iy) {
    const real fx = (p.x - grid.origin.x) / map::kCellResolution_m;
    const real fy = (p.y - grid.origin.y) / map::kCellResolution_m;
    if (!std::isfinite(fx) || !std::isfinite(fy) || fx < real(0) ||
        fy < real(0)) {
        return false;
    }
    const real cx = std::floor(fx);
    const real cy = std::floor(fy);
    if (cx >= static_cast<real>(grid.width) ||
        cy >= static_cast<real>(grid.height)) {
        return false;
    }
    ix = static_cast<std::size_t>(cx);
    iy = static_cast<std::size_t>(cy);
    return true;
}

// Map-frame centre of cell (ix, iy). Waypoints are cell centres
// [ASSUMED: cell-centre convention, Phase A assumption 2].
Point2D cell_centre(const map::GridMap& grid, std::size_t ix, std::size_t iy) {
    return Point2D{
        grid.origin.x + (static_cast<real>(ix) + real(0.5)) * map::kCellResolution_m,
        grid.origin.y + (static_cast<real>(iy) + real(0.5)) * map::kCellResolution_m,
    };
}

// Exact cell-centre clearance memoization for one planner radius. The cache is
// caller-owned and is reset at the start of every plan(); a NaN entry means
// "not computed yet". The geometry is unchanged because the cached value comes
// from the same map::clearance() used by the non-cached path.
real cached_cell_clearance(const map::GridMap& grid, std::size_t cell,
                           real radius, real* cache, std::size_t capacity) {
    if (cache == nullptr || cell >= capacity) {
        return -std::numeric_limits<real>::infinity();
    }
    real value = cache[cell];
    if (std::isnan(value)) {
        value = map::clearance(
            grid, cell_centre(grid, cell % grid.width, cell / grid.width), radius);
        cache[cell] = value;
    }
    return value;
}

void clear_clearance_caches(PlannerWorkspace& ws, std::size_t cell_count) {
    const real nan = std::numeric_limits<real>::quiet_NaN();
    std::fill(ws.clearance_robot, ws.clearance_robot + cell_count, nan);
    std::fill(ws.clearance_smooth, ws.clearance_smooth + cell_count, nan);
}

// Octile distance between two cells, in cell units. Admissible and
// consistent for 8-connected moves with costs 1 and sqrt(2).
real octile_distance(const map::GridMap& grid, std::size_t a, std::size_t b) {
    const std::size_t w = grid.width;
    const std::size_t ax = a % w;
    const std::size_t ay = a / w;
    const std::size_t bx = b % w;
    const std::size_t by = b / w;
    const real dx = static_cast<real>(ax > bx ? ax - bx : bx - ax);
    const real dy = static_cast<real>(ay > by ? ay - by : by - ay);
    const real major = dx > dy ? dx : dy;
    const real minor = dx > dy ? dy : dx;
    return major + (kDiagonalCost - real(1)) * minor;
}

// Maximum smoothed segment length in cells: PATH_SMOOTH_MAX_SEGMENT_M
// divided by the cell size (PH-0022). Returns false unless the cap is finite,
// > 0, and at least one cell diagonal, so the smoother can always take one grid
// step without breaking the cap.
bool segment_cap_cells(real& cap_cells) {
    const real cap_m = PATH_SMOOTH_MAX_SEGMENT_M;
    if (!std::isfinite(cap_m) || !(cap_m > real(0))) {
        return false;
    }
    const real cells = cap_m / map::kCellResolution_m;
    if (!(cells >= std::sqrt(real(2)))) {
        return false;
    }
    cap_cells = cells;
    return true;
}

// Every cell along the Bresenham line must have at least `radius` clearance.
// The boundary is exactly guide_clearance_m, measured by the same
// map::clearance() function TEB uses. The Bresenham walk preserves the existing
// line-of-sight behaviour [FROM: user approval, current task].
bool line_is_clear(const map::GridMap& grid, std::size_t from,
                   std::size_t to, real radius, real* cache) {
    if (!std::isfinite(radius) || radius < real(0)) {
        return false;
    }
    const long long w = static_cast<long long>(grid.width);
    long long x = static_cast<long long>(from) % w;
    long long y = static_cast<long long>(from) / w;
    const long long x1 = static_cast<long long>(to) % w;
    const long long y1 = static_cast<long long>(to) / w;
    const long long dx = std::llabs(x1 - x);
    const long long dy = -std::llabs(y1 - y);
    const long long sx = x < x1 ? 1 : -1;
    const long long sy = y < y1 ? 1 : -1;
    long long err = dx + dy;
    bool first = true;
    for (;;) {
        const std::size_t cell = static_cast<std::size_t>(y) * grid.width +
                                 static_cast<std::size_t>(x);
        // The start cell is the point already validated by the caller. Its
        // centre can be up to half a cell diagonal closer to an obstacle than
        // the point, so re-checking it here can reject every edge out of a
        // physically clear start. Every later cell is checked normally
        // [FROM: box/A* trace, current task].
        if (!first &&
            inside_radius(cached_cell_clearance(grid, cell, radius, cache,
                                                grid.width * grid.height),
                          radius)) {
            return false;
        }
        first = false;
        if (x == x1 && y == y1) {
            return true;
        }
        const long long e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y += sy;
        }
    }
}

// True when the straight distance between two cells is at most `max_cells`.
bool within_length(const map::GridMap& grid, std::size_t from, std::size_t to,
                   real max_cells) {
    const real dx = static_cast<real>(from % grid.width) -
                    static_cast<real>(to % grid.width);
    const real dy = static_cast<real>(from / grid.width) -
                    static_cast<real>(to / grid.width);
    return dx * dx + dy * dy <= max_cells * max_cells;
}

// A shortcut from `prev` through `cur` to `cand` must not require a turn tighter
// than min_turn_radius. A circular arc of radius R between the two segments
// needs a turn angle no larger than 2*asin(chord/(2R)); longer chords allow a
// larger corner angle. This keeps the guide followable before arc rounding
// [FROM: user approval, current task].
bool turn_is_feasible(Point2D prev, Point2D cur, Point2D cand,
                      real min_turn_radius) {
    const real ux = cur.x - prev.x;
    const real uy = cur.y - prev.y;
    const real vx = cand.x - cur.x;
    const real vy = cand.y - cur.y;
    const real lu = std::sqrt(ux * ux + uy * uy);
    const real lv = std::sqrt(vx * vx + vy * vy);
    if (!(lu > real(0)) || !(lv > real(0))) {
        return true;
    }
    const real cosine =
        std::clamp((ux * vx + uy * vy) / (lu * lv), real(-1), real(1));
    const real angle = std::acos(cosine);
    const real chord = std::sqrt(vx * vx + vy * vy);
    const real ratio = std::clamp(chord / (real(2) * min_turn_radius),
                                  real(0), real(1));
    return angle <= real(2) * std::asin(ratio) + real(1e-4);
}

// Greedy string pulling over chain[0 .. count), start first. From each kept
// cell, jump to the farthest later cell reached by a clear line no longer than
// `max_cells` (PH-0022) and by a turn the minimum radius can follow. If none is
// clear, take the next cell, which is already a valid grid step. Kept cells are
// written at an index <= the index last read, so no unread entry is overwritten.
// Returns the new count.
std::size_t smooth_chain(const map::GridMap& grid, std::size_t* chain,
                         std::size_t count, real radius, real max_cells,
                         real min_turn_radius, real* cache) {
    if (count <= 2) {
        return count;
    }
    std::size_t kept = 1;
    std::size_t cur = 0;
    while (cur + 1 < count) {
        std::size_t next = cur + 1;
        for (std::size_t j = count - 1; j > cur + 1; --j) {
            if (within_length(grid, chain[cur], chain[j], max_cells) &&
                line_is_clear(grid, chain[cur], chain[j], radius, cache) &&
                (cur == 0 ||
                 turn_is_feasible(cell_centre(grid, chain[cur - 1] % grid.width,
                                              chain[cur - 1] / grid.width),
                                  cell_centre(grid, chain[cur] % grid.width,
                                              chain[cur] / grid.width),
                                  cell_centre(grid, chain[j] % grid.width,
                                              chain[j] / grid.width),
                                  min_turn_radius))) {
                next = j;
                break;
            }
        }
        chain[kept++] = chain[next];
        cur = next;
    }
    return kept;
}

real wrap_to_pi(real angle) {
    constexpr real kTwoPi = real(6.28318530717958647692);
    constexpr real kPi = real(3.14159265358979323846);
    while (angle > kPi) {
        angle -= kTwoPi;
    }
    while (angle <= -kPi) {
        angle += kTwoPi;
    }
    return angle;
}

struct ArcInfo {
    bool ok = false;
    Point2D center{};
    real radius = real(0);
    real start_angle = real(0);
    real sweep = real(0);
    std::size_t steps = 0;
};

Point2D arc_point(const ArcInfo& arc, std::size_t index) {
    if (arc.steps == 0) {
        return arc.center;
    }
    const real fraction =
        static_cast<real>(index) / static_cast<real>(arc.steps);
    const real angle = arc.start_angle + arc.sweep * fraction;
    return Point2D{arc.center.x + arc.radius * std::cos(angle),
                   arc.center.y + arc.radius * std::sin(angle)};
}

// Try to replace one polyline corner with a circular arc of radius R. The arc
// must fit inside both adjacent segments, turn no more than 2.2 rad, stay in
// the grid and keep the guide clearance at every sampled point. A rejected
// corner is left untouched; TEB still checks the physical footprint there
// [FROM: user approval, current task].
ArcInfo make_arc(Point2D a, Point2D p, Point2D b, real radius,
                 const map::GridMap& grid, real clearance) {
    ArcInfo arc;
    const real ux = p.x - a.x;
    const real uy = p.y - a.y;
    const real vx = b.x - p.x;
    const real vy = b.y - p.y;
    const real lu = std::sqrt(ux * ux + uy * uy);
    const real lv = std::sqrt(vx * vx + vy * vy);
    if (!(lu > real(1e-4)) || !(lv > real(1e-4))) {
        return arc;
    }
    const real cosine =
        std::clamp((ux * vx + uy * vy) / (lu * lv), real(-1), real(1));
    const real angle = std::acos(cosine);
    if (angle < real(0.05) || angle > real(2.2)) {
        return arc;
    }
    const real tangent_distance = radius * std::tan(angle * real(0.5));
    if (!std::isfinite(tangent_distance) ||
        tangent_distance > real(0.45) * std::min(lu, lv)) {
        return arc;
    }
    const real cross = ux * vy - uy * vx;
    if (!(std::fabs(cross) > real(1e-6))) {
        return arc;
    }
    const Point2D tangent_in{p.x - (ux / lu) * tangent_distance,
                             p.y - (uy / lu) * tangent_distance};
    const Point2D tangent_out{p.x + (vx / lv) * tangent_distance,
                              p.y + (vy / lv) * tangent_distance};
    const Point2D normal = cross > real(0)
                               ? Point2D{-uy / lu, ux / lu}
                               : Point2D{uy / lu, -ux / lu};
    arc.center = Point2D{tangent_in.x + normal.x * radius,
                         tangent_in.y + normal.y * radius};
    arc.radius = radius;
    arc.start_angle = std::atan2(tangent_in.y - arc.center.y,
                                 tangent_in.x - arc.center.x);
    const real end_angle = std::atan2(tangent_out.y - arc.center.y,
                                      tangent_out.x - arc.center.x);
    real sweep = wrap_to_pi(end_angle - arc.start_angle);
    if (cross > real(0) && sweep < real(0)) {
        sweep += real(6.28318530717958647692);
    } else if (cross < real(0) && sweep > real(0)) {
        sweep -= real(6.28318530717958647692);
    }
    if (!(std::fabs(sweep) > real(1e-4))) {
        return arc;
    }
    const real steps_real =
        std::ceil(std::fabs(sweep) * radius /
                  (real(0.5) * map::kCellResolution_m));
    arc.steps = static_cast<std::size_t>(std::clamp(
        steps_real, real(2), real(12)));
    arc.sweep = sweep;

    if (!std::isfinite(arc.center.x) || !std::isfinite(arc.center.y)) {
        return ArcInfo{};
    }
    for (std::size_t i = 0; i <= arc.steps; ++i) {
        const Point2D q = arc_point(arc, i);
        std::size_t ix = 0;
        std::size_t iy = 0;
        if (!point_to_cell(grid, q, ix, iy) ||
            inside_radius(map::clearance(grid, q, clearance), clearance)) {
            return ArcInfo{};
        }
    }
    arc.ok = true;
    return arc;
}

// Rounds every interior corner that fits, in place. The output can be longer
// than the input, so the count is computed first and the points are written
// backwards from the end; a write never passes an unread input point.
Status round_guide_corners(const map::GridMap& grid, Point2D* points,
                           std::size_t count, std::size_t capacity,
                           real radius, real min_turn_radius,
                           std::size_t& out_count) {
    if (count < 3) {
        out_count = count;
        return Status::Valid;
    }
    if (count > (std::numeric_limits<std::size_t>::max() - 2) / 13) {
        return Status::Fault;
    }
    std::size_t total = 2;
    for (std::size_t i = 1; i + 1 < count; ++i) {
        const ArcInfo arc =
            make_arc(points[i - 1], points[i], points[i + 1],
                     min_turn_radius, grid, radius);
        total += arc.ok ? arc.steps + 1 : 1;
    }
    if (points == nullptr || total > capacity) {
        return Status::Fault;
    }

    std::size_t write = total - 1;
    points[write--] = points[count - 1];
    Point2D next_original = points[count - 1];
    for (std::size_t i = count - 1; i > 1; --i) {
        const std::size_t index = i - 1;
        const Point2D current_original = points[index];
        const ArcInfo arc =
            make_arc(points[index - 1], current_original, next_original,
                     min_turn_radius, grid, radius);
        if (!arc.ok) {
            points[write--] = current_original;
        } else {
            for (std::size_t j = arc.steps + 1; j > 0; --j) {
                points[write--] = arc_point(arc, j - 1);
            }
        }
        next_original = current_original;
    }
    out_count = total;
    return Status::Valid;
}

// ---------------------------------------------------------------------------
// Forward end-connector
// ---------------------------------------------------------------------------

constexpr real kPiValue = real(3.14159265358979323846);

// One forward arc+straight candidate from an anchor pose with a known heading.
struct ForwardConnector {
    bool ok = false;
    std::size_t arc_steps = 0;
    std::size_t straight_steps = 0;
    real arc_start_angle = real(0);
    real arc_sweep = real(0);
    Point2D center{};
    Point2D tangent{};
    real length = real(0);
};

real positive_angle(real angle) {
    const real two_pi = real(2) * kPiValue;
    while (angle < real(0)) {
        angle += two_pi;
    }
    while (angle >= two_pi) {
        angle -= two_pi;
    }
    return angle;
}

bool connector_point_clear(const map::GridMap& grid, Point2D p, real radius) {
    std::size_t ix = 0;
    std::size_t iy = 0;
    if (!point_to_cell(grid, p, ix, iy)) {
        return false;
    }
    return !inside_radius(map::clearance(grid, p, radius), radius);
}

// Build the tangent arc+straight from `anchor` (position and heading) to the
// goal for one turn side (+1 left, -1 right). The goal must lie outside the
// turning circle, the forward tangent must point at it, and the arc sweep must
// be at most pi/2. Every arc and intermediate straight sample is checked at
// `smooth_clearance`; the exact goal uses `goal_clearance` because the goal
// point is validated at the guide radius. Returns false if the candidate is
// geometrically impossible or blocked.
bool make_forward_connector(const map::GridMap& grid, Pose2D anchor,
                            Point2D goal, real radius,
                            real smooth_clearance, real goal_clearance,
                            int side, ForwardConnector& out) {
    if (side == 0 || !std::isfinite(radius) || !(radius > real(0)) ||
        !std::isfinite(anchor.x) || !std::isfinite(anchor.y) ||
        !std::isfinite(anchor.theta) || !std::isfinite(goal.x) ||
        !std::isfinite(goal.y)) {
        return false;
    }
    const real nx = -std::sin(anchor.theta) * static_cast<real>(side);
    const real ny = std::cos(anchor.theta) * static_cast<real>(side);
    const Point2D center{anchor.x + radius * nx, anchor.y + radius * ny};
    const real gx = goal.x - center.x;
    const real gy = goal.y - center.y;
    const real d = std::sqrt(gx * gx + gy * gy);
    if (!(d > radius + real(1e-4))) {
        return false;  // goal inside or on the turning circle
    }
    const real phi_goal = std::atan2(gy, gx);
    const real alpha = std::acos(std::clamp(radius / d, real(-1), real(1)));
    const real phi_anchor = std::atan2(anchor.y - center.y, anchor.x - center.x);

    bool found = false;
    ForwardConnector best{};
    for (int t = 0; t < 2; ++t) {
        const real phi_tangent = phi_goal + (t == 0 ? alpha : -alpha);
        const Point2D tangent{center.x + radius * std::cos(phi_tangent),
                              center.y + radius * std::sin(phi_tangent)};
        const real sweep = positive_angle(
            static_cast<real>(side) * (phi_tangent - phi_anchor));
        if (!(sweep <= kPiValue / real(2) + real(1e-5))) {
            continue;
        }
        const real heading =
            phi_tangent +
            static_cast<real>(side) * kPiValue / real(2);
        const real tx = goal.x - tangent.x;
        const real ty = goal.y - tangent.y;
        const real along = tx * std::cos(heading) + ty * std::sin(heading);
        if (along < -real(1e-5)) {
            continue;  // tangent faces away from the goal
        }
        const real straight_length = std::sqrt(tx * tx + ty * ty);
        ForwardConnector c;
        c.ok = true;
        c.arc_start_angle = phi_anchor;
        c.arc_sweep = sweep;
        c.center = center;
        c.tangent = tangent;
        c.arc_steps =
            sweep <= real(1e-6)
                ? 0
                : static_cast<std::size_t>(std::ceil(
                      sweep * radius /
                      (real(0.5) * map::kCellResolution_m)));
        c.straight_steps = std::max<std::size_t>(
            1, static_cast<std::size_t>(std::ceil(
                   straight_length /
                   (real(0.5) * map::kCellResolution_m))));
        c.length = sweep * radius + straight_length;
        if (!found || c.length < best.length - real(1e-5)) {
            best = c;
            found = true;
        }
    }
    if (!found) {
        return false;
    }

    for (std::size_t i = 1; i <= best.arc_steps; ++i) {
        const real fraction =
            static_cast<real>(i) / static_cast<real>(best.arc_steps);
        const real angle = best.arc_start_angle +
                           static_cast<real>(side) * best.arc_sweep * fraction;
        const Point2D p{best.center.x + radius * std::cos(angle),
                        best.center.y + radius * std::sin(angle)};
        if (!connector_point_clear(grid, p, smooth_clearance)) {
            return false;
        }
    }
    const real dx = goal.x - best.tangent.x;
    const real dy = goal.y - best.tangent.y;
    for (std::size_t i = 1; i <= best.straight_steps; ++i) {
        const real fraction =
            static_cast<real>(i) / static_cast<real>(best.straight_steps);
        const Point2D p{best.tangent.x + fraction * dx,
                        best.tangent.y + fraction * dy};
        const real radius_here =
            i == best.straight_steps ? goal_clearance : smooth_clearance;
        if (!connector_point_clear(grid, p, radius_here)) {
            return false;
        }
    }
    out = best;
    return true;
}

// Search state for one A* plan() call. Holds references to caller storage only.
struct Search {
    const map::GridMap& grid;
    PlannerWorkspace& ws;
    std::size_t goal_cell;
    std::size_t heap_size;
};

// Octile distance to the goal, in cell units.
real heuristic(const Search& s, std::size_t cell) {
    return octile_distance(s.grid, cell, s.goal_cell);
}

real f_cost(const Search& s, std::size_t cell) {
    return s.ws.g_cost[cell] + heuristic(s, cell);
}

// Heap order: lower f first; ties broken by lower cell index. Deterministic.
bool before(const Search& s, std::size_t a, std::size_t b) {
    const real fa = f_cost(s, a);
    const real fb = f_cost(s, b);
    if (fa != fb) {
        return fa < fb;
    }
    return a < b;
}

void place(const Search& s, std::size_t pos, std::size_t cell) {
    s.ws.heap[pos] = cell;
    s.ws.heap_slot[cell] = pos;
}

void sift_up(const Search& s, std::size_t pos) {
    const std::size_t cell = s.ws.heap[pos];
    while (pos > 0) {
        const std::size_t parent_pos = (pos - 1) / 2;
        const std::size_t parent = s.ws.heap[parent_pos];
        if (!before(s, cell, parent)) {
            break;
        }
        place(s, pos, parent);
        pos = parent_pos;
    }
    place(s, pos, cell);
}

void sift_down(const Search& s, std::size_t pos) {
    const std::size_t cell = s.ws.heap[pos];
    for (;;) {
        std::size_t child_pos = 2 * pos + 1;
        if (child_pos >= s.heap_size) {
            break;
        }
        if (child_pos + 1 < s.heap_size &&
            before(s, s.ws.heap[child_pos + 1], s.ws.heap[child_pos])) {
            ++child_pos;
        }
        if (!before(s, s.ws.heap[child_pos], cell)) {
            break;
        }
        place(s, pos, s.ws.heap[child_pos]);
        pos = child_pos;
    }
    place(s, pos, cell);
}

void push(Search& s, std::size_t cell) {
    place(s, s.heap_size, cell);
    ++s.heap_size;
    sift_up(s, s.heap_size - 1);
}

std::size_t pop(Search& s) {
    const std::size_t top = s.ws.heap[0];
    s.ws.heap_slot[top] = kNoCell;
    --s.heap_size;
    if (s.heap_size > 0) {
        place(s, 0, s.ws.heap[s.heap_size]);
        sift_down(s, 0);
    }
    return top;
}

// D*-Lite key helpers. Keys are stored per cell so the open list can update
// and remove entries without touching unrelated entries.
real dstar_key1(const DStarWorkspace& d, const map::GridMap& grid,
                std::size_t cell) {
    const real m = std::min(d.g_cost[cell], d.rhs[cell]);
    return m + octile_distance(grid, cell, d.start_cell) + d.km;
}

void dstar_set_key(DStarWorkspace& d, const map::GridMap& grid,
                   std::size_t cell) {
    const real m = std::min(d.g_cost[cell], d.rhs[cell]);
    d.key1[cell] = dstar_key1(d, grid, cell);
    d.key2[cell] = m;
}

bool dstar_before(const DStarWorkspace& d, std::size_t a, std::size_t b) {
    if (d.key1[a] != d.key1[b]) {
        return d.key1[a] < d.key1[b];
    }
    if (d.key2[a] != d.key2[b]) {
        return d.key2[a] < d.key2[b];
    }
    return a < b;
}

void dstar_place(DStarWorkspace& d, std::size_t pos, std::size_t cell) {
    d.heap[pos] = cell;
    d.heap_slot[cell] = pos;
}

void dstar_sift_up(DStarWorkspace& d, std::size_t pos) {
    const std::size_t cell = d.heap[pos];
    while (pos > 0) {
        const std::size_t parent_pos = (pos - 1) / 2;
        const std::size_t parent = d.heap[parent_pos];
        if (!dstar_before(d, cell, parent)) {
            break;
        }
        dstar_place(d, pos, parent);
        pos = parent_pos;
    }
    dstar_place(d, pos, cell);
}

void dstar_sift_down(DStarWorkspace& d, std::size_t pos) {
    const std::size_t cell = d.heap[pos];
    for (;;) {
        std::size_t child_pos = 2 * pos + 1;
        if (child_pos >= d.heap_size) {
            break;
        }
        if (child_pos + 1 < d.heap_size &&
            dstar_before(d, d.heap[child_pos + 1], d.heap[child_pos])) {
            ++child_pos;
        }
        if (!dstar_before(d, d.heap[child_pos], cell)) {
            break;
        }
        dstar_place(d, pos, d.heap[child_pos]);
        pos = child_pos;
    }
    dstar_place(d, pos, cell);
}

void dstar_push(DStarWorkspace& d, std::size_t cell) {
    dstar_place(d, d.heap_size, cell);
    ++d.heap_size;
    dstar_sift_up(d, d.heap_size - 1);
}

std::size_t dstar_pop(DStarWorkspace& d) {
    const std::size_t top = d.heap[0];
    d.heap_slot[top] = kNoCell;
    --d.heap_size;
    if (d.heap_size > 0) {
        dstar_place(d, 0, d.heap[d.heap_size]);
        dstar_sift_down(d, 0);
    }
    return top;
}

void dstar_remove(DStarWorkspace& d, std::size_t cell) {
    const std::size_t pos = d.heap_slot[cell];
    if (pos == kNoCell) {
        return;
    }
    d.heap_slot[cell] = kNoCell;
    --d.heap_size;
    if (pos >= d.heap_size) {
        return;
    }
    dstar_place(d, pos, d.heap[d.heap_size]);
    dstar_sift_up(d, pos);
    if (pos < d.heap_size) {
        dstar_sift_down(d, pos);
    }
}

// Recompute rhs for one cell and update its queue membership. Every edge uses
// the shared line clearance, so D*-Lite has the same boundary as A* and TEB.
void dstar_update_vertex(const map::GridMap& grid, DStarWorkspace& d,
                         std::size_t cell, real radius, real* cache) {
    if (cell == d.goal_cell) {
        d.rhs[cell] = real(0);
    } else {
        real best = std::numeric_limits<real>::infinity();
        const std::size_t w = grid.width;
        const std::size_t h = grid.height;
        const std::size_t cx = cell % w;
        const std::size_t cy = cell / w;
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                if (dx == 0 && dy == 0) {
                    continue;
                }
                const long long nx = static_cast<long long>(cx) + dx;
                const long long ny = static_cast<long long>(cy) + dy;
                if (nx < 0 || ny < 0 || nx >= static_cast<long long>(w) ||
                    ny >= static_cast<long long>(h)) {
                    continue;
                }
                const std::size_t n =
                    static_cast<std::size_t>(ny) * w +
                    static_cast<std::size_t>(nx);
                if (!std::isfinite(d.g_cost[n])) {
                    continue;
                }
                if (!line_is_clear(grid, cell, n, radius, cache)) {
                    continue;
                }
                const bool diagonal = dx != 0 && dy != 0;
                const real step =
                    dstar_step_cost(grid, n, diagonal, radius, cache);
                const real candidate = step + d.g_cost[n];
                if (candidate < best) {
                    best = candidate;
                }
            }
        }
        d.rhs[cell] = best;
    }

    dstar_set_key(d, grid, cell);
    const bool in_queue = d.heap_slot[cell] != kNoCell;
    if (d.g_cost[cell] != d.rhs[cell]) {
        if (!in_queue) {
            dstar_push(d, cell);
        } else {
            const std::size_t pos = d.heap_slot[cell];
            dstar_sift_up(d, pos);
            dstar_sift_down(d, pos);
        }
    } else if (in_queue) {
        dstar_remove(d, cell);
    }
}

void dstar_initialize(const map::GridMap& grid, PlannerWorkspace& ws,
                      std::size_t start_cell, std::size_t goal_cell) {
    DStarWorkspace& d = ws.dstar;
    const std::size_t cell_count = grid.width * grid.height;
    const real inf = std::numeric_limits<real>::infinity();
    std::fill(d.g_cost, d.g_cost + cell_count, inf);
    std::fill(d.rhs, d.rhs + cell_count, inf);
    std::fill(d.heap_slot, d.heap_slot + cell_count, kNoCell);
    std::fill(d.dirty, d.dirty + cell_count, false);
    std::copy(grid.cells, grid.cells + cell_count, d.previous_map);

    d.width = grid.width;
    d.height = grid.height;
    d.origin = grid.origin;
    d.initialized = true;
    d.start_cell = start_cell;
    d.goal_cell = goal_cell;
    d.heap_size = 0;
    d.km = real(0);

    d.rhs[goal_cell] = real(0);
    dstar_set_key(d, grid, goal_cell);
    dstar_push(d, goal_cell);
}

// Apply every changed map cell to the persistent D*-Lite state. A changed
// cell can affect any vertex whose clearance disk contains it, so a bounded
// square around the change is marked dirty first and processed once.
// Returns false when the grid geometry changed and the caller must reinitialize.
bool dstar_process_changes(const map::GridMap& grid, PlannerWorkspace& ws,
                           real radius) {
    DStarWorkspace& d = ws.dstar;
    if (d.width != grid.width || d.height != grid.height ||
        d.origin.x != grid.origin.x || d.origin.y != grid.origin.y) {
        return false;
    }

    const std::size_t w = grid.width;
    const std::size_t h = grid.height;
    const std::size_t cell_count = w * h;
    const real half_diag =
        real(0.5) * map::kCellResolution_m * std::sqrt(real(2));
    const long long window = static_cast<long long>(
        std::ceil((radius + half_diag) / map::kCellResolution_m));

    // Extraction may leave its visited marks in this scratch array; clear them
    // before using it for change deduplication [FROM: goal_near/dstar sweep
    // trace, current task].
    std::fill(d.dirty, d.dirty + cell_count, false);
    std::size_t dirty_count = 0;
    for (std::size_t i = 0; i < cell_count; ++i) {
        if (grid.cells[i] == d.previous_map[i]) {
            continue;
        }
        const long long cx = static_cast<long long>(i % w);
        const long long cy = static_cast<long long>(i / w);
        for (long long dy = -window; dy <= window; ++dy) {
            for (long long dx = -window; dx <= window; ++dx) {
                const long long nx = cx + dx;
                const long long ny = cy + dy;
                if (nx < 0 || ny < 0 || nx >= static_cast<long long>(w) ||
                    ny >= static_cast<long long>(h)) {
                    continue;
                }
                const std::size_t n =
                    static_cast<std::size_t>(ny) * w +
                    static_cast<std::size_t>(nx);
                if (!d.dirty[n]) {
                    d.dirty[n] = true;
                    ws.parent[dirty_count++] = n;
                }
            }
        }
    }

    for (std::size_t i = 0; i < dirty_count; ++i) {
        const std::size_t cell = ws.parent[i];
        d.dirty[cell] = false;
        dstar_update_vertex(grid, d, cell, radius, ws.clearance_robot);
    }
    std::copy(grid.cells, grid.cells + cell_count, d.previous_map);
    return true;
}

// Runs ComputeShortestPath until the start is consistent or the expansion
// budget is exhausted. On timeout the queue and g/rhs state are preserved so
// the next plan() call can continue.
Status dstar_compute_shortest_path(const map::GridMap& grid,
                                   DStarWorkspace& d, std::size_t max_expansions,
                                   real radius, real* cache) {
    std::size_t expansions = 0;
    for (;;) {
        const real start_min = std::min(d.g_cost[d.start_cell],
                                        d.rhs[d.start_cell]);
        const real start_k1 = start_min + d.km;
        const real start_k2 = start_min;

        if (d.heap_size == 0) {
            break;
        }
        const std::size_t top = d.heap[0];
        const real top_k1 = d.key1[top];
        const real top_k2 = d.key2[top];
        // The search loop stays exact. A tolerant termination leaves g and rhs
        // inconsistent by up to the tolerance, and dstar_extract then descends a
        // field that is not a shortest-path field. The wall run regressed to a
        // 1.5 m goal overshoot when this comparison was tolerant
        // [FROM: Phase B trace, current task].
        const bool top_before =
            top_k1 < start_k1 || (top_k1 == start_k1 && top_k2 < start_k2);
        if (!top_before && d.rhs[d.start_cell] == d.g_cost[d.start_cell]) {
            break;
        }
        if (expansions >= max_expansions) {
            return Status::PlannerTimeout;
        }

        const real old_k1 = top_k1;
        const real old_k2 = top_k2;
        const std::size_t u = dstar_pop(d);
        ++expansions;
        dstar_set_key(d, grid, u);
        if (old_k1 < d.key1[u] ||
            (old_k1 == d.key1[u] && old_k2 < d.key2[u])) {
            dstar_push(d, u);
            continue;
        }

        const std::size_t w = grid.width;
        const std::size_t h = grid.height;
        const std::size_t ux = u % w;
        const std::size_t uy = u / w;
        if (d.g_cost[u] > d.rhs[u]) {
            d.g_cost[u] = d.rhs[u];
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0) {
                        continue;
                    }
                    const long long nx = static_cast<long long>(ux) + dx;
                    const long long ny = static_cast<long long>(uy) + dy;
                    if (nx < 0 || ny < 0 || nx >= static_cast<long long>(w) ||
                        ny >= static_cast<long long>(h)) {
                        continue;
                    }
                    dstar_update_vertex(
                        grid, d, static_cast<std::size_t>(ny) * w +
                                      static_cast<std::size_t>(nx),
                        radius, cache);
                }
            }
        } else {
            d.g_cost[u] = std::numeric_limits<real>::infinity();
            dstar_update_vertex(grid, d, u, radius, cache);
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0) {
                        continue;
                    }
                    const long long nx = static_cast<long long>(ux) + dx;
                    const long long ny = static_cast<long long>(uy) + dy;
                    if (nx < 0 || ny < 0 || nx >= static_cast<long long>(w) ||
                        ny >= static_cast<long long>(h)) {
                        continue;
                    }
                    dstar_update_vertex(
                        grid, d, static_cast<std::size_t>(ny) * w +
                                      static_cast<std::size_t>(nx),
                        radius, cache);
                }
            }
        }
    }

    if (!std::isfinite(d.g_cost[d.start_cell]) &&
        !std::isfinite(d.rhs[d.start_cell])) {
        return Status::NoPath;
    }
    if (!cost_equal(d.g_cost[d.start_cell], d.rhs[d.start_cell])) {
        return Status::NoPath;
    }
    return Status::Valid;
}

// Follow the repaired D*-Lite cost field from start to goal, then smooth the
// cell chain with the shared clearance.
Status dstar_extract(const map::GridMap& grid, DStarWorkspace& d,
                     PlannerWorkspace& ws, WaypointBuffer& out, real radius,
                     real smooth_radius, real min_turn_radius,
                     real max_segment_cells,
                     std::size_t& kept_out) {
    const std::size_t w = grid.width;
    const std::size_t cell_count = grid.width * grid.height;
    std::fill(d.dirty, d.dirty + cell_count, false);
    std::size_t count = 0;
    std::size_t cur = d.start_cell;
    d.dirty[cur] = true;
    ws.heap[count++] = cur;
    while (cur != d.goal_cell) {
        if (count >= cell_count) {
            return Status::Fault;
        }
        const std::size_t cx = cur % w;
        const std::size_t cy = cur / w;
        std::size_t best_cell = kNoCell;
        real best_cost = std::numeric_limits<real>::infinity();
        real best_goal_distance = std::numeric_limits<real>::infinity();
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                if (dx == 0 && dy == 0) {
                    continue;
                }
                const long long nx = static_cast<long long>(cx) + dx;
                const long long ny = static_cast<long long>(cy) + dy;
                if (nx < 0 || ny < 0 || nx >= static_cast<long long>(grid.width) ||
                    ny >= static_cast<long long>(grid.height)) {
                    continue;
                }
                const std::size_t n =
                    static_cast<std::size_t>(ny) * w +
                    static_cast<std::size_t>(nx);
                if (!std::isfinite(d.g_cost[n])) {
                    continue;
                }
                // A tie in the cost field must not make extraction revisit a
                // cell. The dirty array is scratch here; process_changes clears
                // it before its next use [FROM: goal_near/dstar sweep trace,
                // current task].
                if (d.dirty[n]) {
                    continue;
                }
                if (!line_is_clear(grid, cur, n, radius, ws.clearance_robot)) {
                    continue;
                }
                const bool diagonal = dx != 0 && dy != 0;
                const real step = dstar_step_cost(grid, n, diagonal, radius,
                                                   ws.clearance_robot);
                const real cost = step + d.g_cost[n];
                const real goal_distance = octile_distance(grid, n, d.goal_cell);
                if (cost < best_cost ||
                    (cost == best_cost &&
                     (goal_distance < best_goal_distance ||
                      (goal_distance == best_goal_distance && n < best_cell)))) {
                    best_cost = cost;
                    best_cell = n;
                    best_goal_distance = goal_distance;
                }
            }
        }
        if (best_cell == kNoCell) {
            return Status::NoPath;
        }
        cur = best_cell;
        d.dirty[cur] = true;
        ws.heap[count++] = cur;
    }

    if (out.data == nullptr || count > out.capacity) {
        return Status::Fault;
    }
    // D*-Lite extracts through cell centres; two cells of slack let the
    // smoother take the same 0.5 m-class shortcut that A* reaches with its
    // parent chain. The geometric clearance check below is unchanged.
    // [ASSUMED: D*-Lite-only smoothing allowance, not PH-0022 itself]
    const std::size_t kept =
        smooth_chain(grid, ws.heap, count, smooth_radius,
                     max_segment_cells + real(2), min_turn_radius,
                     ws.clearance_smooth);
    for (std::size_t i = 0; i < kept; ++i) {
        const std::size_t cell = ws.heap[i];
        out.data[i] = cell_centre(grid, cell % w, cell / w);
    }
    kept_out = kept;
    return Status::Valid;
}

// Deterministic xorshift32 for RRT. The seed is supplied by the caller.
std::uint32_t rrt_next(std::uint32_t& state) {
    std::uint32_t x = state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    state = x;
    return x;
}

real rrt_unit(std::uint32_t& state) {
    return static_cast<real>(rrt_next(state) >> 8) *
           (real(1) / real(16777216));
}

real point_distance_sq(Point2D a, Point2D b) {
    const real dx = a.x - b.x;
    const real dy = a.y - b.y;
    return dx * dx + dy * dy;
}

class AStarPlanner final : public IGlobalPlanner {
public:
    GlobalGuide plan(Point2D start, Point2D goal, map::GridMap map,
                     std::uint64_t map_generation,
                     const GlobalPlannerConfig& config,
                     PlannerWorkspace& ws, WaypointBuffer& out) const override {
        const PointView none{nullptr, 0};

        // Refuse to run without a valid resolution or grid. PH-0008 is
        // unreplaced until initialize() passes.
        if (!std::isfinite(map::kCellResolution_m) ||
            !(map::kCellResolution_m > real(0)) || !grid_is_usable(map)) {
            return GlobalGuide{Status::Fault, Reason::GridInvalid, none};
        }
        if (config.max_expansions == 0) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }
        const real robot_radius = config.guide_clearance_m;
        const real smooth_margin = PATH_SMOOTH_MARGIN_M;
        if (!std::isfinite(robot_radius) || !(robot_radius > real(0)) ||
            !std::isfinite(config.min_turn_radius_m) ||
            !(config.min_turn_radius_m > real(0)) ||
            !std::isfinite(smooth_margin) || smooth_margin < real(0)) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }
        const real smooth_radius = robot_radius + smooth_margin;
        if (!std::isfinite(smooth_radius)) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }
        // Smoothed segment cap (PH-0022).
        real max_segment_cells = real(0);
        if (!segment_cap_cells(max_segment_cells)) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }
        const std::size_t w = map.width;
        const std::size_t h = map.height;
        const std::size_t cell_count = w * h;
        if (!workspace_is_usable(ws, cell_count)) {
            return GlobalGuide{Status::Fault, Reason::PlannerWorkspaceInvalid,
                               none};
        }

        std::size_t sx = 0;
        std::size_t sy = 0;
        std::size_t gx = 0;
        std::size_t gy = 0;
        if (!point_to_cell(map, start, sx, sy)) {
            return GlobalGuide{Status::Fault, Reason::PoseOutsideMap, none};
        }
        if (!point_to_cell(map, goal, gx, gy)) {
            return GlobalGuide{Status::Fault, Reason::GoalOutsideMap, none};
        }
        const std::size_t start_cell = sy * w + sx;
        const std::size_t goal_cell = gy * w + gx;
        // Occupied endpoints are a planning outcome, not malformed input.
        // Unknown endpoints are traversable optimistically.
        if (map.cells[start_cell] == CellState::Occupied) {
            return GlobalGuide{Status::NoPath, Reason::StartOccupied, none};
        }
        if (map.cells[goal_cell] == CellState::Occupied) {
            return GlobalGuide{Status::NoPath, Reason::GoalOccupied, none};
        }
        // The physical start and goal must clear the guide radius TEB uses for
        // its own start state.
        if (inside_radius(map::clearance(map, start, point_check_radius()),
                          point_check_radius())) {
            return GlobalGuide{Status::NoPath, Reason::StartTooClose, none};
        }
        if (inside_radius(map::clearance(map, goal, point_check_radius()),
                          point_check_radius())) {
            return GlobalGuide{Status::NoPath, Reason::GoalTooClose, none};
        }

        // Resume a suspended search only when the key is unchanged. A moved
        // start, a new goal or a changed map restarts from scratch, because
        // g-costs are rooted at the start and the clearance caches describe the
        // old map [FROM: user approval, current task].
        AStarState& st = ws.astar;
        const bool same_search = st.running &&
                                 st.start_cell == start_cell &&
                                 st.goal_cell == goal_cell &&
                                 st.map_generation == map_generation;
        if (!same_search) {
            clear_clearance_caches(ws, cell_count);
            for (std::size_t i = 0; i < cell_count; ++i) {
                ws.g_cost[i] = std::numeric_limits<real>::infinity();
                ws.parent[i] = kNoCell;
                ws.closed[i] = false;
                ws.heap_slot[i] = kNoCell;
            }
            st.start_cell = start_cell;
            st.goal_cell = goal_cell;
            st.map_generation = map_generation;
            Search init{map, ws, goal_cell, 0};
            ws.g_cost[start_cell] = real(0);
            push(init, start_cell);
            st.heap_size = init.heap_size;
            st.running = true;
        }

        Search s{map, ws, goal_cell, st.heap_size};
        std::size_t expansions = 0;
        bool found = false;
        while (s.heap_size > 0) {
            const std::size_t cur = pop(s);
            if (cur == goal_cell) {
                found = true;
                break;
            }
            if (expansions == config.max_expansions) {
                // Keep the open list and the cost field. The next call with the
                // same key continues; the core keeps the previous guide while
                // this search resumes [FROM: user approval, current task].
                st.heap_size = s.heap_size;
                return GlobalGuide{Status::PlannerTimeout,
                                   Reason::PlannerBudgetExhausted, none};
            }
            ++expansions;
            ws.closed[cur] = true;

            const std::size_t cx = cur % w;
            const std::size_t cy = cur / w;
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0) {
                        continue;
                    }
                    const long long nx = static_cast<long long>(cx) + dx;
                    const long long ny = static_cast<long long>(cy) + dy;
                    if (nx < 0 || ny < 0 || nx >= static_cast<long long>(w) ||
                        ny >= static_cast<long long>(h)) {
                        continue;
                    }
                    const std::size_t ux = static_cast<std::size_t>(nx);
                    const std::size_t uy = static_cast<std::size_t>(ny);
                    const std::size_t n = uy * w + ux;
                    if (ws.closed[n]) {
                        continue;
                    }
                    if (!line_is_clear(map, cur, n, robot_radius,
                                       ws.clearance_robot)) {
                        continue;
                    }
                    const bool diagonal = dx != 0 && dy != 0;
                    const real step = diagonal ? kDiagonalCost : real(1);
                    const real tentative = ws.g_cost[cur] + step;
                    if (tentative < ws.g_cost[n]) {
                        ws.parent[n] = cur;
                        ws.g_cost[n] = tentative;
                        if (ws.heap_slot[n] == kNoCell) {
                            push(s, n);
                        } else {
                            sift_up(s, ws.heap_slot[n]);
                        }
                    }
                }
            }
        }
        st.running = false;
        st.heap_size = s.heap_size;
        if (!found) {
            return GlobalGuide{Status::NoPath, Reason::NoPath, none};
        }

        std::size_t count = 1;
        for (std::size_t c = goal_cell; c != start_cell; c = ws.parent[c]) {
            ++count;
        }
        if (out.data == nullptr || count > out.capacity) {
            return GlobalGuide{Status::Fault, Reason::BufferInvalid, none};
        }

        // Copy the parent chain into ws.heap, start first. The open list is
        // finished, so the array can be reused for this. [ASSUMED: reuse is safe
        // after the search; see Phase A]
        std::size_t k = count;
        std::size_t c = goal_cell;
        for (;;) {
            --k;
            ws.heap[k] = c;
            if (c == start_cell) {
                break;
            }
            c = ws.parent[c];
        }
        const std::size_t kept = smooth_chain(
            map, ws.heap, count, smooth_radius, max_segment_cells,
            config.min_turn_radius_m, ws.clearance_smooth);
        for (std::size_t i = 0; i < kept; ++i) {
            const std::size_t cell = ws.heap[i];
            out.data[i] = cell_centre(map, cell % w, cell / w);
        }
        std::size_t rounded = kept;
        const Status round_status = round_guide_corners(
            map, out.data, kept, out.capacity, smooth_radius,
            config.min_turn_radius_m, rounded);
        if (round_status != Status::Valid) {
            return GlobalGuide{round_status, Reason::BufferInvalid, none};
        }
        return GlobalGuide{Status::Valid, Reason::None,
                           PointView{out.data, rounded}};
    }
};

class DStarLitePlanner final : public IGlobalPlanner {
public:
    GlobalGuide plan(Point2D start, Point2D goal, map::GridMap map,
                     std::uint64_t map_generation,
                     const GlobalPlannerConfig& config,
                     PlannerWorkspace& ws, WaypointBuffer& out) const override {
        (void)map_generation;  // D*-Lite diffs the map snapshot itself.
        const PointView none{nullptr, 0};

        if (!std::isfinite(map::kCellResolution_m) ||
            !(map::kCellResolution_m > real(0)) || !grid_is_usable(map)) {
            return GlobalGuide{Status::Fault, Reason::GridInvalid, none};
        }
        if (config.max_expansions == 0) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }
        const real robot_radius = config.guide_clearance_m;
        const real smooth_margin = PATH_SMOOTH_MARGIN_M;
        if (!std::isfinite(robot_radius) || !(robot_radius > real(0)) ||
            !std::isfinite(config.min_turn_radius_m) ||
            !(config.min_turn_radius_m > real(0)) ||
            !std::isfinite(smooth_margin) || smooth_margin < real(0)) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }
        const real smooth_radius = robot_radius + smooth_margin;
        if (!std::isfinite(smooth_radius)) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }
        real max_segment_cells = real(0);
        if (!segment_cap_cells(max_segment_cells)) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }

        const std::size_t w = map.width;
        const std::size_t cell_count = map.width * map.height;
        if (!dstar_workspace_is_usable(ws, cell_count)) {
            return GlobalGuide{Status::Fault, Reason::PlannerWorkspaceInvalid,
                               none};
        }
        clear_clearance_caches(ws, cell_count);

        std::size_t sx = 0;
        std::size_t sy = 0;
        std::size_t gx = 0;
        std::size_t gy = 0;
        if (!point_to_cell(map, start, sx, sy)) {
            return GlobalGuide{Status::Fault, Reason::PoseOutsideMap, none};
        }
        if (!point_to_cell(map, goal, gx, gy)) {
            return GlobalGuide{Status::Fault, Reason::GoalOutsideMap, none};
        }
        const std::size_t start_cell = sy * w + sx;
        const std::size_t goal_cell = gy * w + gx;
        // Occupied endpoints are a planning outcome, not malformed input.
        // Unknown endpoints are traversable optimistically.
        if (map.cells[start_cell] == CellState::Occupied) {
            return GlobalGuide{Status::NoPath, Reason::StartOccupied, none};
        }
        if (map.cells[goal_cell] == CellState::Occupied) {
            return GlobalGuide{Status::NoPath, Reason::GoalOccupied, none};
        }
        if (inside_radius(map::clearance(map, start, point_check_radius()),
                          point_check_radius())) {
            return GlobalGuide{Status::NoPath, Reason::StartTooClose, none};
        }
        if (inside_radius(map::clearance(map, goal, point_check_radius()),
                          point_check_radius())) {
            return GlobalGuide{Status::NoPath, Reason::GoalTooClose, none};
        }

        DStarWorkspace& d = ws.dstar;
        const bool geometry_changed =
            !d.initialized || d.width != map.width || d.height != map.height ||
            d.origin.x != map.origin.x || d.origin.y != map.origin.y;
        const bool goal_changed = !d.initialized || d.goal_cell != goal_cell;
        if (geometry_changed || goal_changed) {
            // A D*-Lite search is rooted at the goal; a new goal invalidates
            // the old cost field, so reset it [ASSUMED: standard D*-Lite].
            dstar_initialize(map, ws, start_cell, goal_cell);
        } else {
            if (d.start_cell != start_cell) {
                d.km += octile_distance(map, start_cell, d.start_cell);
                d.start_cell = start_cell;
            }
            if (!dstar_process_changes(map, ws, robot_radius)) {
                dstar_initialize(map, ws, start_cell, goal_cell);
            }
        }

        // A map update can invalidate the current start or goal cell. Unknown
        // is traversable, so only Occupied blocks the search.
        if (map.cells[start_cell] == CellState::Occupied) {
            return GlobalGuide{Status::NoPath, Reason::StartOccupied, none};
        }
        if (map.cells[goal_cell] == CellState::Occupied) {
            return GlobalGuide{Status::NoPath, Reason::GoalOccupied, none};
        }
        if (inside_radius(map::clearance(map, start, point_check_radius()),
                          point_check_radius())) {
            return GlobalGuide{Status::NoPath, Reason::StartTooClose, none};
        }
        if (inside_radius(map::clearance(map, goal, point_check_radius()),
                          point_check_radius())) {
            return GlobalGuide{Status::NoPath, Reason::GoalTooClose, none};
        }

        Status search = dstar_compute_shortest_path(
            map, d, config.max_expansions, robot_radius, ws.clearance_robot);
        if (search == Status::NoPath) {
            // The persistent field can be left inconsistent by a map update
            // that changes a cost tie. A fresh deterministic search is a retry,
            // not a fallback: it either finds a route or proves none exists
            // [FROM: goal_near/dstar sweep trace, current task].
            dstar_initialize(map, ws, start_cell, goal_cell);
            search = dstar_compute_shortest_path(
                map, d, config.max_expansions, robot_radius,
                ws.clearance_robot);
        }
        if (search != Status::Valid) {
            const Reason reason = search == Status::PlannerTimeout
                                      ? Reason::PlannerBudgetExhausted
                                      : search == Status::NoPath
                                            ? Reason::NoPath
                                            : Reason::NumericalFault;
            return GlobalGuide{search, reason, none};
        }
        std::size_t kept = 0;
        const Status extracted =
            dstar_extract(map, d, ws, out, robot_radius, smooth_radius,
                          config.min_turn_radius_m, max_segment_cells, kept);
        if (extracted != Status::Valid) {
            return GlobalGuide{extracted,
                               extracted == Status::NoPath ? Reason::NoPath
                                                           : Reason::BufferInvalid,
                               none};
        }
        std::size_t rounded = kept;
        const Status round_status = round_guide_corners(
            map, out.data, kept, out.capacity, smooth_radius,
            config.min_turn_radius_m, rounded);
        if (round_status != Status::Valid) {
            return GlobalGuide{round_status, Reason::BufferInvalid, none};
        }
        return GlobalGuide{Status::Valid, Reason::None,
                           PointView{out.data, rounded}};
    }
};

class RrtPlanner final : public IGlobalPlanner {
public:
    GlobalGuide plan(Point2D start, Point2D goal, map::GridMap map,
                     std::uint64_t map_generation,
                     const GlobalPlannerConfig& config,
                     PlannerWorkspace& ws, WaypointBuffer& out) const override {
        (void)map_generation;  // RRT rebuilds its tree on every call.
        const PointView none{nullptr, 0};

        if (!std::isfinite(map::kCellResolution_m) ||
            !(map::kCellResolution_m > real(0)) || !grid_is_usable(map)) {
            return GlobalGuide{Status::Fault, Reason::GridInvalid, none};
        }
        if (config.max_nodes == 0 || !std::isfinite(config.rrt_step_size) ||
            !(config.rrt_step_size > real(0)) ||
            !std::isfinite(config.rrt_goal_tolerance) ||
            config.rrt_goal_tolerance < real(0) ||
            !std::isfinite(config.rrt_goal_bias) ||
            config.rrt_goal_bias < real(0) || config.rrt_goal_bias > real(1) ||
            config.rrt_seed == 0) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }
        const real robot_radius = config.guide_clearance_m;
        const real smooth_margin = PATH_SMOOTH_MARGIN_M;
        if (!std::isfinite(robot_radius) || !(robot_radius > real(0)) ||
            !std::isfinite(config.min_turn_radius_m) ||
            !(config.min_turn_radius_m > real(0)) ||
            !std::isfinite(smooth_margin) || smooth_margin < real(0)) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }
        const real smooth_radius = robot_radius + smooth_margin;
        if (!std::isfinite(smooth_radius)) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }
        real max_segment_cells = real(0);
        if (!segment_cap_cells(max_segment_cells)) {
            return GlobalGuide{Status::Fault, Reason::PlannerConfigInvalid,
                               none};
        }
        if (!rrt_workspace_is_usable(ws, config.max_nodes,
                                     map.width * map.height)) {
            return GlobalGuide{Status::Fault, Reason::PlannerWorkspaceInvalid,
                               none};
        }
        clear_clearance_caches(ws, map.width * map.height);

        std::size_t sx = 0;
        std::size_t sy = 0;
        std::size_t gx = 0;
        std::size_t gy = 0;
        if (!point_to_cell(map, start, sx, sy)) {
            return GlobalGuide{Status::Fault, Reason::PoseOutsideMap, none};
        }
        if (!point_to_cell(map, goal, gx, gy)) {
            return GlobalGuide{Status::Fault, Reason::GoalOutsideMap, none};
        }
        const std::size_t w = map.width;
        const std::size_t start_cell = sy * w + sx;
        const std::size_t goal_cell = gy * w + gx;
        // Occupied endpoints are a planning outcome, not malformed input.
        // Unknown endpoints are traversable optimistically.
        if (map.cells[start_cell] == CellState::Occupied) {
            return GlobalGuide{Status::NoPath, Reason::StartOccupied, none};
        }
        if (map.cells[goal_cell] == CellState::Occupied) {
            return GlobalGuide{Status::NoPath, Reason::GoalOccupied, none};
        }
        if (inside_radius(map::clearance(map, start, point_check_radius()),
                          point_check_radius())) {
            return GlobalGuide{Status::NoPath, Reason::StartTooClose, none};
        }
        if (inside_radius(map::clearance(map, goal, point_check_radius()),
                          point_check_radius())) {
            return GlobalGuide{Status::NoPath, Reason::GoalTooClose, none};
        }

        // A straight start-to-goal segment is the shortest possible guide.
        // Check it before building a tree so an open map does not pay RRT cost.
        if (line_is_clear(map, start_cell, goal_cell, robot_radius,
                          ws.clearance_robot)) {
            if (out.data == nullptr || out.capacity < 2) {
                return GlobalGuide{Status::Fault, Reason::BufferInvalid, none};
            }
            out.data[0] = start;
            out.data[1] = goal;
            return GlobalGuide{Status::Valid, Reason::None,
                               PointView{out.data, 2}};
        }

        RrtWorkspace& rrt = ws.rrt;
        rrt.rng_state = config.rrt_seed;
        rrt.nodes[0] = start;
        rrt.parents[0] = kNoCell;
        std::size_t node_count = 1;
        std::size_t goal_index = kNoCell;
        real goal_path_cost = std::numeric_limits<real>::infinity();

        if (std::sqrt(point_distance_sq(start, goal)) <=
            config.rrt_goal_tolerance) {
            goal_index = 0;
            goal_path_cost = real(0);
        }

        const real map_width = static_cast<real>(map.width) *
                               map::kCellResolution_m;
        const real map_height = static_cast<real>(map.height) *
                                map::kCellResolution_m;
        // Reserve one node slot for the exact goal. The sampling loop starts
        // with the root already in the tree, so it adds at most max_nodes - 2
        // nodes and the exact goal can still be appended within the bound.
        const std::size_t sample_limit =
            config.max_nodes > 1 ? config.max_nodes - 1 : 1;
        for (std::size_t attempt = 1;
             attempt < sample_limit && goal_path_cost > real(0); ++attempt) {
            Point2D sample;
            if (rrt_unit(rrt.rng_state) < config.rrt_goal_bias) {
                sample = goal;
            } else {
                sample = Point2D{
                    map.origin.x + rrt_unit(rrt.rng_state) * map_width,
                    map.origin.y + rrt_unit(rrt.rng_state) * map_height,
                };
            }

            std::size_t nearest = 0;
            real nearest_dist_sq = point_distance_sq(rrt.nodes[0], sample);
            for (std::size_t i = 1; i < node_count; ++i) {
                const real d = point_distance_sq(rrt.nodes[i], sample);
                if (d < nearest_dist_sq) {
                    nearest_dist_sq = d;
                    nearest = i;
                }
            }
            const real nearest_dist = std::sqrt(nearest_dist_sq);
            if (!(nearest_dist > real(0))) {
                continue;
            }

            Point2D next;
            if (nearest_dist <= config.rrt_step_size) {
                next = sample;
            } else {
                const real scale = config.rrt_step_size / nearest_dist;
                next = Point2D{rrt.nodes[nearest].x +
                                   (sample.x - rrt.nodes[nearest].x) * scale,
                               rrt.nodes[nearest].y +
                                   (sample.y - rrt.nodes[nearest].y) * scale};
            }

            std::size_t nix = 0;
            std::size_t niy = 0;
            std::size_t cix = 0;
            std::size_t ciy = 0;
            if (!point_to_cell(map, rrt.nodes[nearest], nix, niy) ||
                !point_to_cell(map, next, cix, ciy)) {
                continue;
            }
            const std::size_t nearest_cell = niy * w + nix;
            const std::size_t next_cell = ciy * w + cix;
            if (!line_is_clear(map, nearest_cell, next_cell, robot_radius,
                               ws.clearance_robot)) {
                continue;
            }

            rrt.nodes[node_count] = next;
            rrt.parents[node_count] = nearest;
            const std::size_t added = node_count;
            ++node_count;
            if (std::sqrt(point_distance_sq(next, goal)) <=
                config.rrt_goal_tolerance) {
                // Keep sampling and retain the cheapest goal-reaching node,
                // not the first random one. This stays within max_nodes.
                real path_cost = real(0);
                for (std::size_t cur = added; rrt.parents[cur] != kNoCell;
                     cur = rrt.parents[cur]) {
                    path_cost += std::sqrt(point_distance_sq(
                        rrt.nodes[cur], rrt.nodes[rrt.parents[cur]]));
                }
                if (path_cost < goal_path_cost) {
                    goal_path_cost = path_cost;
                    goal_index = added;
                }
            }
        }

        if (goal_index == kNoCell) {
            // max_nodes is the work budget; exhausting it is a timeout, and the
            // core keeps the previous guide while the next call retries.
            return GlobalGuide{Status::PlannerTimeout,
                               Reason::PlannerBudgetExhausted, none};
        }

        // Add the exact goal when the final edge is clear; otherwise the
        // tolerance node is the guide endpoint.
        const Point2D tolerance_node = rrt.nodes[goal_index];
        if (point_distance_sq(tolerance_node, goal) > real(0) &&
            node_count < config.max_nodes) {
            std::size_t tix = 0;
            std::size_t tiy = 0;
            if (point_to_cell(map, tolerance_node, tix, tiy) &&
                line_is_clear(map, tiy * w + tix, goal_cell, robot_radius,
                              ws.clearance_robot)) {
                rrt.nodes[node_count] = goal;
                rrt.parents[node_count] = goal_index;
                goal_index = node_count;
                ++node_count;
            }
        }

        std::size_t path_count = 0;
        for (std::size_t cur = goal_index; cur != kNoCell;
             cur = rrt.parents[cur]) {
            if (path_count >= rrt.capacity) {
                return GlobalGuide{Status::Fault, Reason::BufferInvalid, none};
            }
            rrt.path[path_count++] = cur;
            if (cur == 0) {
                break;
            }
        }
        if (path_count == 0) {
            return GlobalGuide{Status::Fault, Reason::BufferInvalid, none};
        }

        if (path_count > ws.capacity) {
            return GlobalGuide{Status::Fault, Reason::BufferInvalid, none};
        }

        // Greedy line-of-sight pull from the goal back toward the root. The
        // path array is goal-first, so the scan keeps the farthest ancestor
        // visible from the current anchor. This removes random intermediate
        // tree nodes before the cell-chain smoother sees them.
        std::size_t kept_count = 0;
        std::size_t anchor = 0;
        ws.heap[kept_count++] = rrt.path[0];
        while (anchor + 1 < path_count) {
            std::size_t next = anchor + 1;
            const Point2D anchor_point = rrt.nodes[rrt.path[anchor]];
            std::size_t ax = 0;
            std::size_t ay = 0;
            if (!point_to_cell(map, anchor_point, ax, ay)) {
                return GlobalGuide{Status::Fault, Reason::RrtStateInvalid,
                                   none};
            }
            const std::size_t anchor_cell = ay * w + ax;
            for (std::size_t j = path_count - 1; j > anchor; --j) {
                const Point2D candidate = rrt.nodes[rrt.path[j]];
                std::size_t cx = 0;
                std::size_t cy = 0;
                if (!point_to_cell(map, candidate, cx, cy)) {
                    continue;
                }
                if (line_is_clear(map, anchor_cell, cy * w + cx,
                                  robot_radius, ws.clearance_robot)) {
                    next = j;
                    break;
                }
            }
            if (kept_count >= ws.capacity) {
                return GlobalGuide{Status::Fault, Reason::BufferInvalid, none};
            }
            ws.heap[kept_count++] = rrt.path[next];
            anchor = next;
        }

        // Reverse the kept node indices into start-to-goal order, then
        // convert and deduplicate adjacent cells in the same buffer. Writing
        // at cell_count <= i never overwrites an unread node index.
        for (std::size_t i = 0; i < kept_count / 2; ++i) {
            const std::size_t tmp = ws.heap[i];
            ws.heap[i] = ws.heap[kept_count - 1 - i];
            ws.heap[kept_count - 1 - i] = tmp;
        }
        std::size_t cell_count = 0;
        for (std::size_t i = 0; i < kept_count; ++i) {
            const Point2D p = rrt.nodes[ws.heap[i]];
            std::size_t ix = 0;
            std::size_t iy = 0;
            if (!point_to_cell(map, p, ix, iy)) {
                return GlobalGuide{Status::Fault, Reason::RrtStateInvalid,
                                   none};
            }
            const std::size_t cell = iy * w + ix;
            if (cell_count == 0 || ws.heap[cell_count - 1] != cell) {
                if (cell_count >= ws.capacity) {
                    return GlobalGuide{Status::Fault, Reason::BufferInvalid, none};
                }
                ws.heap[cell_count++] = cell;
            }
        }
        if (cell_count == 0 || out.data == nullptr ||
            cell_count > out.capacity) {
            return GlobalGuide{Status::Fault, Reason::BufferInvalid, none};
        }

        const std::size_t kept = smooth_chain(
            map, ws.heap, cell_count, smooth_radius, max_segment_cells,
            config.min_turn_radius_m, ws.clearance_smooth);
        for (std::size_t i = 0; i < kept; ++i) {
            const std::size_t cell = ws.heap[i];
            out.data[i] = cell_centre(map, cell % w, cell / w);
        }
        std::size_t rounded = kept;
        const Status round_status = round_guide_corners(
            map, out.data, kept, out.capacity, smooth_radius,
            config.min_turn_radius_m, rounded);
        if (round_status != Status::Valid) {
            return GlobalGuide{round_status, Reason::BufferInvalid, none};
        }
        return GlobalGuide{Status::Valid, Reason::None,
                           PointView{out.data, rounded}};
    }
};

// Used for an invalid enum value. Always Status::Fault, so the caller sees the
// failure rather than a silent switch to another planner.
class UnimplementedPlanner final : public IGlobalPlanner {
public:
    GlobalGuide plan(Point2D, Point2D, map::GridMap, std::uint64_t,
                     const GlobalPlannerConfig&, PlannerWorkspace&,
                     WaypointBuffer&) const override {
        return GlobalGuide{Status::Fault, Reason::PlannerKindInvalid,
                           PointView{nullptr, 0}};
    }
};

}  // namespace

GoalApproachStatus shape_goal_approach(Pose2D pose, Point2D goal,
                                       map::GridMap grid,
                                       const GlobalPlannerConfig& config,
                                       WaypointBuffer& out,
                                       GlobalGuide& guide) {
    if (guide.status != Status::Valid || guide.waypoints.data == nullptr ||
        guide.waypoints.count < 2 || out.data == nullptr) {
        return GoalApproachStatus::NotNeeded;
    }
    if (guide.waypoints.data != out.data) {
        // The guide does not point into the caller buffer, so its tail cannot
        // be rewritten in place. The Core always passes the same buffer.
        return GoalApproachStatus::NotNeeded;
    }
    if (out.capacity < guide.waypoints.count) {
        return GoalApproachStatus::BufferTooSmall;
    }
    const real radius = config.min_turn_radius_m;
    const real clearance = config.guide_clearance_m;
    const real smooth = clearance + static_cast<real>(PATH_SMOOTH_MARGIN_M);
    if (!std::isfinite(radius) || !(radius > real(0)) ||
        !std::isfinite(clearance) || !(clearance > real(0)) ||
        !std::isfinite(smooth) || !(smooth > real(0)) ||
        !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
        !std::isfinite(pose.theta) || !std::isfinite(goal.x) ||
        !std::isfinite(goal.y)) {
        return GoalApproachStatus::NotNeeded;
    }

    const real gx = goal.x - pose.x;
    const real gy = goal.y - pose.y;
    const real distance = std::sqrt(gx * gx + gy * gy);
    const real trigger = real(2) * radius;
    const bool close = distance <= trigger + real(1e-5);
    const real heading_error = std::fabs(
        wrap_to_pi(std::atan2(gy, gx) - pose.theta));
    // Only a goal that is genuinely abeam or behind (more than a quarter turn
    // from the current heading, inside one turning diameter) asks for a
    // connector. An unrounded corner alone is not enough: ordinary tight goals
    // are still trackable by TEB, and treating them as infeasible would stop a
    // certified run [FROM: goal_near/A* trace, current task].
    const bool heading_needs =
        close && heading_error > kPiValue / real(2) + real(1e-4);
    if (!heading_needs) {
        return GoalApproachStatus::NotNeeded;
    }

    bool saw_buffer = false;
    const int sides[2] = {1, -1};
    const auto try_anchor = [&](Pose2D anchor, std::size_t keep,
                                bool write_anchor) -> bool {
        bool found = false;
        int best_side = 0;
        ForwardConnector best{};
        for (const int side : sides) {
            ForwardConnector connector;
            if (!make_forward_connector(grid, anchor, goal, radius, smooth,
                                        clearance, side, connector)) {
                continue;
            }
            if (!found || connector.length < best.length - real(1e-5)) {
                best = connector;
                best_side = side;
                found = true;
            }
        }
        if (!found) {
            return false;
        }
        const std::size_t needed = best.arc_steps + best.straight_steps +
                                   (write_anchor ? 1 : 0);
        if (keep + needed > out.capacity) {
            saw_buffer = true;
            return false;
        }
        std::size_t write = keep;
        if (write_anchor) {
            out.data[write++] = Point2D{anchor.x, anchor.y};
        }
        for (std::size_t i = 1; i <= best.arc_steps; ++i) {
            const real fraction =
                static_cast<real>(i) / static_cast<real>(best.arc_steps);
            const real angle = best.arc_start_angle +
                               static_cast<real>(best_side) *
                                   best.arc_sweep * fraction;
            out.data[write++] =
                Point2D{best.center.x + radius * std::cos(angle),
                        best.center.y + radius * std::sin(angle)};
        }
        const real dx = goal.x - best.tangent.x;
        const real dy = goal.y - best.tangent.y;
        for (std::size_t i = 1; i <= best.straight_steps; ++i) {
            const real fraction =
                static_cast<real>(i) /
                static_cast<real>(best.straight_steps);
            out.data[write++] =
                Point2D{best.tangent.x + fraction * dx,
                        best.tangent.y + fraction * dy};
        }
        guide.waypoints = PointView{out.data, write};
        guide.reason = Reason::None;
        return true;
    };

    // Prefer the connector from the car's current pose: it is the only one
    // that checks the approach against the actual heading. If it is blocked,
    // try the guide tail from the goal backwards.
    if (try_anchor(pose, 0, true)) {
        return GoalApproachStatus::Rewritten;
    }
    for (std::size_t k = guide.waypoints.count - 1; k > 0; --k) {
        const Point2D previous = guide.waypoints.data[k - 1];
        const Point2D current = guide.waypoints.data[k];
        const real ux = current.x - previous.x;
        const real uy = current.y - previous.y;
        const real length = std::sqrt(ux * ux + uy * uy);
        if (!(length > real(1e-6))) {
            continue;
        }
        const Pose2D anchor{current.x, current.y, std::atan2(uy, ux)};
        if (try_anchor(anchor, k + 1, false)) {
            return GoalApproachStatus::Rewritten;
        }
    }
    return saw_buffer ? GoalApproachStatus::BufferTooSmall
                      : GoalApproachStatus::Infeasible;
}

std::unique_ptr<IGlobalPlanner> make_global_planner(GlobalPlannerKind kind) {
    switch (kind) {
        case GlobalPlannerKind::AStar:
            return std::make_unique<AStarPlanner>();
        case GlobalPlannerKind::DStarLite:
            return std::make_unique<DStarLitePlanner>();
        case GlobalPlannerKind::RRT:
            return std::make_unique<RrtPlanner>();
    }
    return std::make_unique<UnimplementedPlanner>();
}

bool needs_replan(const PlanCache& cache, Point2D goal,
                  std::uint64_t map_generation, double now) {
    if (!cache.valid) {
        return true;
    }
    if (goal.x != cache.goal.x || goal.y != cache.goal.y) {
        return true;
    }
    if (map_generation != cache.map_generation) {
        return true;
    }
    // Also true for NaN and for a clock that went backwards.
    if (!(now >= cache.planned_at)) {
        return true;
    }
    return (now - cache.planned_at) >= GLOBAL_PLANNER_REPLAN_PERIOD_S;
}

void record_plan(PlanCache& cache, Point2D goal,
                 std::uint64_t map_generation, double now) {
    cache.valid = true;
    cache.goal = goal;
    cache.map_generation = map_generation;
    cache.planned_at = now;
}

}  // namespace core::global_planner
