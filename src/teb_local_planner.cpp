// TEB local planner implementation. Header: include/core/stages/teb_local_planner.hpp.
//
// Model: kinematic bicycle, x' = v cos(theta), y' = v sin(theta),
// theta' = v tan(delta) / L [ASSUMED: standard Ackermann kinematics; no
// dynamics or slip model is given in AGENTS.md].
//
// Decision variables: speed and steering for each horizon step. Every
// candidate is projected onto the limits (speed box, acceleration, steering
// box, steering rate) before cost evaluation, so the output is always feasible.
//
// Cost: guide distance, obstacle clearance violation, speed error, speed
// change and steering change. Optimization is fixed-iteration projected
// finite-difference descent. A step is accepted only when it lowers the cost.
//
// Performance: the obstacle term uses the Euclidean clearance distance field
// that the map manager builds when the composed grid changes, so this stage
// never scans the whole grid, and the exact map::clearance() scan runs only
// where the field cannot prove the pose is already clear [FROM: Phase A
// approval, Task 1].
// The guide term works in squared distances, so no square root is taken there.
// [FROM: Phase A approval, A1-A7]
//
// Every per-call buffer comes from TebWorkspace, so solve() does not allocate
// [FROM: user approval, Q2].

#include "core/stages/teb_local_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace core::teb {
namespace {

constexpr real kPi = 3.14159265358979323846F;  // [FROM: mathematical constant]
constexpr real kNaN = std::numeric_limits<real>::quiet_NaN();
constexpr real kInf = std::numeric_limits<real>::infinity();

// Time is checked as double so callers cannot narrow a duration by accident.
// One template instead of two overloads: under CORE_REAL_DOUBLE the `real`
// and `double` overloads would collapse to the same signature [FROM: user
// approval, Phase A finding].
template <typename T>
bool is_finite(T v) {
    return std::isfinite(static_cast<double>(v));
}

bool is_non_negative(real v) { return std::isfinite(v) && v >= real(0); }

// Rounding tolerance for input-limit checks, relative to the limit itself.
// 1e-5 is about 33 ULP at 0.3 m/s [FROM: Phase A approval, C1-C3].
constexpr real kInputTolerance = real(1e-5);

// Wraps an angle to (-pi, pi].
real wrap_angle(real a) {
    real w = std::fmod(a + kPi, real(2) * kPi);
    if (w <= real(0)) {
        w += real(2) * kPi;
    }
    return w - kPi;
}

// The body as a 3-circle covering of the rectangular footprint. The circles
// have radius ROBOT_WIDTH_M / 2 and centres on the base_link x axis at the
// rear cap, the midpoint and the front cap [FROM: user approval, current task].
constexpr std::size_t kFootprintCircles = 3;

struct Footprint {
    real radius;                    // m; one circle radius
    real offset[kFootprintCircles]; // m; circle centres along base_link +x
};

// True when the three equal circles cover the body span
// [-ROBOT_REAR_EXTENT_M, +ROBOT_FRONT_EXTENT_M]. The union covers the rectangle
// when the span is at least one diameter and the circle spacing is at most one
// diameter; both follow from front + rear >= width with the centres below.
bool footprint_valid() {
    const real width = static_cast<real>(ROBOT_WIDTH_M);
    const real front = static_cast<real>(ROBOT_FRONT_EXTENT_M);
    const real rear = static_cast<real>(ROBOT_REAR_EXTENT_M);
    return std::isfinite(width) && width > real(0) &&
           std::isfinite(front) && front > real(0) &&
           std::isfinite(rear) && rear > real(0) &&
           front + rear >= width;
}

Footprint make_footprint() {
    const real r = static_cast<real>(ROBOT_WIDTH_M) / real(2);
    const real rear_centre = -static_cast<real>(ROBOT_REAR_EXTENT_M) + r;
    const real front_centre = static_cast<real>(ROBOT_FRONT_EXTENT_M) - r;
    return Footprint{r,
                     {rear_centre, (rear_centre + front_centre) / real(2),
                      front_centre}};
}

// True when every placeholder used by this stage is replaced. A zero or NaN
// placeholder is not a valid physical value. The steering limit must be below
// pi/2, where tan() is finite. The speed policy must be self-consistent: the
// deadband minimum cannot exceed the unknown-space cap, and the cap cannot
// exceed the speed box [FROM: user approval, current task].
bool placeholders_replaced() {
    const double max_steer = static_cast<double>(MAX_STEER_RAD);
    const double max_speed = static_cast<double>(MAX_SPEED_MPS);
    const double max_reverse = static_cast<double>(MAX_REVERSE_SPEED_MPS);
    const double min_speed = static_cast<double>(MIN_SPEED_MPS);
    const double unknown_speed = static_cast<double>(UNKNOWN_SPEED_MPS);
    return WHEELBASE_M > 0.0 && max_steer > 0.0 &&
           max_steer < static_cast<double>(kPi) / 2.0 && max_speed > 0.0 &&
           max_reverse > 0.0 && max_reverse <= max_speed &&
           footprint_valid() && GOAL_TOLERANCE_M > 0.0F &&
           min_speed > 0.0 && unknown_speed >= min_speed &&
           unknown_speed <= max_speed && MAX_ACCEL_MPS2 > 0.0 &&
           MAX_STEER_RATE_RADPS > 0.0 && map::kCellResolution_m > real(0);
}

bool config_valid(const TebConfig& c) {
    // A zero target is a valid stop request. Any nonzero target below the
    // deadband minimum is not producible, so it is a configuration fault
    // rather than a command the projection would silently round
    // [FROM: user approval, current task].
    const bool target_ok =
        is_finite(c.target_speed) &&
        c.target_speed >= real(0) &&
        c.target_speed <= static_cast<real>(MAX_SPEED_MPS) &&
        (c.target_speed == real(0) ||
         c.target_speed >= static_cast<real>(MIN_SPEED_MPS));
    return c.horizon_steps >= 1 && c.horizon_steps <= kMaxHorizonSteps &&
           is_finite(c.step_dt) && c.step_dt > 0.0 && target_ok &&
           c.min_horizon_steps >= 1 &&
           c.min_horizon_steps <= c.horizon_steps &&
           is_finite(c.step_size) && c.step_size > real(0) &&
           is_finite(c.fd_epsilon) && c.fd_epsilon > real(0) &&
           is_finite(c.lookahead_distance_m) &&
           c.lookahead_distance_m > real(0) &&
           is_non_negative(c.w_guide) && is_non_negative(c.w_obstacle) &&
           is_non_negative(c.w_progress) &&
           is_non_negative(c.w_lookahead) &&
           is_non_negative(c.w_speed) && is_non_negative(c.w_accel) &&
           is_non_negative(c.w_steer_change) &&
           is_non_negative(c.planning_margin_m);
}

bool grid_is_usable(const map::GridMap& g) {
    if (g.width == 0 || g.height == 0 || g.cells == nullptr) {
        return false;
    }
    if (g.width > std::numeric_limits<std::size_t>::max() / g.height) {
        return false;
    }
    return is_finite(g.origin.x) && is_finite(g.origin.y);
}

// Projection of a point onto the guide, with its arc-length coordinate and the
// segment that produced it. Projection starts at `start_segment`, so a
// trajectory point cannot jump backwards along a folded guide. The search is
// linear from that segment to the end; the guide is small and the warm start
// and cost reuse the same projection [FROM: user approval, current task].
struct GuideProjection {
    real distance_sq;
    real s;
    std::size_t segment;
};

GuideProjection project_on_guide(const global_planner::PointView& guide,
                                 Point2D p, std::size_t start_segment) {
    if (guide.data == nullptr || guide.count == 0) {
        return GuideProjection{kInf, real(0), 0};
    }
    if (guide.count == 1) {
        const real dx = p.x - guide.data[0].x;
        const real dy = p.y - guide.data[0].y;
        return GuideProjection{dx * dx + dy * dy, real(0), 0};
    }
    const std::size_t last_segment = guide.count - 2;
    const std::size_t first = std::min(start_segment, last_segment);
    real cumulative = real(0);
    for (std::size_t i = 0; i < first; ++i) {
        const real dx = guide.data[i + 1].x - guide.data[i].x;
        const real dy = guide.data[i + 1].y - guide.data[i].y;
        cumulative += std::sqrt(dx * dx + dy * dy);
    }
    real best_sq = kInf;
    real best_s = cumulative;
    std::size_t best_segment = first;
    real segment_start = cumulative;
    for (std::size_t i = first; i <= last_segment; ++i) {
        const Point2D a = guide.data[i];
        const Point2D b = guide.data[i + 1];
        const real vx = b.x - a.x;
        const real vy = b.y - a.y;
        const real len2 = vx * vx + vy * vy;
        const real len = std::sqrt(len2);
        real t = real(0);
        if (len2 > real(0)) {
            t = std::clamp(((p.x - a.x) * vx + (p.y - a.y) * vy) / len2,
                           real(0), real(1));
        }
        const real dx = p.x - (a.x + t * vx);
        const real dy = p.y - (a.y + t * vy);
        const real d2 = dx * dx + dy * dy;
        if (d2 < best_sq) {
            best_sq = d2;
            best_s = segment_start + t * len;
            best_segment = i;
        }
        segment_start += len;
    }
    if (!std::isfinite(best_sq)) {
        const Point2D a = guide.data[0];
        const real dx = p.x - a.x;
        const real dy = p.y - a.y;
        return GuideProjection{dx * dx + dy * dy, real(0), 0};
    }
    return GuideProjection{best_sq, best_s, best_segment};
}

real guide_length(const global_planner::PointView& guide) {
    real length = real(0);
    for (std::size_t i = 0; i + 1 < guide.count; ++i) {
        const real dx = guide.data[i + 1].x - guide.data[i].x;
        const real dy = guide.data[i + 1].y - guide.data[i].y;
        length += std::sqrt(dx * dx + dy * dy);
    }
    return length;
}

// Point and tangent heading at arc length s. At the end of the guide the last
// non-degenerate segment heading is held.
void point_at_s(const global_planner::PointView& guide, real s, Point2D& point,
                real& heading) {
    if (guide.data == nullptr || guide.count == 0) {
        point = Point2D{real(0), real(0)};
        heading = real(0);
        return;
    }
    if (guide.count == 1) {
        point = guide.data[0];
        heading = real(0);
        return;
    }
    real remaining = std::max(s, real(0));
    real last_heading = real(0);
    for (std::size_t i = 0; i + 1 < guide.count; ++i) {
        const Point2D a = guide.data[i];
        const Point2D b = guide.data[i + 1];
        const real vx = b.x - a.x;
        const real vy = b.y - a.y;
        const real len = std::sqrt(vx * vx + vy * vy);
        if (len > real(0)) {
            last_heading = std::atan2(vy, vx);
            if (remaining <= len) {
                const real t = remaining / len;
                point = Point2D{a.x + t * vx, a.y + t * vy};
                heading = last_heading;
                return;
            }
            remaining -= len;
        }
    }
    point = guide.data[guide.count - 1];
    heading = last_heading;
}

// Everything the cost and projection need, fixed for one solve() call.
struct Problem {
    Pose2D start;
    real v0;     // m/s; initial speed (validated against PH-0004)
    real delta0; // rad; initial steering (validated against PH-0002)
    global_planner::PointView guide;
    map::GridMap costmap;
    TebConfig cfg;
    Footprint body;               // 3-circle covering of the footprint
    const real* clearance_field;  // m; Occupied clearance at every cell centre
    real clear_gate;              // m; aimed radius plus half a cell diagonal
    real guide_s0;                // m; start-pose arc length on the guide
    real guide_length;            // m; total guide arc length
    std::size_t guide_start_segment;  // segment containing the start pose
    real lookahead_heading;       // rad; guide tangent at the lookahead point
    real progress_speed;          // m/s; reference speed for progress targets
};

// True when the clearance field proves, without scanning, that the point is at
// least the aimed radius from every Occupied cell and from the grid border. The
// field holds the clearance at the cell centre; a point anywhere inside that
// cell is at most half a cell diagonal closer to any source, so the field
// value minus half a diagonal bounds the point clearance from below. Testing
// `field >= radius + half diagonal` therefore proves `clearance(p) >= radius`
// [FROM: Phase A approval, A3].
bool field_proves_clear(const Problem& pr, Point2D p) {
    const map::GridMap& g = pr.costmap;
    const real fx = std::floor((p.x - g.origin.x) / map::kCellResolution_m);
    const real fy = std::floor((p.y - g.origin.y) / map::kCellResolution_m);
    if (!(fx >= real(0)) || !(fy >= real(0))) {
        return false;  // Also false for NaN: fall back to the exact scan.
    }
    const auto ix = static_cast<std::size_t>(fx);
    const auto iy = static_cast<std::size_t>(fy);
    if (ix >= g.width || iy >= g.height) {
        return false;
    }
    return pr.clearance_field[iy * g.width + ix] >= pr.clear_gate;
}

// Centre of one footprint circle for a pose. The offset is along base_link +x;
// lateral offset is zero by construction [FROM: user approval, current task].
Point2D circle_centre(const Pose2D& pose, real offset) {
    return Point2D{pose.x + offset * std::cos(pose.theta),
                   pose.y + offset * std::sin(pose.theta)};
}

// True when p lies in an Unknown cell. Unknown space is traversable at
// UNKNOWN_SPEED_MPS; a cell lookup is exact and O(1). Points outside the grid
// are not Unknown: the final collision gate rejects them through the border
// term of map::clearance() [FROM: user approval, current task].
bool unknown_cell(const Problem& pr, Point2D p) {
    const map::GridMap& g = pr.costmap;
    const real fx = std::floor((p.x - g.origin.x) / map::kCellResolution_m);
    const real fy = std::floor((p.y - g.origin.y) / map::kCellResolution_m);
    if (!(fx >= real(0)) || !(fy >= real(0))) {
        return false;  // Also false for NaN.
    }
    const auto ix = static_cast<std::size_t>(fx);
    const auto iy = static_cast<std::size_t>(fy);
    if (ix >= g.width || iy >= g.height) {
        return false;
    }
    return g.cells[iy * g.width + ix] == map::CellState::Unknown;
}

// Forward-simulates the bicycle model. x holds N speeds, then N steering angles.
void rollout(const Problem& pr, const real* x, Pose2D* poses) {
    const std::size_t n = pr.cfg.horizon_steps;
    const real dt = static_cast<real>(pr.cfg.step_dt);
    poses[0] = pr.start;
    for (std::size_t k = 0; k < n; ++k) {
        const Pose2D s = poses[k];
        const real v = x[k];
        const real delta = x[n + k];
        poses[k + 1] = Pose2D{
            s.x + v * std::cos(s.theta) * dt,
            s.y + v * std::sin(s.theta) * dt,
            wrap_angle(s.theta + v * std::tan(delta) / static_cast<real>(WHEELBASE_M) * dt)};
    }
}

real total_cost(const Problem& pr, const real* x, Pose2D* poses) {
    const std::size_t n = pr.cfg.horizon_steps;
    // Every footprint circle aims one planning margin plus one half-cell
    // diagonal outside its physical radius. The half diagonal compensates for
    // map::clearance() being sampled at cell centres: the true clearance of a
    // point can be up to that much smaller than the cell-centre field reports
    // [FROM: box/A* trace, current task].
    const real aimed_radius = pr.clear_gate;
    rollout(pr, x, poses);

    real j = real(0);
    const real dt = static_cast<real>(pr.cfg.step_dt);
    GuideProjection previous{real(0), pr.guide_s0, pr.guide_start_segment};
    for (std::size_t k = 1; k <= n; ++k) {
        const Point2D p{poses[k].x, poses[k].y};
        const GuideProjection projection =
            project_on_guide(pr.guide, p, previous.segment);
        // Progress is monotonic: a trajectory point may stay at the same arc
        // length, but it cannot jump back to an earlier part of a folded
        // guide [FROM: user approval, current task].
        const real s = std::max(projection.s, previous.s);
        const real s_ref = std::min(
            pr.guide_s0 + pr.progress_speed * dt * static_cast<real>(k),
            pr.guide_length);
        j += pr.cfg.w_guide * projection.distance_sq +
             pr.cfg.w_progress * (s - s_ref) * (s - s_ref);
        previous = GuideProjection{projection.distance_sq, s, projection.segment};
        // The 3-circle covering is the collision model. Each circle is tested
        // independently, so a corner or a wall between circle centres cannot be
        // missed [FROM: user approval, current task].
        for (std::size_t c = 0; c < kFootprintCircles; ++c) {
            const Point2D centre = circle_centre(poses[k], pr.body.offset[c]);
            // The field proves the centre clear of every Occupied cell and the
            // grid border, so the exact scan would return a zero violation.
            // Skipping it changes no cost, only the number of cells scanned
            // [A3].
            real violation = real(0);
            if (!field_proves_clear(pr, centre)) {
                violation = std::max(
                    real(0), aimed_radius -
                                 map::clearance(pr.costmap, centre, aimed_radius));
            }
            j += pr.cfg.w_obstacle * violation * violation;
        }
    }
    if (n > 0 && pr.cfg.w_lookahead > real(0)) {
        const real heading_error =
            wrap_angle(poses[n].theta - pr.lookahead_heading);
        j += pr.cfg.w_lookahead * heading_error * heading_error;
    }
    for (std::size_t k = 0; k < n; ++k) {
        const real v = x[k];
        const real v_prev = k == 0 ? pr.v0 : x[k - 1];
        const real delta = x[n + k];
        const real d_prev = k == 0 ? pr.delta0 : x[n + k - 1];
        const real e_speed = v - pr.cfg.target_speed;
        const real e_accel = v - v_prev;
        const real e_steer = delta - d_prev;
        j += pr.cfg.w_speed * e_speed * e_speed + pr.cfg.w_accel * e_accel * e_accel +
             pr.cfg.w_steer_change * e_steer * e_steer;
    }
    return j;
}

// Projects x onto the limits, in order. Each speed is clamped to the forward
// speed box, the acceleration window around the previous speed, the
// minimum-speed deadband and the unknown-space cap. Each steering angle is
// clamped to the steering box and to the rate window around the previous angle.
// Both windows contain the previous value, so the clamp bounds are ordered and
// the result is always feasible.
//
// TEB is forward-only: reverse is the Core recovery supervisor's job. The
// deadband maps any nonzero forward speed below MIN_SPEED_MPS to MIN_SPEED_MPS
// when the acceleration window can reach it, otherwise to zero. The command
// set is {0} union [MIN_SPEED_MPS, MAX_SPEED_MPS], so the car is never asked
// for a speed in the stall band [FROM: floor-test measurement and user
// approval, current task].
//
// The unknown cap lowers a speed whose step starts in, or ends in, an Unknown
// cell. It decelerates inside the acceleration window; if the window cannot
// reach the cap in one step, it commands the fastest allowed deceleration and
// the next steps finish the job. The cap is therefore a best-effort physical
// limit, not a reason to reject an otherwise safe plan.
// `poses` is caller scratch (workspace.trajectory); project() overwrites it.
void project(const Problem& pr, real* x, Pose2D* poses) {
    const std::size_t n = pr.cfg.horizon_steps;
    const real dt = static_cast<real>(pr.cfg.step_dt);
    const real v_max = static_cast<real>(MAX_SPEED_MPS);
    const real v_min = static_cast<real>(MIN_SPEED_MPS);
    const real v_unknown = static_cast<real>(UNKNOWN_SPEED_MPS);
    const real dv_max = static_cast<real>(MAX_ACCEL_MPS2) * dt;
    const real d_max = static_cast<real>(MAX_STEER_RAD);
    const real dd_max = static_cast<real>(MAX_STEER_RATE_RADPS) * dt;

    // Steering is independent of the speed limits, so it is projected first.
    real d_prev = pr.delta0;
    for (std::size_t k = 0; k < n; ++k) {
        const real lo = std::max(-d_max, d_prev - dd_max);
        const real hi = std::min(d_max, d_prev + dd_max);
        x[n + k] = std::clamp(x[n + k], lo, hi);
        d_prev = x[n + k];
    }

    poses[0] = pr.start;
    // A measured negative speed can remain from a just-finished recovery; the
    // first forward command is a stop, not a reverse request.
    real v_prev = std::max(real(0), pr.v0);
    for (std::size_t k = 0; k < n; ++k) {
        const real lo = std::max(real(0), v_prev - dv_max);
        const real hi = std::min(v_max, v_prev + dv_max);
        real v = std::clamp(x[k], lo, hi);

        const Pose2D start{poses[k].x, poses[k].y, poses[k].theta};
        const auto next_pose = [&start, &x, n, k, dt](real speed) {
            return Pose2D{
                start.x + speed * std::cos(start.theta) * dt,
                start.y + speed * std::sin(start.theta) * dt,
                wrap_angle(start.theta + speed * std::tan(x[n + k]) /
                                            static_cast<real>(WHEELBASE_M) * dt)};
        };
        Pose2D next = next_pose(v);
        const bool unknown =
            unknown_cell(pr, Point2D{start.x, start.y}) ||
            unknown_cell(pr, Point2D{next.x, next.y});
        if (unknown && v > v_unknown) {
            v = std::max(v_unknown, lo);
        }

        if (v > real(0) && v < v_min) {
            v = v_min <= hi ? v_min : real(0);
        }

        x[k] = v;
        next = next_pose(v);
        poses[k + 1] = next;
        v_prev = v;
    }
}

LocalPlan invalid_plan(Status status, Reason reason) {
    return LocalPlan{kNaN, kNaN, PoseView{nullptr, 0}, status, reason};
}

// Byte ranges [p, p + bytes) overlap. A range that wraps uintptr_t is treated
// as overlapping so an impossible pointer can never pass the alias check.
bool ranges_overlap(const void* a, std::size_t a_bytes, const void* b,
                    std::size_t b_bytes) {
    if (a_bytes == 0 || b_bytes == 0) {
        return false;
    }
    const std::uintptr_t a0 = reinterpret_cast<std::uintptr_t>(a);
    const std::uintptr_t b0 = reinterpret_cast<std::uintptr_t>(b);
    const std::uintptr_t max = std::numeric_limits<std::uintptr_t>::max();
    if (a0 > max - a_bytes || b0 > max - b_bytes) {
        return true;
    }
    return a0 < b0 + b_bytes && b0 < a0 + a_bytes;
}

// The workspace arrays must be pairwise non-overlapping: touching storage
// would let one update overwrite another, silently corrupting the descent.
bool workspace_is_usable(const TebWorkspace& ws, std::size_t dim,
                         std::size_t poses) {
    if (ws.decision_capacity < dim || ws.trajectory_capacity < poses) {
        return false;
    }
    const real* const arrays[4] = {ws.x, ws.grad, ws.probe, ws.cand};
    for (const real* a : arrays) {
        if (a == nullptr) {
            return false;
        }
    }
    const std::size_t decision_bytes = dim * sizeof(real);
    const std::size_t trajectory_bytes = poses * sizeof(Pose2D);
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = i + 1; j < 4; ++j) {
            if (ranges_overlap(arrays[i], decision_bytes, arrays[j],
                               decision_bytes)) {
                return false;
            }
        }
    }
    if (ws.trajectory == nullptr) {
        return false;
    }
    for (const real* a : arrays) {
        if (ranges_overlap(a, decision_bytes, ws.trajectory,
                           trajectory_bytes)) {
            return false;
        }
    }
    return true;
}

}  // namespace

LocalPlan TebLocalPlanner::solve(const InputSnapshot& snapshot,
                                 const odometry::OdometryEstimate& odometry,
                                 const global_planner::GlobalGuide& guide,
                                 map::GridMap costmap,
                                 const map::DistanceField& field,
                                 const TebConfig& config,
                                 TebWorkspace& workspace) const {
    // Placeholders and configuration. Invalid input is a Fault, never a fallback.
    if (!placeholders_replaced() || !config_valid(config)) {
        return invalid_plan(Status::Fault, Reason::TebConfigInvalid);
    }
    if (!grid_is_usable(costmap)) {
        return invalid_plan(Status::Fault, Reason::TebGridInvalid);
    }

    // Upstream status is propagated, so a stale or no-path input is not hidden.
    if (odometry.status != Status::Valid) {
        return invalid_plan(odometry.status, Reason::OdometryInvalid);
    }
    const Pose2D& pose = snapshot.pose;
    if (!is_finite(pose.x) || !is_finite(pose.y) || !is_finite(pose.theta)) {
        return invalid_plan(Status::Fault, Reason::PoseInvalid);
    }

    // Arrival is a successful terminal state and is checked before the guide: a
    // reached goal needs no route. A NaN goal is no-goal mode, never arrival
    // [FROM: user approval, current task].
    if (is_finite(snapshot.goal.x) && is_finite(snapshot.goal.y)) {
        const real dx = snapshot.goal.x - pose.x;
        const real dy = snapshot.goal.y - pose.y;
        const real distance = std::sqrt(dx * dx + dy * dy);
        if (is_finite(distance) &&
            distance <= static_cast<real>(GOAL_TOLERANCE_M)) {
            return LocalPlan{real(0), real(0), PoseView{nullptr, 0},
                             Status::GoalReached, Reason::None};
        }
    }

    if (guide.status != Status::Valid) {
        return invalid_plan(guide.status, guide.reason);
    }
    if (guide.waypoints.data == nullptr || guide.waypoints.count == 0) {
        return invalid_plan(Status::Fault, Reason::GuideInvalid);
    }
    for (std::size_t i = 0; i < guide.waypoints.count; ++i) {
        if (!is_finite(guide.waypoints.data[i].x) || !is_finite(guide.waypoints.data[i].y)) {
            return invalid_plan(Status::Fault, Reason::GuideInvalid);
        }
    }

    // Initial state. The initial speed and steering must already lie inside
    // the limits, so the projection below is always feasible.
    if (!is_finite(odometry.forward_speed) || !is_finite(snapshot.steering_angle)) {
        return invalid_plan(Status::Fault, Reason::PoseInvalid);
    }
    // The measured speed is an initial condition, not a command. The command
    // projection below enforces [0, MAX_SPEED_MPS], so a finite measurement
    // outside the box (motor overshoot, or the car coasting after a reverse) is
    // saturated to the same box instead of faulting the run. The saturation is
    // reported on the Valid plan; a non-finite speed stays a Fault [FROM:
    // floor feedback, Item 16].
    const real v_upper = static_cast<real>(MAX_SPEED_MPS);
    const real v_lower = -static_cast<real>(MAX_REVERSE_SPEED_MPS);
    real measured_speed = odometry.forward_speed;
    bool speed_clamped = false;
    if (measured_speed > v_upper) {
        measured_speed = v_upper;
        speed_clamped = true;
    } else if (measured_speed < v_lower) {
        measured_speed = v_lower;
        speed_clamped = true;
    }
    const real steer_limit =
        static_cast<real>(MAX_STEER_RAD) * (real(1) + kInputTolerance);
    if (std::fabs(snapshot.steering_angle) > steer_limit) {
        return invalid_plan(Status::Fault, Reason::StateInvalid);
    }

    // Horizon by guide arc length, not by waypoint count. Waypoint count says
    // nothing about physical length: a two-point guide can be 2 m long and a
    // seven-point guide can be 0.2 m long [FROM: user approval, current task].
    const real path_length = guide_length(guide.waypoints);
    const real progress_speed =
        std::max({std::fabs(config.target_speed),
                  static_cast<real>(MIN_SPEED_MPS),
                  std::fabs(measured_speed)});
    const real step_distance =
        progress_speed * static_cast<real>(config.step_dt);
    TebConfig effective = config;
    if (path_length <= real(0)) {
        effective.horizon_steps = config.min_horizon_steps;
    } else if (path_length <
               step_distance * static_cast<real>(config.horizon_steps)) {
        const std::size_t reduced = static_cast<std::size_t>(
            std::ceil(path_length / step_distance));
        effective.horizon_steps =
            std::clamp(reduced, config.min_horizon_steps, config.horizon_steps);
    }
    const std::size_t n = effective.horizon_steps;
    if (n > (std::numeric_limits<std::size_t>::max() - 1) / 2) {
        return invalid_plan(Status::Fault, Reason::TebHorizonInvalid);
    }
    const std::size_t dim = 2 * n;
    const std::size_t poses = n + 1;
    if (!workspace_is_usable(workspace, dim, poses)) {
        return invalid_plan(Status::Fault, Reason::BufferInvalid);
    }

    // The field is built by the map manager when the composed grid changes, so
    // this stage only checks that it describes the costmap it was given. A
    // mismatch is a Fault, never a silent rebuild [FROM: Phase A approval,
    // Task 1].
    if (field.values == nullptr || field.width != costmap.width ||
        field.height != costmap.height ||
        field.origin.x != costmap.origin.x ||
        field.origin.y != costmap.origin.y) {
        return invalid_plan(Status::Fault, Reason::MapInvalid);
    }

    const Footprint body = make_footprint();
    const real half_diag =
        real(0.5) * map::kCellResolution_m * std::sqrt(real(2));
    const GuideProjection start_projection = project_on_guide(
        guide.waypoints, Point2D{pose.x, pose.y}, 0);
    const real lookahead_s =
        std::min(start_projection.s + config.lookahead_distance_m, path_length);
    Point2D lookahead_point{};
    real lookahead_heading = real(0);
    point_at_s(guide.waypoints, lookahead_s, lookahead_point, lookahead_heading);
    (void)lookahead_point;  // only the terminal heading is costed
    const Problem pr{pose,
                     measured_speed,
                     snapshot.steering_angle,
                     guide.waypoints,
                     costmap,
                     effective,
                     body,
                     field.values,
                     body.radius + effective.planning_margin_m + half_diag,
                     start_projection.s,
                     path_length,
                     start_projection.segment,
                     lookahead_heading,
                     progress_speed};

    real* const x = workspace.x;
    real* const grad = workspace.grad;
    real* const probe = workspace.probe;
    real* const cand = workspace.cand;
    Pose2D* const trial = workspace.trajectory;

    // Warm start from a pure-pursuit rollout along the guide. The first
    // trajectory already turns toward the lookahead point, so the 100 fixed
    // descent iterations refine a feasible shape instead of discovering the
    // bend from a straight-line initial guess [FROM: user approval, current
    // task].
    const real dt = static_cast<real>(config.step_dt);
    const real dv_max = static_cast<real>(MAX_ACCEL_MPS2) * dt;
    const real dd_max = static_cast<real>(MAX_STEER_RATE_RADPS) * dt;
    Pose2D warm_pose = pose;
    real warm_s = start_projection.s;
    std::size_t warm_segment = start_projection.segment;
    real warm_v = std::max(real(0), measured_speed);
    real warm_delta = snapshot.steering_angle;
    for (std::size_t k = 0; k < n; ++k) {
        const real target_s = std::min(
            warm_s + config.lookahead_distance_m, path_length);
        Point2D target{};
        real target_heading = real(0);
        point_at_s(guide.waypoints, target_s, target, target_heading);
        (void)target_heading;
        const real dx = target.x - warm_pose.x;
        const real dy = target.y - warm_pose.y;
        const real ld = std::hypot(dx, dy);
        real delta_cmd = warm_delta;
        if (ld > real(1e-4)) {
            const real alpha = wrap_angle(std::atan2(dy, dx) - warm_pose.theta);
            const real curvature = real(2) * std::sin(alpha) /
                                   std::max(ld, real(1e-3));
            delta_cmd = std::atan(curvature * static_cast<real>(WHEELBASE_M));
            const real lo = std::max(-static_cast<real>(MAX_STEER_RAD),
                                     warm_delta - dd_max);
            const real hi = std::min(static_cast<real>(MAX_STEER_RAD),
                                     warm_delta + dd_max);
            delta_cmd = std::clamp(delta_cmd, lo, hi);
        }
        const real vlo = std::max(real(0), warm_v - dv_max);
        const real vhi = std::min(static_cast<real>(MAX_SPEED_MPS),
                                  warm_v + dv_max);
        real v = std::clamp(config.target_speed, vlo, vhi);
        if (v > real(0) && v < static_cast<real>(MIN_SPEED_MPS)) {
            v = static_cast<real>(MIN_SPEED_MPS) <= vhi
                    ? static_cast<real>(MIN_SPEED_MPS)
                    : real(0);
        }
        x[k] = v;
        x[n + k] = delta_cmd;
        warm_pose = Pose2D{
            warm_pose.x + v * std::cos(warm_pose.theta) * dt,
            warm_pose.y + v * std::sin(warm_pose.theta) * dt,
            wrap_angle(warm_pose.theta + v * std::tan(delta_cmd) /
                                           static_cast<real>(WHEELBASE_M) * dt)};
        const GuideProjection projection = project_on_guide(
            guide.waypoints, Point2D{warm_pose.x, warm_pose.y}, warm_segment);
        warm_s = std::max(warm_s, projection.s);
        warm_segment = projection.segment;
        warm_v = v;
        warm_delta = delta_cmd;
    }
    project(pr, x, trial);

    // Fixed-iteration projected descent. The step is halved when a candidate
    // does not lower the cost.
    real j = total_cost(pr, x, trial);
    real eta = config.step_size;
    for (std::size_t it = 0; it < config.iterations; ++it) {
        for (std::size_t i = 0; i < dim; ++i) {
            std::copy(x, x + dim, probe);
            probe[i] += config.fd_epsilon;
            grad[i] = (total_cost(pr, probe, trial) - j) / config.fd_epsilon;
        }
        for (std::size_t i = 0; i < dim; ++i) {
            cand[i] = x[i] - eta * grad[i];
        }
        project(pr, cand, trial);
        const real jc = total_cost(pr, cand, trial);
        if (jc < j) {
            std::copy(cand, cand + dim, x);
            j = jc;
        } else {
            eta *= real(0.5);
        }
    }

    if (!is_finite(j)) {
        return invalid_plan(Status::Fault, Reason::NumericalFault);
    }

    // Final rollout. Every footprint circle at every trajectory point must
    // clear the physical circle radius, or no collision-free local plan was
    // found. This is the hard safety boundary and uses the circle radius
    // exactly, not the planning margin: the margin only biases the optimizer,
    // it does not move the limit [FROM: user decision, current task].
    rollout(pr, x, trial);
    for (std::size_t k = 1; k <= n; ++k) {
        for (std::size_t c = 0; c < kFootprintCircles; ++c) {
            const Point2D centre = circle_centre(trial[k], body.offset[c]);
            if (map::clearance(costmap, centre, body.radius) < body.radius) {
                return invalid_plan(Status::NoPath, Reason::LocalPlanBlocked);
            }
        }
    }

    return LocalPlan{x[0], x[n], PoseView{workspace.trajectory, n + 1},
                     Status::Valid,
                     speed_clamped ? Reason::MeasuredSpeedClamped
                                   : Reason::None};
}

}  // namespace core::teb
