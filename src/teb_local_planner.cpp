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
// Performance: the obstacle term uses a per-solve Euclidean clearance distance
// field built from the costmap, and the exact map::clearance() scan runs only
// where the field cannot prove the pose is already outside the robot radius.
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

// True when every placeholder used by this stage is replaced. A zero or NaN
// placeholder is not a valid physical value. The steering limit must be below
// pi/2, where tan() is finite.
bool placeholders_replaced() {
    const double max_steer = static_cast<double>(MAX_STEER_RAD);
    const double max_speed = static_cast<double>(MAX_SPEED_MPS);
    return WHEELBASE_M > 0.0 && max_steer > 0.0 &&
           max_steer < static_cast<double>(kPi) / 2.0 && max_speed > 0.0 &&
           ROBOT_RADIUS_M > 0.0 && MAX_ACCEL_MPS2 > 0.0 &&
           MAX_STEER_RATE_RADPS > 0.0 && map::kCellResolution_m > real(0);
}

bool config_valid(const TebConfig& c) {
    return c.horizon_steps >= 1 && c.horizon_steps <= kMaxHorizonSteps &&
           is_finite(c.step_dt) && c.step_dt > 0.0 &&
           is_finite(c.target_speed) &&
           std::fabs(c.target_speed) <= static_cast<real>(MAX_SPEED_MPS) &&
           is_finite(c.step_size) && c.step_size > real(0) &&
           is_finite(c.fd_epsilon) && c.fd_epsilon > real(0) &&
           is_non_negative(c.w_guide) && is_non_negative(c.w_obstacle) &&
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

// --- Clearance distance field ---------------------------------------------

// Squared Euclidean distance transform of one line: Felzenszwalb and
// Huttenlocher, "Distance Transforms of Sampled Functions" (2012)
// [FROM: Phase A approval, A1]. `f` holds squared distances in cell units (0 at
// a source); `d` receives the same, spaced by `d_stride` reals. `z` and `v` are
// caller scratch: z needs n + 1 entries, v needs n. No square root is taken
// here, and every term stays finite, so no NaN can enter through the sentinel.
void distance_transform_1d(const real* f, real* d, std::size_t n,
                           std::size_t d_stride, real* z, std::size_t* v) {
    std::size_t k = 0;
    v[0] = 0;
    z[0] = -kInf;
    z[1] = kInf;
    for (std::size_t q = 1; q < n; ++q) {
        const real qr = static_cast<real>(q);
        real s = (f[q] + qr * qr) -
                 (f[v[k]] + static_cast<real>(v[k]) * static_cast<real>(v[k]));
        s /= real(2) * (qr - static_cast<real>(v[k]));
        while (s <= z[k]) {
            --k;
            s = (f[q] + qr * qr) -
                (f[v[k]] + static_cast<real>(v[k]) * static_cast<real>(v[k]));
            s /= real(2) * (qr - static_cast<real>(v[k]));
        }
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = kInf;
    }
    k = 0;
    for (std::size_t q = 0; q < n; ++q) {
        const real qr = static_cast<real>(q);
        while (z[k + 1] < qr) {
            ++k;
        }
        const real diff = qr - static_cast<real>(v[k]);
        d[q * d_stride] = diff * diff + f[v[k]];
    }
}

// Builds the cell-centre clearance field for one solve. Entry i is
//   min(grid-border distance, sqrt(nearest blocked cell centre) - half diagonal)
// which is exactly map::clearance() evaluated at that cell centre: the same
// source set (anything that is not Free), the same half-diagonal reduction and
// the same border term [FROM: Phase A approval, A2].
bool build_clearance_field(const map::GridMap& g, real* field, real* scratch,
                           std::size_t* index) {
    const std::size_t w = g.width;
    const std::size_t h = g.height;
    const real res = map::kCellResolution_m;
    if (!(res > real(0)) || w == 0 || h == 0) {
        return false;
    }
    const std::size_t n = w > h ? w : h;
    real* const f = scratch;      // n reals: the line being transformed
    real* const z = scratch + n;  // n + 1 reals: lower-envelope boundaries
    // A finite sentinel larger than any real squared distance in the grid, so
    // the transform never subtracts one infinity from another.
    const real far_sq = static_cast<real>(w) * static_cast<real>(w) +
                        static_cast<real>(h) * static_cast<real>(h);

    for (std::size_t i = 0; i < w * h; ++i) {
        field[i] = g.cells[i] == map::CellState::Free ? far_sq : real(0);
    }

    // Columns, written back with a stride of one row.
    for (std::size_t x = 0; x < w; ++x) {
        for (std::size_t y = 0; y < h; ++y) {
            f[y] = field[y * w + x];
        }
        distance_transform_1d(f, field + x, h, w, z, index);
    }
    // Rows, over the column-transformed values.
    for (std::size_t y = 0; y < h; ++y) {
        real* const row = field + y * w;
        std::copy(row, row + w, f);
        distance_transform_1d(f, row, w, 1, z, index);
    }

    // Cells converted to metres, folded with the grid-border term.
    const real half_diag = real(0.5) * res * std::sqrt(real(2));
    const real x_max = static_cast<real>(w) * res;
    const real y_max = static_cast<real>(h) * res;
    for (std::size_t y = 0; y < h; ++y) {
        const real cy = (static_cast<real>(y) + real(0.5)) * res;
        for (std::size_t x = 0; x < w; ++x) {
            const real cx = (static_cast<real>(x) + real(0.5)) * res;
            const real blocked = std::sqrt(field[y * w + x]) * res - half_diag;
            const real border = std::min({cx, x_max - cx, cy, y_max - cy});
            field[y * w + x] = std::min(blocked, border);
        }
    }
    return true;
}

// Squared distance from p to the segment a->b. The guide cost is squared, so
// this path never takes a square root [FROM: Phase A approval, A7].
real distance_sq_to_segment(Point2D p, Point2D a, Point2D b) {
    const real vx = b.x - a.x;
    const real vy = b.y - a.y;
    const real len2 = vx * vx + vy * vy;
    const real t =
        len2 > real(0)
            ? std::clamp(((p.x - a.x) * vx + (p.y - a.y) * vy) / len2, real(0), real(1))
            : real(0);
    const real dx = p.x - (a.x + t * vx);
    const real dy = p.y - (a.y + t * vy);
    return dx * dx + dy * dy;
}

// Squared distance from p to the guide polyline. The guide has at least one
// waypoint. A segment whose bounding box is already farther than the best
// distance found cannot be the nearest one, so it is skipped before any
// projection arithmetic [FROM: Phase A approval, A6].
real distance_sq_to_guide(const global_planner::PointView& guide, Point2D p) {
    if (guide.count == 1) {
        const real dx = p.x - guide.data[0].x;
        const real dy = p.y - guide.data[0].y;
        return dx * dx + dy * dy;
    }
    real best = kInf;
    for (std::size_t i = 0; i + 1 < guide.count; ++i) {
        const Point2D a = guide.data[i];
        const Point2D b = guide.data[i + 1];
        const real ox = std::max(
            {std::min(a.x, b.x) - p.x, real(0), p.x - std::max(a.x, b.x)});
        const real oy = std::max(
            {std::min(a.y, b.y) - p.y, real(0), p.y - std::max(a.y, b.y)});
        if (ox * ox + oy * oy >= best) {
            continue;
        }
        best = std::min(best, distance_sq_to_segment(p, a, b));
    }
    return best;
}

// Everything the cost and projection need, fixed for one solve() call.
struct Problem {
    Pose2D start;
    real v0;     // m/s; initial speed (validated against PH-0004)
    real delta0; // rad; initial steering (validated against PH-0002)
    global_planner::PointView guide;
    map::GridMap costmap;
    TebConfig cfg;
    const real* clearance_field;  // m; cell clearance at every cell centre
    real clear_gate;              // m; ROBOT_RADIUS_M plus half a cell diagonal
};

// True when the clearance field proves, without scanning, that the pose is at
// least ROBOT_RADIUS_M from every blocked cell and from the grid border. The
// field holds the clearance at the cell centre; a pose anywhere inside that
// cell is at most half a cell diagonal closer to any source, so the field
// value minus half a diagonal bounds the pose clearance from below. Testing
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
    // The optimizer aims one margin outside the physical radius, so a plan that
    // converges slightly inside its target still clears ROBOT_RADIUS_M. The
    // final gate in solve() is the physical check and stays at exactly
    // ROBOT_RADIUS_M [FROM: user decision, current task].
    const real radius =
        static_cast<real>(ROBOT_RADIUS_M) + pr.cfg.planning_margin_m;
    rollout(pr, x, poses);

    real j = real(0);
    for (std::size_t k = 1; k <= n; ++k) {
        const Point2D p{poses[k].x, poses[k].y};
        j += pr.cfg.w_guide * distance_sq_to_guide(pr.guide, p);
        // The field proves the pose clear of every blocked cell and the grid
        // border, so the exact scan would return a zero violation. Skipping it
        // changes no cost, only the number of cells scanned [A3].
        real violation = real(0);
        if (!field_proves_clear(pr, p)) {
            violation =
                std::max(real(0), radius - map::clearance(pr.costmap, p, radius));
        }
        j += pr.cfg.w_obstacle * violation * violation;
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

// Projects x onto the limits, in order. Each speed is clamped to the speed box
// and to the acceleration window around the previous speed. Each steering
// angle is clamped to the steering box and to the rate window around the
// previous angle. Both windows contain the previous value, so the clamp bounds
// are ordered and the result is always feasible.
void project(const Problem& pr, real* x) {
    const std::size_t n = pr.cfg.horizon_steps;
    const real dt = static_cast<real>(pr.cfg.step_dt);
    const real v_max = static_cast<real>(MAX_SPEED_MPS);
    const real dv_max = static_cast<real>(MAX_ACCEL_MPS2) * dt;
    const real d_max = static_cast<real>(MAX_STEER_RAD);
    const real dd_max = static_cast<real>(MAX_STEER_RATE_RADPS) * dt;

    real v_prev = pr.v0;
    for (std::size_t k = 0; k < n; ++k) {
        const real lo = std::max(-v_max, v_prev - dv_max);
        const real hi = std::min(v_max, v_prev + dv_max);
        x[k] = std::clamp(x[k], lo, hi);
        v_prev = x[k];
    }

    real d_prev = pr.delta0;
    for (std::size_t k = 0; k < n; ++k) {
        const real lo = std::max(-d_max, d_prev - dd_max);
        const real hi = std::min(d_max, d_prev + dd_max);
        x[n + k] = std::clamp(x[n + k], lo, hi);
        d_prev = x[n + k];
    }
}

LocalPlan invalid_plan(Status status) {
    return LocalPlan{kNaN, kNaN, PoseView{nullptr, 0}, status};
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
                                 const TebConfig& config,
                                 TebWorkspace& workspace) const {
    // Placeholders and configuration. Invalid input is a Fault, never a fallback.
    if (!placeholders_replaced() || !config_valid(config) || !grid_is_usable(costmap)) {
        return invalid_plan(Status::Fault);
    }

    // Upstream status is propagated, so a stale or no-path input is not hidden.
    if (odometry.status != Status::Valid) {
        return invalid_plan(odometry.status);
    }
    if (guide.status != Status::Valid) {
        return invalid_plan(guide.status);
    }
    if (guide.waypoints.data == nullptr || guide.waypoints.count == 0) {
        return invalid_plan(Status::Fault);
    }
    for (std::size_t i = 0; i < guide.waypoints.count; ++i) {
        if (!is_finite(guide.waypoints.data[i].x) || !is_finite(guide.waypoints.data[i].y)) {
            return invalid_plan(Status::Fault);
        }
    }

    // Initial state. The initial speed and steering must already lie inside
    // the limits, so the projection below is always feasible.
    const Pose2D& pose = snapshot.pose;
    if (!is_finite(pose.x) || !is_finite(pose.y) || !is_finite(pose.theta) ||
        !is_finite(odometry.forward_speed) || !is_finite(snapshot.steering_angle)) {
        return invalid_plan(Status::Fault);
    }
    // The speed is reconstructed by the odometry stage from encoder RPM, so a
    // value that sat exactly at the limit can return one ULP above it. The
    // projection below still clamps to the exact limit, so accepting the
    // tolerance changes no command; without it the check is a fatal Fault on a
    // rounding difference [FROM: Phase B trace, cross-build Fault at the speed
    // limit].
    const real speed_limit =
        static_cast<real>(MAX_SPEED_MPS) * (real(1) + kInputTolerance);
    const real steer_limit =
        static_cast<real>(MAX_STEER_RAD) * (real(1) + kInputTolerance);
    if (std::fabs(odometry.forward_speed) > speed_limit ||
        std::fabs(snapshot.steering_angle) > steer_limit) {
        return invalid_plan(Status::Fault);
    }

    // A guide shorter than the configured preview cannot fill the horizon.
    // Keep the previous 10-step horizon for that case instead of optimizing
    // against guide points that do not exist yet [FROM: Phase B trace, short
    // RRT guides; prior TEB horizon].
    TebConfig effective = config;
    if (guide.waypoints.count < effective.horizon_steps) {
        effective.horizon_steps = std::min(effective.horizon_steps, std::size_t{10});
    }
    const std::size_t n = effective.horizon_steps;
    if (n > (std::numeric_limits<std::size_t>::max() - 1) / 2) {
        return invalid_plan(Status::Fault);
    }
    const std::size_t dim = 2 * n;
    const std::size_t poses = n + 1;
    if (!workspace_is_usable(workspace, dim, poses)) {
        return invalid_plan(Status::Fault);
    }

    // Clearance distance field for this solve [FROM: Phase A approval,
    // A1-A3]. It is rebuilt from the costmap every call, so there is no
    // cross-cycle state and nothing to invalidate.
    const std::size_t cell_count = costmap.width * costmap.height;
    const std::size_t max_extent =
        costmap.width > costmap.height ? costmap.width : costmap.height;
    if (workspace.field_capacity < cell_count ||
        workspace.clearance_field == nullptr ||
        workspace.field_scratch_capacity < 2 * max_extent + 2 ||
        workspace.field_scratch == nullptr ||
        workspace.field_index_capacity < max_extent ||
        workspace.field_index == nullptr) {
        return invalid_plan(Status::Fault);
    }
    if (!build_clearance_field(costmap, workspace.clearance_field,
                               workspace.field_scratch,
                               workspace.field_index)) {
        return invalid_plan(Status::Fault);
    }

    const real half_diag =
        real(0.5) * map::kCellResolution_m * std::sqrt(real(2));
    const Problem pr{pose,
                     odometry.forward_speed,
                     snapshot.steering_angle,
                     guide.waypoints,
                     costmap,
                     effective,
                     workspace.clearance_field,
                     static_cast<real>(ROBOT_RADIUS_M) +
                         effective.planning_margin_m + half_diag};

    real* const x = workspace.x;
    real* const grad = workspace.grad;
    real* const probe = workspace.probe;
    real* const cand = workspace.cand;

    // Start from the current speed and steering held constant over the horizon.
    std::fill(x, x + n, odometry.forward_speed);
    std::fill(x + n, x + dim, snapshot.steering_angle);
    project(pr, x);

    // Fixed-iteration projected descent. The step is halved when a candidate
    // does not lower the cost.
    real j = total_cost(pr, x, workspace.trajectory);
    real eta = config.step_size;
    for (std::size_t it = 0; it < config.iterations; ++it) {
        for (std::size_t i = 0; i < dim; ++i) {
            std::copy(x, x + dim, probe);
            probe[i] += config.fd_epsilon;
            grad[i] = (total_cost(pr, probe, workspace.trajectory) - j) / config.fd_epsilon;
        }
        for (std::size_t i = 0; i < dim; ++i) {
            cand[i] = x[i] - eta * grad[i];
        }
        project(pr, cand);
        const real jc = total_cost(pr, cand, workspace.trajectory);
        if (jc < j) {
            std::copy(cand, cand + dim, x);
            j = jc;
        } else {
            eta *= real(0.5);
        }
    }

    if (!is_finite(j)) {
        return invalid_plan(Status::Fault);
    }

    // Final rollout. Every trajectory point must keep the robot radius clear
    // of blocked cells, or no collision-free local plan was found. This is the
    // hard safety boundary and uses ROBOT_RADIUS_M exactly, not the planning
    // margin: the margin only biases the optimizer, it does not move the limit
    // [FROM: user decision, current task].
    rollout(pr, x, workspace.trajectory);
    const real radius = static_cast<real>(ROBOT_RADIUS_M);
    for (std::size_t k = 1; k <= n; ++k) {
        if (map::clearance(costmap,
                           Point2D{workspace.trajectory[k].x,
                                   workspace.trajectory[k].y},
                           radius) < radius) {
            return invalid_plan(Status::NoPath);
        }
    }

    return LocalPlan{x[0], x[n], PoseView{workspace.trajectory, n + 1}, Status::Valid};
}

}  // namespace core::teb
