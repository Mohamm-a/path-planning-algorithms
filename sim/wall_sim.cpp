// End-to-end wall simulation for core::Core. Opt-in build only
// (CMake option ROBOT_CORE_BUILD_SIM). Not part of the core.
//
// Scenario [FROM: user answer, Phase B]:
//   start (1.0, 1.0, 0.0), goal (8.0, 8.0), goal tolerance 0.2 m,
//   wall segment (5.0, 2.0) -> (5.0, 8.0), 180 beams over -1.57..1.57 rad,
//   cycle dt 0.1 s, max 800 cycles, wall clearance 0.05 m beyond every
//   footprint circle radius.
//
// Plant model [ASSUMED: the robot tracks next_pose exactly each cycle; no
// actuator or sensor noise]. Sensor values are derived from the applied motion
// so that the core's odometry reproduces the same pose:
//   omega = wrap(theta' - theta) / dt
//   v     = ((x' - x) cos(theta_mid) + (y' - y) sin(theta_mid)) / dt
//   rpm   = v * 60 / (2 pi * WHEEL_RADIUS_M)
//   delta = atan(WHEELBASE_M * omega / v)   (0 when v ~ 0)
//
// LiDAR: each beam is cast from the configured LiDAR mount at angle
// theta + LIDAR_MOUNT_THETA_RAD + alpha against the wall. A beam with no hit
// within LIDAR_MAX_RANGE_M returns the first value above max range, which the
// map manager treats as "no return".
//
// Placeholder values are supplied with -D on the compiler command line.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <chrono>
#include <cstring>
#include <limits>
#include <memory>
#include <vector>

#include "core/core.hpp"
#include "core/stages/global_planner_manager.hpp"
#include "core/stages/map_manager.hpp"
#include "core/stages/odometry.hpp"
#include "core/stages/output_converter.hpp"
#include "core/stages/teb_local_planner.hpp"

using namespace core;

namespace {

// Goal x and y in m. Used both for the goal point and to size the grid.
constexpr real kGoalExtent_m = 8.0F;  // m [FROM: user answer]
// Map margin beyond the goal, in m, so the planner's inflation and clearance
// fit inside the grid [ASSUMED: sized to reproduce the original 100-cell grid at 0.1 m].
constexpr real kMapMargin_m = 2.0F;
// Grid cells per side, sized from the configured MAP_RESOLUTION_M so the goal
// and margin stay inside the map at any resolution [FROM: integrity audit fix approval].
// Rounded, not truncated: real division can fall just below the exact integer.
const std::size_t kN = static_cast<std::size_t>(std::lround(
    (static_cast<double>(kGoalExtent_m) + static_cast<double>(kMapMargin_m)) /
    static_cast<double>(map::kCellResolution_m)));
constexpr real kOrigin = 0.0F;      // m; map-frame position of cell (0, 0)
constexpr double kDt = 0.1;         // s [FROM: user answer]
constexpr real kGoalTol = 0.2F;     // m [FROM: user answer]
// The 0.3 m/s target needs a longer run than the original 0.4 m/s scenario;
// 800 cycles gives the same 80 s of simulated time without changing the
// physical limits [FROM: hardware feedback, current task].
constexpr int kMaxCycles = 800;
// Default TEB target speed (m/s). Overridden by the optional speed argument.
// The unmodified run uses 0.3 m/s, the measured maximum [FROM: lidcar hardware
// measurement, current task].
constexpr real kDefaultSpeed_mps = 0.3F;
// Sim-only TEB weight defaults. The guide weight is 0.3 rather than the old
// 1.0 so the 0.30 m robot steers wide of the wall corner instead of grazing it
// at 0.3 m/s; the core itself supplies no weight defaults
// [FROM: user decision, final run].
constexpr real kDefaultWGuide = 0.3F;
constexpr real kDefaultWObstacle = 10.0F;  // [ASSUMED: prior make_teb_config value]
constexpr real kClearanceMargin = 0.05F;  // m beyond the footprint radius
                                          // [FROM: user answer]
// RRT runtime values approved for the wall harness [FROM: user approval,
// Part 2 Phase A]. They are tunables, not physical placeholders.
// 1000 nodes: nearest-neighbour search is O(n^2), so 4000 cost the wall run's
// worst step 17.6 ms; back at 1000 the wall still completes [FROM: Phase B
// measurement, Task 2].
constexpr std::size_t kRrtMaxNodes = 1000;
constexpr real kRrtStepSize_m = 0.30F;
constexpr real kRrtGoalTolerance_m = 0.20F;
constexpr real kRrtGoalBias = 0.05F;
constexpr std::uint32_t kRrtSeed = 1;
constexpr int kBeams = 180;         // [FROM: user answer]
constexpr real kAlphaMin = -1.57F; // rad [FROM: user answer]
constexpr real kAlphaMax = 1.57F;  // rad [FROM: user answer]
constexpr real kPi = 3.14159265358979323846F;
// TEB horizon used by the sim. Its decision buffers are sized from it. The
// optional CLI horizon must not exceed this value. The 12-step preview lets
// TEB see past the wall corner; short guides are capped to 10 inside TEB.
// [FROM: Phase B trace, D*-Lite corner failure at horizon 10].
constexpr std::size_t kTebHorizon = 12;
constexpr std::size_t kDefaultTebIterations = 100;
// TEB aims this far outside each footprint circle radius so its own tracking
// error cannot put the accepted plan inside the physical circle. The hard
// safety gate is unchanged and stays at the circle radius [FROM: user decision,
// current task].
//
// 0.03 m rather than 0.02: the descent is iteration-limited (100 accepted steps
// with the cost still falling), and at 0.02 it still landed 20.6 mm inside its
// target, which failed box/rrt under -ffp-contract=off. 0.05 fixed that but
// broke the wall A* run; 0.03 passes both [FROM: Phase B trace, current task].
constexpr real kTebPlanningMargin_m = 0.03F;

const Point2D kStart{1.0F, 1.0F};   // m [FROM: user answer]
const Point2D kGoal{kGoalExtent_m, kGoalExtent_m};  // m [FROM: user answer]
const Point2D kWallA{5.0F, 2.0F};   // m [FROM: user answer]
const Point2D kWallB{5.0F, 8.0F};   // m [FROM: user answer]

// Wraps an angle to (-pi, pi].
real wrap_angle(real a) {
    real t = std::fmod(a + kPi, real(2) * kPi);
    if (t <= real(0)) {
        t += real(2) * kPi;
    }
    return t - kPi;
}

// Range along the unit ray from (ox, oy) at angle ang to the wall, or +inf.
real ray_range(real ox, real oy, real ang) {
    const real dx = std::cos(ang);
    const real dy = std::sin(ang);
    const real ex = kWallB.x - kWallA.x;
    const real ey = kWallB.y - kWallA.y;
    const real denom = dx * ey - dy * ex;  // cross(d, e)
    if (std::fabs(denom) < real(1e-6)) {
        return std::numeric_limits<real>::infinity();
    }
    const real ax = kWallA.x - ox;
    const real ay = kWallA.y - oy;
    const real t = (ax * ey - ay * ex) / denom;  // along the ray
    const real s = (ax * dy - ay * dx) / denom;  // along the wall
    if (t < real(0) || s < real(0) || s > real(1)) {
        return std::numeric_limits<real>::infinity();
    }
    return t;
}

// Shortest distance from (px, py) to the wall segment.
real dist_to_wall(real px, real py) {
    const real ex = kWallB.x - kWallA.x;
    const real ey = kWallB.y - kWallA.y;
    const real len2 = ex * ex + ey * ey;
    const real u = std::clamp(((px - kWallA.x) * ex + (py - kWallA.y) * ey) / len2,
                              real(0), real(1));
    const real cx = kWallA.x + u * ex - px;
    const real cy = kWallA.y + u * ey - py;
    return std::hypot(cx, cy);
}

// One LiDAR scan from the configured mount. Beams with no hit in range are set
// just past the max range, so the map manager treats them as no return.
std::vector<LidarPoint> scan(const Pose2D& p) {
    const real no_return = std::nextafter(static_cast<real>(LIDAR_MAX_RANGE_M),
                                          std::numeric_limits<real>::infinity());
    const real c = std::cos(p.theta);
    const real s = std::sin(p.theta);
    const real mount_x = static_cast<real>(LIDAR_MOUNT_X_M);
    const real mount_y = static_cast<real>(LIDAR_MOUNT_Y_M);
    const real mount_theta = static_cast<real>(LIDAR_MOUNT_THETA_RAD);
    const real ox = p.x + c * mount_x - s * mount_y;
    const real oy = p.y + s * mount_x + c * mount_y;
    const real mount_angle = p.theta + mount_theta;
    std::vector<LidarPoint> pts;
    pts.reserve(kBeams);
    for (int i = 0; i < kBeams; ++i) {
        const real alpha = kAlphaMin + static_cast<real>(i) * (kAlphaMax - kAlphaMin) /
                                             static_cast<real>(kBeams - 1);
        real r = ray_range(ox, oy, mount_angle + alpha);
        if (!(r <= static_cast<real>(LIDAR_MAX_RANGE_M))) {
            r = no_return;
        }
        pts.push_back(LidarPoint{r, alpha});
    }
    return pts;
}

struct Sensors {
    real rpm;
    real steer;
    real yaw_rate;
};

// Sensor values that make the core's odometry reproduce the applied motion.
Sensors sensors_for_motion(const Pose2D& p, const Pose2D& q) {
    const real dt = static_cast<real>(kDt);
    const real omega = wrap_angle(q.theta - p.theta) / dt;
    const real theta_mid = p.theta + omega * dt / real(2);
    const real v = ((q.x - p.x) * std::cos(theta_mid) +
                    (q.y - p.y) * std::sin(theta_mid)) / dt;
    const real steer_raw =
        std::fabs(v) > real(1e-6)
            ? std::atan(static_cast<real>(WHEELBASE_M) * omega / v)
            : real(0);
    // Clamp to the steering limit. This models the physical hard stops of the
    // Ackermann steering mechanism: the plant cannot steer past
    // MAX_STEER_RAD, so the reported steering angle must not either.
    const real steer = std::clamp(steer_raw, -static_cast<real>(MAX_STEER_RAD),
                                  static_cast<real>(MAX_STEER_RAD));
    const real rpm = v * real(60) /
                     (real(2) * kPi * static_cast<real>(WHEEL_RADIUS_M));
    return Sensors{rpm, steer, omega};
}

// TEB and global planner tuning: values carried over from the test
// harness. [ASSUMED: not supplied by the user; horizon_steps and
// weights are tunables, step_dt is set to the user's 0.1 s.]
teb::TebConfig make_teb_config(real target_speed, real w_guide, real w_obstacle,
                               std::size_t iterations = kDefaultTebIterations,
                               std::size_t horizon = kTebHorizon) {
    teb::TebConfig tc{};
    tc.horizon_steps = horizon;
    tc.step_dt = kDt;
    tc.target_speed = target_speed;
    tc.iterations = iterations;
    tc.step_size = real(0.1);
    // The finite-difference step must stay above binary32 rounding noise in the
    // cost. The previous 1e-6 was sized for double and is below float
    // resolution at the cost's magnitude [ASSUMED: 1e-3, the usual float FD step].
    tc.fd_epsilon = real(1e-3);
    tc.w_guide = w_guide;
    tc.w_progress = real(0.3);
    tc.w_lookahead = real(0.3);
    tc.w_obstacle = w_obstacle;
    tc.w_speed = real(0.1);
    tc.w_accel = real(0.1);
    tc.w_steer_change = real(0.1);
    tc.planning_margin_m = kTebPlanningMargin_m;
    tc.lookahead_distance_m = real(0.8);
    tc.min_horizon_steps = std::min<std::size_t>(8, horizon);
    return tc;
}

global_planner::GlobalPlannerConfig make_planner_config() {
    global_planner::GlobalPlannerConfig pc{};
    pc.max_expansions = 100000;
    pc.max_nodes = kRrtMaxNodes;
    pc.rrt_step_size = kRrtStepSize_m;
    pc.rrt_goal_tolerance = kRrtGoalTolerance_m;
    pc.rrt_goal_bias = kRrtGoalBias;
    pc.rrt_seed = kRrtSeed;
    pc.guide_clearance_m = static_cast<real>(ROBOT_WIDTH_M) / real(2) +
                           kTebPlanningMargin_m +
                           real(0.5) * map::kCellResolution_m *
                               std::sqrt(real(2));
    pc.min_turn_radius_m = static_cast<real>(WHEELBASE_M) /
                           std::tan(static_cast<real>(MAX_STEER_RAD));
    pc.goal_snap_radius_m = real(0.15);
    pc.goal_snap_hold_s = 1.0;
    return pc;
}

RecoveryConfig make_recovery_config() {
    RecoveryConfig rc{};
    rc.reverse_speed_mps = static_cast<real>(MAX_REVERSE_SPEED_MPS);
    rc.reverse_distance_m = real(0.30);
    rc.trigger_time_s = 2.0;
    rc.progress_epsilon_m = real(0.05);
    rc.max_attempts = 2;
    rc.min_reverse_clearance_m = static_cast<real>(ROBOT_WIDTH_M) / real(2) +
                                 kTebPlanningMargin_m;
    rc.settle_cycles = 2;
    return rc;
}

// Owns every caller-side buffer so the Core's views stay valid.
struct World {
    std::vector<map::CellState> fixed;
    std::vector<map::CellState> slam;
    std::vector<map::CellState> inflation;
    std::vector<map::CellState> composed;
    std::vector<real> g_cost;
    std::vector<std::size_t> parent;
    std::unique_ptr<bool[]> closed;
    std::vector<std::size_t> heap;
    std::vector<std::size_t> heap_slot;
    std::vector<real> clearance_robot;
    std::vector<real> clearance_smooth;
    // Persistent D*-Lite workspace.
    std::vector<real> dstar_g;
    std::vector<real> dstar_rhs;
    std::vector<real> dstar_key1;
    std::vector<real> dstar_key2;
    std::vector<std::size_t> dstar_heap;
    std::vector<std::size_t> dstar_heap_slot;
    std::unique_ptr<map::CellState[]> dstar_previous;
    std::unique_ptr<bool[]> dstar_dirty;
    // RRT tree.
    std::vector<Point2D> rrt_nodes;
    std::vector<std::size_t> rrt_parents;
    std::vector<std::size_t> rrt_path;
    std::vector<Point2D> waypoints;
    // TEB workspace: caller-owned, so step() does not allocate [Q2].
    std::vector<real> teb_x;
    std::vector<real> teb_grad;
    std::vector<real> teb_probe;
    std::vector<real> teb_cand;
    std::vector<Pose2D> teb_trajectory;
    // TEB clearance distance field [FROM: Phase A approval, A1].
    std::vector<real> teb_field;
    std::vector<real> teb_field_scratch;
    std::vector<std::size_t> teb_field_index;

    World()
        : fixed(kN * kN, map::CellState::Free),  // no fixed obstacles; the wall is sensed
          slam(kN * kN, map::CellState::Unknown),
          inflation(kN * kN, map::CellState::Unknown),
          composed(kN * kN, map::CellState::Unknown),
          g_cost(kN * kN),
          parent(kN * kN),
          closed(new bool[kN * kN]()),
          heap(kN * kN),
          heap_slot(kN * kN),
          clearance_robot(kN * kN),
          clearance_smooth(kN * kN),
          dstar_g(kN * kN),
          dstar_rhs(kN * kN),
          dstar_key1(kN * kN),
          dstar_key2(kN * kN),
          dstar_heap(kN * kN),
          dstar_heap_slot(kN * kN),
          dstar_previous(new map::CellState[kN * kN]()),
          dstar_dirty(new bool[kN * kN]()),
          rrt_nodes(kRrtMaxNodes),
          rrt_parents(kRrtMaxNodes),
          rrt_path(kRrtMaxNodes),
          waypoints(256),
          teb_x(2 * kTebHorizon),
          teb_grad(2 * kTebHorizon),
          teb_probe(2 * kTebHorizon),
          teb_cand(2 * kTebHorizon),
          teb_trajectory(kTebHorizon + 1),
          teb_field(kN * kN),
          teb_field_scratch(2 * kN + 2),
          teb_field_index(kN) {}

    Core make_core(real target_speed, real w_guide, real w_obstacle,
                   std::size_t iterations = kDefaultTebIterations,
                   std::size_t horizon = kTebHorizon) {
        const teb::TebConfig tc =
            make_teb_config(target_speed, w_guide, w_obstacle, iterations, horizon);
        const global_planner::GlobalPlannerConfig pc = make_planner_config();

        map::GridMap fixed_map{Point2D{kOrigin, kOrigin}, kN, kN, fixed.data()};
        map::MutableGridMap slam_m{Point2D{kOrigin, kOrigin}, kN, kN, slam.data()};
        map::MutableGridMap infl_m{Point2D{kOrigin, kOrigin}, kN, kN, inflation.data()};
        map::MutableGridMap comp_m{Point2D{kOrigin, kOrigin}, kN, kN, composed.data()};

        global_planner::PlannerWorkspace ws{};
        ws.capacity = kN * kN;
        ws.g_cost = g_cost.data();
        ws.parent = parent.data();
        ws.closed = closed.get();
        ws.heap = heap.data();
        ws.heap_slot = heap_slot.data();
        ws.clearance_robot = clearance_robot.data();
        ws.clearance_smooth = clearance_smooth.data();
        ws.dstar.capacity = kN * kN;
        ws.dstar.g_cost = dstar_g.data();
        ws.dstar.rhs = dstar_rhs.data();
        ws.dstar.key1 = dstar_key1.data();
        ws.dstar.key2 = dstar_key2.data();
        ws.dstar.heap = dstar_heap.data();
        ws.dstar.heap_slot = dstar_heap_slot.data();
        ws.dstar.previous_map = dstar_previous.get();
        ws.dstar.dirty = dstar_dirty.get();
        ws.dstar.width = 0;
        ws.dstar.height = 0;
        ws.dstar.origin = Point2D{0.0F, 0.0F};
        ws.dstar.initialized = false;
        ws.dstar.start_cell = 0;
        ws.dstar.goal_cell = 0;
        ws.dstar.heap_size = 0;
        ws.dstar.km = 0.0F;

        ws.rrt.capacity = kRrtMaxNodes;
        ws.rrt.nodes = rrt_nodes.data();
        ws.rrt.parents = rrt_parents.data();
        ws.rrt.path = rrt_path.data();
        ws.rrt.rng_state = kRrtSeed;

        teb::TebWorkspace tws{};
        tws.decision_capacity = teb_x.size();
        tws.x = teb_x.data();
        tws.grad = teb_grad.data();
        tws.probe = teb_probe.data();
        tws.cand = teb_cand.data();
        tws.trajectory_capacity = teb_trajectory.size();
        tws.trajectory = teb_trajectory.data();
        tws.field_capacity = teb_field.size();
        tws.clearance_field = teb_field.data();
        tws.field_scratch_capacity = teb_field_scratch.size();
        tws.field_scratch = teb_field_scratch.data();
        tws.field_index_capacity = teb_field_index.size();
        tws.field_index = teb_field_index.data();

        global_planner::WaypointBuffer wb{waypoints.data(), waypoints.size()};
        return Core(tc, pc, make_recovery_config(), fixed_map, slam_m, infl_m,
                    comp_m, ws, tws, wb);
    }
};

}  // namespace

// Host-side step timing, printed to stderr so the stdout table stays
// parseable. Sim-only: the core itself never reads a clock [FROM: Phase A
// approval, A8].
struct StepTimer {
    double total_s = 0.0;
    double max_s = 0.0;
    long steps = 0;
    ~StepTimer() {
        if (steps > 1) {
            std::fprintf(
                stderr,
                "TIMING steps=%ld total_ms=%.1f mean_ms=%.3f max_ms=%.3f\n",
                steps, total_s * 1000.0, total_s * 1000.0 / static_cast<double>(steps),
                max_s * 1000.0);
        }
    }
};

int main(int argc, char** argv) {
    // Optional speed argument (m/s): wall_sim [speed_mps].
    double speed = static_cast<double>(kDefaultSpeed_mps);
    if (argc > 1) {
        char* end = nullptr;
        speed = std::strtod(argv[1], &end);
        if (end == argv[1] || *end != '\0' || !(speed > 0.0)) {
            std::printf("RESULT FAIL invalid speed argument '%s'\n", argv[1]);
            return 2;
        }
    }
    // Optional TEB weights: wall_sim [speed] [w_guide] [w_obstacle].
    double w_guide = static_cast<double>(kDefaultWGuide);
    double w_obstacle = static_cast<double>(kDefaultWObstacle);
    if (argc > 2) {
        char* end = nullptr;
        w_guide = std::strtod(argv[2], &end);
        if (end == argv[2] || *end != '\0' || !(w_guide >= 0.0)) {
            std::printf("RESULT FAIL invalid w_guide argument '%s'\n", argv[2]);
            return 2;
        }
    }
    if (argc > 3) {
        char* end = nullptr;
        w_obstacle = std::strtod(argv[3], &end);
        if (end == argv[3] || *end != '\0' || !(w_obstacle >= 0.0)) {
            std::printf("RESULT FAIL invalid w_obstacle argument '%s'\n", argv[3]);
            return 2;
        }
    }
    GlobalPlannerKind planner = GlobalPlannerKind::AStar;
    if (argc > 4) {
        if (std::strcmp(argv[4], "astar") == 0) {
            planner = GlobalPlannerKind::AStar;
        } else if (std::strcmp(argv[4], "dstar") == 0) {
            planner = GlobalPlannerKind::DStarLite;
        } else if (std::strcmp(argv[4], "rrt") == 0) {
            planner = GlobalPlannerKind::RRT;
        } else {
            std::printf("RESULT FAIL invalid planner argument '%s'\n", argv[4]);
            return 2;
        }
    }
    std::size_t teb_iterations = kDefaultTebIterations;
    std::size_t teb_horizon = kTebHorizon;
    if (argc > 5) {
        char* end = nullptr;
        const unsigned long parsed = std::strtoul(argv[5], &end, 10);
        if (end == argv[5] || *end != '\0' || parsed == 0 ||
            parsed > std::numeric_limits<std::size_t>::max()) {
            std::printf("RESULT FAIL invalid iterations argument '%s'\n", argv[5]);
            return 2;
        }
        teb_iterations = static_cast<std::size_t>(parsed);
    }
    if (argc > 6) {
        char* end = nullptr;
        const unsigned long parsed = std::strtoul(argv[6], &end, 10);
        if (end == argv[6] || *end != '\0' || parsed == 0 ||
            parsed > kTebHorizon) {
            std::printf("RESULT FAIL invalid horizon argument '%s'\n", argv[6]);
            return 2;
        }
        teb_horizon = static_cast<std::size_t>(parsed);
    }
    World w;
    Core core = w.make_core(static_cast<real>(speed), static_cast<real>(w_guide),
                            static_cast<real>(w_obstacle), teb_iterations,
                            teb_horizon);
    if (core.initialize() != Status::Valid) {
        std::printf("RESULT FAIL initialize\n");
        return 2;
    }

    StepTimer timer;
    Pose2D pose{kStart.x, kStart.y, real(0)};
    Sensors last{real(0), real(0), real(0)};  // robot starts at rest
    std::printf("planner %s\n", argc > 4 ? argv[4] : "astar");
    std::printf("cycle t x y theta status dist_goal clearance\n");

    for (int k = 0; k < kMaxCycles; ++k) {
        const double t = static_cast<double>(k) * kDt;
        const real dist_goal = std::hypot(kGoal.x - pose.x, kGoal.y - pose.y);
        // The body is the 3-circle covering TEB enforces [FROM: user approval,
        // current task].
        const real body_radius = static_cast<real>(ROBOT_WIDTH_M) / real(2);
        const real rear_centre =
            -static_cast<real>(ROBOT_REAR_EXTENT_M) + body_radius;
        const real front_centre =
            static_cast<real>(ROBOT_FRONT_EXTENT_M) - body_radius;
        const real offsets[3] = {rear_centre,
                                 (rear_centre + front_centre) / real(2),
                                 front_centre};
        real nearest_wall = std::numeric_limits<real>::infinity();
        for (const real offset : offsets) {
            nearest_wall = std::min(
                nearest_wall,
                dist_to_wall(pose.x + offset * std::cos(pose.theta),
                             pose.y + offset * std::sin(pose.theta)));
        }
        const real clearance = nearest_wall - body_radius;

        if (clearance < kClearanceMargin) {
            std::printf("RESULT FAIL wall clearance at cycle %d pose %.9f %.9f %.9f\n", k,
                        static_cast<double>(pose.x),
                        static_cast<double>(pose.y),
                        static_cast<double>(pose.theta));
            return 1;
        }
        if (dist_goal <= kGoalTol) {
            std::printf("RESULT SUCCESS cycles=%d final %.9f %.9f %.9f\n", k,
                        static_cast<double>(pose.x),
                        static_cast<double>(pose.y),
                        static_cast<double>(pose.theta));
            return 0;
        }

        const std::vector<LidarPoint> pts = scan(pose);
        InputSnapshot s{};
        s.pose = pose;
        s.goal = kGoal;
        s.lidar = LidarView{pts.data(), pts.size()};
        s.is_new_sweep = true;  // the sim generates a fresh sweep every cycle
        s.encoder_rpm = last.rpm;
        s.steering_angle = last.steer;
        s.gyro_yaw_rate = last.yaw_rate;
        s.global_planner = planner;
        s.timestamp = t;
        s.dt = kDt;
        s.pose_timestamp = t;
        s.lidar_timestamp = t;
        s.encoder_timestamp = t;
        s.gyro_timestamp = t;
        s.steering_timestamp = t;

        const auto step_begin = std::chrono::steady_clock::now();
        const Output out = core.step(s);
        const double step_s = std::chrono::duration<double>(
                                  std::chrono::steady_clock::now() - step_begin)
                                  .count();
        timer.total_s += step_s;
        timer.max_s = std::max(timer.max_s, step_s);
        ++timer.steps;
        if (out.status != Status::Valid) {
            std::printf("RESULT FAIL status %d detail %d at cycle %d\n",
                        static_cast<int>(out.status),
                        static_cast<int>(out.reason), k);
            return 1;
        }

        std::printf("%d %.3f %.9f %.9f %.9f %d %.9f %.9f\n", k, t,
                    static_cast<double>(pose.x), static_cast<double>(pose.y),
                    static_cast<double>(pose.theta),
                    static_cast<int>(out.status),
                    static_cast<double>(dist_goal),
                    static_cast<double>(clearance));
        last = sensors_for_motion(pose, out.next_pose);
        pose = out.next_pose;
    }

    std::printf("RESULT FAIL max cycles (%d) reached without goal, final %.9f %.9f %.9f\n",
                kMaxCycles, static_cast<double>(pose.x),
                static_cast<double>(pose.y), static_cast<double>(pose.theta));
    return 1;
}
