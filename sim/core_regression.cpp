// Regression harness for the safety-critical Phase B fixes. It is a sim-only
// executable (built with ROBOT_CORE_BUILD_SIM) and uses only the public Core
// boundary, so it exercises the same path as the wall simulation.
//
// Covered here:
//   1. C1: finite goal -> NaN goal -> same finite goal must replan instead of
//      reusing the straight-ahead no-goal guide.
//   2. C3: horizon_steps above kMaxHorizonSteps returns Fault.
//   3. L1/L2: overlapping grid and TEB workspace storage returns Fault.
//   4. Occupied goal returns NoPath with Reason::GoalOccupied.
//   5. Arrival returns GoalReached with zero commands.
//   6. A tiny expansion budget returns PlannerTimeout with
//      Reason::PlannerBudgetExhausted, then resumes and completes.
//   7. Unknown space is traversable at UNKNOWN_SPEED_MPS.
//   8. A Valid command never lies in the (0, MIN_SPEED_MPS) stall band.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <vector>

#include "core/core.hpp"
#include "core/stages/global_planner_manager.hpp"
#include "core/stages/map_manager.hpp"
#include "core/stages/teb_local_planner.hpp"

namespace {

using namespace core;

constexpr std::size_t kN = 100;
constexpr std::size_t kCells = kN * kN;
constexpr std::size_t kHorizon = 10;
constexpr double kDt = 0.1;

struct Fixture {
    std::vector<map::CellState> fixed{kCells, map::CellState::Free};
    std::vector<map::CellState> slam{kCells, map::CellState::Unknown};
    std::vector<map::CellState> inflation{kCells, map::CellState::Unknown};
    std::vector<map::CellState> composed{kCells, map::CellState::Unknown};
    std::vector<real> g = std::vector<real>(kCells);
    std::vector<std::size_t> parent = std::vector<std::size_t>(kCells);
    std::vector<std::size_t> heap = std::vector<std::size_t>(kCells);
    std::vector<std::size_t> slot = std::vector<std::size_t>(kCells);
    std::vector<real> clearance_robot = std::vector<real>(kCells);
    std::vector<real> clearance_smooth = std::vector<real>(kCells);
    std::unique_ptr<bool[]> closed{new bool[kCells]()};
    std::vector<Point2D> waypoints = std::vector<Point2D>(kCells);
    std::vector<real> x = std::vector<real>(2 * kHorizon);
    std::vector<real> grad = std::vector<real>(2 * kHorizon);
    std::vector<real> probe = std::vector<real>(2 * kHorizon);
    std::vector<real> cand = std::vector<real>(2 * kHorizon);
    std::vector<Pose2D> trajectory = std::vector<Pose2D>(kHorizon + 1);
    std::vector<real> field = std::vector<real>(kCells);
    std::vector<real> field_scratch = std::vector<real>(2 * kN + 2);
    std::vector<std::size_t> field_index = std::vector<std::size_t>(kN);

    teb::TebConfig teb_config(std::size_t horizon = kHorizon) const {
        teb::TebConfig c{};
        c.horizon_steps = horizon;
        c.step_dt = kDt;
        c.target_speed = real(0.2);
        c.iterations = 20;
        c.step_size = real(0.1);
        c.fd_epsilon = real(1e-3);
        c.w_guide = real(0.3);
        c.w_progress = real(0.3);
        c.w_lookahead = real(0.3);
        c.w_obstacle = real(10);
        c.w_speed = real(0.1);
        c.w_accel = real(0.1);
        c.w_steer_change = real(0.1);
        c.lookahead_distance_m = real(0.8);
        c.min_horizon_steps = std::min<std::size_t>(8, horizon);
        return c;
    }

    global_planner::GlobalPlannerConfig planner_config() const {
        global_planner::GlobalPlannerConfig c{};
        c.max_expansions = 10000;
        c.max_nodes = 100;
        c.rrt_step_size = real(0.3);
        c.rrt_goal_tolerance = real(0.2);
        c.rrt_goal_bias = real(0.05);
        c.rrt_seed = 1;
        c.guide_clearance_m = static_cast<real>(ROBOT_WIDTH_M) / real(2) +
                              real(0.03) +
                              real(0.5) * map::kCellResolution_m *
                                  std::sqrt(real(2));
        c.min_turn_radius_m = static_cast<real>(WHEELBASE_M) /
                              std::tan(static_cast<real>(MAX_STEER_RAD));
        c.goal_snap_radius_m = real(0.15);
        c.goal_snap_hold_s = 1.0;
        return c;
    }

    RecoveryConfig recovery_config(double trigger_time_s = 2.0) const {
        RecoveryConfig c{};
        c.reverse_speed_mps = static_cast<real>(MAX_REVERSE_SPEED_MPS);
        c.reverse_distance_m = real(0.30);
        c.trigger_time_s = trigger_time_s;
        c.progress_epsilon_m = real(0.05);
        c.max_attempts = 2;
        c.min_reverse_clearance_m = static_cast<real>(ROBOT_WIDTH_M) / real(2) +
                                    real(0.03);
        c.settle_cycles = 2;
        return c;
    }

    Core make(std::size_t horizon = kHorizon, real* aliased_grad = nullptr,
              map::CellState* aliased_slam = nullptr,
              std::size_t max_expansions = 10000,
              double recovery_trigger_s = 2.0) {
        global_planner::PlannerWorkspace ws{};
        ws.capacity = kCells;
        ws.g_cost = g.data();
        ws.parent = parent.data();
        ws.closed = closed.get();
        ws.heap = heap.data();
        ws.heap_slot = slot.data();
        ws.clearance_robot = clearance_robot.data();
        ws.clearance_smooth = clearance_smooth.data();

        teb::TebWorkspace tw{};
        tw.decision_capacity = x.size();
        tw.x = x.data();
        tw.grad = aliased_grad == nullptr ? grad.data() : aliased_grad;
        tw.probe = probe.data();
        tw.cand = cand.data();
        tw.trajectory_capacity = trajectory.size();
        tw.trajectory = trajectory.data();
        tw.field_capacity = field.size();
        tw.clearance_field = field.data();
        tw.field_scratch_capacity = field_scratch.size();
        tw.field_scratch = field_scratch.data();
        tw.field_index_capacity = field_index.size();
        tw.field_index = field_index.data();

        global_planner::GlobalPlannerConfig pc = planner_config();
        pc.max_expansions = max_expansions;
        return Core(
            teb_config(horizon), pc, recovery_config(recovery_trigger_s),
            map::GridMap{Point2D{0, 0}, kN, kN, fixed.data()},
            map::MutableGridMap{Point2D{0, 0}, kN, kN,
                                aliased_slam == nullptr ? slam.data()
                                                        : aliased_slam},
            map::MutableGridMap{Point2D{0, 0}, kN, kN, inflation.data()},
            map::MutableGridMap{Point2D{0, 0}, kN, kN, composed.data()}, ws, tw,
            global_planner::WaypointBuffer{waypoints.data(), waypoints.size()});
    }
};

InputSnapshot snapshot(double t, Pose2D pose, Point2D goal, bool sweep) {
    InputSnapshot s{};
    s.pose = pose;
    s.goal = goal;
    s.is_new_sweep = sweep;
    s.encoder_rpm = real(0);
    s.steering_angle = real(0);
    s.gyro_yaw_rate = real(0);
    s.global_planner = GlobalPlannerKind::AStar;
    s.timestamp = t;
    s.dt = kDt;
    s.pose_timestamp = t;
    s.lidar_timestamp = t;
    s.encoder_timestamp = t;
    s.gyro_timestamp = t;
    s.steering_timestamp = t;
    return s;
}

bool fault_output(const Output& o) {
    return o.status == Status::Fault && std::isnan(o.next_pose.x) &&
           std::isnan(o.next_pose.y) && std::isnan(o.next_pose.theta);
}

int test_no_goal_cache() {
    Fixture f;
    Core core = f.make();
    if (core.initialize() != Status::Valid) {
        std::printf("C1 initialize failed\n");
        return 1;
    }

    const Point2D goal{3.0f, 2.0f};
    Output out = core.step(snapshot(1.0, Pose2D{2.0f, 2.0f, 0.0f}, goal, true));
    if (out.status != Status::Valid) {
        std::printf("C1 initial finite status=%d\n", static_cast<int>(out.status));
        return 1;
    }

    const real nan = std::numeric_limits<real>::quiet_NaN();
    out = core.step(snapshot(1.1, Pose2D{2.0f, 2.0f, 1.5707963f},
                             Point2D{nan, 2.0f}, false));
    if (out.status != Status::Valid) {
        std::printf("C1 no-goal status=%d\n", static_cast<int>(out.status));
        return 1;
    }
    // Keep the same finite goal and map generation, but block the start cell
    // directly in the caller-owned composed grid. If the no-goal cycle left
    // the cache valid, step() would reuse the straight-ahead guide and report
    // Valid. After the C1 fix it must replan, see the occupied start, and
    // return a fault/non-Valid status.
    const std::size_t start_cell = 40 * kN + 40;  // (2.0 m, 2.0 m) at 0.05 m
    f.composed[start_cell] = map::CellState::Occupied;
    out = core.step(snapshot(1.2, Pose2D{2.0f, 2.0f, 0.0f}, goal, false));
    const bool replanned = out.status != Status::Valid;
    std::printf("C1 replanned=%d status=%d nan=%d\n", replanned ? 1 : 0,
                static_cast<int>(out.status), fault_output(out) ? 1 : 0);
    if (!replanned) {
        return 1;
    }

    // Restore the cell and pass the replan period, so the same finite goal
    // must produce a valid plan again rather than a cached fault.
    f.composed[start_cell] = map::CellState::Free;
    out = core.step(snapshot(2.0, Pose2D{2.0f, 2.0f, 0.0f}, goal, false));
    const bool recovered = out.status == Status::Valid;
    std::printf("C1 recovered=%d status=%d\n", recovered ? 1 : 0,
                static_cast<int>(out.status));
    return recovered ? 0 : 1;
}

int test_horizon_bound() {
    Fixture f;
    Core core = f.make(teb::kMaxHorizonSteps + 1);
    if (core.initialize() != Status::Valid) {
        std::printf("C3 initialize failed\n");
        return 1;
    }
    const Output out = core.step(snapshot(
        1.0, Pose2D{2.0f, 2.0f, 0.0f}, Point2D{3.0f, 2.0f}, true));
    std::printf("C3 horizon status=%d nan=%d\n", static_cast<int>(out.status),
                fault_output(out) ? 1 : 0);
    return fault_output(out) ? 0 : 1;
}

int test_teb_alias() {
    Fixture f;
    // Offset by one real: the ranges overlap without sharing a base pointer.
    Core core = f.make(kHorizon, f.x.data() + 1);
    if (core.initialize() != Status::Valid) {
        std::printf("L2 initialize failed\n");
        return 1;
    }
    const Output out = core.step(snapshot(
        1.0, Pose2D{2.0f, 2.0f, 0.0f}, Point2D{3.0f, 2.0f}, true));
    std::printf("L2 teb alias status=%d nan=%d\n", static_cast<int>(out.status),
                fault_output(out) ? 1 : 0);
    return fault_output(out) ? 0 : 1;
}

int test_grid_alias() {
    Fixture f;
    // Offset by one cell: the fixed and SLAM ranges overlap, not just alias.
    Core core = f.make(kHorizon, nullptr, f.fixed.data() + 1);
    if (core.initialize() != Status::Valid) {
        std::printf("L1 initialize failed\n");
        return 1;
    }
    const Output out = core.step(snapshot(
        1.0, Pose2D{2.0f, 2.0f, 0.0f}, Point2D{3.0f, 2.0f}, true));
    std::printf("L1 grid alias status=%d nan=%d\n", static_cast<int>(out.status),
                fault_output(out) ? 1 : 0);
    return fault_output(out) ? 0 : 1;
}

int test_stale_timeouts() {
    Fixture f;
    Core core = f.make();
    if (core.initialize() != Status::Valid) {
        std::printf("Q3 initialize failed\n");
        return 1;
    }

    const Pose2D pose{2.0f, 2.0f, 0.0f};
    const Point2D goal{3.0f, 2.0f};
    InputSnapshot s = snapshot(10.0, pose, goal, true);
    s.lidar_timestamp = 10.0;
    Output out = core.step(s);
    if (out.status != Status::Valid) {
        std::printf("Q3 initial map status=%d\n", static_cast<int>(out.status));
        return 1;
    }

    // A newly delivered sweep with a start-stamped 5.4 s age is accepted by the
    // LiDAR-specific threshold, while a 5.6 s age is stale.
    s = snapshot(20.0, pose, goal, true);
    s.lidar_timestamp = 14.6;
    out = core.step(s);
    const bool accepted = out.status == Status::Valid;

    s = snapshot(20.1, pose, goal, true);
    s.lidar_timestamp = 14.5;
    out = core.step(s);
    const bool stale = out.status == Status::StaleSensor &&
                       std::isnan(out.next_pose.x) &&
                       std::isnan(out.next_pose.y) &&
                       std::isnan(out.next_pose.theta);

    // A repeated sweep is not age-checked and must not update the map.
    s = snapshot(21.0, pose, goal, false);
    s.lidar_timestamp = 0.0;
    out = core.step(s);
    const bool repeated = out.status == Status::Valid;

    std::printf("Q3 accepted=%d stale=%d repeated=%d\n", accepted ? 1 : 0,
                stale ? 1 : 0, repeated ? 1 : 0);
    return accepted && stale && repeated ? 0 : 1;
}

// R4: an Occupied goal is a planning outcome, not a Fault.
int test_occupied_goal() {
    Fixture f;
    Core core = f.make();
    if (core.initialize() != Status::Valid) {
        std::printf("R4 initialize failed\n");
        return 1;
    }
    const Point2D goal{3.0f, 2.0f};
    // (3.0 m, 2.0 m) at 0.05 m/cell, origin (0, 0).
    f.fixed[40 * kN + 60] = map::CellState::Occupied;
    const Output out = core.step(
        snapshot(1.0, Pose2D{2.0f, 2.0f, 0.0f}, goal, true));
    const bool ok = out.status == Status::NoPath &&
                    out.reason == Reason::GoalOccupied &&
                    std::isnan(out.next_pose.x) && std::isnan(out.next_pose.y);
    std::printf("R4 occupied_goal status=%d reason=%d ok=%d\n",
                static_cast<int>(out.status), static_cast<int>(out.reason),
                ok ? 1 : 0);
    return ok ? 0 : 1;
}

// R5: inside GOAL_TOLERANCE_M the core reports GoalReached and commands zero.
int test_goal_reached() {
    Fixture f;
    Core core = f.make();
    if (core.initialize() != Status::Valid) {
        std::printf("R5 initialize failed\n");
        return 1;
    }
    const Pose2D pose{2.0f, 2.0f, 0.3f};
    const Point2D goal{2.1f, 2.0f};  // 0.1 m away
    const Output out = core.step(snapshot(1.0, pose, goal, true));
    const bool ok = out.status == Status::GoalReached &&
                    out.reason == Reason::None && out.v_cmd == real(0) &&
                    out.delta_cmd == real(0) && out.next_pose.x == pose.x &&
                    out.next_pose.y == pose.y &&
                    out.next_pose.theta == pose.theta;
    std::printf("R5 goal_reached status=%d reason=%d v=%.3f delta=%.3f ok=%d\n",
                static_cast<int>(out.status), static_cast<int>(out.reason),
                static_cast<double>(out.v_cmd),
                static_cast<double>(out.delta_cmd), ok ? 1 : 0);
    return ok ? 0 : 1;
}

// R6/R8: a small expansion budget times out with the resumable reason, resumes
// across cycles, completes, and never commands a speed in the stall band.
int test_budget_resume() {
    Fixture f;
    Core core = f.make(kHorizon, nullptr, nullptr, 4);
    if (core.initialize() != Status::Valid) {
        std::printf("R6 initialize failed\n");
        return 1;
    }
    const Pose2D pose{2.0f, 2.0f, 0.0f};
    const Point2D goal{3.0f, 2.0f};
    bool saw_timeout = false;
    bool bad_timeout_reason = false;
    Output out{};
    int cycles = 0;
    for (; cycles < 120; ++cycles) {
        const double t = 1.0 + 0.1 * static_cast<double>(cycles);
        out = core.step(snapshot(t, pose, goal, cycles == 0));
        if (out.status == Status::PlannerTimeout) {
            saw_timeout = true;
            bad_timeout_reason =
                bad_timeout_reason ||
                out.reason != Reason::PlannerBudgetExhausted;
            continue;
        }
        break;
    }
    bool ok = saw_timeout && !bad_timeout_reason &&
              out.status == Status::Valid && out.reason == Reason::None;
    if (ok) {
        const real speed = std::fabs(out.v_cmd);
        ok = speed == real(0) ||
             speed >= static_cast<real>(MIN_SPEED_MPS) - real(1e-5);
    }
    std::printf(
        "R6/R8 budget_resume timeout=%d bad_reason=%d cycles=%d status=%d "
        "v=%.3f ok=%d\n",
        saw_timeout ? 1 : 0, bad_timeout_reason ? 1 : 0, cycles,
        static_cast<int>(out.status), static_cast<double>(out.v_cmd),
        ok ? 1 : 0);
    return ok ? 0 : 1;
}

// R7: Unknown space is traversable and capped at UNKNOWN_SPEED_MPS.
int test_unknown_traversal() {
    Fixture f;
    Core core = f.make();
    if (core.initialize() != Status::Valid) {
        std::printf("R7 initialize failed\n");
        return 1;
    }
    // No layer has information: every composed cell is Unknown.
    std::fill(f.fixed.begin(), f.fixed.end(), map::CellState::Unknown);
    const Output out = core.step(
        snapshot(1.0, Pose2D{2.0f, 2.0f, 0.0f}, Point2D{3.0f, 2.0f}, true));
    const real speed = std::fabs(out.v_cmd);
    const bool ok = out.status == Status::Valid &&
                    speed <= static_cast<real>(UNKNOWN_SPEED_MPS) + real(1e-5) &&
                    (speed == real(0) ||
                     speed >= static_cast<real>(MIN_SPEED_MPS) - real(1e-5));
    std::printf("R7 unknown_traversal status=%d reason=%d v=%.3f ok=%d\n",
                static_cast<int>(out.status), static_cast<int>(out.reason),
                static_cast<double>(out.v_cmd), ok ? 1 : 0);
    return ok ? 0 : 1;
}

// R9: the split configuration reasons name the failing stage, not a generic
// ConfigInvalid.
int test_reason_split() {
    Fixture teb_fixture;
    Core teb_core = teb_fixture.make(0);
    if (teb_core.initialize() != Status::Valid) {
        std::printf("R9 teb initialize failed\n");
        return 1;
    }
    const Output teb_out = teb_core.step(snapshot(
        1.0, Pose2D{2.0f, 2.0f, 0.0f}, Point2D{3.0f, 2.0f}, true));

    Fixture planner_fixture;
    Core planner_core = planner_fixture.make(kHorizon, nullptr, nullptr, 0);
    if (planner_core.initialize() != Status::Valid) {
        std::printf("R9 planner initialize failed\n");
        return 1;
    }
    const Output planner_out = planner_core.step(snapshot(
        1.0, Pose2D{2.0f, 2.0f, 0.0f}, Point2D{3.0f, 2.0f}, true));

    const bool ok = teb_out.status == Status::Fault &&
                    teb_out.reason == Reason::TebConfigInvalid &&
                    planner_out.status == Status::Fault &&
                    planner_out.reason == Reason::PlannerConfigInvalid;
    std::printf("R9 reasons teb=%d planner=%d ok=%d\n",
                static_cast<int>(teb_out.reason),
                static_cast<int>(planner_out.reason), ok ? 1 : 0);
    return ok ? 0 : 1;
}

// R10: a goal whose point is too close to an occupied region is snapped for
// planning, while the original goal remains the GoalReached target.
int test_goal_snap() {
    Fixture f;
    // Occupied block to the right of the requested goal at (3.0, 2.0). The
    // exact goal is 0.05 m from the block; the nearest clear cell centre is
    // within the 0.15 m snap radius.
    for (std::size_t y = 36; y <= 44; ++y) {
        for (std::size_t x = 65; x <= 67; ++x) {
            f.fixed[y * kN + x] = map::CellState::Occupied;
        }
    }
    Core core = f.make();
    if (core.initialize() != Status::Valid) {
        std::printf("R10 initialize failed\n");
        return 1;
    }
    const Point2D goal{3.1f, 2.0f};
    const Output out = core.step(
        snapshot(1.0, Pose2D{2.0f, 2.0f, 0.0f}, goal, true));
    // The exact goal is closer than the guide clearance; a Valid plan proves
    // Core snapped the planning goal rather than passing the exact goal to the
    // global planner, which would return GoalTooClose.
    const bool ok = out.status == Status::Valid &&
                    out.reason != Reason::GoalTooClose &&
                    out.reason != Reason::GoalOccupied;
    std::printf("R10 goal_snap status=%d reason=%d ok=%d\n",
                static_cast<int>(out.status), static_cast<int>(out.reason),
                ok ? 1 : 0);
    return ok ? 0 : 1;
}

// Shared 1.45 m-wide corridor (0.3 .. 1.75 m in x, 0.3 .. 2.85 m in y) used by
// the connector and turn-pair cases. The width fits the car but not a full
// turning circle, so a forward-only end connector is blocked.
void make_corridor(Fixture& f) {
    constexpr std::size_t x0 = 6;   // 0.30 m
    constexpr std::size_t x1 = 35;  // 1.75 m
    constexpr std::size_t y0 = 6;   // 0.30 m
    constexpr std::size_t y1 = 57;  // 2.85 m
    for (std::size_t y = 0; y < kN; ++y) {
        for (std::size_t x = 0; x < kN; ++x) {
            if (x < x0 || x > x1 || y < y0 || y > y1) {
                f.fixed[y * kN + x] = map::CellState::Occupied;
            }
        }
    }
}

// R12: a finite measured speed outside the box is saturated, not faulted; the
// command stays inside the same box and the reason names the saturation. A
// non-finite speed still faults at the odometry stage.
int test_measured_speed_clamp() {
    Fixture f;
    Core core = f.make();
    if (core.initialize() != Status::Valid) {
        std::printf("R12 initialize failed\n");
        return 1;
    }
    constexpr real kRpmToRadPerS =
        static_cast<real>(6.283185307179586) / real(60);
    const Point2D goal{3.0f, 2.0f};
    const Pose2D pose{2.0f, 2.0f, 0.0f};
    InputSnapshot s = snapshot(1.0, pose, goal, true);
    s.encoder_rpm =
        real(2) * static_cast<real>(MAX_SPEED_MPS) /
        (kRpmToRadPerS * static_cast<real>(WHEEL_RADIUS_M));
    Output out = core.step(s);
    const Status clamp_status = out.status;
    const Reason clamp_reason = out.reason;
    const real clamp_v = out.v_cmd;
    const bool clamped =
        clamp_status == Status::Valid &&
        clamp_reason == Reason::MeasuredSpeedClamped &&
        clamp_v <= static_cast<real>(MAX_SPEED_MPS) + real(1e-6) &&
        clamp_v >= -static_cast<real>(MAX_REVERSE_SPEED_MPS) - real(1e-6);

    s = snapshot(1.2, pose, goal, false);
    s.encoder_rpm = std::numeric_limits<real>::quiet_NaN();
    out = core.step(s);
    const bool nan_fault = out.status == Status::Fault &&
                           std::isnan(out.next_pose.x) &&
                           std::isnan(out.v_cmd);
    std::printf(
        "R12 clamp=%d status=%d reason=%d v=%.3f nan_fault=%d ok=%d\n",
        clamped ? 1 : 0, static_cast<int>(clamp_status),
        static_cast<int>(clamp_reason), static_cast<double>(clamp_v),
        nan_fault ? 1 : 0, clamped && nan_fault ? 1 : 0);
    return clamped && nan_fault ? 0 : 1;
}

// R13: in the narrow corridor, start close to a goal that is abeam and behind.
// The forward connector is infeasible, so recovery must execute a reverse
// phase followed by a forward phase and reduce the goal distance. This is the
// state-machine counterpart to the goal_abeam acceptance scenario.
int test_turn_pair() {
    Fixture f;
    make_corridor(f);
    Core core = f.make(kHorizon, nullptr, nullptr, 10000, 0.01);
    if (core.initialize() != Status::Valid) {
        std::printf("R13 initialize failed\n");
        return 1;
    }
    const Point2D goal{0.75f, 0.8f};
    Pose2D pose{1.0f, 1.0f, 1.5707963f};
    const real start_distance =
        std::hypot(goal.x - pose.x, goal.y - pose.y);
    real best_distance = start_distance;
    bool reversed = false;
    bool forwarded = false;
    bool bad_status = false;
    for (int k = 0; k < 240; ++k) {
        const Output out =
            core.step(snapshot(1.0 + 0.1 * static_cast<double>(k), pose, goal,
                               k == 0));
        if (out.status != Status::Valid) {
            bad_status = true;
            break;
        }
        if (out.reason == Reason::RecoveryReverse && out.v_cmd < real(0)) {
            reversed = true;
        }
        if (out.reason == Reason::RecoveryForward && out.v_cmd > real(0)) {
            forwarded = true;
        }
        pose = out.next_pose;
        best_distance = std::min(
            best_distance, std::hypot(goal.x - pose.x, goal.y - pose.y));
        if (best_distance <= static_cast<real>(GOAL_TOLERANCE_M)) {
            break;
        }
    }
    const bool ok = reversed && forwarded && !bad_status &&
                    best_distance < start_distance - real(0.05);
    std::printf(
        "R13 turn reverse=%d forward=%d status_bad=%d start=%.3f best=%.3f ok=%d\n",
        reversed ? 1 : 0, forwarded ? 1 : 0, bad_status ? 1 : 0,
        static_cast<double>(start_distance),
        static_cast<double>(best_distance), ok ? 1 : 0);
    return ok ? 0 : 1;
}

// R14: the end-connector is skipped when the goal is ahead, rewritten around a
// pose with more than a quarter turn of heading error, refuses to truncate a
// connector that does not fit, and reports Infeasible in the narrow corridor.
int test_goal_connector() {
    Fixture f;
    const global_planner::GlobalPlannerConfig pc = f.planner_config();
    const map::GridMap grid{Point2D{0, 0}, kN, kN, f.fixed.data()};
    const Point2D goal{3.0f, 2.0f};
    f.waypoints[0] = Point2D{2.0f, 2.0f};
    f.waypoints[1] = Point2D{2.5f, 2.0f};
    f.waypoints[2] = goal;
    global_planner::GlobalGuide guide{};
    guide.status = Status::Valid;
    guide.reason = Reason::None;
    guide.waypoints = global_planner::PointView{f.waypoints.data(), 3};
    global_planner::WaypointBuffer buffer{f.waypoints.data(), f.waypoints.size()};
    const global_planner::GoalApproachStatus ahead =
        global_planner::shape_goal_approach(
            Pose2D{2.0f, 2.0f, 0.0f}, goal, grid, pc, buffer, guide);

    guide.waypoints = global_planner::PointView{f.waypoints.data(), 3};
    const global_planner::GoalApproachStatus rewritten =
        global_planner::shape_goal_approach(
            Pose2D{2.0f, 2.0f, 2.0f}, goal, grid, pc, buffer, guide);
    const bool rewrote =
        rewritten == global_planner::GoalApproachStatus::Rewritten &&
        guide.waypoints.count >= 2 &&
        guide.waypoints.data[guide.waypoints.count - 1].x == goal.x &&
        guide.waypoints.data[guide.waypoints.count - 1].y == goal.y;

    guide.waypoints = global_planner::PointView{f.waypoints.data(), 3};
    global_planner::WaypointBuffer small{f.waypoints.data(), 2};
    const global_planner::GoalApproachStatus too_small =
        global_planner::shape_goal_approach(
            Pose2D{2.0f, 2.0f, 2.0f}, goal, grid, pc, small, guide);
    const bool buffered =
        too_small == global_planner::GoalApproachStatus::BufferTooSmall;

    Fixture c;
    make_corridor(c);
    const map::GridMap corridor{Point2D{0, 0}, kN, kN, c.fixed.data()};
    c.waypoints[0] = Point2D{1.0f, 1.0f};
    c.waypoints[1] = Point2D{0.75f, 0.8f};
    global_planner::GlobalGuide blocked{};
    blocked.status = Status::Valid;
    blocked.reason = Reason::None;
    blocked.waypoints = global_planner::PointView{c.waypoints.data(), 2};
    global_planner::WaypointBuffer blocked_buffer{c.waypoints.data(),
                                                c.waypoints.size()};
    const global_planner::GoalApproachStatus infeasible =
        global_planner::shape_goal_approach(
            Pose2D{1.0f, 1.0f, 1.5707963f}, Point2D{0.75f, 0.8f}, corridor,
            pc, blocked_buffer, blocked);
    const bool no_forward =
        infeasible == global_planner::GoalApproachStatus::Infeasible &&
        ahead == global_planner::GoalApproachStatus::NotNeeded;
    std::printf(
        "R14 connector ahead=%d rewritten=%d small=%d infeasible=%d ok=%d\n",
        static_cast<int>(ahead), static_cast<int>(rewritten),
        static_cast<int>(too_small), static_cast<int>(infeasible),
        (rewrote && buffered && no_forward) ? 1 : 0);
    return rewrote && buffered && no_forward ? 0 : 1;
}

// R11: a locally blocked cycle spends the no-progress window and then emits a
// bounded reverse arc into known Free space.
int test_reverse_recovery() {
    Fixture f;
    Core core = f.make(kHorizon, nullptr, nullptr, 10000, 0.01);
    if (core.initialize() != Status::Valid) {
        std::printf("R11 initialize failed\n");
        return 1;
    }
    const Point2D goal{3.0f, 2.0f};
    const Pose2D pose{2.0f, 2.0f, 0.0f};
    Output out = core.step(snapshot(1.0, pose, goal, true));
    if (out.status != Status::Valid) {
        std::printf("R11 first status=%d\n", static_cast<int>(out.status));
        return 1;
    }
    // Insert a block in the caller-owned composed grid without changing the
    // planner cache key, so the old guide still points through it and TEB is
    // the stage that reports the block.
    for (std::size_t y = 38; y <= 42; ++y) {
        for (std::size_t x = 48; x <= 55; ++x) {
            f.composed[y * kN + x] = map::CellState::Occupied;
        }
    }
    out = core.step(snapshot(1.02, pose, goal, false));
    // The Core holds a Valid no-progress cycle while it arms recovery instead
    // of exporting the transient NoPath, so accept either form here.
    const bool blocked =
        out.status == Status::NoPath ||
        (out.status == Status::Valid && out.reason == Reason::NoProgress);
    out = core.step(snapshot(1.04, pose, goal, false));
    out = core.step(snapshot(1.14, pose, goal, false));
    const bool reversed = out.status == Status::Valid &&
                          out.reason == Reason::RecoveryReverse &&
                          out.v_cmd < real(0) && out.next_pose.x < pose.x;
    std::printf("R11 reverse blocked=%d status=%d reason=%d v=%.3f x=%.3f ok=%d\n",
                blocked ? 1 : 0, static_cast<int>(out.status),
                static_cast<int>(out.reason), static_cast<double>(out.v_cmd),
                static_cast<double>(out.next_pose.x), reversed ? 1 : 0);
    return blocked && reversed ? 0 : 1;
}

}  // namespace

int main() {
    const int failures = test_no_goal_cache() + test_horizon_bound() +
                         test_teb_alias() + test_grid_alias() +
                         test_stale_timeouts() + test_occupied_goal() +
                         test_goal_reached() + test_budget_resume() +
                         test_unknown_traversal() + test_reason_split() +
                         test_goal_snap() + test_reverse_recovery() +
                         test_measured_speed_clamp() + test_turn_pair() +
                         test_goal_connector();
    std::printf("RESULT %s failures=%d\n", failures == 0 ? "PASS" : "FAIL",
                failures);
    return failures == 0 ? 0 : 1;
}
