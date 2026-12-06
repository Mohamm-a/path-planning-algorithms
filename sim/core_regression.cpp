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
        c.w_obstacle = real(10);
        c.w_speed = real(0.1);
        c.w_accel = real(0.1);
        c.w_steer_change = real(0.1);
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
        return c;
    }

    Core make(std::size_t horizon = kHorizon, real* aliased_grad = nullptr,
              map::CellState* aliased_slam = nullptr,
              std::size_t max_expansions = 10000) {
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
            teb_config(horizon), pc,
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

}  // namespace

int main() {
    const int failures = test_no_goal_cache() + test_horizon_bound() +
                         test_teb_alias() + test_grid_alias() +
                         test_stale_timeouts() + test_occupied_goal() +
                         test_goal_reached() + test_budget_resume() +
                         test_unknown_traversal();
    std::printf("RESULT %s failures=%d\n", failures == 0 ? "PASS" : "FAIL",
                failures);
    return failures == 0 ? 0 : 1;
}
