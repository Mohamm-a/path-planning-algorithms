# core

> **Status:** Core architecture complete and verified. Ready for physical robot integration.
> All 24 physical values are compiled in; `MAX_REVERSE_SPEED_MPS`
> (PH-0030) is an open 0.10 m/s provisional value pending a CAD/motor
> measurement, and the other 23 are resolved; see `UNKNOWNS.md`.

A header-only-facade C++17 core for an Ackermann-constrained robot. The core is
a deterministic blackbox with one `step()` call per control cycle. It has no
hardware, ROS, logging, clock, or file I/O dependencies. All storage is
caller-owned.

Pipeline per `step()`: odometry → map manager → global planner (on demand) →
TEB local planner → output converter → status.

The global planner is selectable per snapshot: A*, D*-Lite or RRT. All three
return the same topological guide format and plan on
`GlobalPlannerConfig::guide_clearance_m` (the TEB footprint radius plus its
planning margin and one half-cell diagonal), while TEB enforces the full
3-circle body. The guide is smoothed with the minimum turning radius and its
corners are rounded into arcs where they fit. Unknown cells are traversable,
optimistically, at `UNKNOWN_SPEED_MPS`. TEB is forward-only; reverse motion is
produced only by the bounded Core recovery supervisor, which executes either a
single back-out arc or a reverse+forward turn-around when the goal is abeam or
behind. On approach, a guide whose goal lies within one turning diameter with
more than a quarter turn of heading error is rewritten with a tangent-arc end
connector before TEB sees it.

## Build

Requires CMake 3.16+ and a C++17 compiler. Every library is built with
`-Wall -Wextra -Wpedantic -Wdouble-promotion -Werror`.

```bash
cmake -S . -B build
cmake --build build
cmake --install build --prefix <install-prefix>
```

## Using the core from another CMake project

After `cmake --install`, an external project uses the exported package:

```cmake
find_package(robot_core REQUIRED)
target_link_libraries(my_robot PRIVATE robot_core::core_facade)
```

Configure the consumer with `-DCMAKE_PREFIX_PATH=<install-prefix>`. Headers are
installed under `<install-prefix>/include` and the package config under
`<install-prefix>/lib/cmake/robot_core`. The installed package has no version
file yet.

Targets (the six library targets are exported as `robot_core::<name>`; `core_compile_check` is build-only):

| Target | Contents |
| --- | --- |
| `core` | Interface target: include path and C++17 requirement only |
| `core_facade` | `Core` facade (`src/core.cpp`) and links every stage library |
| `core_odometry`, `core_map`, `core_global_planner`, `core_teb_local_planner`, `core_output_converter` | Stage implementations |
| `core_compile_check` | Build-only header check. Not a test, not installed or exported |

Link your application against `robot_core::core_facade`. Without CMake, add
`include/` to the include path and link every `libcore_*.a` in `lib/`. The
archives depend on each other.

## Configured physical values

Every physical value is a compile-time value in `include/core/placeholders.hpp`
(named `WHEELBASE_M`, `MAX_STEER_RAD`, and so on). The approved configuration is
compiled in and recorded as `RESOLVED` in `UNKNOWNS.md`.

The installed copy of `placeholders.hpp` ships with those values. Override one
without editing the header by passing it on the compiler command line, for
example `-DWHEELBASE_M=<value>`. Each define is guarded by `#ifndef`.
The guard in `initialize()` rejects out-of-range overrides; it cannot check that
an override is physically correct.

### Setting overrides from a parent CMake project

When the core is built as part of a parent project with `add_subdirectory`,
set the overrides on the `core` interface target. Every stage library links to
`core` publicly, so all of them receive the same values:

```cmake
add_subdirectory(path/to/core)
target_compile_definitions(core INTERFACE
    WHEELBASE_M=<value>
    MAX_STEER_RAD=<value>)
```

> **Note:** A define set only on your own application target does not reach the
> core's compiled archives. Set overrides on `core` (or on the core build
> itself) so every translation unit uses the same value. The installed package
> has no CMake hook for this, so pass overrides when building the core.

`initialize()` validates all configured values and returns `Status::Fault`
if any is outside its physical domain. `Core::step()` refuses to run before a
`Valid` `initialize()`. The approved values are compiled in; override them only
through a reviewed change.

## Instantiation

`Core` takes configuration by value and buffers by non-owning view. The views
must stay valid for the lifetime of the `Core`. `Core` is not copyable.

| Argument | Type | Purpose |
| --- | --- | --- |
| `teb_config` | `teb::TebConfig` | TEB tuning. Must be supplied in full |
| `planner_config` | `global_planner::GlobalPlannerConfig` | A*/D*-Lite expansion limit and RRT limits |
| `recovery_config` | `RecoveryConfig` | Bounded back-out and turn-around limits; separate from TEB |
| `fixed_borders` | `map::GridMap` | Static map layer (read-only) |
| `slam_overlay` | `map::MutableGridMap` | SLAM layer. Updated in place each cycle |
| `inflation` | `map::MutableGridMap` | Inflation layer, written each cycle |
| `composed` | `map::MutableGridMap` | Costmap the planners read, written each cycle |
| `teb_workspace` | `teb::TebWorkspace` | TEB scratch: four arrays of `2 * horizon_steps` reals, `horizon_steps + 1` poses, and the map manager's clearance distance field (`N` reals, `2 * max(W, H) + 2` reals, `max(W, H)` indices) |
| `workspace` | `global_planner::PlannerWorkspace` | Caller-owned A*, D*-Lite and RRT scratch, including the two clearance caches |
| `waypoints` | `global_planner::WaypointBuffer` | Output storage for the global guide |

The four grids must share the same `origin`, `width` and `height`. They must
not alias each other's storage. `map_manager` returns `Status::Fault`
otherwise.

## Buffer sizing

Let `W` and `H` be the grid extents in cells. `N = W * H`. The caller owns every
buffer; `plan()` and `step()` perform no heap allocation.

| Buffer | Requirement | Bytes |
| --- | --- | --- |
| Each grid (`fixed`, `slam`, `inflation`, `composed`) | `N` cells | `N * sizeof(map::CellState)` (1 byte each) |
| `PlannerWorkspace` A* arrays (`g_cost`, `parent`, `closed`, `heap`, `heap_slot`) | all five non-null, `capacity >= N` | `N * (sizeof(real) + 3 * sizeof(std::size_t) + sizeof(bool))` |
| `PlannerWorkspace` clearance caches (`clearance_robot`, `clearance_smooth`) | both non-null and distinct, `capacity >= N` | `2 * N * sizeof(real)` |
| `PlannerWorkspace::dstar` | all eight arrays non-null, `capacity >= N`; A* `parent` and `heap` are reused for the dirty list and extracted chain | `N * (4 * sizeof(real) + 2 * sizeof(std::size_t) + 2)` |
| `PlannerWorkspace::rrt` | `capacity >= max_nodes`; the A* `heap` must cover `N` for the smoothed cell chain | `max_nodes * (sizeof(Point2D) + 2 * sizeof(std::size_t))` |
| `WaypointBuffer` | `capacity >= N` | `N * sizeof(Point2D)` |
| `teb::TebWorkspace` | four arrays of `2 * horizon_steps` reals, `horizon_steps + 1` poses, plus a distance field: `N` reals, `2 * max(W, H) + 2` reals, `max(W, H)` indices | `4 * 2 * horizon_steps * sizeof(real) + (horizon_steps + 1) * sizeof(Pose2D) + N * sizeof(real) + (2 * max(W, H) + 2) * sizeof(real) + max(W, H) * sizeof(std::size_t)` |

With `real = float`, the A* portion of `PlannerWorkspace` is 25 B per cell on a
32-bit target and 37 B per cell on a 64-bit host. The D*-Lite and RRT arrays are
only needed for those planners; filling `PlannerWorkspace` with zeroes and
leaving the nested workspaces empty is valid for A*, provided both clearance
cache arrays are supplied. Each of the four grid layers adds one byte
per cell. [FROM: the struct definitions]

`N` is a worst-case bound. A planner path visits each cell at most once. A
smaller workspace, RRT array or waypoint capacity returns `Status::Fault` and
writes nothing. A degree of freedom in `GlobalPlannerConfig` is validated by
the selected planner only.

## Contract

- `InputSnapshot` is immutable per cycle. Units are m, rad, s, rad/s. The
  encoder is RPM, the one documented exception.
- `encoder_rpm` is **effective rear-wheel RPM**, not raw motor RPM. The lidcar
  encoder is mounted before the differential; the adapter must divide its raw
  reading by the combined gearbox and differential ratio before filling the
  snapshot. The core applies the wheel-radius conversion directly.
- Each sensor has its own sample time (`pose_timestamp`, `lidar_timestamp`,
  `encoder_timestamp`, `gyro_timestamp`, `steering_timestamp`), in the same
  epoch as `timestamp`.
- `snapshot.is_new_sweep` marks a LiDAR sweep captured since the previous
  cycle. When it is false, the lidar timestamp is not age-checked and the map
  is not updated. When it is true, the timestamp must be within
  `LIDAR_STALE_TIMEOUT_S`, which is separate from the fast-sensor timeout.
- `teb_config.step_dt` must equal `snapshot.dt`. Otherwise `step()` returns
  `Status::Fault`.
- `Output` always carries `dt`, `timestamp`, `frame_id` (`Frame::Map`) and
  `status`. If any stage is not `Valid`, `next_pose` is NaN.
- `Output` also carries `v_cmd` (m/s) and `delta_cmd` (rad, positive left) for
  the first horizon step. Both are NaN when `status` is not `Valid` and not
  `GoalReached`. `GoalReached` reports the current pose and exactly zero
  commands, so the host can stop.
- `Output::reason` is diagnostic. It names the first failing sensor, the
  planner outcome (for example `GoalOccupied`) or the local-plan rejection; it
  never changes the control decision. When `status` is `Valid` it is `None`,
  except for the advisory/diagnostic values `PlannerBudgetExhausted`,
  `MeasuredSpeedClamped`, `RecoveryReverse` and `RecoveryForward`.
- The core is deterministic. It reads no wall clock, and it holds no hidden
  state beyond the `Core` object.

## Coordinate frame

- The `base_link` frame origin is located at the center of the rear axle on the
  ground plane. The +x axis points forward, and the +y axis points left.
- Sensor mounts (`LIDAR_MOUNT_X_M`, `LIDAR_MOUNT_Y_M`) are measured from this
  origin.

## Status

| Status | Meaning |
| --- | --- |
| `Valid` | Stage output is usable |
| `NoPath` | Occupied start or goal, insufficient guide clearance at an endpoint, no route in the composed grid, no forward end connector in the approach zone (`GoalApproachInfeasible`), or no collision-free TEB trajectory |
| `StaleSensor` | A checked fast-sensor age exceeds `SENSOR_STALE_TIMEOUT_S` (PH-0005), or a newly delivered LiDAR sweep exceeds `LIDAR_STALE_TIMEOUT_S` (PH-0023) |
| `PlannerTimeout` | A*/D*-Lite exceeded `max_expansions`, or RRT exhausted `max_nodes` without reaching the goal tolerance. The search state is resumable and the previous guide is kept while the request is unchanged |
| `Fault` | Invalid input, uninitialized core, placeholder guard, or undersized buffer. Also a negative or non-finite sensor age |
| `GoalReached` | The pose is within `GOAL_TOLERANCE_M` of the goal. `v_cmd` and `delta_cmd` are exactly zero and `next_pose` is the current pose |

There are no silent fallbacks. A non-`Valid` status is always reported.

### Reason codes

`Reason` explains the status. The main groups:

| Reason | Meaning |
| --- | --- |
| `None` | No diagnosis; the normal value for `Valid` and `GoalReached` |
| `NotInitialized`, `DtMismatch`, `BufferInvalid`, `ConfigMutated` | Setup or interface failure |
| `ConfigInvalid`, `GridInvalid`, `PlannerKindInvalid`, `PlannerConfigInvalid`, `PlannerWorkspaceInvalid`, `NoGoalGuideInvalid`, `TebConfigInvalid`, `TebHorizonInvalid`, `TebGridInvalid`, `RecoveryConfigInvalid`, `RrtStateInvalid` | Stage-specific configuration, geometry or workspace failure |
| `GoalInvalid`, `PoseOutsideMap`, `GoalOutsideMap` | Goal/pose classification |
| `SampleTimeInvalid`, `StalePose`, `StaleLidar`, `StaleEncoder`, `StaleGyro`, `StaleSteering` | Sensor freshness |
| `OdometryInvalid`, `MapInvalid`, `GuideInvalid`, `PoseInvalid`, `StateInvalid` | Stage input failure |
| `StartOccupied`, `GoalOccupied`, `StartTooClose`, `GoalTooClose`, `NoPath` | Global planning outcome |
| `PlannerBudgetExhausted` | Expansion or node budget spent; A*/D*-Lite state is resumable |
| `LocalPlanBlocked`, `NumericalFault` | TEB collision rejection or non-finite optimization result |
| `RecoveryReverse`, `RecoveryForward`, `RecoveryBlocked`, `RecoveryExhausted`, `NoProgress` | Core recovery diagnosis; `RecoveryReverse` and `RecoveryForward` are Valid arc commands |
| `MeasuredSpeedClamped` | Valid: a finite measured speed outside the command box was saturated to it |
| `GoalApproachInfeasible` | NoPath: the goal is in the approach zone and no forward tangent-arc connector exists |

## Known limitations

- **Corner stall and recovery.** TEB is forward-only and may return
  `LocalPlanBlocked` at a tight corner. Core then waits
  `RecoveryConfig::trigger_time_s` without pose progress. In the approach zone
  (goal within `2 * min_turn_radius_m`) it first evaluates reverse+forward
  turn-around pairs and picks the one that minimizes final goal distance plus
  `min_turn_radius_m * |heading error|`; if no pair improves on the current
  pose, it falls back to the bounded single back-out arc. Both phases run only
  through known `Free` cells at `min_reverse_clearance_m`. Exhaustion is
  reported as `NoPath`, never silently hidden. The reverse speed is PH-0030,
  still provisional. A snap-to-exact goal refinement invalidates the plan
  cache but does not abort an in-flight pair. [FROM: `src/core.cpp`]
- **Measured-speed saturation.** A finite measured speed outside
  `[-MAX_REVERSE_SPEED_MPS, MAX_SPEED_MPS]` is clamped inside TEB and reported
  as `MeasuredSpeedClamped` on a Valid cycle; it is not a `Fault`. A non-finite
  speed still faults at odometry. This changes the tie-breaking of a few
  nominal traces relative to the pre-clamp baseline; all nominal acceptance
  runs still pass. [FROM: floor feedback, Item 16]
- **End-connector trigger is narrow.** The forward connector is attempted only
  when the goal is within one turning diameter and the heading error exceeds
  90 degrees. A merely tight final corner is left to TEB; treating it as
  infeasible stopped a certified `goal_near` run during development. Nominal
  acceptance rejects both `RecoveryReverse` and `RecoveryForward`. [FROM:
  Phase B implementation, current task]
- **D*-Lite path-shape allowance.** D*-Lite smoothing permits two extra cell
  steps over `PH-0022` for its cell-centre extraction. The clearance check is
  unchanged, but this is a D*-Lite-specific shaping assumption. See
  `sim/README.md` for the passing runs.
- **No version file.** The installed package has no version file yet.
- **Physical values.** 23 values are resolved and `MAX_REVERSE_SPEED_MPS` is
  open at a provisional 0.10 m/s. Overriding them requires a rebuild;
  `initialize()` rejects out-of-range values.
- **Footprint is provisional.** `ROBOT_WIDTH_M`, `ROBOT_FRONT_EXTENT_M` and
  `ROBOT_REAR_EXTENT_M` are approved floor-test dimensions, not a
  CAD measurement. A dimension change requires re-running the acceptance
  matrix.
- **Wall baseline moved.** The 3-circle body and guide clearance change the
  historical wall outcome. The wall is a baseline, not an acceptance test; see
  `sim/README.md`.

## Example

The example below compiles against this repository. It uses only stationary
inputs and the approved configuration, so it returns `Valid`.

```cpp
#include <cstddef>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

#include "core/core.hpp"
#include "core/stages/global_planner_manager.hpp"
#include "core/stages/map_manager.hpp"
#include "core/stages/teb_local_planner.hpp"

int main() {
    using namespace core;

    constexpr std::size_t N = 200;       // grid is N x N cells; 10 m at 0.05 m/cell
    constexpr double kOrigin = -5.0;     // m; map-frame position of cell (0, 0)
    constexpr double kDt = 0.2;          // s
    constexpr std::size_t kHorizon = 10; // TEB horizon steps

    // Caller-owned storage, sized per "Buffer sizing".
    std::vector<map::CellState> fixed(N * N, map::CellState::Free);
    std::vector<map::CellState> slam(N * N, map::CellState::Unknown);
    std::vector<map::CellState> inflation(N * N, map::CellState::Unknown);
    std::vector<map::CellState> composed(N * N, map::CellState::Unknown);
    std::vector<real> g_cost(N * N);
    std::vector<std::size_t> parent(N * N);
    std::unique_ptr<bool[]> closed(new bool[N * N]());
    std::vector<std::size_t> heap(N * N);
    std::vector<std::size_t> heap_slot(N * N);
    std::vector<real> clearance_robot(N * N);
    std::vector<real> clearance_smooth(N * N);
    std::vector<Point2D> waypoints(N * N);
    std::vector<real> teb_x(2 * kHorizon);
    std::vector<real> teb_grad(2 * kHorizon);
    std::vector<real> teb_probe(2 * kHorizon);
    std::vector<real> teb_cand(2 * kHorizon);
    std::vector<Pose2D> teb_trajectory(kHorizon + 1);
    std::vector<real> teb_field(N * N);
    std::vector<real> teb_field_scratch(2 * N + 2);
    std::vector<std::size_t> teb_field_index(N);

    teb::TebConfig teb_cfg{};
    teb_cfg.horizon_steps = kHorizon;
    teb_cfg.step_dt = kDt;
    teb_cfg.target_speed = 0.3;  // m/s; must not exceed MAX_SPEED_MPS
    teb_cfg.iterations = 100;
    teb_cfg.step_size = 0.1;
    teb_cfg.fd_epsilon = 1e-3;  // above float rounding noise in the cost
    teb_cfg.w_guide = 1.0;
    teb_cfg.w_progress = 0.3;
    teb_cfg.w_lookahead = 0.3;
    teb_cfg.w_obstacle = 10.0;
    teb_cfg.w_speed = 0.1;
    teb_cfg.w_accel = 0.1;
    teb_cfg.w_steer_change = 0.1;
    teb_cfg.lookahead_distance_m = 0.8;  // m; terminal anticipation
    teb_cfg.min_horizon_steps = 8;       // >= 1 and <= horizon_steps
    teb_cfg.planning_margin_m = 0.03;    // m; outside each footprint circle

    global_planner::GlobalPlannerConfig planner_cfg{};
    planner_cfg.max_expansions = 100000;
    planner_cfg.guide_clearance_m = 0.165;  // body + margin + half cell diagonal
    planner_cfg.min_turn_radius_m =
        static_cast<real>(WHEELBASE_M) /
        std::tan(static_cast<real>(MAX_STEER_RAD));
    planner_cfg.goal_snap_radius_m = 0.15;
    planner_cfg.goal_snap_hold_s = 1.0;

    RecoveryConfig recovery_cfg{};
    recovery_cfg.reverse_speed_mps = static_cast<real>(MAX_REVERSE_SPEED_MPS);
    recovery_cfg.reverse_distance_m = 0.30;
    recovery_cfg.trigger_time_s = 2.0;
    recovery_cfg.progress_epsilon_m = 0.05;
    recovery_cfg.max_attempts = 2;
    recovery_cfg.min_reverse_clearance_m = 0.13;
    recovery_cfg.settle_cycles = 2;

    // This example allocates only the A* scratch. To use D*-Lite, also fill
    // PlannerWorkspace::dstar; to use RRT, set max_nodes/rrt_step_size/
    // rrt_goal_tolerance/rrt_goal_bias/rrt_seed and fill PlannerWorkspace::rrt.
    // See "Buffer sizing" for the array requirements.

    // Initialize the nested D*/RRT workspaces to zero, then fill the A*
    // scratch used by this example. This keeps the aggregate complete under
    // -Wmissing-field-initializers.
    global_planner::PlannerWorkspace planner_ws{};
    planner_ws.capacity = N * N;
    planner_ws.g_cost = g_cost.data();
    planner_ws.parent = parent.data();
    planner_ws.closed = closed.get();
    planner_ws.heap = heap.data();
    planner_ws.heap_slot = heap_slot.data();
    planner_ws.clearance_robot = clearance_robot.data();
    planner_ws.clearance_smooth = clearance_smooth.data();

    Core core(teb_cfg, planner_cfg, recovery_cfg,
              map::GridMap{Point2D{kOrigin, kOrigin}, N, N, fixed.data()},
              map::MutableGridMap{Point2D{kOrigin, kOrigin}, N, N, slam.data()},
              map::MutableGridMap{Point2D{kOrigin, kOrigin}, N, N, inflation.data()},
              map::MutableGridMap{Point2D{kOrigin, kOrigin}, N, N, composed.data()},
              planner_ws,
              teb::TebWorkspace{teb_x.size(), teb_x.data(), teb_grad.data(),
                                teb_probe.data(), teb_cand.data(),
                                teb_trajectory.size(), teb_trajectory.data(),
                                teb_field.size(), teb_field.data(),
                                teb_field_scratch.size(), teb_field_scratch.data(),
                                teb_field_index.size(), teb_field_index.data()},
              global_planner::WaypointBuffer{waypoints.data(), waypoints.size()});

    if (core.initialize() != Status::Valid) {
        std::printf("refusing to run: core configuration is invalid\n");
        return 1;
    }

    // Stationary robot, no LiDAR returns, all samples taken at the snapshot time.
    InputSnapshot s{};
    s.pose = Pose2D{0.0, 0.0, 0.0};
    s.goal = Point2D{3.0, 0.0};
    s.lidar = LidarView{nullptr, 0};
    s.is_new_sweep = true;
    s.encoder_rpm = 0.0;
    s.steering_angle = 0.0;
    s.gyro_yaw_rate = 0.0;
    s.global_planner = GlobalPlannerKind::AStar;
    s.timestamp = 1.0;
    s.dt = kDt;
    s.pose_timestamp = s.timestamp;
    s.lidar_timestamp = s.timestamp;
    s.encoder_timestamp = s.timestamp;
    s.gyro_timestamp = s.timestamp;
    s.steering_timestamp = s.timestamp;

    const Output out = core.step(s);
    std::printf("status=%d next_pose=(%.3f, %.3f, %.3f) dt=%.3f\n",
                static_cast<int>(out.status), out.next_pose.x, out.next_pose.y,
                out.next_pose.theta, out.dt);
    return out.status == Status::Valid ? 0 : 2;
}
```
