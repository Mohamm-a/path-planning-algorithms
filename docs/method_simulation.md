# Simulation

## Purpose

`sim/wall_sim.cpp` is an end-to-end test of `core::Core`. It runs the core in a closed loop against a simulated plant: a robot that moves in a 2D world with one wall. It is opt-in and is not part of the core. It is enabled by the CMake option `ROBOT_CORE_BUILD_SIM`. [FROM: sim/wall_sim.cpp header, sim/README.md]

## Scenario

The scenario uses these named constants. The values are not written here.

| Name | Meaning |
|---|---|
| `kStart` | Starting position of the robot. |
| `kGoal` | Goal position. |
| `kWallA`, `kWallB` | End points of one straight wall segment (the wall is sensed by the virtual LiDAR; the fixed map layer is all Free). |
| `kGoalExtent_m` | Goal coordinate used to size the grid. |
| `kMapMargin_m` | Margin beyond the goal, so inflation and clearance fit inside the grid. |
| `kN` | Grid cells per side, computed from `MAP_RESOLUTION_M` and the goal. |
| `kDt` | Cycle period, which must equal the core's `dt`. |
| `kBeams`, `kAlphaMin`, `kAlphaMax` | Number of LiDAR beams and their angular span. |
| `kGoalTol` | Distance to the goal that counts as reached. |
| `kClearanceMargin` | Required clearance beyond each footprint circle radius (`ROBOT_WIDTH_M / 2`). |
| `kMaxCycles` | Upper bound on control cycles. |

The grid size is derived from `MAP_RESOLUTION_M`, so the goal and margin stay inside the map at any resolution. [FROM: sim/wall_sim.cpp]

## Test loop

Each cycle does the following, in order:

```text
initialize the core (fail with RESULT FAIL initialize if the guard refuses)
pose = kStart, sensors = at rest

for cycle k from 0 to kMaxCycles - 1:
    check the success and failure criteria on the current pose
    if a criterion is met: stop and report RESULT

    1. Generate virtual LiDAR:
         for each beam i in the sweep:
             cast a ray from the configured LiDAR mount at angle
             (theta + LIDAR_MOUNT_THETA_RAD + alpha_i) against the wall
             return the hit distance, or a value above LIDAR_MAX_RANGE_M if no hit
    2. Build InputSnapshot:
         pose, goal, lidar view, the sensor values from the last motion,
         all five sample times = t = k * kDt, global planner = selected
         astar, dstar or rrt (default astar)
    3. out = core.step(snapshot)
         if out.status is not Valid: report RESULT FAIL status and stop
    4. Move the virtual robot:
         the plant sets pose = out.next_pose exactly (no noise)
    5. Derive the sensor values for the next cycle from the applied motion:
         omega = wrapped heading change / kDt
         v     = forward component of the displacement / kDt
         rpm   = v converted with WHEEL_RADIUS_M
         delta = atan(WHEELBASE_M * omega / v), or 0 when v is near zero
```

- The plant is ideal. The robot tracks `next_pose` exactly each cycle. [ASSUMED: no actuator or sensor noise; sim/README.md]
- Sensor values are derived from the applied motion, so the core's odometry reproduces the simulated pose. The steering value is derived from the same bicycle relation as `method_kinematics.md`.
- The LiDAR uses the same mount convention as the core. [FROM: sim/wall_sim.cpp]

## Success criteria

The run ends with one of these results, checked in this order each cycle:

| Result | Condition | Exit |
|---|---|---|
| `RESULT FAIL wall clearance` | The nearest of the three footprint circles is closer to the wall than its radius plus `kClearanceMargin`. | Non-zero |
| `RESULT SUCCESS` | Distance to the goal is at most `kGoalTol`. | Zero |
| `RESULT FAIL status` | The core returns a status other than `Valid`. | Non-zero |
| `RESULT FAIL max cycles` | `kMaxCycles` is reached without reaching the goal. | Non-zero |
| `RESULT FAIL initialize` | The configuration guard rejects an out-of-range value. | Non-zero |

The wall check runs before the goal check. A pose that is both clear of the goal and too close to the wall is a failure. [FROM: sim/wall_sim.cpp]

The fixed layer is all `Free`; the wall enters the map only through the SLAM
layer. Cells the LiDAR has not observed are `Unknown`. The global planner may
route through them optimistically, and TEB caps entry at `UNKNOWN_SPEED_MPS`,
so the wall run exercises unknown-space traversal as well as obstacle tracking.
[FROM: user approval, current task]

> **Note:** The sim uses the approved values compiled into `placeholders.hpp`; it does not pass any `-D` overrides. `initialize()` validates the configuration before the run starts. [FROM: include/core/placeholders.hpp]

## Acceptance scenarios

`sim/acceptance_sim.cpp` is the certification run. It uses the same ideal plant
and requires every cycle to be `Valid`, the goal to be reached inside the cycle
cap, and the 3-circle body to keep at least `kClearanceMargin` (0.05 m) from
every obstacle. A negative command, `Reason::RecoveryReverse` or
`Reason::RecoveryForward` in a nominal run is a failure; `goal_abeam` is the one
intentional recovery scenario and must produce both phases.

| Scenario | Geometry | What it exercises |
|---|---|---|
| `corridor` | 2 m wide, 5 m long straight corridor | Straight tracking, no recovery |
| `box` | 8 m × 8 m room, 1.2 m block on the diagonal | Detour around a block |
| `box_path` | 6 m × 4 m room, 0.8 m block directly on the start-goal line | Box-in-path detour with 1.6 m side gaps |
| `goal_near` | 5 m × 5 m room, goal 0.20 m from an inflated block side | Goal snapping; original goal remains the GoalReached target |
| `goal_abeam` | 1.45 m corridor, goal 0.32 m behind-left, 129 degrees off heading | Forward connector infeasible; reverse+forward turn-around |

Nominal results with the approved values (`-O2`, `-ffp-contract=off`):

| Scenario | A* | D*-Lite | RRT |
|---|---|---|---|
| `corridor` | pass, 162 cycles, hash `C2C2AC4D` | pass, 162, `C2C2AC4D` | pass, 162, `C2C2AC4D` |
| `box` | pass, 296, `E8C3BBE5` | pass, 295, `D4F797A7` | pass, 331, `598E8297` |
| `box_path` | pass, 152, `1AB66EA5` | pass, 151, `3764D1E7` | pass, 170, `9B35C8ED` |
| `goal_near` | pass, 79, `68A45907` | pass, 79, `68A45907` | pass, 83, `E206A277` |
| `goal_abeam` | pass, 77, `AD4769EF` | pass, 77, `AD4769EF` | pass, 77, `AD4769EF` |

The `box`/RRT and `box_path`/A* hashes moved because the R12 measured-speed
clamp now saturates a finite overspeed before TEB; all runs still pass. The wall
baseline is not an acceptance test: it flips on sub-ULP differences. With the
current code it succeeds for all three planners (A* 381 cycles, D*-Lite 376,
RRT 459), but those counts are recorded, not certified. The RRT count moved from
the pre-clamp 386 for the same reason.

The regression harness adds R12 (clamp), R13 (reverse+forward pair) and R14
(connector `NotNeeded`/`Rewritten`/`BufferTooSmall`/`Infeasible`); all pass.
