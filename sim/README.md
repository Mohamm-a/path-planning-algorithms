# Simulation harnesses

Three opt-in developer tools for `core::Core`. None is part of the core library
and none is built by default:

| Target | Purpose |
| --- | --- |
| `wall_sim` | End-to-end wall scenario; the historical baseline |
| `core_regression` | Safety regression (C1, C3, L1, L2, Q3, R4-R14) |
| `acceptance_sim` | Deterministic corridor, box, box-in-path, goal-near-obstacle and goal-abeam acceptance test |

## Scenario

| Item | Value |
| --- | --- |
| Start pose | (1.0 m, 1.0 m, 0.0 rad) |
| Goal | (8.0 m, 8.0 m) |
| Goal tolerance | 0.2 m |
| Wall | segment (5.0, 2.0) to (5.0, 8.0) |
| LiDAR | 180 beams over -1.57 to 1.57 rad |
| Cycle period | 0.1 s |
| Max cycles | 800 |
| Wall clearance | 0.05 m beyond each footprint circle radius |

The plant model assumes the robot tracks `next_pose` exactly each cycle, with
no actuator or sensor noise. Sensor values are derived from the applied motion,
so the core's odometry reproduces the simulated pose.

## Build

The sim is off by default. Enable it with the CMake option `ROBOT_CORE_BUILD_SIM`:

```bash
cmake -S . -B build -DROBOT_CORE_BUILD_SIM=ON \
      -DCMAKE_CXX_FLAGS="-DWHEELBASE_M=<value> -DMAX_STEER_RAD=<value> \
        -DMAX_SPEED_MPS=<value> -DSENSOR_STALE_TIMEOUT_S=<value> \
        -DLIDAR_STALE_TIMEOUT_S=<value> \
        -DINFLATION_RADIUS_M=<value> -DMAP_RESOLUTION_M=<value> \
        -DWHEEL_RADIUS_M=<value> -DLIDAR_MOUNT_X_M=<value> \
        -DLIDAR_MOUNT_Y_M=<value> -DLIDAR_MOUNT_THETA_RAD=<value> \
        -DLIDAR_MAX_RANGE_M=<value> -DGLOBAL_PLANNER_REPLAN_PERIOD_S=<value> \
        -DROBOT_WIDTH_M=<value> -DROBOT_FRONT_EXTENT_M=<value> \
        -DROBOT_REAR_EXTENT_M=<value> -DGOAL_TOLERANCE_M=<value> \
        -DMIN_SPEED_MPS=<value> -DUNKNOWN_SPEED_MPS=<value> \
        -DMAX_ACCEL_MPS2=<value> \
        -DMAX_REVERSE_SPEED_MPS=<value> \
        -DMAX_STEER_RATE_RADPS=<value> -DPATH_SMOOTH_MARGIN_M=<value> \
        -DPATH_SMOOTH_MAX_SEGMENT_M=<value>"
cmake --build build --target wall_sim
cmake --build build --target core_regression
cmake --build build --target acceptance_sim
```

> **Note:** The placeholders must be supplied in `CMAKE_CXX_FLAGS` so the
> core libraries and the sim compile with the same values. Passing them as
> plain `-D` cache variables does not work. The sim does not provide values. If a placeholder is unset, `initialize()` refuses
> to run and the sim prints `RESULT FAIL initialize`. See
> [`UNKNOWNS.md`](../UNKNOWNS.md) for the full placeholder list.

## Run

```bash
./build/sim/wall_sim [speed_mps] [w_guide] [w_obstacle] [astar|dstar|rrt] [iterations] [horizon_steps]
```

| Argument | Default | Meaning |
| --- | --- | --- |
| `speed_mps` | 0.3 | Target speed, must be > 0 and <= `MAX_SPEED_MPS` |
| `w_guide` | 0.3 | TEB weight for the global guide, must be >= 0 |
| `w_obstacle` | 10.0 | TEB weight for obstacles, must be >= 0 |
| `planner` | `astar` | Global planner: `astar`, `dstar` or `rrt` |
| `iterations` | 100 | TEB finite-difference iterations, must be > 0 |
| `horizon_steps` | 12 | TEB horizon, 1 to 12 |

Invalid arguments print `RESULT FAIL invalid <name> argument '<value>'`.

## Output

The first line is a header. Each following line is one control cycle:

```
cycle t x y theta status dist_goal clearance
```

| Column | Unit | Meaning |
| --- | --- | --- |
| `cycle` | count | Control cycle index |
| `t` | s | Simulated time |
| `x`, `y` | m | Map-frame position |
| `theta` | rad | Heading |
| `status` | enum | `Status` value from `core.hpp` (0 = `Valid`, 1 = `NoPath`, ...) |
| `dist_goal` | m | Distance to goal |
| `clearance` | m | Distance from the nearest of the three footprint circles to the wall, minus the circle radius |

The run ends with exactly one `RESULT` line:

- `RESULT SUCCESS cycles=<n> final <x> <y> <theta>`: goal reached.
- `RESULT FAIL max cycles (800) reached without goal, ...`: goal not reached.
- `RESULT FAIL wall clearance at cycle ...`: the robot came inside the wall clearance.
- `RESULT FAIL status <n> at cycle ...`: the core returned a non-`Valid` status.
- `RESULT FAIL initialize`: the core refused to initialize (see the note above).

`wall_sim` and `acceptance_sim` also print a `TIMING steps=<n> total_ms=<t>
mean_ms=<m> max_ms=<x>` line to **stderr** once the run ends. It is host
wall-clock around `core.step()` only, for comparing TEB cost between builds;
stdout stays parseable. The core never reads a clock.

## Results with the approved values (`-O2`, pinned `-ffp-contract=off`)

Command: `wall_sim 0.3 0.3 10 <planner>` (0.3 m/s target, TEB weights 0.3 and
10, 800-cycle limit). These are the shipped-mode outcomes; no physical value was
weakened to obtain them.

| Planner | Result | Outcome |
| --- | --- | --- |
| `astar` | `RESULT SUCCESS cycles=381 final 8.044895172 7.810740471 1.324816465` | Reaches the 0.2 m goal tolerance |
| `dstar` | `RESULT SUCCESS cycles=376 final 7.873571396 7.875632763 0.992663622` | Reaches the 0.2 m goal tolerance |
| `rrt` | `RESULT SUCCESS cycles=459 final 7.929700375 7.844523907 1.145234823` | Reaches the 0.2 m goal tolerance |

With the former 0.30 m single circle the wall outcome moved with the contraction
mode: D*-Lite reached the goal at 492 cycles with contraction on and exhausted
the 800-cycle cap with `-ffp-contract=off` [FROM: Phase B measurement, Task 5].
The outcome is identical at `-O0` and `-O2` within a mode, so this is a rounding
sensitivity, not an optimisation artifact: contraction changes the last bits of
the cost sums and the ties between equal-cost grid neighbours, and near the
wall-end corner that is enough to change whether the guide is trackable. That
history is why the wall is a baseline, not a certification test. The current
3-circle footprint and guide tracking reach the goal with all three planners;
the counts are recorded above, not tuned. The wall is not an acceptance test.

`acceptance_sim` is the scenario that certifies a build. Its scenarios keep every
boolean decision 0.1 m away from its threshold. The current pinned build passes
all twelve nominal runs plus the intentional `goal_abeam` recovery scenario.

The guide boundary is `GlobalPlannerConfig::guide_clearance_m = 0.165 m` (body
radius + planning margin + one half-cell diagonal), so it matches what TEB can
track. TEB reduces its effective horizon by guide arc length, never below
`min_horizon_steps`, rather than by waypoint count.

`clearance` is the minimum over the three footprint circles of (distance to the
wall minus the circle radius), so a positive value means the whole body is
outside the wall. The harness fails when it falls below the separate 0.05 m
margin. A `NoPath` result is a pipeline status, not a wall-clearance failure.

## Deterministic acceptance test

`acceptance_sim` is the scenario to certify a build against. The wall above is
kept as a baseline but is **not** an acceptance test: it flips on sub-ULP
differences between builds, so it cannot certify an ESP32 build.

```text
acceptance_sim [corridor|box|box_path|goal_near|goal_abeam] [astar|dstar|rrt] [sweep | dx dy]
```

| Scenario | Geometry | Why it is robust |
| --- | --- | --- |
| `corridor` | 2 m wide, 5 m long straight corridor | No corner. 1.0 m to each wall on the centreline |
| `box` | 8 m × 8 m room, one 1.2 m block on the diagonal | One detour decision, 3.4 m between block and wall |
| `box_path` | 6 m × 4 m room, one 0.8 m block directly on the start-goal line | Box-in-path detour, 1.6 m side gaps |
| `goal_near` | 5 m × 5 m room, goal 0.20 m from an inflated block side | Goal snapping and original-goal arrival |
| `goal_abeam` | 1.45 m corridor, goal 0.32 m behind-left, 129 degrees off heading | Forward connector is infeasible; reverse+forward turn-around reaches the goal |

The obstacles sit in the fixed-borders layer, so every planner knows the map
from cycle 0 and the run tests planning and tracking, not exploration. Pass
criteria: every cycle `Valid`, goal reached inside the cycle cap, and the
physical distance from the 3-circle body to every obstacle at or above 0.05 m (edge to
obstacle, with the circle radius already subtracted).

Results at `-O2` (current footprint):

| Scenario | Planner | Cycles | Min clearance, m | `TRACE` hash |
| --- | --- | --- | --- | --- |
| `corridor` | `astar` | 162 | 0.873 | `C2C2AC4D` |
| `corridor` | `dstar` | 162 | 0.873 | `C2C2AC4D` |
| `corridor` | `rrt` | 162 | 0.900 | `C2C2AC4D` |
| `box` | `astar` | 296 | 0.106 | `E8C3BBE5` |
| `box` | `dstar` | 295 | 0.116 | `D4F797A7` |
| `box` | `rrt` | 331 | 0.183 | `598E8297` |
| `box_path` | `astar` | 152 | 0.124 | `1AB66EA5` |
| `box_path` | `dstar` | 151 | 0.121 | `3764D1E7` |
| `box_path` | `rrt` | 170 | 0.170 | `9B35C8ED` |
| `goal_near` | `astar` | 79 | 0.201 | `68A45907` |
| `goal_near` | `dstar` | 79 | 0.200 | `68A45907` |
| `goal_near` | `rrt` | 83 | 0.215 | `E206A277` |
| `goal_abeam` | `astar` | 77 | 0.371 | `AD4769EF` |
| `goal_abeam` | `dstar` | 77 | 0.371 | `AD4769EF` |
| `goal_abeam` | `rrt` | 77 | 0.371 | `AD4769EF` |

All twelve nominal runs pass with no recovery event (no negative command and no
`Reason::RecoveryReverse` or `Reason::RecoveryForward`). `goal_abeam` is the
intentional exception: it must command at least one reverse and one forward
recovery arc, and all three planners reach the goal in 77 cycles. The
`box_path` and `goal_near` scenarios cover the two earlier floor failures; both
pass with all three planners. Each run ends with a `TRACE ... hash=` line over
the per-cycle status. Compare that hash across builds; identical means the same
status on every cycle. The per-cycle table is printed too, so a divergence can
be located by diffing two runs.

The `box`/RRT and `box_path`/A* hashes, and the wall RRT cycle count, moved from
the pre-clamp baseline because a finite measured speed slightly above
`MAX_SPEED_MPS` is now saturated before TEB. This is the intended R12 behavior;
the paths still pass. The `goal_near` and corridor hashes are unchanged.

**Cross-build rule:** builds must match in `-ffp-contract`, not just in `-O`
level. `-O0` and `-O2` agree exactly when the contraction mode matches.
Measured 2026-12-01 on host x86-64 with the former 0.30 m single circle:

| Build | corridor | box |
| --- | --- | --- |
| contraction on | pass (3/3) | pass (3/3) |
| contraction off | pass (3/3) | pass (3/3) |

`-ffp-contract=off` is pinned in `CMakeLists.txt`, so there is one mode to
certify. The current baseline was measured at `-O2` with that pin; an `-O0`
re-run is not part of this task. `TebConfig::planning_margin_m` is 0.03 m in
both harnesses: the optimizer aims that far outside each circle radius so a
descent that stops a fraction of a millimetre short still leaves the accepted
plan outside the physical circle. The hard safety gate is unchanged.

`sweep` runs the nominal start pose plus the four ±1 mm corners and requires
every run to pass. With the current footprint all four scenarios pass 5/5 for
A* and RRT, and `corridor`, `box` and `box_path` pass 5/5 for D*-Lite; 59 of 60
sweep runs pass [FROM: Phase B measurement, current task].

**Open robustness item — goal_near/dstar 4/5.** The `+0.001, +0.001` start
fails at cycle 14 with `NoPath`/`LocalPlanBlocked`; it is not a clearance
violation. A 1 mm start shift changes the snapped goal cell and the first
local plan. This is accepted as a known robustness limitation: the nominal
12/12 matrix above is the certification baseline, and the hardware team will
test the floor and report back if the goal-snap logic needs adjustment [FROM:
Phase C decision].

## Phase B safety regressions

`core_regression` additionally covers the floor-test Items 16 and 17:

| Test | Check | Result |
| --- | --- | --- |
| R12 | 2x `MAX_SPEED_MPS` measured speed is clamped to the command box with `Reason::MeasuredSpeedClamped`; a NaN speed still faults | pass |
| R13 | In the 1.45 m corridor, the reverse+forward pair executes and reduces goal distance from 0.320 m to 0.197 m | pass |
| R14 | Connector is `NotNeeded` ahead, `Rewritten` with a tail ending at the goal, `BufferTooSmall` at capacity 2, and `Infeasible` in the corridor | pass |

The end-connector is attempted only when the goal is within one turning
diameter and the heading error exceeds 90 degrees. The earlier broader
"unrounded final corner" trigger was removed after it returned
`GoalApproachInfeasible` on the certified `goal_near`/A* run. `PH-0030` remains
`OPEN`; no new placeholder or configuration field was added.

## TEB option diagnostic

The optional settings `iterations = 20`, `horizon_steps = 6` were tested with
`wall_sim 0.3 0.3 10 <planner> 20 6`. They did not complete a run:

| Planner | Outcome |
| --- | --- |
| `astar` | `RESULT FAIL status 1 at cycle 148` |
| `dstar` | `RESULT FAIL status 1 at cycle 188` |
| `rrt` | `RESULT FAIL status 4 at cycle 106` |

The option is retained for tuning experiments, but these settings are not
recommended as a passing hardware configuration. The default is 100 iterations
and 12 horizon steps.

The default `w_guide = 0.3` run is the accepted baseline; no TEB weight was
changed in the harness for the passing results.
