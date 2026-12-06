# Simulation harnesses

Three opt-in developer tools for `core::Core`. None is part of the core library
and none is built by default:

| Target | Purpose |
| --- | --- |
| `wall_sim` | End-to-end wall scenario; the historical baseline |
| `core_regression` | Safety regression (C1, C3, L1, L2, Q3) |
| `acceptance_sim` | Deterministic corridor and single-block acceptance test |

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
| `astar` | `RESULT SUCCESS cycles=513 final 7.934571743 7.825733662 1.087340593` | Reaches the 0.2 m goal tolerance |
| `dstar` | `RESULT FAIL max cycles (800) reached without goal, final 7.683037281 6.665812016 -0.346580267` | Nominal baseline miss, recorded not tuned |
| `rrt` | `RESULT SUCCESS cycles=399 final 7.932327747 7.821430683 1.150513411` | Reaches the 0.2 m goal tolerance |

With the former 0.30 m single circle the wall outcome moved with the contraction
mode: D*-Lite reached the goal at 492 cycles with contraction on and exhausted
the 800-cycle cap with `-ffp-contract=off` [FROM: Phase B measurement, Task 5].
The outcome is identical at `-O0` and `-O2` within a mode, so this is a rounding
sensitivity, not an optimisation artifact: contraction changes the last bits of
the cost sums and the ties between equal-cost grid neighbours, and near the
wall-end corner that is enough to change whether the guide is trackable. That
history is why the wall is a baseline, not a certification test. The current
3-circle footprint moved the three outcomes again: A* and RRT now reach the
goal, D*-Lite does not. All three are recorded above, not tuned.

**Known limitation — wall D*-Lite.** The 800-cycle `max_cycles` result is
accepted as the new baseline. It is not a clearance violation and not an
acceptance failure; the wall scenario is kept only as a regression baseline.
The nominal acceptance matrix below passes 6/6 [FROM: user decision, current
task].

`acceptance_sim` is the scenario that certifies a build. Its scenarios keep every
boolean decision 0.1 m away from its threshold. The current pinned build passes
all six nominal runs.

The D*-Lite run uses the goal-progress extraction tie, the D*-Lite-only
two-cell smoothing allowance, and the soft clearance preference documented in
`docs/method_algorithms.md`; the physical guide boundary is now the inscribed
half-width `ROBOT_WIDTH_M / 2 = 0.10 m`, while TEB enforces the 3-circle body,
and the final soft target is still 0.45 m. The 12-step TEB preview is long
enough to see past the wall-end corner that caused `NoPath` at 10 steps. TEB
caps the effective horizon at 10 when the incoming guide has fewer waypoints
than the configured horizon; this keeps short RRT guides from being optimized
against nonexistent points. The `rrt` run also uses the straight-line shortcut,
reserved exact-goal slot, and backward line-of-sight pull.

`clearance` is the minimum over the three footprint circles of (distance to the
wall minus the circle radius), so a positive value means the whole body is
outside the wall. The harness fails when it falls below the separate 0.05 m
margin. A `NoPath` result is a pipeline status, not a wall-clearance failure.

## Deterministic acceptance test

`acceptance_sim` is the scenario to certify a build against. The wall above is
kept as a baseline but is **not** an acceptance test: it flips on sub-ULP
differences between builds, so it cannot certify an ESP32 build.

```text
acceptance_sim [corridor|box] [astar|dstar|rrt] [sweep | dx dy]
```

| Scenario | Geometry | Why it is robust |
| --- | --- | --- |
| `corridor` | 2 m wide, 5 m long straight corridor | No corner. 1.0 m to each wall on the centreline |
| `box` | 8 m × 8 m room, one 1.2 m block on the diagonal | One detour decision, 3.4 m between block and wall |

The obstacles sit in the fixed-borders layer, so every planner knows the map
from cycle 0 and the run tests planning and tracking, not exploration. Pass
criteria: every cycle `Valid`, goal reached inside the cycle cap, and the
physical distance from the 3-circle body to every obstacle at or above 0.05 m (edge to
obstacle, with the circle radius already subtracted).

Results at `-O2` (current footprint):

| Scenario | Planner | Cycles | Min clearance, m | `TRACE` hash |
| --- | --- | --- | --- | --- |
| `corridor` | `astar` | 164 | 0.794 | `6E8F5D95` |
| `corridor` | `dstar` | 166 | 0.812 | `8490641D` |
| `corridor` | `rrt` | 163 | 0.884 | `E5753D37` |
| `box` | `astar` | 347 | 0.104 | `332CD657` |
| `box` | `dstar` | 370 | 0.151 | `17D7588D` |
| `box` | `rrt` | 469 | 0.241 | `BFA9C2CF` |

All six nominal runs pass. `box/rrt` no longer stalls: the 3-circle body and the
inscribed guide radius replace the single 0.15 m circle that produced the
earlier `max_cycles` failure. Each run ends with a `TRACE ... hash=` line over
the per-cycle status. Compare that hash across builds; identical means the same
status on every cycle. The per-cycle table is printed too, so a divergence can
be located by diffing two runs.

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
every run to pass. With the current footprint: `corridor` passes 5/5 for all
three planners; `box/astar` passes 5/5; `box/dstar` passes 3/5 and `box/rrt`
passes 3/5. Every miss is a `NoPath` status at a perturbed start (plus one
`max_cycles` for `box/dstar`), never a clearance violation [FROM: Phase B
measurement, current task]. The nominal pose is one of the five runs, so the
full matrix above is the certified result and the sweep records start-pose
sensitivity.

**Open robustness item — box sweeps 3/5.** `box/dstar` and `box/rrt` pass three
of five starts; every miss is `NoPath` at a perturbed pose (plus one
`max_cycles` for `box/dstar`), never a clearance violation. This is accepted as
the new baseline: optimistic unknown/start-pose assumptions make those two
runs start-sensitive. Whether 5/5 is required is left to the hardware team
[FROM: user decision, current task].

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
