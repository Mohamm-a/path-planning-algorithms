# Architecture

## Purpose

The core is a drop-in C++ library for an Ackermann-constrained autonomous robot. It exposes one deterministic entry point, `step()`, and treats everything outside its boundary as unknown: sensor drivers, hardware I/O, logging, clock, map loading, e-stop, and localization. The host system supplies every input as an immutable snapshot and receives one output per cycle.
[FROM: AGENTS.md §1]

## Blackbox design

- One public header (`include/core/core.hpp`) and one facade (`Core`).
- The host includes one header and calls `initialize()` once, then `step(InputSnapshot)` each cycle.
- No globals, singletons, or hidden state. All grids and planner buffers are caller-owned views that must outlive the `Core`.
- No file I/O, network I/O, threads, or wall-clock reads. The snapshot timestamp is the only time source.
- The same inputs produce the same outputs.
[FROM: include/core/core.hpp, src/core.cpp, AGENTS.md §4–5]

## Five-stage pipeline

`Core::step()` runs these stages in this fixed order:

| # | Stage | Source | Runs | Role |
|---|---|---|---|---|
| 1 | Odometry | `src/odometry.cpp` | Every cycle | Predicts the next pose from encoder speed and gyro yaw rate. |
| 2 | Map manager | `src/map_manager.cpp` | On a new sweep | Updates the SLAM overlay from LiDAR, rebuilds inflation, composes the costmap, and rebuilds the clearance `DistanceField` when that composed grid changes. A repeated sweep reuses the existing map and field. |
| 3 | Global planner manager | `src/global_planner_manager.cpp` | On demand | Produces a topological guide (waypoints) when the goal, map generation, or replan period changes. Rewrites an abeam goal tail with a forward tangent-arc connector when one exists. |
| 3a | Core recovery supervisor | `src/core.cpp` | Trigger after TEB; execution before the next TEB solve | Detects a local block, an infeasible goal approach or zero progress and executes a bounded back-out or reverse+forward turn-around through known `Free` cells; TEB itself is forward-only. |
| 4 | TEB local planner | `src/teb_local_planner.cpp` | Every cycle | Optimizes speed and steering over a horizon under Ackermann limits, reading the pre-computed `DistanceField` from the map manager instead of building one. |
| 5 | Output converter | `src/output_converter.cpp` | Every cycle | Builds the `Output` from the local plan. |

Each stage returns a `Status`. A stage that is not `Valid` stops the cycle. The output is then reported with a `NaN` pose and the stage's status. No stage result is replaced by a fallback.
[FROM: src/core.cpp, AGENTS.md §2]

Step 0, before odometry, checks sensor freshness (see `method_data_flow.md`). The facade also checks that `teb_config.step_dt` equals `snapshot.dt`. A mismatch returns `Fault`.

A repeated LiDAR sweep (`is_new_sweep == false`) is not age-checked, because it is the same measurement and not new data. Its beams are not re-marked: the map stage is skipped and the composed grid is reused. If no sweep has ever been mapped, `step()` returns `Fault` rather than planning on caller-initialized cells. [FROM: user approval, Q3]

## Distance field ownership

The clearance distance field belongs to the map manager, not the local planner.
[FROM: Phase A approval, Task 1]

| Property | Behaviour |
|---|---|
| Type | `map::DistanceField`, a non-owning view of the map manager's field storage: one `real` per cell plus the grid origin, width and height |
| Owner | `GridMapManager`; the storage itself is caller-owned and lent to the `Core` |
| Rebuild trigger | `first_success` or `composed_changed` inside `GridMapManager::update()`, **not** `is_new_sweep` |
| Transform | Felzenszwalb–Huttenlocher, one pass over the composed grid |
| Validation | Storage is checked before any mutation, so a short or aliased buffer returns `Fault` and leaves the field untouched |
| Consumer | `TebLocalPlanner::solve()` takes `const map::DistanceField&` and never builds one |
| Mismatch | A field whose geometry does not match the costmap returns `Fault`; the planner does not silently rebuild |

A new sweep that composes to the same grid does not pay for a rebuild, which is
why the trigger is the composed grid and not the sweep flag. The field at a
cell centre bounds the pose clearance from below by half a diagonal, so
`map::clearance()` is still called where the field cannot prove the pose clear.
The field is built from `Occupied` cells only: `Unknown` cells are traversable,
so they contribute no obstacle clearance. The final safety gate stays exact at
the physical footprint circle radius (`ROBOT_WIDTH_M / 2`).
[FROM: user approval, current task]

On the car the field is rebuilt once per LiDAR sweep, not once per 100 ms
cycle. The host simulation delivers a fresh sweep every cycle, so it rebuilds on
59.8% of wall cycles (295/493) and 78.9% of box cycles (363/460)
[FROM: Phase B measurement, Task 1].

## Footprint and unknown space

The body is a rectangle centred on the rear axle: longitudinal span
`[-ROBOT_REAR_EXTENT_M, +ROBOT_FRONT_EXTENT_M]`, lateral half-width
`ROBOT_WIDTH_M / 2` (PH-0024 to PH-0026).

| Consumer | Model | Why |
|---|---|---|
| Global planners | `GlobalPlannerConfig::guide_clearance_m` (body radius + planning margin + one half-cell diagonal, 0.165 m for the approved values) | The guide must be trackable by TEB; the half-cell diagonal compensates for cell-centre map sampling |
| TEB local planner | Three equal circles of radius `ROBOT_WIDTH_M / 2`, centres at rear cap, midpoint and front cap | Approximates the body without a single over-conservative circle; corners lie outside the circles |
| Acceptance harness | The same three circles | Checks the physical body, not the guide |

`Unknown` cells are traversable. The global planners treat them as free for
search; TEB limits a step that starts in or enters `Unknown` to
`UNKNOWN_SPEED_MPS`. `map::clearance()` therefore counts `Occupied` cells and
the grid border only. [FROM: user approval, current task]

When the pose is within `GOAL_TOLERANCE_M` of the original finite goal, TEB returns
`GoalReached` with exactly zero speed and steering, and the output converter
reports the current pose. The host may stop the goal. [FROM: user approval,
current task]

The global planner may receive a snapped planning goal, but `GoalReached` is
always measured to the requested goal. The snap radius and hold are runtime
config fields; see `docs/method_algorithms.md` §6.

## Configured physical values

The 24 physical values are compile-time `#define`s in `include/core/placeholders.hpp` (for example `WHEELBASE_M`). Twenty-three are approved and compiled in; `MAX_REVERSE_SPEED_MPS` (PH-0030) is an open 0.10 m/s provisional value pending a CAD/motor measurement, and every other row is `RESOLVED` in `UNKNOWNS.md`.

- Each value can be overridden with `-D` on the compiler command line or by defining it before the include.
- Each value has a row in `UNKNOWNS.md` (`PH-xxxx`). Rows are append-only.
- The approved values are part of the configuration, not runtime tunables.
[FROM: include/core/placeholders.hpp, UNKNOWNS.md, AGENTS.md §6]

Runtime tuning (planner weights, iteration counts, horizon, guide clearance, goal snap and recovery limits) is passed as `TebConfig`, `GlobalPlannerConfig` and `RecoveryConfig`. These have no defaults. The caller must supply every field.
[FROM: include/core/stages/teb_local_planner.hpp, include/core/stages/global_planner_manager.hpp, include/core/core.hpp]

## Startup guard

`initialize()` returns `Status::Valid` only when all configured values are in their valid physical range:

- `Fault` if any of these is not met: `WHEELBASE_M > 0`, `MAX_STEER_RAD > 0`, `MAX_SPEED_MPS > 0`, `SENSOR_STALE_TIMEOUT_S > 0`, `LIDAR_STALE_TIMEOUT_S > 0`, `INFLATION_RADIUS_M >= 0`, `MAP_RESOLUTION_M > 0`, `WHEEL_RADIUS_M > 0`, the three LiDAR mount values are finite, `LIDAR_MAX_RANGE_M > 0`, `GLOBAL_PLANNER_REPLAN_PERIOD_S > 0`, `ROBOT_WIDTH_M > 0`, `ROBOT_FRONT_EXTENT_M > 0`, `ROBOT_REAR_EXTENT_M > 0`, `ROBOT_FRONT_EXTENT_M + ROBOT_REAR_EXTENT_M >= ROBOT_WIDTH_M`, `GOAL_TOLERANCE_M > 0`, `MIN_SPEED_MPS > 0`, `UNKNOWN_SPEED_MPS >= MIN_SPEED_MPS`, `UNKNOWN_SPEED_MPS <= MAX_SPEED_MPS`, `MAX_REVERSE_SPEED_MPS > 0`, `MAX_REVERSE_SPEED_MPS <= MAX_SPEED_MPS`, `MAX_ACCEL_MPS2 > 0`, `MAX_STEER_RATE_RADPS > 0`, `PATH_SMOOTH_MARGIN_M >= 0`, `PATH_SMOOTH_MAX_SEGMENT_M > 0`.
- `Core::initialize()` stores the result. `step()` returns `Fault` until a `Valid` result is stored.

The guard checks that a value is in range. It cannot check whether the value is physically correct.
[FROM: include/core/core.hpp, src/core.cpp]

> **Note:** `PH-0003` (`MIN_TURN_RADIUS_M`) and `PH-0006` (`GLOBAL_PLANNER_TIMEOUT_S`) were dropped. The minimum turn radius is derived from `WHEELBASE_M / tan(MAX_STEER_RAD)`, and the planner budget is `GlobalPlannerConfig::max_expansions`. `PH-0018` (`ROBOT_RADIUS_M`) was dropped in the floor-feedback overhaul and replaced by the footprint values PH-0024 to PH-0026. [FROM: UNKNOWNS.md]
