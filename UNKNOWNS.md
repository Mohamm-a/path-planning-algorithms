# UNKNOWNS.md

Authoritative registry of every unknown variable (placeholder) in the codebase.
Defined by AGENTS.md section 6. Rows are append-only; never delete a row.
A placeholder without a row, or a row without a placeholder, is a defect.

Resolved rows keep the original Sentinel and Guard columns for history. The
approved value is compiled in `include/core/placeholders.hpp`; `initialize()`
retains a range check so an invalid override still fails loudly.

## Row format

```text
| ID | Placeholder | Type / Unit | Sentinel | Affects | Guard | Added by | Status | Resolution |
```

| Field | Meaning |
|---|---|
| `ID` | Stable short ID, e.g. `PH-0001`. Never reused. |
| `Placeholder` | Exact `#define` name used in code. |
| `Type / Unit` | e.g. `double / m`, `enum`, `Pose2D`. |
| `Sentinel` | Sentinel value used and why it cannot be valid. |
| `Affects` | Pipeline stage(s) or module(s). |
| `Guard` | Guard that fires if the placeholder is unreplaced. |
| `Added by` | Task or commit that introduced it. |
| `Status` | `PROPOSED`, `OPEN`, `RESOLVED`, or `DROPPED` (proposed, then withdrawn before code; user approval). |
| `Resolution` | `RESOLVED` only: value supplied, by whom, when. |

## Registry

| ID | Placeholder | Type / Unit | Sentinel | Affects | Guard | Added by | Status | Resolution |
|---|---|---|---|---|---|---|---|---|
| PH-0001 | `WHEELBASE_M` | real / m | 0.0; zero is not a valid axle distance | TEB local planner | `initialize()` returns `Status::Fault` | Map/guide and Ackermann/runtime-limit task | RESOLVED | 0.245 m [FROM: user decision, Phase B] |
| PH-0002 | `MAX_STEER_RAD` | real / rad | 0.0; zero steering limit cannot steer | TEB local planner | `initialize()` returns `Status::Fault` | Map/guide and Ackermann/runtime-limit task | RESOLVED | 0.39 rad, roughly 22 degrees [FROM: lidcar hardware measurement, current task] |
| PH-0003 | `MIN_TURN_RADIUS_M` | real / m | 0.0; zero turn radius is not physical | TEB local planner (Ackermann) | None (define and guard removed) | Map/guide and Ackermann/runtime-limit task | DROPPED | [FROM: user answer, TEB Phase A approval] Derived as `WHEELBASE_M / tan(MAX_STEER_RAD)` instead of stored independently, so the two values cannot disagree. Define removed from `placeholders.hpp`; guard removed from `initialize()`. |
| PH-0004 | `MAX_SPEED_MPS` | real / m/s | 0.0; zero speed limit cannot move | TEB local planner | `initialize()` returns `Status::Fault` | Map/guide and Ackermann/runtime-limit task | RESOLVED | 0.3 m/s; motor runs out of duty cycle above this [FROM: lidcar hardware measurement, current task] |
| PH-0005 | `SENSOR_STALE_TIMEOUT_S` | real / s | 0.0; zero timeout marks all data stale | Status (`StaleSensor`) for pose, encoder, gyro and steering | `initialize()` returns `Status::Fault` | Map/guide and Ackermann/runtime-limit task | RESOLVED | 1.0 s; LiDAR has a separate PH-0023 threshold [FROM: user decision, current task] |
| PH-0006 | `GLOBAL_PLANNER_TIMEOUT_S` | double / s | 0.0; zero timeout fails every plan | Status (`PlannerTimeout`), global planner manager | None (define and guard removed) | Map/guide and Ackermann/runtime-limit task | DROPPED | [FROM: user answer, PH-0006 open question] Replaced by the deterministic `GlobalPlannerConfig::max_expansions` budget, because the core may not read wall-clock time. Define removed from `placeholders.hpp`; guard removed from `initialize()`. |
| PH-0007 | `INFLATION_RADIUS_M` | real / m | -1.0; 0.0 is valid (no inflation), negative is not | Map manager (Inflation layer) | `initialize()` returns `Status::Fault` while value < 0.0 | Map/guide and Ackermann/runtime-limit task | RESOLVED | 0.05 m [FROM: user decision, Phase B] |
| PH-0008 | `MAP_RESOLUTION_M` | real / m per cell | 0.0; zero cell size is undefined | Map manager (`GridMap`, `kCellResolution_m`) | `initialize()` returns `Status::Fault` | Map/guide and Ackermann/runtime-limit task | RESOLVED | 0.05 m/cell [FROM: user decision, Phase B] |
| PH-0009 | `WHEEL_RADIUS_M` | real / m | 0.0; zero radius is not physical | Odometry (forward speed) | `initialize()` and `EncoderGyroOdometry::predict()` return `Status::Fault` | Odometry task | RESOLVED | 0.055 m [FROM: lidcar hardware measurement, current task]. The raw encoder is on the motor shaft before the differential; the adapter supplies the effective rear-wheel RPM, so the core applies no gearbox or differential ratio. |
| PH-0010 | `LIDAR_MOUNT_X_M` | real / m | NaN; zero is a valid position, so NaN is used | Map manager (LiDAR frame) | `initialize()` returns `Status::Fault` while not finite | Map manager task | RESOLVED | 0.275 m forward of the rear axle [FROM: user correction, current task] |
| PH-0011 | `LIDAR_MOUNT_Y_M` | real / m | NaN; zero is a valid position, so NaN is used | Map manager (LiDAR frame) | `initialize()` returns `Status::Fault` while not finite | Map manager task | RESOLVED | 0.0 m; no lateral offset [FROM: user correction, current task] |
| PH-0012 | `LIDAR_MOUNT_THETA_RAD` | real / rad | NaN; zero is a valid angle, so NaN is used | Map manager (LiDAR frame) | `initialize()` returns `Status::Fault` while not finite | Map manager task | RESOLVED | 0.0 rad [FROM: user decision, Phase B] |
| PH-0013 | None | - | - | - | - | - | DROPPED | [FROM: user instruction, audit approval] Dropped before implementation (X/Y lever arm not needed for 2D yaw). No `#define` was ever written. |
| PH-0014 | None | - | - | - | - | - | DROPPED | [FROM: user instruction, audit approval] Dropped before implementation (X/Y lever arm not needed for 2D yaw). No `#define` was ever written. |
| PH-0015 | `IMU_MOUNT_THETA_RAD` | real / rad | NaN; zero is a valid angle, so NaN is used | IMU yaw sign (only if the IMU is inverted) | Not yet in code (PROPOSED) | Odometry task | DROPPED | [FROM: user instruction, removed before code]. Withdrawn before any placeholder was written; row kept for history. |
| PH-0016 | `LIDAR_MAX_RANGE_M` | real / m | 0.0; zero range cannot observe anything | Map manager (ray length and occupied-endpoint marking) | `initialize()` returns `Status::Fault` while not > 0.0 | Map manager task | RESOLVED | 8.0 m; nominal sensor range [FROM: user decision, Phase B] |
| PH-0017 | `GLOBAL_PLANNER_REPLAN_PERIOD_S` | double / s | 0.0; zero would replan every cycle, which is not a chosen policy | Global planner manager (`needs_replan`) | `initialize()` returns `Status::Fault` while not > 0.0 | Global planner task | RESOLVED | 0.1 s [FROM: user decision, Phase B] |
| PH-0018 | `ROBOT_RADIUS_M` | real / m | 0.0; zero footprint radius is not physical | TEB local planner (obstacle cost, circumscribed circle) | None (define and guard removed) | TEB local planner task | DROPPED | Was 0.30 m [FROM: user decision, Phase B], then 0.15 m [FROM: user decision, prior task]. DROPPED in the floor-feedback overhaul: the single circumscribed circle was replaced by the rectangular footprint PH-0024–PH-0026 and the 3-circle TEB covering. The define and its guard were removed [FROM: user approval, current task]. |
| PH-0019 | `MAX_ACCEL_MPS2` | real / m/s^2 | 0.0; zero would forbid any speed change | TEB local planner (acceleration limit) | `initialize()` returns `Status::Fault` while not > 0.0 | TEB local planner task | RESOLVED | 1.0 m/s^2 [FROM: user decision, Phase B] |
| PH-0020 | `MAX_STEER_RATE_RADPS` | real / rad/s | 0.0; zero would freeze the steering | TEB local planner (steering-rate limit, servo speed) | `initialize()` returns `Status::Fault` while not > 0.0 | TEB local planner task | RESOLVED | pi/3 rad/s = 1.0471975511965976 [FROM: user decision, Phase B] |
| PH-0021 | `PATH_SMOOTH_MARGIN_M` | real / m | -1.0; 0.0 is valid (footprint only), negative is not | Global planner (A*, D*-Lite and RRT path smoothing clearance) | `initialize()` returns `Status::Fault` while value < 0.0; each planner's `plan()` returns `Status::Fault` while the value is non-finite or < 0.0 | Path smoothing task | RESOLVED | 0.0 m [FROM: user decision, Phase B]. A 0.05 m value was evaluated and reverted: it did not change the `box/rrt` `-ffp-contract=off` failure at cycle 303 and caused a new `box/astar` failure at cycle 156. The rejected TEB trajectory missed `ROBOT_RADIUS_M` by 1.03 mm, so a smoother margin cannot address it. The guide boundary is now `GlobalPlannerConfig::guide_clearance_m`; that 1.03 mm measurement refers to the old 0.15 m circle [FROM: user approval, current task]. |
| PH-0022 | `PATH_SMOOTH_MAX_SEGMENT_M` | real / m | 0.0; a zero cap allows no jump | Global planner (`smooth_chain`, max length of one smoothed segment) | `initialize()` returns `Status::Fault` while not > 0.0; A*, D*-Lite and RRT `plan()` return `Status::Fault` while not finite, <= 0.0, or < one cell diagonal (via `segment_cap_cells()`) | Path smoothing segment-cap task | RESOLVED | 0.5 m [FROM: user decision, Phase B] |
| PH-0023 | `LIDAR_STALE_TIMEOUT_S` | real / s | 0.0; zero timeout would mark every delivered sweep stale | Status (`StaleSensor`) when `is_new_sweep` is true | `initialize()` returns `Status::Fault` while not finite or <= 0.0 | Hardware feedback follow-up | RESOLVED | 5.5 s; covers a ~5 s sweep stamped at its start, while fast sensors retain the 1.0 s PH-0005 threshold [FROM: lidcar hardware measurement and user decision, prior task] |
| PH-0024 | `ROBOT_WIDTH_M` | real / m | 0.0; zero body width is not physical | TEB local planner (3-circle footprint), global planners (guide-clearance input) | `initialize()` returns `Status::Fault` while not finite or <= 0.0, or while the 3 circles do not cover the body | Floor-feedback overhaul | RESOLVED | 0.20 m [FROM: user decision, current task]. Half this value is the TEB circle radius; the global guide uses `guide_clearance_m`. |
| PH-0025 | `ROBOT_FRONT_EXTENT_M` | real / m | 0.0; zero forward extent is not physical | TEB local planner (front circle centre) | `initialize()` returns `Status::Fault` while not finite or <= 0.0, or while `ROBOT_FRONT_EXTENT_M + ROBOT_REAR_EXTENT_M < ROBOT_WIDTH_M` | Floor-feedback overhaul | RESOLVED | 0.30 m, provisional derived floor-test dimension [FROM: user decision, current task] |
| PH-0026 | `ROBOT_REAR_EXTENT_M` | real / m | 0.0; zero rear extent is not physical | TEB local planner (rear circle centre) | `initialize()` returns `Status::Fault` while not finite or <= 0.0, or while the 3 circles do not cover the body | Floor-feedback overhaul | RESOLVED | 0.06 m, provisional derived floor-test dimension [FROM: user decision, current task] |
| PH-0027 | `GOAL_TOLERANCE_M` | real / m | 0.0; zero tolerance would require exact arrival | Status (`GoalReached`), TEB local planner | `initialize()` returns `Status::Fault` while not finite or <= 0.0 | Floor-feedback overhaul | RESOLVED | 0.20 m [FROM: user decision, current task] |
| PH-0028 | `MIN_SPEED_MPS` | real / m/s | 0.0; the deadband set would be empty | TEB local planner (projection deadband) | `initialize()` returns `Status::Fault` while not finite or <= 0.0, or while `MIN_SPEED_MPS > UNKNOWN_SPEED_MPS` or `MIN_SPEED_MPS > MAX_SPEED_MPS` | Floor-feedback overhaul | RESOLVED | 0.1 m/s; the drive stalls near 0.07 m/s, so the command set is {0} union [0.1, 0.3] m/s [FROM: floor-test measurement and user decision, current task] |
| PH-0029 | `UNKNOWN_SPEED_MPS` | real / m/s | 0.0; zero would make unknown space untraversable | TEB local planner (unknown-space speed cap) | `initialize()` returns `Status::Fault` while not finite or <= 0.0, or while `UNKNOWN_SPEED_MPS < MIN_SPEED_MPS` or `UNKNOWN_SPEED_MPS > MAX_SPEED_MPS` | Floor-feedback overhaul | RESOLVED | 0.1 m/s; unknown space is traversable, optimistically, at the deadband minimum [FROM: user decision, current task] |
| PH-0030 | `MAX_REVERSE_SPEED_MPS` | real / m/s | 0.0; zero reverse speed cannot execute a recovery arc | Core recovery supervisor (reverse arc speed) | `initialize()` returns `Status::Fault` while not finite, <= 0.0, or > `MAX_SPEED_MPS`; `RecoveryConfig` validation also rejects a reverse speed above it | Floor-feedback overhaul, Phase B | OPEN | 0.10 m/s provisional [FROM: user decision, current task]; `[TODO: measure from CAD/motor]` the hardware team measures the safe reverse speed on the car. |
