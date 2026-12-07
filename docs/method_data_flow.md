# Data flow

## Scalar types

The core uses one alias, `real = float`, for every spatial and kinematic quantity: coordinates, angles, speeds, map resolution and planner weights. Timestamps and durations (`timestamp`, `dt`, the per-sensor sample times, `TebConfig::step_dt`) stay `double`. A binary32 timestamp cannot resolve small intervals at Unix-epoch magnitude, and the stale check subtracts two timestamps, so time must not narrow.
[FROM: `include/core/core.hpp`, user approval Q1]

The conversion is done once at each boundary use: for example odometry takes `snapshot.dt` as `double` and converts it to `real` for the integration step.

## Frames and units

[FROM: AGENTS.md section 5; README "Coordinate frame"]

- The API uses SI units only: m, rad, s, rad/s. `encoder_rpm` is the single documented exception.
- The `base_link` origin is the centre of the rear axle on the ground plane. +x is forward, +y is left.
- `theta` is CCW-positive and normalized to (-pi, pi] at the boundary.
- LiDAR: `r` is the beam length in m; `alpha` is the beam angle in rad, CCW from the lidar's +x axis. Every beam is cast from `snapshot.pose`, so a sweep captured while the robot moves must be motion-compensated by the host.
- `LIDAR_MOUNT_X_M`, `LIDAR_MOUNT_Y_M` and `LIDAR_MOUNT_THETA_RAD` are measured from the `base_link` origin.
- All five sensor timestamps and `timestamp` share one epoch, in seconds.

## Inputs

Each cycle the host builds one immutable `InputSnapshot` ([FROM: include/core/core.hpp]).

| Field | Frame / unit | Meaning |
|---|---|---|
| `pose` | `map`, m, m, rad | Localized pose (`Pose2D`), already in the map frame. |
| `goal` | `map`, m, m | Goal position (`Point2D`). NaN in either component selects no-goal mode. |
| `lidar` | `lidar`, m, rad | Non-owning view of beam returns (`LidarPoint`: `r`, `alpha`). |
| `is_new_sweep` | bool | True when `lidar` holds a sweep captured since the previous cycle. |
| `encoder_rpm` | RPM | Drive-wheel rotation rate. Documented exception to the rad/s rule. |
| `steering_angle` | rad | Steering angle; positive is a left turn. |
| `gyro_yaw_rate` | rad/s | Yaw rate; positive is CCW. |
| `global_planner` | enum | Validated planner in effect: `AStar`, `DStarLite`, or `RRT`; all three are implemented. |
| `timestamp` | s | Current cycle time, in the host's epoch. |
| `dt` | s | Cycle period, supplied by the host. |
| `pose_timestamp`, `lidar_timestamp`, `encoder_timestamp`, `gyro_timestamp`, `steering_timestamp` | s | Sample time of each sensor, in the same epoch as `timestamp`. |

The `LidarView` is a pointer and a count. The caller owns the storage, and the core does not allocate for it.

## Output

`step()` returns an `Output` ([FROM: include/core/core.hpp]):

| Field | Meaning |
|---|---|
| `next_pose` | Next pose (`Pose2D`) in `map`. `theta` is normalized to (-π, π]. |
| `v_cmd` | Speed for the first horizon step, in m/s. |
| `delta_cmd` | Steering for the first horizon step, in rad; positive is left. |
| `dt` | Cycle period, copied from the snapshot. |
| `timestamp` | Cycle time, copied from the snapshot. |
| `frame_id` | Always `Frame::Map`. |
| `status` | One of the codes below. |
| `reason` | Diagnostic reason for `status`. It never changes the control decision. |

The commands come from the local plan, not from a conversion of `next_pose`. They describe the same first step, so a host may use either. When `status` is not `Valid` and not `GoalReached`, `next_pose`, `v_cmd` and `delta_cmd` are all `NaN`. `GoalReached` is the success exception: `next_pose` is the current pose and both commands are exactly zero.
[FROM: user approval Q5, `src/output_converter.cpp`; GoalReached FROM: user approval, current task]

## Status codes

| Code | Set when |
|---|---|
| `Valid` | Every stage succeeded. `next_pose` and the commands are usable. |
| `NoPath` | The global guide or the local plan has no collision-free route. |
| `StaleSensor` | A checked fast-sensor sample is older than `SENSOR_STALE_TIMEOUT_S`, or a newly delivered LiDAR sweep is older than `LIDAR_STALE_TIMEOUT_S`. |
| `PlannerTimeout` | A* or D*-Lite exhausts `GlobalPlannerConfig::max_expansions`, or RRT exhausts `max_nodes`. A*/D*-Lite keep their search state and resume on the next call. |
| `Fault` | Core not initialized, a non-finite pose or sensor time in the future, `teb_config.step_dt` not equal to `snapshot.dt`, an out-of-range configured value, no sweep ever mapped, or any invalid stage input. |
| `GoalReached` | The pose is within `GOAL_TOLERANCE_M` of the original finite goal, even if the planner used a snapped goal. The output commands exactly zero speed and steering. |

Stage order determines which code wins. Freshness is checked first, so a stale or future sensor is reported before any stage runs. `Fault` takes priority over `StaleSensor` when both occur. Arrival is checked before the global guide and the planner: a reached goal reports `GoalReached` even when no route exists. [FROM: src/core.cpp]

`Status` has no silent default. `Output::status` defaults to `Fault`, so an unset output is never read as valid. [FROM: include/core/core.hpp]

### Reason codes

`Reason` names the specific condition behind a status: the stale sensor
(`StalePose`, `StaleLidar`, ...), the planning outcome (`StartOccupied`,
`GoalOccupied`, `StartTooClose`, `GoalTooClose`, `NoPath`), the budget
(`PlannerBudgetExhausted`), the local collision rejection (`LocalPlanBlocked`),
the local collision rejection (`LocalPlanBlocked`), a stage-specific setup
failure (`TebConfigInvalid`, `TebHorizonInvalid`, `TebGridInvalid`,
`PlannerConfigInvalid`, `PlannerWorkspaceInvalid`, `GridInvalid`,
`RecoveryConfigInvalid`, `RrtStateInvalid`, `ConfigMutated`), a goal-approach
failure (`GoalApproachInfeasible`), a speed saturation
(`MeasuredSpeedClamped`), or a recovery outcome (`RecoveryReverse`,
`RecoveryForward`, `RecoveryBlocked`, `RecoveryExhausted`, `NoProgress`).

On a `Valid` cycle `reason` is normally `None`. A valid cycle that keeps the
previous guide while a bounded A*/D*-Lite search resumes reports
`PlannerBudgetExhausted`, which is advisory only. A valid cycle that saturated
the measured speed reports `MeasuredSpeedClamped`; the recovery arcs report
`RecoveryReverse` and `RecoveryForward`. [FROM: user approval, current task]

A nominal acceptance run treats any negative `v_cmd`, `Reason::RecoveryReverse`
or `Reason::RecoveryForward` as a failure. The `goal_abeam` scenario is the one
intentional exception and must exercise both phases.

## Goal resolution and recovery

The requested goal is kept for `GoalReached`; a separate planning goal may be
snapped to the nearest clear Free cell centre within
`GlobalPlannerConfig::goal_snap_radius_m` when the requested point fails the
guide clearance. The snap is held for `goal_snap_hold_s` to prevent
oscillation. When the hold expires and the exact goal becomes usable, the plan
cache is invalidated but an in-flight recovery pair is not aborted. If no clear
candidate exists, the original goal is passed to the planner so `GoalOccupied`
or `GoalTooClose` is reported.

The trigger is evaluated after TEB: `LocalPlanBlocked`, `GoalApproachInfeasible`,
or a `Valid` plan with no pose progress for `trigger_time_s`. The resulting
state is executed at the start of the next cycle, before the global planner and
TEB. The supervisor first tries a reverse+forward turn pair when the goal is in
the approach zone; if no pair improves, it falls back to one bounded reverse arc
in known `Free` space only. TEB never commands reverse. A snap-to-exact goal
refinement invalidates the plan cache but does not abort the pair. See
`docs/method_algorithms.md` §5–6.

## Sensor timestamp staleness

`sensor_freshness()` runs before any stage. For the pose, encoder, gyro and steering timestamps:

1. Compute `age = timestamp - sample_time`.
2. If `age` is not finite or `age < 0`, return `Fault`. A negative age means the sample is from the future.
3. If `age > SENSOR_STALE_TIMEOUT_S`, mark the snapshot stale.

The LiDAR timestamp is checked only when `is_new_sweep` is true, and it uses the
separate `LIDAR_STALE_TIMEOUT_S` threshold. A sweep takes much longer than a
control cycle, so the host repeats the latest complete sweep and its original
timestamp; treating that repeat as stale would stop the core between sweeps, so
the repeated sweep is not re-age-checked and the map manager is not asked to
mark the same beams again. The 5.5 s LiDAR budget covers a roughly 5 s sweep
whose timestamp is stamped at the start, while the 1.0 s fast-sensor budget
still catches a stalled pose, encoder, gyro or steering source.
[FROM: user approval Q3, `src/core.cpp`]

After the checks, return `StaleSensor` if any checked sensor was stale, otherwise `Valid`. The thresholds are `SENSOR_STALE_TIMEOUT_S` (`PH-0005`, 1.0 s) and `LIDAR_STALE_TIMEOUT_S` (`PH-0023`, 5.5 s). The reason reports the first stale sensor in the fixed order pose, encoder, gyro, steering, then LiDAR; a negative or non-finite age reports `SampleTimeInvalid`.

> **Note:** With `is_new_sweep == false`, `step()` reuses the map built by the last sweep. If no sweep has been mapped yet, `step()` returns `Fault` rather than planning on caller-initialized cells.

## No-goal mode

A `goal` with a NaN component selects no-goal mode. `step()` skips the global planner and the plan cache, writes a straight-line guide ahead of the robot, and passes it to the local planner. The guide covers the farthest distance one TEB horizon can travel at `MAX_SPEED_MPS`, so the guide cost does not pull the robot back at the end of the horizon. The status remains `Valid` while all other checks pass. No-goal mode never reports `GoalReached`, because there is no finite goal.

A finite goal inside `GOAL_TOLERANCE_M` skips the global planner: TEB checks arrival before the guide and returns `GoalReached`. [FROM: user approval, current task]
[FROM: user approval Q4, `src/core.cpp`]

> **Assumption:** The host sets both goal components to NaN together. A goal with one NaN component is treated as no-goal, and a finite but unreachable goal still returns `NoPath` or `Fault` from the planner.
