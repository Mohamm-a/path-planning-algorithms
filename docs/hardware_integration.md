# Hardware integration: response to the lidcar fit and gap review

Answers to `algo-fit-gap.md` (ESP32-S3, Zephyr 4.4, 10 Hz navigation thread).
Sources below are marked `[FROM: ...]` or `[ASSUMED: ...]` as required by
AGENTS.md. Nothing here is measured on the target: all run-time numbers are
host measurements or the lidcar team's own estimates.

> **Status:** Q1–Q5 and Q9 are implemented. Q6 and Q7 are answered with
> constraints, not values. The double-width regression is deprecated; the
> production and ESP-32 build use `float`, and no double-build acceptance
> claim is made.

## What changed since your review

| Topic | Before your review | Now |
|---|---|---|
| Scalar width | `double` throughout | `using real = float` for geometry, kinematics and costs; `double` for time |
| `step()` allocation | `std::vector` inside TEB | caller-owned `TebWorkspace`; no allocation in `step()` |
| Slow LiDAR | every cycle age-checked, re-marked | `InputSnapshot::is_new_sweep` gates both |
| No goal | not supported | NaN goal selects a straight reactive guide |
| Output | pose only | `v_cmd` and `delta_cmd` added |
| Pin you reviewed | `43025eb` | `760412d` (Phase B safety fixes; float is the supported build) |

## Q1 — `float` through a single alias

Yes. `include/core/core.hpp` defines `using real = float;` and every spatial or
kinematic field uses it: `Pose2D`, `Point2D`, `LidarPoint`, the motion inputs,
`TebConfig` speeds and weights, the A* `g_cost` array and
`map::kCellResolution_m`.

Time stays `double`: `timestamp`, `dt`, the five sensor sample times,
`TebConfig::step_dt` and the plan-cache timestamp. A binary32 significand has 24
bits, so at Unix-epoch magnitude its spacing is 256 s; the stale check subtracts
two timestamps, so time must not narrow. Geometry is converted once at each
boundary, for example `snapshot.dt` is narrowed for the odometry integration
step.

`CORE_REAL_DOUBLE` is **deprecated**. It was a verification-only configuration,
not a second supported ABI: it changes every struct layout, so all translation
units in a target must agree or the program is ill-formed. Do not use it for
vehicle validation.

## Q2 — no allocation in `step()`

`step()` allocates nothing. Every per-call buffer is caller-owned:

| Buffer | Contents |
|---|---|
| `teb::TebWorkspace` | decision vector, gradient, probe, candidate (`2 * horizon_steps` reals each) and `horizon_steps + 1` trajectory poses |
| `global_planner::PlannerWorkspace` | `g_cost`, `parent`, `closed`, `heap`, `heap_slot`, and the two per-plan clearance caches |
| `global_planner::WaypointBuffer` | global guide store |
| four `map` grids | fixed borders, SLAM overlay, inflation, composed costmap |

A null, undersized or aliased workspace returns `Status::Fault`; it is never
silently allocated or truncated. `Core` allocates once in its constructor
(`std::unique_ptr<Impl>`), which is setup, not control-loop time.

## Q3 — a 5 s sweep

Pass the latest complete sweep with its original timestamp and set
`is_new_sweep = true` only on the cycle it is new. On every later cycle set
`is_new_sweep = false`, either repeating the same view or passing an empty one.

When `is_new_sweep` is false:

- `lidar_timestamp` is **not** age-checked, so the repeated sweep cannot make
  the core `StaleSensor`;
- the map manager is not called, so beams are not re-marked and the inflation
  layer is not rebuilt;
- `map_generation()` does not change, so the cached global plan stays valid.

> **Important:** on the arrival cycle (`is_new_sweep == true`) the timestamp
> **is** checked against `LIDAR_STALE_TIMEOUT_S` (`PH-0023`, 5.5 s), not the
> 1.0 s fast-sensor timeout. You may stamp either the start or the completion
> time: a 5 s sweep stamped at its start is about 5 s old on delivery and still
> fits the 5.5 s LiDAR budget. The 1.0 s `SENSOR_STALE_TIMEOUT_S` continues to
> protect the pose, encoder, gyro and steering samples, so a late IMU or encoder
> reading is still caught promptly.

Two further consequences for your platform:

1. Every beam is cast from the current `snapshot.pose`. The core has no
   per-beam timestamp and no motion compensation, so a sweep collected while
   the car moves smears along the direction of travel unless the adapter
   compensates it (or the car is stationary during the sweep).
2. If the very first cycle reports `is_new_sweep == false`, no map exists yet
   and the core returns `Status::Fault` rather than planning on uninitialized
   cells. Send one real sweep first.

## Q4 — no goal

A `goal` with a NaN component selects no-goal mode. The core skips the global
planner, invalidates the plan cache, and writes a straight guide from the
current pose along the current heading, long enough for one TEB horizon at
`MAX_SPEED_MPS`. TEB still enforces the Ackermann limits, the acceleration
limit and obstacle clearance, so the local planner acts as a reactive obstacle
avoider. The cycle stays `Valid` while every other check passes.

The host chooses the mode per cycle. The no-goal cycle invalidates the cache,
so a later finite goal with the same coordinates replans instead of reusing
the straight-ahead guide. The guide waypoints must fit in the caller's
`WaypointBuffer`.

## Q5 — commands in the output

`Output` now contains:

```cpp
real v_cmd;      // m/s; speed for the first horizon step
real delta_cmd;  // rad; steering for the first horizon step; + = left
```

They are copied from the same local-plan step that produces `next_pose`, so
the pose and the commands always describe one consistent command. When
`status` is not `Valid`, `next_pose`, `v_cmd` and `delta_cmd` are all NaN.

## Q6 — map size and cell size

The core imposes no minimum size and no fixed cell size. What it requires is
that the grid contains the start, the goal, the robot footprint plus
`INFLATION_RADIUS_M` around every obstacle, and the TEB horizon reach. Beyond
that, larger cells reduce memory and A* work but coarsen the inflation
boundary.

With `real = float`, a 32-bit A* planner workspace is

```text
sizeof(real) + 3 * sizeof(size_t) + sizeof(bool) + 2 * sizeof(real)
    = 4 + 12 + 1 + 8 = 25 B/cell
```

The last two terms are the exact cell-clearance caches; they are allocated by
the caller and required by every selected global planner. Adding four 1-byte
grid layers gives **29 B/cell** in total. Recalculating your table:

| Area | Cell | Cells | Workspace (25 B) | Grids (4 B) | Total |
|---|---|---|---|---|---|
| 10 × 10 m | 5 cm | 40 000 | 1 000 KB | 160 KB | ≈ 1.16 MB |
| 10 × 10 m | 10 cm | 10 000 | 250 KB | 40 KB | ≈ 290 KB |
| 5 × 5 m | 10 cm | 2 500 | 63 KB | 10 KB | ≈ 73 KB |

All three fit your 8 MB PSRAM. The core does not care which row you choose; we have no scenario that
sets a minimum.

## Q7 — step time and TEB settings

**No timing is claimed.** We have not measured `step()` on the ESP32-S3, and the
12 ms desktop figure is yours, not ours. Whether the 20–50 ms target is met is
exactly what your step 2 must measure. We accept 20–50 ms as the target.

What the refactor removes is specific and structural:

- `real = float` removes the software-double path on the FPU-less-for-double
  LX7;
- the zero-allocation TEB removes per-cycle heap work and its fragmentation.

Neither is a measured speedup, and neither alone proves the budget.

The proposed `iterations = 20`, `horizon_steps = 6` option was added to
`wall_sim` and tested at the approved physical values. It did **not** pass any
of the three planner runs: A* returned `NoPath` at cycle 148, D*-Lite at cycle
188, and RRT at cycle 106. It is therefore not reported as a recommended
hardware setting. The default `wall_sim` configuration is 100 iterations and
12 horizon steps; TEB caps the effective horizon at 10 when the guide is
shorter than the configured horizon.

**TEB recommendation:** keep the verified 100-iteration, 12-step configuration
(10 steps for short guides); do not ship the reduced 20/6 setting based on this
test.

### Floating-point contraction limitation

The production `-O2` verification does not enable `-ffp-contract=fast`. A
separate diagnostic build with that flag produced a different closed-loop
outcome: A* returned `NoPath` at cycle 330, D*-Lite failed at the wall corner
(cycle 209 with the earlier 0.41 m target, cycle 211 with the final 0.45 m
target), while RRT still succeeded in 419 cycles. The strict build with the
same source and physical values passes A* and RRT.

This is a **known limitation of compiler floating-point contraction on the
target architecture**: FMA contraction changes the last bits of the geometry
and cost calculations, and at this steering limit that is enough to change
whether the guide is trackable. It is not hidden by loosening
`ROBOT_RADIUS_M`, and no source-level fix is claimed. The ESP32 build must use
the same contraction mode as the verification build, or be revalidated with
the measured results above.

The knobs you may reduce are runtime configuration, not code changes:
`TebConfig::horizon_steps` and `TebConfig::iterations` dominate the cost, which
is `O(iterations × 2N × N)` cost evaluations for a horizon of `N` steps. The
global planner already runs on demand, gated by
`GLOBAL_PLANNER_REPLAN_PERIOD_S`, not every cycle. `step_dt` must equal
`snapshot.dt`; it is not a free parameter.

## Q8 — odometry-only pose

The core treats `snapshot.pose` as the localized rear-axle pose in `map` and
cannot verify or correct it. Odometry supplies only the initial speed and yaw
rate for TEB; it never corrects the pose. There is no scan matching or
localization inside the core.

So dead-reckoned poses are accepted as input, but drift is yours to bound. A
drifting pose also smears the SLAM overlay, because beams are marked from the
supplied pose, and a 5 s sweep gives the car more time to move during one scan.

## Q9 — sharing rules and the float check

**Section 5 (west project), accepted.** We agree to all five rules:

- the lidcar repository never edits files under `algorithms/robot_core`;
- the car pins an exact commit and moves it by a reviewed `west.yml` change;
- we need no `zephyr/module.yml`, Kconfig or Zephyr CMake;
- our CMake, tests and `wall_sim` keep working;
- the repository stays readable to everyone who builds the car.

Your earlier pin `43025eb` is an ancestor of `760412d`, which contains the float
geometry, the zero-allocation TEB, the sweep gating, the `v_cmd`/`delta_cmd`
output, and the earlier Phase B safety and robustness fixes. The hardware
feedback values and the clearance cache in this change are newer than
`760412d`; review and pin the exact commit that contains them before the step 2
ESP32 timing test. If the timing test forces code changes, they will land as a
new reviewed commit
rather than a moving branch.

The pin is the last code-and-test commit; later documentation-only commits do
not change the core behaviour covered by that pin.

**Section 6 (float check):** the double-width comparison is deprecated and is
not a release criterion. The production build is float.

## Double regression (deprecated)

`CORE_REAL_DOUBLE` / `-DROBOT_CORE_REAL_DOUBLE=ON` was a verification-only
scalar-width experiment. It is **deprecated** and is not part of the supported
contract or the release gate. The production and ESP-32 build use `real = float`;
a double build changes every struct layout and must not be mixed with float
translation units. The earlier closed-loop comparison did not meet the proposed
one-cell criterion and is not an acceptance claim. Do not use this option for
vehicle validation.

## Adapter Requirements

Conventions the adapter must honour. [FROM: AGENTS.md section 5, README
"Coordinate frame", `include/core/core.hpp`.]

> **WARNING — encoder location.** The encoder is mounted on the motor shaft
> before the differential. The adapter MUST convert the raw encoder RPM into
> the final rear-wheel RPM (by dividing by the combined gear ratio) before
> passing it into the `InputSnapshot`.

The core expects the effective rear-wheel rotation rate. It has no gearbox or
differential model and performs no conversion. The combined ratio and the
encoder's native resolution are lidcar hardware values; they are not assumed
in this document and must be supplied by the hardware team.

### Units

| Quantity | Core unit | From lidcar | Conversion |
|---|---|---|---|
| Position | m | cm | divide by 100 |
| Angle, steering | rad | centi-degrees | multiply by π / 18000 |
| Time, durations | s | ms | divide by 1000 |
| Speed | m/s | — | from your plant |
| Encoder | wheel RPM | motor-shaft RPM | divide by the combined gearbox × differential ratio |

### Frames

- Frame names: `map`, `odom`, `base_link`, `lidar`, `imu`.
- `base_link` origin: centre of the rear axle on the ground plane.
- `base_link` axes: **+x forward, +y left**.
- Heading: CCW positive, normalized to (-π, π] at the boundary.
- The input pose is the rear-axle pose in `map`, not the body centre and not
  the LiDAR position.

Your framework uses +y forward and +x right. That is a −90° rotation about z:

```text
x_base_link =  y_lidcar
y_base_link = -x_lidcar
```

Apply the same rotation to heading and to every vector before filling
`InputSnapshot`. [ASSUMED: derived from your §2 table; verify the heading sign
against your encoder convention.]

### LiDAR

- `r` in m; `alpha` in rad, CCW from the **lidar's** +x axis.
- Your sweep angle (0 = right, 90 = ahead, 180 = left) maps to
  `alpha = (angle_deg − 90) × π / 180`.
- A beam with no return inside `LIDAR_MAX_RANGE_M` must be reported with
  `r > LIDAR_MAX_RANGE_M`; the map manager then treats it as no return.
- Beams are cast from `snapshot.pose`. Motion-compensate a moving sweep.
- The mount offsets `LIDAR_MOUNT_X_M`, `LIDAR_MOUNT_Y_M`,
  `LIDAR_MOUNT_THETA_RAD` are measured from `base_link`.

### Timestamps and cycle

- `timestamp` and all five sensor times are `double` seconds in one epoch.
- `snapshot.dt` must equal `TebConfig::step_dt`; both are 0.1 s at 10 Hz.
- Set `is_new_sweep` as described in Q3, and stamp the sweep as you will
  interpret it (start or completion).
- A negative age (a sample from the future) is a `Fault`, not a stale sensor.

### Goal and output

- Finite `goal` → normal A* + TEB.
- NaN in either goal component → no-goal reactive mode.
- Consume `v_cmd` (m/s) and `delta_cmd` (rad, positive left) directly; do not
  invert `next_pose`.
- Any status other than `Valid` means all three numeric outputs are NaN.

### Buffers and configuration

- Every grid, waypoint buffer and workspace is a non-owning view. Keep the
  storage alive for the lifetime of `Core`, and do not alias the four grids or
  the TEB arrays.
- The four grids must share `origin`, `width` and `height`.
- The 18 physical values are compiled in; override them only through a
  reviewed build. `initialize()` returns `Fault` if an override is outside its
  valid range, and `step()` refuses to run before a `Valid` `initialize()`.
