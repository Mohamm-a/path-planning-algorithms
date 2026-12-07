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
| TEB speed box | symmetric, reverse possible | forward-only `[0, MAX_SPEED_MPS]`; a finite measured speed outside the box is saturated with `MeasuredSpeedClamped`, and reverse belongs to the Core recovery supervisor |
| Reverse recovery | none | bounded back-out or reverse+forward turn-around through known `Free` cells; `MAX_REVERSE_SPEED_MPS` = PH-0030 |
| Goal approach | follow the smoothed guide | if the goal is within one turning diameter with more than 90 degrees of heading error, the guide tail is rewritten with a tangent-arc connector; if no connector exists, `NoPath`/`GoalApproachInfeasible` starts a turn-around |
| Goal near obstacle | planner receives the raw goal | planning goal snaps up to 0.15 m to a clear cell; `GoalReached` still uses the original goal |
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

The host chooses the mode per cycle. TEB is forward-only in either mode; the
no-goal guide never requests reverse. The no-goal cycle invalidates the cache,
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

Your correction matches these numbers: 25 B/cell of workspace plus 4 B/cell of
grids is 1.16 MB at 10 m × 10 m and 5 cm.

**One correction of our own.** The 25 B/cell formula covers the A* arrays only.
D*-Lite keeps its persistent repair state in the same caller-owned workspace and
needs 26 B/cell more:

| D*-Lite array | Bytes per cell, 32-bit |
|---|---|
| `g_cost`, `rhs`, `key1`, `key2` | 16 (4 × `real`) |
| `heap`, `heap_slot` | 8 (2 × `size_t`) |
| `previous_map` | 1 (`CellState`) |
| `dirty` | 1 (`bool`) |

So D*-Lite is **51 B/cell** of workspace, or 55 B/cell with the four grid
layers: about **2.2 MB** at 10 m × 10 m and 5 cm, not 1.16 MB. A* and RRT stay
at 25 B/cell. All of them still fit your 8 MB PSRAM; only the D*-Lite row of
the table above changes. [FROM: the `DStarWorkspace` fields in
`include/core/stages/global_planner_manager.hpp`.]

## Q7 — step time and TEB settings

**No timing is claimed.** We have not measured `step()` on the ESP32-S3, and the
12 ms desktop figure is yours, not ours. Whether the 20–50 ms target is met is
exactly what your step 2 must measure. We accept 20–50 ms as the target.

What the refactor removes is specific and structural:

- `real = float` removes the software-double path on the FPU-less-for-double
  LX7;
- the zero-allocation TEB removes per-cycle heap work and its fragmentation.

Neither is a measured speedup, and neither alone proves the budget.

### Measured TEB cost, host x86-64

> **Note:** The TEB timing measurements in this section were recorded with the
> former single 0.15 m radius. The current configuration uses the 3-circle
> footprint, which evaluates three obstacle centres per pose instead of one,
> so the current TEB cost is higher. The algorithmic conclusions still hold;
> the absolute host numbers are historical.

The obstacle term was the bottleneck: 12 cost evaluations per iteration, each
scanning roughly 200 cells per pose. The map manager now owns an exact Euclidean
clearance distance field (Felzenszwalb–Huttenlocher) and rebuilds it when the
composed grid changes; TEB reads it and calls `map::clearance()` only where the
field cannot prove the pose is already clear of the aimed circle radius. The guide term
works in squared distances and skips segments by bounding box.

Mean `step()` over the wall run, median of three runs on the same machine:

| Planner | Before | After | Ratio |
|---|---|---|---|
| A* | 5.12 ms | 2.66 ms | 1.9× |
| D*-Lite | 4.04 ms | 1.64 ms | 2.5× |
| RRT | 2.83 ms | 3.36 ms | 0.84× |

The RRT column is slower because its node budget rose from 1000 to 4000 in the
same change; its TEB share fell like the others. These are host numbers and say
nothing about the ESP32-S3; they bound the algorithmic gain only. The RRT budget
is back to 1000 nodes, so the RRT row above is historical. The field
costs one pass over the grid per rebuild and needs three caller-owned buffers:
`clearance_field` (one real per cell), plus 1-D scratch of
`2 × max(width, height) + 2` reals and `max(width, height)` indices.

#### Distance field rebuild timing

`map::DistanceField` is owned by `GridMapManager`. It is a non-owning view of the
map manager's field storage, rebuilt inside `GridMapManager::update()`, and
passed to `TebLocalPlanner::solve()` by `const` reference; TEB never builds one
and returns `Fault` rather than rebuilding if the geometry does not match
[FROM: Phase A approval, Task 1].

The field is rebuilt only when the composed grid changes, so the cost follows
the lidar sweep, not the 10 Hz control cycle:

| Context | Cycles per rebuild | Rebuild share of cycles |
|---|---|---|
| Host simulation | ~1.7 | ~60% (295/493 wall, 363/460 box) |
| Physical car, 5 s sweep | ~50 | ~2% |

The simulation generates a fresh LiDAR sweep every cycle, so a rebuild lands on
about 60% of simulated cycles on the wall and 79% on the box [FROM: Phase B
rebuild counters, Task 1]. On the physical car the 5-second sweep delivers a new
scan once per 5 seconds, which is one scan per 50 cycles at 10 Hz, so the same
build is paid once per 50 cycles instead of every 1.7.

The projected build cost is 0.13–0.25 s per rebuild [FROM: user-provided
projection for the ESP32-S3; UNKNOWN: not measured on hardware]. Amortised over
50 cycles that is **3–5 ms per cycle**, 6–10% of the 50 ms budget — well within
it. This is also why the host `step()` timing above does not improve: the host
is charged a rebuild every ~1.7 cycles, so the saving appears on the car, not on
the desktop.

The proposed `iterations = 20`, `horizon_steps = 6` option was added to
`wall_sim` and tested at the approved physical values. It did **not** pass any
of the three planner runs: A* returned `NoPath` at cycle 148, D*-Lite at cycle
188, and RRT at cycle 106. It is therefore not reported as a recommended
hardware setting. The default `wall_sim` configuration is 100 iterations and
12 horizon steps. TEB reduces the effective horizon by guide arc length, not
waypoint count, with `min_horizon_steps` as the floor. No ESP32 timing is
claimed for the new progress/lookahead/curvature work; see the TODO in
`docs/method_embedded_decisions.md`.

**TEB recommendation:** keep the verified 100-iteration, 12-step configuration
(10 steps for short guides); do not ship the reduced 20/6 setting based on this
test.

### Floating-point contraction and ULP sensitivity

You were right that the wall scenario is not a usable acceptance test. It fails
on sub-ULP differences, and no amount of tuning makes a tight-gap scenario
insensitive to them. The measurements below are host x86-64 with the approved
physical values, taken 2026-12-01.

`wall_sim 0.3 0.3 10 <planner>`, four builds of the same commit:

| Build | A* | D*-Lite | RRT |
|---|---|---|---|
| `-O2` (compiler default contraction) | success | success | success |
| `-O0` (same contraction) | success | success | success |
| `-O2 -ffp-contract=off` | success | **fail** | success |
| `-O0 -ffp-contract=off` | success | **fail** | success |

The result is identical across optimisation levels and changes with the
contraction mode. Contraction changes the last bits of the geometry, the cost
sums and the tie-breaks between equal-cost grid neighbours; near the wall
corner that is enough to change whether the guide is trackable.

**The rule is therefore:** the host regression build and the ESP32 build must
use the **same `-ffp-contract` mode**. Matching the mode makes the result
reproducible; matching only the optimisation level does not. The verification
build for the numbers in this repository uses the compiler default, with no
`-ffp-contract=fast`.

`sim/acceptance_sim` is the scenario to certify against, not the wall. It is
built so no boolean decision sits within 0.1 m of its threshold, and its
outcome is independent of the optimisation level. One case is still sensitive
to the contraction mode, described below:

| Build | corridor A* / D* / RRT | box A* / D* / RRT |
|---|---|---|
| `-O2`, contraction on | pass / pass / pass | pass / pass / pass |
| `-O0`, contraction on | pass / pass / pass | pass / pass / pass |
| `-O2 -ffp-contract=off` | pass / pass / pass | pass / pass / pass |
| `-O0 -ffp-contract=off` | pass / pass / pass | pass / pass / pass |
| status trace hash | identical in all four | identical within a mode |

All 24 runs pass. The status trace is identical between `-O0` and `-O2` in every
case; the box traces differ between contraction modes but both runs pass, which
is the agreed criterion (same status every cycle, final pose within one cell).

### Build mode is pinned

`-ffp-contract=off` is a compile option on the `core` interface target, so every
host build and every consumer linking `robot_core::core` inherits it
[FROM: Phase A approval, Task 5]. The matrix above therefore collapses to two
builds (`-O0`, `-O2`), both with contraction off.

Two limits are worth stating plainly:

- The lidcar build compiles `src/*.cpp` itself and does not use this CMake, so
  this pins our builds only. The ESP32 must pass `-ffp-contract=off` on its
  side; nothing here can reach it.
- A consumer that passes `-ffp-contract=fast` after linking still overrides it,
  because the last flag wins.

With the former 0.30 m radius the wall scenario moved with the mode: A* 493 →
450 cycles, and D*-Lite went from success at 492 cycles to out of cycles at 800
[FROM: Phase B measurement, Task 5]. With the 3-circle footprint and the pinned
command, all three planners reach the goal: A* in 381 cycles, D*-Lite in 376 and
RRT in 386 [FROM: Phase B measurement, current task]. The wall is not the
acceptance test; all twelve nominal acceptance runs pass in the pinned mode.

> **Resolved — box / RRT under `-ffp-contract=off`.** With contraction off the
> RRT tree differs, the guide rounds the block more tightly, and TEB's final
> rollout gate used to return `NoPath` at cycle 303. Measured at the gate, the
> accepted trajectory was **1.03 mm** inside the old 0.15 m `ROBOT_RADIUS_M`
> circle — about 30 000 times one ULP. That is an optimizer limit, not a
> rounding comparison, so no tolerance could be sized to absorb it. The
> floor-feedback overhaul later replaced that circle with the 3-circle
> footprint and the guide with the trackable `guide_clearance_m`; the nominal
> `box/rrt` run now passes in 332 cycles with hash `925793B5` [FROM: Phase B
> measurement, current task].
>
> The cause is that the descent is **iteration-limited**: a probe at the failing
> cycle showed all 100 iterations accepted, with the cost still falling when the
> budget ran out (`j` 0.03656 → 0.03480). TEB converges to the edge of whatever
> clearance it is asked for, and stops a fraction of a millimetre short.
>
> `TebConfig::planning_margin_m` now makes the optimizer aim
> `circle_radius + margin` while the final gate still enforces the circle
> radius exactly. The margin is **0.03 m**: 0.02 was still short by 20.6 mm and
> left the `box/rrt` failure in place; 0.05 fixed it but made the wall A* run
> miss the goal inside 800 cycles. The hard safety boundary is unchanged — the
> margin only biases the cost, it never moves the limit.

Source-level changes made in this task to remove the fatal-at-one-ULP
comparisons, none of which widens the physical boundary:

- D*-Lite's final consistency test is relative (`1e-5`) instead of exact
  equality. The search loop and path extraction stay exact, because a tolerant
  termination leaves an inconsistent cost field and regressed the wall run to a
  1.5 m goal overshoot.
- Clearance comparisons in D*-Lite, RRT and `line_is_clear` accept a `1e-5` m
  tolerance, so a pose one ULP inside the radius is not rejected.
- TEB clamps a finite measured speed to
  `[-MAX_REVERSE_SPEED_MPS, MAX_SPEED_MPS]` instead of faulting. The odometry
  stage reconstructs speed from encoder RPM; a value at or above the limit can
  exceed it by one ULP or, after a bad encoder sample, by much more. The plan is
  still Valid, the command projection is unchanged, and the cycle reports
  `Reason::MeasuredSpeedClamped`. A non-finite speed still faults at odometry
  [FROM: floor feedback, Item 16]. The former `1e-5` input guard is superseded
  by this clamp.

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

## `main` branch SLAM prototype

**Confirmed: do not merge it.** `docs/src/SLAM.cpp` exists only on `main`, added
by commit `98c0208` ("SLAM + README"). It is absent from `build`, it is not
referenced by any target in `CMakeLists.txt`, and it is not included by any
header. It is an unintegrated prototype, not a stage of the core.

The SLAM that the pipeline actually uses is the caller-owned ray-cast overlay in
`map_manager` (`LayerKind::SlamOverlay`), which is unrelated to that file and is
shipped on `build`. Treat the `main` file as design notes only.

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
- `GoalReached` reports the current pose and exactly zero commands; stop the goal.
- Any other status than `Valid` or `GoalReached` means all three numeric outputs
  are NaN.

### Buffers and configuration

- Every grid, waypoint buffer and workspace is a non-owning view. Keep the
  storage alive for the lifetime of `Core`, and do not alias the four grids or
  the TEB arrays.
- The four grids must share `origin`, `width` and `height`.
- The 24 physical values are compiled in, with PH-0030
  (`MAX_REVERSE_SPEED_MPS`) still open at a provisional 0.10 m/s; override them only through a
  reviewed build. `initialize()` returns `Fault` if an override is outside its
  valid range, and `step()` refuses to run before a `Valid` `initialize()`.
