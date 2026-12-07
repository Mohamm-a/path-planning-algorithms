# Master method summary

This document gives a formal, implementation-independent overview of the core. It covers the data flow, the kinematic model, the four algorithmic stages, the embedded constraints, the configuration guard, and the verification method. Detailed derivations and edge cases are in the companion method documents.

## 1. System architecture and data flow

### 1.1 Input snapshot

The host supplies one immutable snapshot per control cycle. The snapshot is the complete input to the core; the core reads no sensors, clock, or global state directly.

| Input | Representation | Meaning |
|---|---|---|
| Pose | `(x, y, theta)` in the map frame | Localized rear-axle pose. `theta` is positive counter-clockwise. |
| Goal | `(x, y)` in the map frame | Desired position. A NaN goal selects no-goal mode, where the local planner follows a straight reactive guide. |
| LiDAR | Sequence of `(r, alpha)` | Beam length in metres and beam angle in radians, measured counter-clockwise from the LiDAR +x axis. The host owns the storage. |
| Encoder | Signed wheel RPM | Effective rear-wheel rotation rate. The raw encoder is mounted on the motor shaft before the differential; the adapter divides by the combined gearbox and differential ratio. |
| Steering | Radians | Measured steering angle; positive is a left turn. |
| Gyro | Radians per second | Measured yaw rate; positive is counter-clockwise. |
| Timing | Timestamp, `dt`, five sensor sample times | One epoch, in seconds. `dt` is the control period and must equal the local planner's horizon step. |
| Sweep flag | Boolean | True only when the LiDAR view contains a sweep captured since the previous cycle. |
| Planner kind | Enumeration | Requests A*, D* Lite, or RRT; all three are implemented. |

The LiDAR is deliberately allowed to be slower than the control loop. A complete sweep is delivered once and then repeated with `is_new_sweep = false` until the next sweep is ready. A newly delivered sweep may be stamped at its start; the 5.5 s `LIDAR_STALE_TIMEOUT_S` budget covers a roughly five-second sweep, while the fast sensors keep the 1.0 s timeout.

The `encoder_rpm` field is the **effective rear-wheel RPM**, not raw motor RPM. The core applies the wheel-radius conversion directly, so passing motor-shaft RPM would overstate speed by the combined gearbox and differential ratio. The lidcar adapter owns that division.

### 1.2 Output

| Output | Representation | Meaning |
|---|---|---|
| Next pose | `(x, y, theta)` in the map frame | Pose after the first horizon step. `theta` is normalized to (-pi, pi]. |
| Speed command | Metres per second | Speed for the first horizon step. |
| Steering command | Radians | Steering for the first horizon step; positive is a left turn. |
| Timing and frame | `dt`, `timestamp`, `frame_id` | Cycle period, cycle time, and map-frame identifier. |
| Status | Enumeration | `Valid`, `NoPath`, `StaleSensor`, `PlannerTimeout`, or `Fault`. |

The commands are taken from the same local-plan step that produces the next pose, so pose and commands are always consistent. When the status is not `Valid`, the next pose and both commands are NaN. A consumer therefore cannot accidentally execute a partial or failed plan.

### 1.3 Pipeline

The pipeline order is fixed:

| Stage | Runs | Function |
|---|---|---|
| 0. Freshness check | Every cycle | Rejects future, non-finite, or stale sensor samples before any planning. The LiDAR age is checked only when `is_new_sweep` is true. |
| 1. Odometry | Every cycle | Converts encoder speed and gyro yaw rate into a predicted motion and forward speed. |
| 2. Map manager | On a new sweep | Marks the SLAM overlay, rebuilds the inflation layer, composes the costmap, and rebuilds the clearance distance field when the composed grid changes. A repeated sweep reuses the previous map and field without re-marking beams. |
| 3. Global planner | On demand | Runs the selected planner (A*, D*-Lite, or RRT) when the goal, map generation, or replan period changes. Produces a topological waypoint guide. |
| 4. TEB local planner | Every cycle | Optimizes forward speed and steering over a fixed horizon under the Ackermann limits and obstacle clearance, reading the pre-computed distance field instead of building one. |
| 4a. Recovery supervisor | Trigger after TEB, execution before the next TEB solve | Executes a bounded back-out or reverse+forward turn-around through known `Free` cells when TEB blocks, the goal approach is infeasible, or there is no progress. |
| 5. Output converter | Every cycle | Publishes the first plan step as the next pose and the two commands. |

Each stage returns a status. A non-`Valid` status halts the cycle immediately: later stages do not run, the output carries that status, and the numeric fields are NaN. There is no silent fallback to a previous plan, zero command, or alternative algorithm. This fail-stop behaviour is what makes a failed map update, a missing path, or an invalid sensor sample visible to the host.

The freshness check has one deliberate exception. When `is_new_sweep` is false, the LiDAR timestamp is not re-aged, because the same complete sweep is being reused and is not new data. The map manager is also skipped, so the costmap remains unchanged. If no sweep has ever been mapped, the cycle returns `Fault` rather than planning on uninitialized cells.

## 2. Kinematics and physics

### 2.1 Ackermann bicycle model

The robot is modelled as a kinematic bicycle: the two front wheels are merged into one steered wheel and the two rear wheels into one driven wheel. The state is position `(x, y)` and heading `theta` in the map frame. The model is:

```text
x'     = v * cos(theta)
y'     = v * sin(theta)
theta' = v * tan(delta) / L
```

where `v` is the signed forward speed, `delta` is the steering angle, and `L` is the wheelbase. The corresponding yaw-rate relation is:

```text
Yaw Rate = (Speed * tan(Steering)) / Wheelbase
```

The steering angle must remain strictly below a right angle, because `tan(delta)` is unbounded at `±pi/2`. The hardware limit is `0.39 rad` (approximately 22 degrees), which keeps the tangent finite. With a wheelbase of 0.245 m, the minimum rear-axle turn radius is:

```text
R_min = L / tan(delta_max) = 0.245 / tan(0.39) = 0.596 m
```

The model is kinematic: it assumes ideal rolling, no tyre slip, no actuator delay, and perfect tracking of the commanded speed and steering. These assumptions are appropriate for the low-speed planning layer; they are not a dynamic vehicle model.

### 2.2 Why the origin is the rear axle

The `base_link` origin is defined as the centre of the rear axle on the ground plane. This is a mathematical requirement, not a naming convention. The bicycle equations describe the motion of the rear-axle centre: the heading rate depends on the distance from that centre to the front axle. If the origin were moved to the body centre or the front axle, the `x'` and `y'` equations would describe that point's motion, and the `tan(delta)/L` term would no longer produce the correct yaw rate.

The host must therefore supply the pose of the rear-axle centre, not the geometric centre of the chassis. Sensor mount offsets are measured from the same origin. The LiDAR is mounted 0.275 m forward of the rear axle, on the centreline: x = 0.275 m and y = 0. Its height is not represented because the map is two-dimensional.

## 3. Algorithmic logic

The following pseudocode is intentionally implementation-independent. It shows the logical flow and the decisions that affect behaviour, not the C++ syntax.

### 3.1 Odometry

Odometry uses the encoder for signed forward speed and the gyro for yaw rate. The steering angle is not used in this stage; it is consumed later by the local planner.

```text
function ODOMETRY(snapshot):
    if wheel radius is not positive, or any input is non-finite:
        return Fault

    wheel_angular_rate = encoder_rpm * (2*pi / 60)
    speed              = wheel_angular_rate * wheel_radius
    yaw_rate           = gyro_yaw_rate

    mid_heading = theta + yaw_rate * dt / 2
    x_next      = x + speed * cos(mid_heading) * dt
    y_next      = y + speed * sin(mid_heading) * dt
    theta_next  = wrap_to_pi(theta + yaw_rate * dt)

    return Valid with (x_next, y_next, theta_next), speed, yaw_rate
```

The midpoint heading integrates half of the yaw change before propagating position, which gives a second-order update over one control cycle. The wheel radius is the effective radius of the drive wheel. The core applies no gearbox or differential ratio: `encoder_rpm` must already be the rear-wheel RPM produced by the adapter's conversion.

### 3.2 Map manager

The map manager is the only stage that writes the occupancy representation. It runs only when a new sweep is delivered.

```text
function UPDATE_MAP(pose, lidar, is_new_sweep):
    if not is_new_sweep:
        if no map has ever been built:
            return Fault
        return the existing map

    for each beam in the sweep:
        origin = pose position + rotate(lidar mount offset, pose.theta)
        angle  = pose.theta + lidar mount yaw + beam.alpha
        length = min(beam.r, lidar_max_range)
        endpoint = origin + length * (cos(angle), sin(angle))

        clip the segment from origin to endpoint to the grid
        if the segment is entirely outside:
            continue

        for each cell crossed by the clipped segment:
            mark the cell Free

        if the return is within range and the endpoint is inside:
            mark the final cell Occupied

    rebuild the inflation layer:
        set every inflation cell to Unknown
        for each Occupied cell in the fixed or SLAM layer:
            mark every cell whose centre is within the inflation radius

    compose the layers:
        Occupied if any layer is Occupied
        else Free if any layer is Free
        else Unknown

    if the composed map changed:
        rebuild the clearance distance field from the composed grid
        (Felzenszwalb-Huttenlocher, one pass over the grid; the field is a
         non-owning view of caller-supplied storage)

    increment the map generation if the composed map changed
    return Valid
```

The map manager owns the clearance distance field. The rebuild trigger is the
composed grid, not the sweep flag: a new sweep that composes to the same grid
pays nothing, and a first successful map always builds the field. The local
planner reads the field through the same non-owning view and never builds one;
a field whose geometry does not match the incoming costmap is a `Fault`, not a
silent rebuild. The field at a cell centre bounds the pose clearance from below
by half a diagonal, so the exact `clearance()` scan is still used where the
field cannot prove the pose clear, and the final rollout gate stays exact at
the footprint circle radius. The field is built from `Occupied` cells only;
`Unknown` cells are traversable. On the car this costs one rebuild per LiDAR
sweep rather than one per control cycle. [FROM: user approval, current task]

Two properties matter for a slow LiDAR:

1. A repeated sweep is not re-marked. The map generation and the global plan therefore remain stable between sweeps.
2. The repeated sweep is not age-checked. A five-second sweep does not make the core report `StaleSensor` on every cycle; the host controls when a sweep is genuinely new.

When a sweep is new, its age is compared with `LIDAR_STALE_TIMEOUT_S` (5.5 s), not the 1.0 s fast-sensor threshold. The separate budget covers a roughly five-second sweep whose timestamp is stamped at the start; the pose, encoder, gyro and steering checks keep the short 1.0 s timeout.

Cells that have never been observed are `Unknown`. All three planners treat them as traversable, optimistically: a route may cross unseen space, and TEB caps a step that starts in or enters `Unknown` at `UNKNOWN_SPEED_MPS`. A known obstacle still blocks, because `Occupied` cells and their inflation are excluded by `map::clearance()`. [FROM: user approval, current task]

### 3.3 Global planners: A*, D*-Lite and RRT

The selected global planner runs on demand: when the goal changes, when the map generation changes, or when the replan period has elapsed. It searches the composed costmap, not the raw LiDAR frame. All three planners return the same guide format and use the shared `map::clearance()` boundary with `GlobalPlannerConfig::guide_clearance_m` (body radius + planning margin + one half-cell diagonal). TEB enforces the 3-circle physical body. The guide is curvature-aware and rounds fit corners at `min_turn_radius_m`; TEB is forward-only, and reverse comes only from the Core recovery supervisor. [FROM: user approval, current task]

```text
function PLAN_A_STAR(start, goal, composed_map, map_generation):
    if start or goal is outside the grid, or the grid is unusable:
        return Fault
    if start or goal is Occupied:
        return NoPath with StartOccupied or GoalOccupied
    (Unknown cells are traversable)

    if the suspended search is keyed on the same start cell, goal cell and
    map generation:
        continue that open list and cost field
    else:
        reset the arrays and push the start

    open_list = min-heap ordered by f = g + h
    g[start] = 0
    expansions = 0

    while open_list is not empty:
        current = pop the cell with the lowest f
        if current is the goal:
            reconstruct the path through the parent links
            mark the suspended state finished
            break
        if expansions reached the configured budget:
            keep the open list and cost field
            return PlannerTimeout with PlannerBudgetExhausted

        expansions += 1
        for each of the eight neighbours:
            skip if the neighbour is closed
            skip if line_is_clear(current, neighbour, guide_radius) is false
            tentative = g[current] + step_cost
            if tentative improves g[neighbour]:
                update parent and g; insert or decrease the key

    if the goal was not reached:
        return NoPath

    guide = smooth the cell path by greedy line-of-sight jumps
    return Valid with guide waypoints
```

The heuristic is octile distance, which is consistent for the eight-connected move costs. Ties are broken by the lower cell index, so the search is deterministic.

`line_is_clear` walks the candidate segment with Bresenham and requires `clearance(cell centre, guide_radius) >= guide_radius` at every visited cell, where `guide_radius = ROBOT_WIDTH_M / 2`. TEB uses the same `clearance()` function but checks the full 3-circle body.

Smoothing shortens the path by jumping to the farthest cell that is visible along a straight line. Every cell along the candidate segment must satisfy the shared clearance, and the jump length is capped. The result is a topological guide: a short polyline that tells the local planner where to go, not a full trajectory.

D*-Lite keeps its `g`, `rhs` and priority queue across calls. Geometry or goal changes reinitialize the cost field; start motion updates the accumulated `km`; map changes are diffed against the previous snapshot and the affected vertices are repaired. Extraction minimises `step + g`, then octile distance to the goal, then the lower cell index. Each D*-Lite step also carries a soft clearance preference below 0.45 m; it shapes the route but does not replace the strict guide-radius check. Its cell-centre chain allows two extra cells over the A* smoothing cap. It reports `NoPath` when the start cannot be made consistent and `PlannerTimeout` when the expansion budget is exhausted. A budget-exhausted search keeps its queue and resumes on the next call; the facade keeps the previous guide while the request is unchanged.

RRT grows a bounded tree with linear nearest-neighbour search, a deterministic xorshift32 seed, goal-biased samples, step-size steering and a `line_is_clear` edge check. It keeps the cheapest goal-tolerance node over the sampling budget, reserves a slot for the exact goal, appends it when that edge is clear, and pulls line-of-sight shortcuts from the goal back toward the root before smoothing. A clear start-to-goal segment returns directly. Exhausting `max_nodes` returns `PlannerTimeout`; it never falls back to A*. Unlike A* and D*-Lite, RRT rebuilds its tree on every call, so a timeout keeps the previous guide but does not resume the tree.

### 3.4 Local planner: projected finite-difference TEB

The local planner runs every cycle. It optimizes a sequence of `N` speeds and `N` steering angles over a horizon of `N` steps. The decision vector has `2N` entries. The first speed and first steering angle become the commands for the current cycle.

The cost function has these terms:

```text
J = sum over trajectory points k of:
        w_guide * (distance to the guide polyline)^2
      + w_progress * (s_k - s_ref,k)^2
      + sum over the 3 footprint circles c of
            w_obstacle * max(0, aimed_radius - clearance(centre(k, c)))^2
  + sum over horizon steps of:
        w_speed        * (speed - target_speed)^2
      + w_accel        * (speed_k - speed_{k-1})^2
      + w_steer_change * (steering_k - steering_{k-1})^2
  + w_lookahead * (theta_N - heading_at_lookahead)^2
```

The guide term pulls the trajectory toward the global route, and the progress term rewards monotonic arc-length advance along it. The obstacle term tests every circle of the 3-circle body against `aimed_radius = ROBOT_WIDTH_M / 2 + planning_margin_m + half_cell_diagonal`, using the pre-computed distance field where it can prove the point clear and the exact `clearance()` scan otherwise. Radius is 0.10 m with centres at 0.04, 0.12 and 0.20 m from the rear axle for the approved dimensions; the circles span the body length and width on the centreline, while the rectangle's corners lie outside them. The speed term tracks the reference speed, the acceleration and steering-change terms discourage abrupt commands, and the lookahead term anticipates the guide heading beyond the short control horizon. All weights are runtime configuration; the core supplies no defaults.

The optimizer is a projected finite-difference descent:

```text
function TEB(pose, initial_speed, initial_steering, guide, costmap, distance_field, config):
    x = pure_pursuit_warm_start(pose, guide, config)   # forward-only
    x = project_onto_limits(x)
    J = cost(x)
    step = config.step_size

    repeat config.iterations times:
        for each component i of x:
            probe = x with component i increased by config.fd_epsilon
            gradient[i] = (cost(probe) - J) / config.fd_epsilon

        candidate = project_onto_limits(x - step * gradient)
        candidate_cost = cost(candidate)
        if candidate_cost < J:
            x = candidate
            J = candidate_cost
        else:
            step = step / 2

    poses = rollout(x)
    if any footprint circle is closer than its physical radius to a blocked cell:
        return NoPath

    return Valid with first speed, first steering, and the trajectory
```

Projection enforces the physical limits before every cost evaluation:

| Limit | Configured value |
|---|---|
| Wheelbase | 0.245 m |
| Maximum steering magnitude | 0.39 rad (approximately 22 degrees) |
| Maximum speed | 0.3 m/s |
| Maximum acceleration | 1.0 m/s² |
| Maximum steering rate | pi/3 rad/s |
| Footprint | 0.20 m wide, 0.30 m front / 0.06 m rear; 3 circles of radius 0.10 m |
| Minimum nonzero speed | 0.1 m/s |
| Unknown-space speed cap | 0.1 m/s |
| Goal tolerance | 0.20 m |

Speeds are clamped to the forward-only box `[0, MAX_SPEED_MPS]` and to an acceleration window around the previous speed, then to the minimum-speed deadband and the unknown-space cap. The deadband makes the command set `{0} ∪ [0.1, 0.3] m/s`; a nonzero speed below the minimum is raised when the acceleration window allows it, otherwise set to zero. The unknown cap lowers a step that starts in or enters an `Unknown` cell, decelerating within the acceleration window. Steering angles are clamped to the steering box and to a rate window around the previous angle. Because projection happens after every candidate step, the optimizer only searches over feasible histories; the output cannot violate the limits even if the unconstrained gradient points outside them.

TEB never commands a negative speed. A bounded Core recovery supervisor, not TEB, executes reverse arcs and only through known `Free` cells; in the approach zone it can execute a reverse+forward turn-around as one attempt. Before TEB, an abeam goal whose forward connector is infeasible is handled by that supervisor; a finite measured speed outside the command box is saturated and reported as `MeasuredSpeedClamped`. The final rollout is checked point by point, for every footprint circle. If any circle at any point on the horizon is inside its physical radius of a blocked cell, the cycle returns `NoPath` rather than publishing a colliding command. When the pose is within `GOAL_TOLERANCE_M` of the original finite goal, TEB returns `GoalReached` with exactly zero speed and steering before any guide or collision check.

### 3.5 Goal resolution and recovery

The requested goal is always the `GoalReached` target. The global planner may receive a snapped planning goal: when the requested point lacks guide clearance, Core searches clear cell centres within `GlobalPlannerConfig::goal_snap_radius_m` (0.15 m) and holds the snap for `goal_snap_hold_s`. If no candidate exists, the original goal is passed through so the planner returns `GoalOccupied` or `GoalTooClose`.

After TEB, the Core recovery supervisor watches for `LocalPlanBlocked`, `GoalApproachInfeasible` or zero progress. After `RecoveryConfig::trigger_time_s` it selects a **turn pair** first when the goal is inside `2 * min_turn_radius_m`: reverse candidates are simulated, then a forward arc from each reverse end. A pair is safe only when every 3-circle pose of both phases stays in known `Free` cells at `min_reverse_clearance_m`; it is scored by final goal distance plus `min_turn_radius_m * |heading error|`. If no pair improves on the current pose, the supervisor falls back to the longest safe single reverse arc at `reverse_speed_mps`. The reverse phase reports `RecoveryReverse`; after `settle_cycles` the forward phase reports `RecoveryForward`; exhausted attempts return `NoPath`. The plan cache is invalidated when a pair starts and after each attempt. TEB's speed box stays forward-only, and nominal acceptance rejects any reverse or forward recovery command except in the intentional `goal_abeam` scenario.

## 4. Embedded system constraints

### 4.1 Single precision for geometry, double precision for time

The core defines one scalar alias for spatial and kinematic quantities: positions, angles, speeds, map resolution, and planner weights are single-precision `float`. Timestamps and durations remain `double`.

The reason is specific to the target class of microcontroller. The ESP32-S3 has a single-precision floating-point unit; double-precision arithmetic is performed in software and is substantially more expensive. Geometry at the scale of a small robot, with a map resolution of 0.05 m, does not need binary64 precision. Using `float` for geometry removes the software-double path from the control loop.

Time is different. At Unix-epoch magnitude, a binary32 value has a spacing of roughly 256 seconds, so a `float` timestamp cannot represent sub-second sensor ages. The staleness check subtracts two timestamps; if time were narrowed, a fresh sample could appear old or a stale sample could appear fresh. Timestamps and `dt` therefore stay `double`, and geometry is converted once at each boundary.

A verification-only build can switch the geometry alias to `double` for regression testing. That build is not a second supported ABI: it changes every structure layout, so all translation units in a target must use the same setting.

### 4.2 Zero allocation in the control loop

The core is designed for a deterministic real-time loop on Zephyr. `step()` performs no heap allocation. Every buffer is caller-owned and supplied through a non-owning view:

| Buffer | Contents |
|---|---|
| TEB workspace | Decision vector, gradient, probe, candidate, and trajectory poses |
| A* workspace | Cost array, parent array, closed flags, heap, and heap slots |
| Grid views | Fixed borders, SLAM overlay, inflation layer, composed costmap |
| Waypoint buffer | Global guide output |

The `Core` object allocates its private implementation once during construction, which is setup rather than control-loop work. A null, undersized, or aliased workspace returns `Fault`; the core never allocates a replacement or silently truncates a buffer.

This design avoids heap fragmentation, unpredictable allocator latency, and out-of-memory failures during motion. It also makes memory use statically analysable. At 32 bits, the A* workspace is 25 bytes per cell: a 4-byte cost, three 4-byte indices/flags, one byte for the closed flag, and two 4-byte clearance caches. Four one-byte grid layers bring the total to 29 bytes per cell. A 10 m by 10 m map at 0.05 m resolution has 40,000 cells and requires approximately 1.16 MB, which fits the target's PSRAM.

## 5. Placeholder and guard system

Every physical dimension, limit, calibration, and timing constant is a compile-time `#define` in `placeholders.hpp`. This keeps the physical configuration out of runtime state and guarantees that every translation unit in a build sees the same value.

Twenty-three values are approved and recorded as `RESOLVED`; `MAX_REVERSE_SPEED_MPS` (PH-0030) is an open provisional value with a TODO measurement:

| Quantity | Placeholder | Value |
|---|---|---|
| Wheelbase | `WHEELBASE_M` | 0.245 m |
| Maximum steering | `MAX_STEER_RAD` | 0.39 rad (approximately 22 degrees) |
| Maximum speed | `MAX_SPEED_MPS` | 0.3 m/s |
| Fast-sensor stale timeout | `SENSOR_STALE_TIMEOUT_S` | 1.0 s |
| LiDAR stale timeout | `LIDAR_STALE_TIMEOUT_S` | 5.5 s |
| Inflation radius | `INFLATION_RADIUS_M` | 0.05 m |
| Map resolution | `MAP_RESOLUTION_M` | 0.05 m per cell |
| Wheel radius | `WHEEL_RADIUS_M` | 0.055 m |
| LiDAR x offset | `LIDAR_MOUNT_X_M` | 0.275 m |
| LiDAR y offset | `LIDAR_MOUNT_Y_M` | 0.0 m |
| LiDAR yaw | `LIDAR_MOUNT_THETA_RAD` | 0.0 rad |
| LiDAR maximum range | `LIDAR_MAX_RANGE_M` | 8.0 m |
| Replan period | `GLOBAL_PLANNER_REPLAN_PERIOD_S` | 0.1 s |
| Body width | `ROBOT_WIDTH_M` | 0.20 m |
| Front extent | `ROBOT_FRONT_EXTENT_M` | 0.30 m |
| Rear extent | `ROBOT_REAR_EXTENT_M` | 0.06 m |
| Goal tolerance | `GOAL_TOLERANCE_M` | 0.20 m |
| Minimum nonzero speed | `MIN_SPEED_MPS` | 0.1 m/s |
| Unknown-space speed cap | `UNKNOWN_SPEED_MPS` | 0.1 m/s |
| Maximum acceleration | `MAX_ACCEL_MPS2` | 1.0 m/s² |
| Maximum steering rate | `MAX_STEER_RATE_RADPS` | pi/3 rad/s |
| Path smoothing margin | `PATH_SMOOTH_MARGIN_M` | 0.0 m |
| Maximum smoothed segment | `PATH_SMOOTH_MAX_SEGMENT_M` | 0.5 m |
| Maximum reverse speed | `MAX_REVERSE_SPEED_MPS` | 0.10 m/s (provisional, OPEN) |

The `initialize()` guard validates the configuration before the first cycle. It rejects zero or negative values where a positive quantity is required, negative values where zero is valid, and non-finite mount poses. A failure returns `Fault`; `step()` refuses to run until initialization succeeds. The guard cannot judge whether a value is physically correct, so overrides still require a reviewed change and a rebuild.

The guard is intentionally retained after resolution. The values are no longer missing, but a parent build can still override them with `-D`, and an accidental zero or negative value must fail loudly rather than reach the planners.

## 6. Simulation and verification

The architecture is exercised end to end by `sim/wall_sim.cpp`, a two-dimensional closed-loop simulation. A virtual robot moves from a start pose to a goal in a 10 m by 10 m world containing one vertical wall. A virtual LiDAR produces 180 beams over a 180-degree forward span. The plant tracks the commanded next pose exactly, and the encoder, steering, and gyro values for the next cycle are derived from that motion, so the core's odometry reproduces the simulated pose.

The simulation runs at 10 Hz with a 0.1 s control period. It uses the approved physical values: the 0.20 m × 0.36 m footprint approximated by three 0.10 m circles, 0.05 m map resolution, 0.05 m inflation, 0.3 m/s target speed, and the selected global planner plus TEB. The wall is sensed through the LiDAR rather than loaded into the fixed layer, so the map manager, inflation layer, and global planner all participate.

A run succeeds only when all of the following hold:

1. The robot reaches the goal within the configured tolerance.
2. The distance from the nearest footprint circle to the wall, minus the circle radius, never falls below the simulation's clearance margin.
3. Every cycle returns `Valid`; `NoPath`, `StaleSensor`, `PlannerTimeout`, and `Fault` terminate the run.
4. The run completes within the cycle limit.

The wall harness is a baseline, not a certification test. It sits close enough
to a boolean decision boundary that contraction of floating-point multiply-adds
can change the outcome: at the former 0.30 m radius D*-Lite reached the goal in
492 cycles with contraction on and exhausted the 800-cycle cap with it off. In
the current configuration (3-circle footprint, pinned contraction) all three
planners reach the goal: A* in 381 cycles, D*-Lite in 376 and RRT in 459. The
counts moved with the footprint, the trackable guide clearance and the R12
measured-speed clamp (RRT moved from 386); they are recorded, not tuned.

The certification scenario is `sim/acceptance_sim`: scenarios constructed so
that no boolean decision lies within 0.1 m of its threshold.

| Scenario | Planner | Cycles | Min clearance, m | `TRACE` hash |
|---|---|---|---|---|
| `corridor` | A* / D*-Lite / RRT | 162 / 162 / 162 | 0.873 / 0.873 / 0.900 | `C2C2AC4D` all |
| `box` | A* / D*-Lite / RRT | 296 / 295 / 331 | 0.106 / 0.116 / 0.183 | `E8C3BBE5` / `D4F797A7` / `598E8297` |
| `box_path` | A* / D*-Lite / RRT | 152 / 151 / 170 | 0.124 / 0.121 / 0.170 | `1AB66EA5` / `3764D1E7` / `9B35C8ED` |
| `goal_near` | A* / D*-Lite / RRT | 79 / 79 / 83 | 0.201 / 0.200 / 0.215 | `68A45907` / `68A45907` / `E206A277` |
| `goal_abeam` | A* / D*-Lite / RRT | 77 / 77 / 77 | 0.371 / 0.371 / 0.371 | `AD4769EF` all |

All twelve nominal runs pass, and none commands reverse or forward recovery.
`goal_abeam` intentionally commands both phases and reaches the goal with all
three planners. Each run ends with a status-trace hash over the per-cycle
status; the current baseline was measured at `-O2` with contraction off. The
`box`/RRT and `box_path`/A* hashes moved when the R12 measured-speed clamp was
added; all runs still pass. `box_path`, `goal_near` and `goal_abeam` cover the
floor failures. The former 0.30 m baseline also passed the older scenarios 3/3
in both contraction modes; the current footprint was not re-run in both modes.

The build pins `-ffp-contract=off` on the core interface target, so the host
build and every consumer linking it inherit one rounding mode
[FROM: Phase A approval, Task 5]. The pin is what makes a result reproducible:
at the former 0.30 m radius the wall D*-Lite run succeeded with contraction on
and failed with it off. The ESP32 build compiles the sources itself and must
pass the same flag on its side.

`acceptance_sim` also has a `sweep` mode that repeats each scenario at the
nominal start pose and four ±1 mm corners. With the current footprint:
59 of 60 sweep runs pass. `corridor`, `box` and `box_path` pass 5/5 for all
three planners; `goal_near` passes 5/5 for A* and RRT and 4/5 for D*-Lite. The
single miss is `NoPath`/`LocalPlanBlocked` at the `+0.001, +0.001` start, never
a clearance violation. The nominal pose is one of the five runs, so the full
matrix above is the certified result and the sweep records start-pose
sensitivity.
[FROM: Phase B measurement, current task]

Runs are built with `-O2 -Wall -Wextra -Wpedantic -Wdouble-promotion -Werror`;
compilation and the startup guard pass. Exact commands, hashes and per-cycle
traces are in `sim/README.md`.

The simulation validates the interaction of the stages, the map/inflation pipeline, the guide smoothing, the local planner's feasibility checks, and the output contract. It is not a hardware test: the plant is ideal, there is no sensor or actuator noise, and the ESP32-S3 execution time is not measured. Those measurements remain part of the physical commissioning step.
