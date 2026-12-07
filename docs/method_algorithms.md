# Algorithms

Pseudocode below is a logical description, not C++. Names match the code.

## 1. Odometry

Source: `src/odometry.cpp`. [FROM: src/odometry.cpp header]

Odometry uses the encoder for forward speed and the gyro for yaw rate. It does not use `steering_angle`. The steering value stays in the snapshot for other stages.

```text
function predict_odometry(snapshot):
    if WHEEL_RADIUS_M is not positive, or any input is not finite:
        return Fault with NaN fields
    v     = encoder_rpm * (2π / 60) * WHEEL_RADIUS_M      # m/s, signed
    omega = gyro_yaw_rate                                  # rad/s
    theta_mid = theta + omega * dt / 2
    x_next = x + v * cos(theta_mid) * dt
    y_next = y + v * sin(theta_mid) * dt
    theta_next = wrap_to_(-π, π](theta + omega * dt)
    return Valid with (x_next, y_next, theta_next), forward_speed = v
```

- `WHEEL_RADIUS_M` is configured as `PH-0009` (0.055 m). The guard rejects zero and negative values.
- The midpoint heading halves the yaw change, which gives a second-order position update over one cycle. [ASSUMED: midpoint integration is the standard choice; AGENTS.md does not specify the scheme.]
- Sign: positive `encoder_rpm` is forward, negative is reverse. [ASSUMED: from odometry header comment.]

## 2. Map manager

Source: `src/map_manager.cpp`. Three layers, composed with priority Occupied > Free > Unknown, plus the clearance distance field that the local planner reads. [FROM: src/map_manager.cpp]

`Core::step()` runs this stage only when `is_new_sweep` is true. On a repeated sweep it reuses the composed grid unchanged and skips the LiDAR age check, so a slow sensor does not stop the core between sweeps. [FROM: user approval, Q3]

### 2a. LiDAR ray marking (SLAM overlay)

```text
function cast_beam(slam_grid, pose, beam):
    sensor_origin = pose position + rotate(LIDAR mount offset, pose.theta)
    beam_angle    = pose.theta + LIDAR_MOUNT_THETA_RAD + beam.alpha
    length        = min(beam.r, LIDAR_MAX_RANGE_M)
    endpoint      = sensor_origin + length * (cos(beam_angle), sin(beam_angle))

    clip the segment (origin, endpoint) to the grid box
    if the clip is empty:
        return                       # beam lies outside the grid: no change

    hit = beam.r <= LIDAR_MAX_RANGE_M
          and the endpoint was not clipped
          and the endpoint is inside the grid

    for each cell the clipped segment passes through:
        set the cell to Free
    if hit:
        set the final cell to Occupied
```

- A return beyond `LIDAR_MAX_RANGE_M` marks every traversed cell Free and does not mark an endpoint. The beam is truncated at the range.
- Cells the beam passes through are Free. The cell where a real return lands is Occupied.
- The mount offsets are configured values (`PH-0010` to `PH-0012`): x = 0.275 m, y = 0.0 m, yaw = 0.0 rad. They are measured from `base_link`.

### 2b. Inflation layer (safety buffer)

```text
function build_inflation(fixed_grid, slam_grid, inflation_grid):
    set every cell of inflation_grid to Unknown
    for each cell c in fixed_grid or slam_grid that is Occupied:
        for each cell n within INFLATION_RADIUS_M of c (cell-center distance):
            set inflation_grid[n] = Occupied
```

- Cell distance uses cell centers: an offset `(dx, dy)` is inflated when `(dx² + dy²) * res² ≤ INFLATION_RADIUS_M²`. [ASSUMED: metric radius, from map_manager.cpp comment.]
- `INFLATION_RADIUS_M` is configured as `PH-0007` (0.05 m). A value of `0` is valid and means no inflation; a negative value is rejected.
- Inflation is a separate layer, not a branch inside a planner. [FROM: AGENTS.md §2]

### 2c. Composition

```text
function compose(fixed, slam, inflation):
    for each cell i:
        if any layer is Occupied: composed[i] = Occupied
        else if any layer is Free: composed[i] = Free
        else: composed[i] = Unknown
```

### 2d. Clearance distance field

The map manager owns the clearance distance field; the local planner only reads
it. [FROM: Phase A approval, Task 1]

```text
function rebuild_field(composed):
    for each cell centre c:
        field[c] = distance to the nearest cell that is not Free, bounded by
                   the distance to the grid border
        field[c] = field[c] - half_diagonal       # same reduction as clearance()

after compose():
    if first_success or composed_changed:
        rebuild_field(composed)
```

- The transform is Felzenszwalb–Huttenlocher: two 1-D passes per axis, so the cost is linear in the cell count rather than quadratic.
- `field[c]` equals `map::clearance(composed, c)` at that cell centre: same source set (`Occupied` only; `Unknown` is traversable), same half-diagonal reduction, same border term. [FROM: user approval, current task]
- The trigger is the composed grid, not `is_new_sweep`. A new sweep that composes to the same cells leaves the field valid, so it is not rebuilt.
- Storage is validated before any grid is mutated, so a short or aliased buffer returns `Fault` and leaves the previous grid and field intact.
- `map::DistanceField` is a non-owning view: `values` (one `real` per cell), `origin`, `width` and `height`, plus 1-D scratch of `2 * max(width, height) + 2` reals and `max(width, height)` indices. The storage is caller-owned; in the `Core` it is lent from `TebWorkspace`.

## 3. Global planners

Source: `src/global_planner_manager.cpp`. `GlobalPlannerKind::AStar`,
`DStarLite` and `RRT` are implemented. `make_global_planner()` selects one; an
unknown enum value returns a planner that always reports `Fault`, never a
fallback to another algorithm. `Core::step()` calls the selected planner only
when `needs_replan()` says the cached guide is stale (goal, map generation or
replan period).

### 3a. Shared clearance boundary

All three planners and TEB use `map::clearance()` as the obstacle boundary; TEB
skips the scan only where the distance field (§2d) proves the pose already
clear. It returns the signed distance from a map-frame point to the nearest
`Occupied` cell or to the grid edge, minus half a cell diagonal. `Unknown` cells
are traversable and contribute nothing. A segment is clear when every cell
visited by a Bresenham walk has `clearance >=` the radius passed by the caller.
The two consumers use different radii: the global guide uses
`GlobalPlannerConfig::guide_clearance_m`, which is the TEB footprint radius plus
its planning margin and one half-cell diagonal (0.165 m for the approved
values), and TEB uses the 3-circle body at three centres. The old fixed
seven-cell search disk, the single 0.15 m circle and the inscribed 0.10 m guide
are gone. [FROM: user approval, current task]

The global planners cache cell-centre clearance once per plan. `PlannerWorkspace`
carries two caller-owned arrays: `clearance_robot` for the guide radius and
`clearance_smooth` for the radius plus `PATH_SMOOTH_MARGIN_M`. A cache entry is
the exact `map::clearance(cell_centre, radius)` value used by the uncached
check; the map, goal and configuration cannot change during one `plan()` call.
The caches are cleared whenever a search (re)starts, so a new composed map or an
override is never observed through a stale entry. These two arrays belong to the
global planners only; TEB reads the map manager's distance field (§2d) and keeps
no clearance cache of its own.

```text
function line_is_clear(from_cell, to_cell, radius, cache):
    for each cell (x, y) on the Bresenham line from_cell -> to_cell:
        if (x, y) is not from_cell and cache(x, y, radius) < radius:
            return false
    return true
```

The first cell is the point already validated by the caller. Its centre can be
up to half a cell diagonal closer to an obstacle than the exact start point, so
re-checking it would reject every edge out of a physically clear start. Every
later cell is checked normally.

### 3b. A*: grid search

```text
function plan_astar(start, goal, composed_grid, map_generation):
    if start or goal is outside the grid, or the planner inputs are invalid: return Fault
    if start or goal is Occupied: return NoPath with StartOccupied or GoalOccupied
    if start or goal is inside the guide radius of an Occupied cell:
        return NoPath with StartTooClose or GoalTooClose
    (Unknown cells are traversable)
    if the suspended search has the same start cell, goal cell and map generation:
        restore its open list, g, parent, closed and heap_slot
    else:
        reset the arrays and push the start
    open list = min-heap keyed on f = g + h, ties broken by lower cell index
    g[start] = 0
    expansions = 0
    while open list is not empty:
        cur = pop lowest f
        if cur == goal: reconstruct path via parent links; mark search finished; break
        if expansions == max_expansions:
            keep the open list and cost field; return PlannerTimeout
        expansions += 1
        mark cur closed
        for each of 8 neighbours n of cur:
            skip if n is closed
            skip if line_is_clear(cur, n, guide_clearance_m, clearance_robot) is false
            tentative = g[cur] + (1 if orthogonal, sqrt(2) if diagonal)
            if tentative < g[n]:
                parent[n] = cur; g[n] = tentative; push or decrease-key n
    if goal was not reached: return NoPath
```

- The heuristic is octile distance: the larger axis difference plus `(sqrt(2) − 1)` times the smaller one. It is consistent for these move costs, so the first time the goal is popped gives a shortest path.
- Every edge is checked with the shared `line_is_clear` boundary above. A* uses `GlobalPlannerConfig::guide_clearance_m`, with no separate cell-disk approximation; TEB checks the 3-circle body approximation.
- The exact start and goal points use `ROBOT_WIDTH_M / 2 + half_cell_diagonal`, not the full guide clearance. A start slightly closer than the guide radius is still plannable; TEB drives away from it.
- The expansion budget is `GlobalPlannerConfig::max_expansions`, which replaces the wall-clock timeout (`PH-0006`, dropped). A budget-exhausted search is resumable: its open list and cost field stay in `PlannerWorkspace::astar`, keyed on the start cell, goal cell and map generation. The facade keeps the previous guide while the request is unchanged and retries the search next cycle. [FROM: user approval, current task]

### 3c. Line-of-sight smoothing (A*, D*-Lite and RRT)

The grid path is a chain of cells. Smoothing shortens it with greedy string pulling.

```text
function smooth_chain(chain, min_turn_radius):
    kept = [chain[0]]
    cur = 0
    while cur is not the last cell:
        next = cur + 1                       # always a valid grid step
        for j from the last cell down to cur + 2:
            if segment(chain[cur], chain[j]) is no longer than PATH_SMOOTH_MAX_SEGMENT_M
               and line_is_clear(chain[cur], chain[j], clearance radius, cache)
               and turn(chain[cur-1], chain[cur], chain[j]) fits min_turn_radius:
                next = j
                break                        # farthest clear jump wins
        append chain[next] to kept
        cur = next
    return kept
```

- `line_is_clear` walks the segment cell by cell (Bresenham) and requires `clearance >= guide_clearance_m + PATH_SMOOTH_MARGIN_M` at every visited cell after the anchor. D*-Lite and RRT call this same smoother, so their guides have the same clearance boundary.
- The `min_turn_radius_m` check rejects a shortcut whose corner angle needs a tighter arc than the car can steer. After smoothing, every interior corner that fits is replaced by a circular arc of exactly `min_turn_radius_m`; a corner that does not fit is left as a polyline corner and TEB's final footprint check owns it.
- `PATH_SMOOTH_MAX_SEGMENT_M` (`PH-0022`, 0.5 m) caps the length of one jump. It must be at least one cell diagonal, or the smoother cannot take a single grid step.
- `PATH_SMOOTH_MARGIN_M` (`PH-0021`, 0.0 m) is the extra guide clearance. `0` is valid (guide clearance only). A 0.05 m value was evaluated and reverted; see `docs/hardware_integration.md`, "Measured TEB cost". The margin is not the lever for TEB tracking error: it widens the guide, and the failure it was meant to fix missed the old radius by 1.03 mm, which the smoother cannot reach.

The result is a guide polyline. It is a topological guide, not a trajectory. [FROM: AGENTS.md §2]

### 3d. D*-Lite

`DStarWorkspace` keeps `g`, `rhs`, priority keys, heap membership, a previous
map snapshot and accumulated start-motion cost `km`. Arrays are supplied by the
caller and never allocated by `plan()`.

```text
function plan_dstar(start, goal, grid):
    validate config, grid, start/goal cells and clearance
    if grid geometry or goal changed:
        initialize every g = rhs = infinity
        rhs[goal] = 0; queue = {goal}; km = 0
        previous_map = grid
    else:
        km += octile(old_start, new_start)
        for each cell whose occupancy changed from previous_map:
            mark a square of radius ceil((guide_radius + half_diag) / res)
        for each dirty cell once:
            recompute rhs from successor g + step with line_is_clear
            push, decrease-key or remove that cell
        previous_map = grid
    compute_shortest_path up to max_expansions
    follow finite-g successors from start to goal:
        skip cells already visited in this extraction
        minimise step + g, then smaller octile distance to the goal
        break any remaining tie with the lower cell index
    smooth the cell chain with the shared clearance
    return Valid, or NoPath / PlannerTimeout
```

- `km` keeps the heuristic consistent when the robot moves without a new map.
  Moving the start never reinitializes the cost field.
- The goal is the search root. A goal change reinitializes because the old
  cost field is rooted at the old goal.
- `compute_shortest_path` stops when the start is consistent or the expansion
  budget is exhausted. A timeout preserves the queue and `g`/`rhs` so the next
  call continues; it is reported, not hidden. The facade keeps the previous
  guide while the goal and map generation are unchanged.
- A blocked start or goal, insufficient start/goal clearance, or an
  unreachable start returns `NoPath`. Extraction can also return `NoPath` if no
  finite successor has a clear edge.
- If the persistent D*-Lite field reports `NoPath`, the planner reinitializes
  once and runs a fresh deterministic search. This is a retry of the same
  algorithm, not a switch to another planner; a genuinely unreachable goal
  still returns `NoPath`.
- The extraction tie-break deliberately includes goal progress; the lower
  index remains the final deterministic tie-break after equal cost and equal
  goal distance.
- D*-Lite adds a small soft clearance preference to each extracted/shortest-
  path step: below 0.45 m measured centre clearance, the step cost grows with
  the deficit. This is path shaping only. It does not change the physical
  guide-radius check, and it removes the near-equal route choice that differed
  between `-O0` and `-O2`/FMA builds. The target and weight are named constants
  in `src/global_planner_manager.cpp` and are tagged `[ASSUMED]`.
- D*-Lite smoothing allows two extra cell steps over `PH-0022` because the
  extracted chain is expressed at cell centres. This is a D*-Lite-only path
  shaping allowance, tagged `[ASSUMED]`; the clearance check itself still uses
  exactly the guide radius, and A* keeps the unchanged 0.5 m cap.

### 3e. RRT

`RrtWorkspace` holds bounded `nodes`, `parents` and `path` arrays. Runtime
values come from `GlobalPlannerConfig`: `max_nodes`, `rrt_step_size`,
`rrt_goal_tolerance`, `rrt_goal_bias` and `rrt_seed`.

```text
function plan_rrt(start, goal, grid):
    validate config, workspace, start/goal cells and clearance
    if start or goal is Occupied: return NoPath with StartOccupied or GoalOccupied
    if line_is_clear(start, goal, guide_radius):
        return straight guide [start, goal]
    tree = {start}; rng_state = rrt_seed
    reserve one tree slot for the exact goal
    for attempt in 1 .. max_nodes-2:
        sample = goal with probability rrt_goal_bias, else uniform over grid
        nearest = linear scan of the tree
        next = nearest + min(step_size, distance) toward sample
        if line_is_clear(nearest, next, guide_radius):
            append next with parent nearest
            if distance(next, goal) <= goal_tolerance:
                keep the cheapest goal-reaching node found so far
    if no goal-reaching node: return PlannerTimeout
    append exact goal when that final edge is clear
    pull from the goal back toward the root, keeping the farthest ancestor
        visible from the current anchor
    reverse the kept chain; deduplicate cells; smooth with shared clearance
    return Valid
```

- Nearest-neighbour search is linear over the bounded tree; there is no k-d
  tree and no allocation.
- xorshift32 supplies deterministic samples and is reset to `rrt_seed` on each
  call, so the same inputs produce the same guide.
- The first goal-reaching node is not accepted blindly. Sampling continues to
  the node budget and retains the lowest-cost chain that reached the tolerance.
- A full sampling budget without a goal-reaching node returns `PlannerTimeout`
  with `PlannerBudgetExhausted`. The facade keeps the previous guide while the
  request is unchanged; RRT rebuilds its tree on the next call. It never falls
  back to A*.
- The backward line-of-sight pull removes random intermediate tree nodes
  before the cell-chain smoother sees them. The straight start-to-goal check
  short-circuits an open map.

### 3f. Goal end-connector

After the planner returns a Valid guide, Core evaluates `shape_goal_approach`
with the plan-time pose. The pass only runs when the goal is within
`2 * min_turn_radius_m` and the heading error to the goal exceeds 90 degrees;
a tight final corner on its own is left to TEB. The connector is a tangent arc
of at most 90 degrees at `min_turn_radius_m`, followed by a straight to the
goal. It is tried on both turn sides and started from the pose as well as from
suitable guide anchors; the shortest clear connector wins. Every sample except
the goal must clear `guide_clearance_m + PATH_SMOOTH_MARGIN_M`; the exact goal
is checked at `guide_clearance_m`. A connector that cannot be built returns
`Infeasible`, which Core maps to `NoPath`/`GoalApproachInfeasible`; one that does
not fit the caller's `WaypointBuffer` returns `BufferTooSmall`, which Core maps
to `Fault`/`BufferInvalid` and never truncates. [FROM: Phase B approval, current
task]

## 4. TEB local planner

Source: `src/teb_local_planner.cpp`. [FROM: src/teb_local_planner.cpp header]

Every per-call buffer (decision vector, gradient, probe, candidate and trajectory) is caller-owned through `TebWorkspace`. `solve()` constructs no containers and performs no heap allocation. A missing, too-small or aliased buffer returns `Fault`. [FROM: user approval, Q2]

The obstacle term reads the clearance distance field that the map manager
builds, passed as `const map::DistanceField&`. `solve()` never builds one, and a
field whose geometry does not match the incoming costmap returns `Fault` rather
than triggering a silent rebuild. [FROM: Phase A approval, Task 1]

The optimizer is **projected finite-difference descent**. It is not an analytic gradient method. Each gradient component comes from a forward difference of the cost.

### 4a. Decision variables

- `N = horizon_steps`, `dt = step_dt`. The effective `N` may be reduced by guide
  arc length, never by waypoint count, and never below `min_horizon_steps`.
- `x` holds `N` speeds followed by `N` steering angles, total `2N`.
- Initial guess: a deterministic pure-pursuit warm start along the guide. At each step it aims at `lookahead_distance_m` ahead, converts the bearing error to a curvature and steering angle, limits the steering by `MAX_STEER_RATE_RADPS`, limits the speed by `MAX_ACCEL_MPS2`, projects, and rolls the bicycle model forward. The descent therefore starts on the correct side of a bend instead of discovering it from a straight line [FROM: user approval, current task].

### 4b. Rollout (bicycle model)

```text
function rollout(pose0, x):
    poses[0] = pose0
    for k in 0 .. N-1:
        v = x[k]; delta = x[N + k]
        poses[k+1].x     = poses[k].x + v * cos(theta_k) * dt
        poses[k+1].y     = poses[k].y + v * sin(theta_k) * dt
        poses[k+1].theta = wrap(theta_k + v * tan(delta) / WHEELBASE_M * dt)
    return poses
```

The steering model is in `method_kinematics.md`.

### 4c. Cost

```text
J(x) = sum over trajectory points k = 1..N of:
           w_guide * (distance from point to global guide polyline)²
         + w_progress * (s_k - s_ref,k)²
         + sum over the 3 footprint circles c of
               w_obstacle * max(0, aimed_radius - clearance(centre(k, c)))²
     + sum over k = 0..N-1 of:
           w_speed        * (v_k - target_speed)²
         + w_accel        * (v_k - v_{k-1})²
         + w_steer_change * (delta_k - delta_{k-1})²
     + w_lookahead * wrap(theta_N - heading_at_lookahead)²
```

- `aimed_radius = ROBOT_WIDTH_M / 2 + planning_margin_m + half_cell_diagonal`. The three circle centres are at `-ROBOT_REAR_EXTENT_M + r`, the midpoint and `ROBOT_FRONT_EXTENT_M - r` along `base_link` +x, with `r = ROBOT_WIDTH_M / 2` (0.04, 0.12 and 0.20 m for the approved dimensions).
- `s_k` is the monotonic arc length of the trajectory point projected on the guide, starting from the start-pose projection. `s_ref,k` advances at the reference speed. Projection starts from the previous segment, so a folded guide cannot make progress jump backwards.
- `heading_at_lookahead` is the guide tangent at `start_s + lookahead_distance_m`. It gives the terminal heading term a preview independent of the short control horizon.
- The obstacle term tests the field first, for each circle. With `half_diag` the cell half-diagonal, if `field(cell) >= aimed_radius + half_diag` the circle centre is provably at least `aimed_radius` from every `Occupied` cell and the grid border, so the violation is exactly zero and no cell is scanned.
- Otherwise `map::clearance(point, aimed_radius)` is evaluated exactly. It is the distance to the nearest `Occupied` cell or to the grid edge, minus a cell half-diagonal; outside the grid it is negative. `Unknown` contributes nothing.
- `planning_margin_m` only biases the target the descent aims at. It never widens the radius passed to `map::clearance()` and never moves the final check. The half-cell diagonal covers the map's cell-centre sampling error, so the target matches the guide clearance.
- `v_{-1}` is the initial speed and `delta_{-1}` is the initial steering.
- Weights are runtime config (`TebConfig`), with no defaults.

### 4d. Projection onto limits

Every candidate is projected before its cost is evaluated, so the output is always feasible.

```text
function project(x):
    v_prev = max(0, initial speed)          # TEB is forward-only
    for k in 0 .. N-1:
        lo = max(0, v_{k-1} - MAX_ACCEL_MPS2 * dt)
        hi = min(MAX_SPEED_MPS, v_{k-1} + MAX_ACCEL_MPS2 * dt)
        v_k = clamp(v_k, lo, hi)
        if the step starts in or ends in an Unknown cell:
            v_k = max(UNKNOWN_SPEED_MPS, lo)       # decelerate as fast as allowed
        if 0 < v_k < MIN_SPEED_MPS:
            v_k = MIN_SPEED_MPS when that is inside [lo, hi], else 0
    for k in 0 .. N-1:
        lo = max(-MAX_STEER_RAD, delta_{k-1} - MAX_STEER_RATE_RADPS * dt)
        hi = min( MAX_STEER_RAD, delta_{k-1} + MAX_STEER_RATE_RADPS * dt)
        delta_k = clamp(delta_k, lo, hi)
```

The command set is therefore `{0} ∪ [MIN_SPEED_MPS, MAX_SPEED_MPS]` outside
unknown space, and at most `UNKNOWN_SPEED_MPS` where the step starts in or
enters `Unknown`. The unknown cap never overrides the acceleration window: if
the window cannot reach the cap in one step, the projection commands the
fastest allowed deceleration and the following steps finish it.
[FROM: user approval, current task]

TEB never commands a negative speed. Reverse is exclusively the Core recovery
supervisor's job; a measured negative speed left over from a just-finished
recovery is treated as zero for the first forward projection.

A finite measured speed outside `[-MAX_REVERSE_SPEED_MPS, MAX_SPEED_MPS]` is
saturated to that box before it enters the optimizer, and a Valid plan reports
`Reason::MeasuredSpeedClamped`. A non-finite speed remains a `Fault`
(`StateInvalid`); a steering angle outside its box is also still a `Fault`. The
clamp is diagnostic, not a silent correction: the output reason names it
[FROM: floor feedback, Item 16].

### 4e. Optimization loop

```text
function solve(x):
    x = project(initial guess)
    J = cost(x)
    eta = step_size
    repeat for a fixed number of iterations:
        for each component i of x:
            grad[i] = (cost(x + fd_epsilon * e_i) - J) / fd_epsilon     # forward difference
        candidate = project(x - eta * grad)
        if cost(candidate) < J:
            x = candidate; J = cost(candidate)      # accept
        else:
            eta = eta / 2                           # reject and shrink the step
    return x
```

- The iteration count is fixed (`TebConfig::iterations`), not run to convergence.
- Each accepted step lowers the cost. A rejected step halves `eta`.
- Because every candidate is projected, the limits hold at every iteration, not only at the end.

### 4f. Final feasibility check

```text
function final_check(x):
    poses = rollout(x)
    for each trajectory point k = 1..N:
        for each footprint circle c:
            if clearance(centre(k, c)) < circle_radius:
                return NoPath with LocalPlanBlocked
    return Valid with first speed x[0] and first steering x[N]
```

This final check always runs the exact `map::clearance()` scan at the physical circle radius; the field is never used to decide `NoPath`. Because the optimizer aims `circle_radius + planning_margin_m + half_cell_diagonal`, a descent that stops a fraction of a millimetre short of its target still leaves the accepted plan outside the physical circle. Before this check, a pose within `GOAL_TOLERANCE_M` of the original finite goal returns `GoalReached` with zero commands [FROM: user approval, current task].

The first speed and first steering are the commands for the current cycle. The output converter turns them into the next pose.

## 5. Core recovery supervisor

Source: `src/core.cpp`. TEB is forward-only, so a locally blocked cycle is
handled one stage above it, not inside the optimizer.

| State | Meaning |
|---|---|
| `Idle` | Normal tracking |
| `Confirm` | A blocked cycle or zero-progress cycle is timing out |
| `Reverse` | A bounded reverse arc is being executed (simultaneously the selected reverse phase of a turn pair) |
| `Settle` | Zero-command cycles after the reverse; the turn pair then enters `Forward` |
| `Forward` | The forward arc of a turn pair is being executed |
| `Exhausted` | Attempts used; every cycle reports `NoPath` until the map changes |

The trigger is `LocalPlanBlocked`, `GoalApproachInfeasible`, or a `Valid` plan
with no pose progress for `trigger_time_s`. A local block inside the approach
zone (goal within `2 * min_turn_radius_m`) is treated as the turn case, because
the car is too close to finish with a forward arc even though the TEB status is
`LocalPlanBlocked` rather than `GoalApproachInfeasible`.

Two recovery modes share the state machine:

- **Back-out.** Five reverse steering candidates (full left, full right, half
  left, half right, straight) are simulated backwards for
  `reverse_distance_m`. A candidate is accepted only when every one of its
  3-circle poses stays inside known `Free` cells and keeps
  `min_reverse_clearance_m`. The longest safe candidate wins; ties prefer more
  clearance. This is the fallback when no turn pair improves.
- **Turn-around.** Reverse candidates are simulated, then a forward arc is
  simulated from each reverse end at the opposite lock, half lock or straight.
  The pair is accepted only if every pose of both arcs is in known `Free`
  space at `min_reverse_clearance_m`. It is scored by final goal distance plus
  `min_turn_radius_m * |heading error|`; the lowest score wins. A pair that does
  not beat the current pose by `progress_epsilon_m` is discarded and the
  back-out fallback runs.

The selected reverse phase emits `Valid`, `v_cmd = -reverse_speed_mps`,
`Reason::RecoveryReverse`; after `settle_cycles` the turn pair emits `Valid`,
`v_cmd = MIN_SPEED_MPS`, `Reason::RecoveryForward`. Every phase checks the
3-circle body against known `Free` cells; neither enters `Unknown`. The plan
cache is invalidated when a pair starts and after each attempt. A snap-to-exact
goal refinement invalidates the cache but does not abort the pair.

Nominal acceptance runs must have no recovery event. A reverse command or
`Reason::RecoveryForward` in a nominal run is a failure; the harness checks
both. The `goal_abeam` scenario is the one intentional exception and must
produce at least one command in each phase.

## 6. Goal resolution

The original requested goal is kept for `GoalReached`. The global planner gets
a resolved goal: if the requested point is not in an `Occupied` cell and has
the guide clearance, it is used unchanged. Otherwise Core searches cell centres
within `goal_snap_radius_m` (0.15 m) for the nearest usable one. A snap is held
for at least `goal_snap_hold_s`; if the exact goal becomes usable, the hold
prevents the planning goal from oscillating. If no candidate exists, the
original goal is passed through so the planner reports `GoalOccupied` or
`GoalTooClose` instead of hiding the failure.
