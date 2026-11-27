# wall_sim

End-to-end wall simulation for `core::Core`. It is an opt-in developer tool.
It is not part of the core library and is not built by default.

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
| Wall clearance | 0.05 m beyond robot radius |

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
        -DROBOT_RADIUS_M=<value> -DMAX_ACCEL_MPS2=<value> \
        -DMAX_STEER_RATE_RADPS=<value> -DPATH_SMOOTH_MARGIN_M=<value> \
        -DPATH_SMOOTH_MAX_SEGMENT_M=<value>"
cmake --build build --target wall_sim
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
| `horizon_steps` | 10 | TEB horizon, 1 to 10 |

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
| `clearance` | m | Distance to the wall minus `ROBOT_RADIUS_M` |

The run ends with exactly one `RESULT` line:

- `RESULT SUCCESS cycles=<n> final <x> <y> <theta>`: goal reached.
- `RESULT FAIL max cycles (800) reached without goal, ...`: goal not reached.
- `RESULT FAIL wall clearance at cycle ...`: the robot came inside the wall clearance.
- `RESULT FAIL status <n> at cycle ...`: the core returned a non-`Valid` status.
- `RESULT FAIL initialize`: the core refused to initialize (see the note above).

## Results with the approved values (`-O2`)

Command: `wall_sim 0.3 0.3 10 <planner>` (0.3 m/s target, TEB weights 0.3 and
10, 800-cycle limit). These are the reproducible outcomes; no physical value was
weakened to obtain them.

| Planner | Result | Outcome |
| --- | --- | --- |
| `astar` | `RESULT SUCCESS cycles=545 final 7.943369389 7.832710266 1.451394320` | Reaches the 0.2 m goal tolerance |
| `dstar` | `RESULT FAIL status 1 at cycle 201` | `NoPath` at the wall corner; see the limitation below |
| `rrt` | `RESULT SUCCESS cycles=426 final 7.943078041 7.829468727 1.187665224` | Reaches the 0.2 m goal tolerance |

The `dstar` run uses the goal-progress extraction tie, the D*-Lite-only
two-cell smoothing allowance, and the soft clearance preference documented in
`docs/method_algorithms.md`; the physical clearance check remains
`ROBOT_RADIUS_M = 0.30 m` and the final soft target is 0.45 m. At the updated
0.39 rad steering limit, the D*-Lite guide reaches the inside of the wall-end
corner near (4.428, 1.988), where the local planner cannot find a feasible
trajectory; it returns `NoPath` at cycle 201. Raising the target from 0.41 m to
0.45 m moved the failure from cycle 200 to 201 but did not make the route
trackable. This is reported as a limitation, not hidden by raising a weight or
weakening the radius. The `rrt` run uses the
straight-line shortcut, reserved exact-goal slot, and backward line-of-sight
pull. A* needs 545 cycles at the lower 0.3 m/s speed; the 800-cycle harness
limit is required for that run.

`clearance` is distance to the wall minus `ROBOT_RADIUS_M`, so a positive value
means the robot circle is still outside the wall. The harness fails when it
falls below the separate 0.05 m margin. A `NoPath` result is a pipeline status,
not a wall-clearance failure.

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
and 10 horizon steps.

The default `w_guide = 0.3` run is the accepted baseline; no TEB weight was
changed in the harness for the RRT result, and the D*-Lite baseline remains a
reported failure at these physical values.
