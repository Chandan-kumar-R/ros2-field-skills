# Nav2 on real robots

Contents: first checks, wobble, replanning, waypoints, costmap.

## First checks

1. Odometry rate, latency and smoothness. A controller cannot be better than its velocity feedback.
2. `map -> odom -> base_link` continuous in `odom`. Jumps belong only in `map -> odom`.
3. One publisher each for `/tf` edges, `/odom` and `/cmd_vel` (`ros2 topic info -v`).
4. Hosts synchronised (`time-sync.md`), if the controller and odometry run on different computers.
5. The behavior tree that actually runs: `ros2 param get /bt_navigator default_nav_to_pose_bt_xml`.

## Wobble or oscillation

Work through these in order. The first two are things a simulation usually does not have, so check them first when the fault appears only on hardware.

1. **Stale pose from clock skew or latency.** The controller corrects an error that has already changed. Test: log `now - tf stamp` on the controller host while driving. If it is negative, or varies by more than a control period, fix sync first.
2. **Commanded against executed velocity.** Plot `/cmd_vel` and `/odom` twist together. A lag above about 0.2 s, a dead band, or a speed limit in the robot driver breaks the controller's prediction. Match limits to what the robot does, not its datasheet.
3. **MPPI timing.** `model_dt` should equal `1 / controller_frequency`. A controller period shorter than `model_dt` gives a warning, a longer one is refused. If the loop misses its rate, lower `batch_size` before the frequency.
4. **Critic balance.** Lower path-following weight a little or lengthen the horizon (`time_steps * model_dt`) if it weaves around the path. Change one critic at a time.
5. **Path quality.** A jagged global path makes a good controller weave. Look at the path before the controller.

Wobble that disappears at half speed points to latency. Wobble that stays points to path or critics.

## Robot does not replan or drives at an obstacle

- **The tree does not replan.** Look for a `RateController` or similar around `ComputePathToPose`. The Humble default replans at 1 Hz for one goal and 0.333 Hz through poses. A tree that computes the path once never reacts.
- **The planner ignores the costmap.** The tutorial `StraightLine` planner draws a line and does not check obstacles. Use SMAC or NavFn for avoidance, or accept that only the controller can avoid.
- **The obstacle is not in the costmap.** View the local and global costmap. Usual causes: QoS mismatch on the sensor topic, `min_obstacle_height`/`max_obstacle_height`, `obstacle_max_range`, missing TF from the sensor frame, or an observation source missing from the `observation_sources` list.
- **Phantom obstacles.** The robot sees itself or an attached tool, or marking works while clearing does not. Crop the sensor around the body. Update the footprint whenever something is mounted on the robot: it changes where the robot can turn.

## Waypoints and outdoor routes

- `NavigateThroughPoses` removes goals with `RemovePassedGoals` within `radius` (0.7 m in the Humble default). Points closer together than that radius are skipped, and a large radius cuts corners.
- To hold a line around a corner, add points before and after it, reduce speed there, and check that the inflation radius leaves the planned line drivable.
- Check the order of coordinates: GeoJSON uses longitude first, many other formats latitude first. Convert once to a local metric frame with a fixed origin and log that origin.
- Set orientations on intermediate poses along the path. A default identity quaternion makes the robot turn to face east.
- The global costmap must contain the goal: use a rolling window or size it for the route.

## Before changing parameters

Record `/tf`, `/tf_static`, `/odom`, `/cmd_vel`, `/plan`, the costmaps and the controller's debug topics for one failing run. Tune with the robot on a stand or in open space, with someone at the emergency stop.
