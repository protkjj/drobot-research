# drobot_nav2_plugins

Wrapper plugins for a robot that both drives and flies: **they hold Nav2's ground controller and progress checker
while the robot is in the air.** The controller and the progress checker you already use stay as they are; these
plugins wrap around them.

| Plugin | Base class | What it does |
|---|---|---|
| `drobot_nav2_plugins::ModeAwareController` | `nav2_core::Controller` | Outputs zero velocity during a flight segment and hands over to the inner controller on the ground |
| `drobot_nav2_plugins::ModeAwareProgressChecker` | `nav2_core::ProgressChecker` | Reports progress during a flight segment and starts measuring again from the landing spot |

Tested with ROS 2 Jazzy, Nav2 1.3.11 and Ubuntu 24.04. It has been verified in simulation only (Gazebo Harmonic).

## Why

Nav2's controller, progress checker and behaviour tree do not know that the robot is flying. During one flight
(about 30 s including the transformation) the controller reports that there is no valid trajectory for a robot
hovering above an obstacle, the progress checker reports that the robot is not moving, and the behaviour tree
runs back-up and spin recoveries until it gives up on the goal.

## Configuration

```yaml
controller_server:
  ros__parameters:
    progress_checker_plugins: ["progress_checker"]
    controller_plugins: ["FollowPath"]
    progress_checker:
      plugin: "drobot_nav2_plugins::ModeAwareProgressChecker"
      inner_plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.2        # parameters of the inner checker stay under the same name
      movement_time_allowance: 30.0
    FollowPath:
      plugin: "drobot_nav2_plugins::ModeAwareController"
      inner_plugin: "nav2_rotation_shim_controller::RotationShimController"
      primary_controller: "dwb_core::DWBLocalPlanner"   # parameters of the inner controller stay under the same name
      # ...
```

The inner plugin is configured under the same name, so the `<name>.*` parameters you already have do not move.
Change `plugin` to the wrapper and put the original value into `inner_plugin`.

| Parameter | Default | Meaning |
|---|---|---|
| `<name>.inner_plugin` | Controller: `nav2_rotation_shim_controller::RotationShimController`. Progress checker: `nav2_controller::SimpleProgressChecker` | The plugin to wrap |
| `<name>.mode_topic` | `/mode_state` | State topic (`std_msgs/String`) |
| `<name>.mode_stale_timeout` | 1.0 | s. If no state arrives for this long the robot is taken to be on the ground |

## `/mode_state`

The state that the flight executor publishes continuously as `std_msgs/String` (in the research repository,
[drobot-research](https://github.com/protkjj/drobot-research), `drobot_mode_manager` publishes it every time it receives `/odom`).

| Value | Meaning | These plugins |
|---|---|---|
| `GROUND` | On the ground | Hand over to the inner plugin |
| `STOPPING` | Coming to a stop at the take-off point | Hold (zero velocity is what makes the robot stop) |
| `TAKING_OFF`, `FLYING`, `LANDING` | Take-off, flight, landing | Hold |
| Anything else, or an empty string | — | Treated as on the ground |

If the state stops arriving for `mode_stale_timeout`, the hold is released and the robot drives as usual. Ground
navigation therefore keeps working when the flight executor has died or is not running.

## After landing

During a flight the global planner keeps returning the path from before the flight (`hold_during_flight` in
[`drobot_hybrid_planner`](../drobot_hybrid_planner)). That path starts at the spot before take-off, and a
controller that follows it from the start turns on the spot after landing. When the robot is back on the ground,
`ModeAwareController` cuts the path in front of the ground pose (`z == 0`) closest to the current position, so
that the controller follows it from the landing spot.

## Used by other packages

`drobot_hybrid_planner` also uses `FlightModeWatcher` (subscribes to the state and answers "should the ground
side be held now?"), `isHoldState()` and `closestGroundIndex()` from `drobot_nav2_plugins/flight_mode.hpp`.

## Tests

```bash
colcon test --packages-select drobot_nav2_plugins && colcon test-result --verbose
```

`test_flight_mode` covers the state decision, a state that stops arriving, and the closest ground pose on a path.

## License

MIT. See `LICENSE` in the repository root.
