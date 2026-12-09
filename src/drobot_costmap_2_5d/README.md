# drobot_costmap_2_5d

Two Nav2 costmap layers that add height to the costmap, and one node that prepares LiDAR scans for the costmap.
[`drobot_hybrid_planner`](../drobot_hybrid_planner) reads the grids of these layers to tell where to drive and
where to fly over.

| Name | Kind | What it does |
|---|---|---|
| `drobot_costmap_2_5d::ElevationLayer` | costmap layer | Collects a height per cell from a camera point cloud, a LiDAR scan and an optional prior height map, and assigns a terrain class |
| `drobot_costmap_2_5d::ElevationHeightLayer` | costmap layer | Holds the real heights known to the layer above in a grid of its own (the planner reads it to choose the flight altitude) |
| `scan_range_bias` | node | Republishes the LiDAR scan with 1 cm added to every range |

Tested with ROS 2 Jazzy, Nav2 1.3.11 and Ubuntu 24.04. It has been verified in simulation only (Gazebo Harmonic).

## ElevationLayer

For every cell the layer accumulates heights and assigns one of four classes from height, slope, roughness and
step height.

| Class | Cost (default) | Meaning |
|---|---|---|
| Free | 0 | Flat ground |
| Rover-traversable | 100 | Can be driven over (up to `rover_traversable_max`) |
| Fly-over | 200 | Cannot be driven over, can be flown over (up to `fly_over_max`) |
| Impassable | 254 | Cannot be crossed (not enough room below the ceiling) |

- **Inputs**: `sensor_msgs/PointCloud2` (`depth_topic`), `sensor_msgs/LaserScan` (`scan_topic`) and the
  `prior_map` file.
- **It overwrites the master cost of every cell whose height it knows with its own class.** Order the layers as
  `["obstacle_layer", "elevation_layer", "elevation_height", "inflation_layer"]`, with inflation last.
- **Use different Fly-over costs in the global and the local costmap.** Global: 200, so the planner can read the
  class. Local: 254, so the ground controller never drives onto such a cell.
- **The tallest obstacle that can be flown over** is
  `ceiling_height - min_ceiling_clearance - robot_height - min_flight_clearance`
  (2.5 - 0.5 - 0.25 - 0.2 = 1.55 m with the example values). Set `fly_over_max` to that value; the layer warns at
  start-up if it is larger. The planner's `energy_model` must use the same numbers.
- **Sensor data that is discarded**: frames taken while the body is tilted more than `level_gate.max_tilt`
  (points taken while crossing a step put the floor at the wrong height), and, when `rover_pose` is set, camera
  points taken while the joints are not in the rover pose (the body sinks when the arms fold and TF does not know).
- **Body height**: a 2D TF puts the robot on the floor even when it stands on a raised platform, so camera points
  come out lower by the platform height and mix with earlier heights in the same cells. With
  `level_gate.height_from_odom` the layer adds the height from `level_gate.odom_topic` to each camera frame.
- **Memory**: with `clear_on_reset: false`, recovery behaviours that clear the costmap do not erase the
  accumulated heights or the prior map.
- With `publish_elevation_grid: true` the heights are published on `<layer name>/elevation_grid`
  (`nav_msgs/OccupancyGrid`, transient local) for inspection in RViz.

### Parameters

All parameters live under the layer name. The values we use are in
[`config/elevation_params.yaml`](config/elevation_params.yaml); the comments in that file are in Korean, so this
table is the English reference. Joint names, the camera field of view and the topics are those of our robot and
must be changed for yours. A test in the research repository (`src/drobot_bringup/test/test_param_consistency.py`)
fails if this table, that file and the parameters the code reads drift apart.

<!-- params:elevation -->
| Parameter | Unit | Meaning |
|---|---|---|
| `enabled` | — | Turn the layer on |
| `height_thresholds.rover_traversable_max` | m | Terrain up to this height can be driven over |
| `height_thresholds.fly_over_max` | m | Obstacles up to this height can be flown over; anything higher is impassable |
| `height_thresholds.confident_flyover_max` | m | In a cell that the LiDAR also hits, a camera height above this value is treated as an underestimate (the top of a close, tall object is outside the camera's vertical field of view) and the cell is not downgraded to Fly-over. Protects walls |
| `height_thresholds.confident_fov_margin` | m | Exception to the rule above: if the measured height is at least this far below the top edge of the camera view at that moment, the top was really seen and the height is trusted. Needs `camera_vertical_fov`. Heights from `prior_map` are exempt |
| `ceiling_height` | m | Ceiling height |
| `robot_height` | m | Body height in flight |
| `min_flight_clearance` | m | Minimum gap between the top of an obstacle and the bottom of the robot |
| `min_ceiling_clearance` | m | Minimum gap between the robot and the ceiling |
| `traversability.max_slope_angle` | deg | Slope limit (normal of a least-squares plane over the 3x3 neighbourhood) |
| `traversability.max_roughness` | m | Limit on the standard deviation of the heights inside a cell |
| `traversability.max_step_height` | m | Limit on the height difference between neighbouring cells |
| `traversability.step_span` | m | Short steps are not treated as slopes: if the terrain rises by no more than `max_step_height` within this radius, only the step rule is applied. Zero turns it off |
| `cost_values.free`, `cost_values.rover_traversable`, `cost_values.fly_over`, `cost_values.impassable` | — | Cost written for each class |
| `use_pointcloud`, `use_laserscan` | — | Which inputs to use |
| `depth_topic` | — | Point cloud topic (`sensor_msgs/PointCloud2`) |
| `scan_topic` | — | Scan topic (`sensor_msgs/LaserScan`) |
| `camera_vertical_fov` | deg | Vertical field of view of the camera. Zero turns off the field-of-view bookkeeping |
| `min_obstacle_height`, `max_obstacle_height` | m | Points below or above this range are ignored |
| `max_sensor_range` | m | Points farther away than this are ignored, for the camera and the LiDAR. Zero means no limit |
| `level_gate.imu_topic` | — | `sensor_msgs/Imu` topic to read the body tilt from |
| `level_gate.odom_topic` | — | `nav_msgs/Odometry` topic to read the body tilt from. With both topics empty the gate is off |
| `level_gate.max_tilt` | deg | Sensor data taken while the body is tilted more than this is discarded |
| `level_gate.window` | s | Time window around each sensor frame in which the tilt is checked |
| `level_gate.height_from_odom` | — | Add the body height read from `level_gate.odom_topic` to camera points, for a TF without height (e.g. EKF `two_d_mode`). Off by default |
| `rover_pose.joints` | — | Joint names (from `sensor_msgs/JointState`). Camera heights are accepted only while these joints are in the rover pose. Empty turns the check off; leave it empty for a robot whose body height does not change |
| `rover_pose.positions` | rad | Joint positions of the rover pose |
| `rover_pose.tolerance` | rad | Tolerance for that comparison |
| `rover_pose.topic` | — | Joint state topic |
| `prior_map` | — | Path of a height map file (format below). Empty means sensors only |
| `publish_elevation_grid` | — | Publish `<layer name>/elevation_grid` |
| `clear_on_reset` | — | Whether a costmap reset also clears the accumulated heights |
<!-- /params:elevation -->

### Prior height map (`prior_map`)

If the map is known in advance it can be given as a text file. Its cells enter the layer as cells of known height;
sensor data keeps being accepted afterwards.

```
# drobot heightmap v1
# any number of comment lines
400 200 0.050000 0.000000 0.000000      <- cells in x, cells in y, resolution (m), origin x, origin y
0.0000 0.0000 0.0400 ...                <- one line per row, one height (m) per cell; the first line is the row with the smallest y
```

The resolution may differ from the costmap's (when several cells fall into one, the highest value is kept). The
research repository ([drobot-research](https://github.com/protkjj/drobot-research)) has a tool that produces such a file
from its SDF worlds: [`tools/sdf_to_heightmap.py`](https://github.com/protkjj/drobot-research/blob/main/tools/sdf_to_heightmap.py).

## ElevationHeightLayer

The grid of `ElevationLayer` holds classes, so the real height cannot be read from it (Fly-over is the same value
from 0.15 m to 1.55 m). This layer keeps the real heights in a grid of its own. It does not touch the master cost.

| Grid value | Meaning |
|---|---|
| 0 to 250 | height = value x `height_unit` (0.01 m by default) |
| 255 | unknown |

| Parameter | Default | Meaning |
|---|---|---|
| `enabled` | `true` | Turn the layer on |
| `source_layer` | `elevation_layer` | Name of the `ElevationLayer` to take the heights from |
| `height_unit` | 0.01 | m. Must equal the planner's `height_unit` |

The planner finds this layer by name inside the same process (the global costmap of planner_server) and reads its
grid directly. No topic is involved.

## scan_range_bias

```bash
ros2 run drobot_costmap_2_5d scan_range_bias --ros-args -p bias:=0.01 -p in_topic:=/scan -p out_topic:=/scan_costmap
```

When the face of an obstacle lies exactly on a boundary between costmap cells, about half of the LiDAR points
on that face fall into the cell on the floor side and the wall becomes one cell thicker (the simulated LiDAR
rounds ranges to 1 cm). Adding that much to every range puts the points on the obstacle side. Values outside the
sensor range, inf and NaN are left unchanged. Only the costmap's `obstacle_layer` and `ElevationLayer` should
read this scan; SLAM and the rest keep using the original `/scan`.

| Parameter | Default | Meaning |
|---|---|---|
| `bias` | 0.01 | m added to each range |
| `in_topic` | `/scan` | Original scan |
| `out_topic` | `/scan_costmap` | Biased scan |

This was found and verified on simulated maps whose obstacles sit exactly on cell boundaries. It may be
unnecessary on a real robot.

## Tests

```bash
colcon test --packages-select drobot_costmap_2_5d && colcon test-result --verbose
```

`test_fov_truncation` (heights cut off by the edge of the camera view), `test_level_gate` (discarding data while
tilted), `test_rover_pose` (rover pose check), `test_sensor_range` (range limit), `test_scan_range_bias` (range bias).

## License

MIT. See `LICENSE` in the repository root.
