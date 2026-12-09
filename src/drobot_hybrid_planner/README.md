# drobot_hybrid_planner

A Nav2 global planner plugin for robots that can both drive and fly. It plans the ground and air parts of a
route in one search and decides where to take off and where to land.

- Plugin: `drobot_hybrid_planner::HybridAStarPlanner` (`nav2_core::GlobalPlanner`)
- A\* over a 2.5D map in which every cell has a terrain class and a height. The robot drives wherever the ground
  is passable; take-off and landing points are inserted only where flying over is cheaper.
- Cost: `wE x energy + wS x mode switches + wT x time`. Energy and time come from per-mode coefficients
  (`energy_model`). The same planner can also minimise distance only, drive only, or fly only, so the methods
  can be compared on equal terms.
- Output: one `nav_msgs/Path`, plus a `drobot_msgs/ModeSwitchPlan` that lists the take-off and landing points.

"Hybrid" refers to the two locomotion modes. This is not the kinodynamic Hybrid-A\* used for car-like robots;
the search is a plain grid A\*.

Tested with ROS 2 Jazzy, Nav2 1.3.11 and Ubuntu 24.04 (GCC 13). It has been verified in simulation only
(Gazebo Harmonic).

## Companion packages

| Package | What it provides | Without it |
|---|---|---|
| [`drobot_msgs`](../drobot_msgs) | `ModeSwitchPlan`, `ModeSwitchPoint` | Does not build |
| [`drobot_nav2_plugins`](../drobot_nav2_plugins) | Wrapper plugins that hold the ground controller and the progress checker during flight, and the helper that reads `/mode_state` | Does not build (the planner uses that helper) |
| [`drobot_costmap_2_5d`](../drobot_costmap_2_5d) | Costmap layers that put terrain classes and heights into the global costmap | It starts, but infers the classes from the master cost and assumes one representative height per class (with warnings). Not recommended |

Not included in these four packages: **the node that actually takes off, flies and lands.** The planner only
decides where. You need a node that follows the contract in
[What the flight executor must do](#what-the-flight-executor-must-do). In the research repository
([drobot-research](https://github.com/protkjj/drobot-research)) the `drobot_mode_manager` package does that job, for the simulated robot only.

## Build

Clone [drobot_nav2](https://github.com/protkjj/drobot_nav2) into the `src/` folder of a colcon workspace and build:

```bash
cd ~/ws/src
git clone https://github.com/protkjj/drobot_nav2.git
cd ~/ws
rosdep install --from-paths src/drobot_nav2 --ignore-src -r -y
colcon build --packages-up-to drobot_hybrid_planner drobot_costmap_2_5d
source install/setup.bash
```

The four packages (`drobot_msgs`, `drobot_nav2_plugins`, `drobot_costmap_2_5d`, `drobot_hybrid_planner`) depend only
on each other and on ROS 2 / Nav2 packages. They are developed in the research repository
[drobot-research](https://github.com/protkjj/drobot-research), where the same four folders live under `src/`, and are exported
from there to drobot_nav2.

`test_nav2_params_file` reads the Nav2 parameter files of the research repository's `drobot_bringup` package; it is
skipped when that package is not next to this one.

## Configuration

Three places in the Nav2 parameter file. A complete file with every value filled in is
[`nav2_params_hybrid_estimated_v1.yaml`](https://github.com/protkjj/drobot-research/blob/main/src/drobot_bringup/config/navigation/nav2_params_hybrid_estimated_v1.yaml)
in the research repository (the one our experiments use).

```yaml
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "drobot_hybrid_planner::HybridAStarPlanner"
      # ... the whole GridBased block of config/hybrid_astar_params.yaml
    energy_model:
      # ... everything under ros__parameters in config/energy_params_estimated_v1.yaml
      #     (directly under planner_server's ros__parameters, NOT under GridBased)

global_costmap:
  global_costmap:
    ros__parameters:
      plugins: ["obstacle_layer", "elevation_layer", "elevation_height", "inflation_layer"]
      elevation_layer:
        plugin: "drobot_costmap_2_5d::ElevationLayer"
        # ... drobot_costmap_2_5d/config/elevation_params.yaml
      elevation_height:
        plugin: "drobot_costmap_2_5d::ElevationHeightLayer"
        source_layer: "elevation_layer"

controller_server:
  ros__parameters:
    progress_checker:
      plugin: "drobot_nav2_plugins::ModeAwareProgressChecker"
      inner_plugin: "nav2_controller::SimpleProgressChecker"                  # the one you were using
    FollowPath:
      plugin: "drobot_nav2_plugins::ModeAwareController"
      inner_plugin: "nav2_rotation_shim_controller::RotationShimController"   # the one you were using
```

**Do not run the planner without parameters.** The defaults compiled into the code are zero for the clearances
(`min_*_clearance`), `clearance_weight` and `air_body_radius`, which gives paths that hug the walls. Copy the
whole `GridBased` block of [`config/hybrid_astar_params.yaml`](config/hybrid_astar_params.yaml); it holds the
values used in our experiments.

### Choosing a method

| Goal | `modal` | `objective` | Also |
|---|---|---|---|
| Weigh energy, time and mode switches; fly when it pays off (default) | `hybrid` | `energy` | |
| Shortest route (flying allowed) | `hybrid` | `distance` | |
| Ground only, go around obstacles | `rover_detour` | `energy` | |
| Ground only, climb over low obstacles | `rover_climb` | `energy` | Height limit: `energy_model.climb_mode.max_height` |
| Fly from start to goal | `drone_only` | `energy` | Set `max_flight_segment: 0.0` to do it in one flight |

An unknown `modal` gives a warning and falls back to `hybrid`. An unknown `objective` stops the planner at
configuration time.

### Planner parameters

All parameters live under the plugin name (`GridBased.` above). The values we use are in
[`config/hybrid_astar_params.yaml`](config/hybrid_astar_params.yaml); the comments in that file are in Korean, so
this table is the English reference. A test in the research repository
(`src/drobot_bringup/test/test_param_consistency.py`) fails if this table, that file and the parameters the code
reads drift apart.

<!-- params:planner -->
| Parameter | Unit | Meaning |
|---|---|---|
| `timeout` | s | Time budget for one plan. When it runs out the plan fails |
| `max_expansions` | — | Upper bound on expanded states; same outcome when exceeded |
| `modal` | — | How obstacles may be crossed: `rover_detour`, `rover_climb`, `hybrid`, `drone_only` (table above) |
| `objective` | — | What the search minimises: `energy` or `distance` (table above) |
| `distance_clearance` | — | With `objective: distance`, also add the clearance cost (`clearance_weight`), converted to metres by dividing by the `energy` cost of one metre of flat driving, so that both objectives give up the same distance to stay off walls. It is charged along the whole horizontal path, flight segments included; charged on driving only, the shortest route would rather fly along a corridor than drive next to its walls. Without it the shortest route grazes corners at the minimum clearance. No effect with `objective: energy` |
| `terrain_layer` | — | Name of the costmap layer whose own grid holds the terrain classes (`ElevationLayer`). The master costmap is used for collision only (INSCRIBED 253, LETHAL 254). If no such layer exists the classes are inferred from the master cost, with a warning |
| `height_layer` | — | Name of the layer that holds real heights (`ElevationHeightLayer`); flight altitude is derived from it. Empty turns it off; without it a representative height per class is used, with a warning |
| `height_unit` | m | One step of the height layer's grid. Must equal that layer's `height_unit` |
| `rover_traversable_max` | m | Terrain up to this height is driven over. Keep it equal to the layer's value of the same name |
| `flyover_representative_height` | m | Height assumed for a fly-over cell when no height layer is available |
| `flight_clearance` | m | Clearance above the terrain under a flight. Flight altitude = height of the cells passed + this value |
| `ceiling_height` | m | Ceiling. Obstacles that would need a higher altitude than the ceiling allows cannot be flown over (body height and margin: `energy_model.robot.*`) |
| `air_body_radius` | m | Body radius in flight. The clearance is kept above every cell within this radius |
| `air_level_step` | m | Candidate altitudes are rounded up to multiples of this, to keep the number of states down |
| `prune_air_levels` | — | Do not create an altitude candidate for a height that a lower candidate already clears. Misses the rare case where flying higher is cheaper because of the ground-effect cost |
| `max_flight_segment` | m | Longest horizontal distance of one flight (take-off to landing). Zero or less means no limit. Must match the limit of the flight executor |
| `flight_segment_margin` | m | Plans stay this much below the limit, to allow for where the robot actually stops before take-off |
| `flight_distance_bin` | m | Bin width used to merge states by distance flown. The limit itself is checked with the exact distance |
| `heuristic_map` | — | Build an obstacle-aware lower bound for the search: a backward Dijkstra over a ground layer and an air layer that charges take-off and landing only where flying is unavoidable. Cuts expanded states by 46–87 % on maps with detours; on ground-only maps it costs the time to build the map (0.1–0.3 s on 30 x 20 m), and ties may be broken differently. Off by default |
| `land_only_on_observed` | — | Land only on cells whose height is known |
| `fly_only_over_observed` | — | Fly only over cells whose height is known; unknown areas are approached on the ground |
| `min_ground_clearance` | m | Cells closer than this to a cell the rover cannot stand on are not driven or landed on |
| `min_landing_clearance`, `min_takeoff_clearance` | m | Larger clearance required at landing and take-off points |
| `clearance_weight` | — | Cost added per metre driven right next to an obstacle (`objective: energy`, or `distance` with `distance_clearance`) |
| `clearance_decay` | 1/m | How fast that cost falls off with distance |
| `clearance_range` | m | Beyond this distance the cost is zero |
| `allow_diagonal` | — | Allow diagonal moves (8-connected grid) |
| `check_diagonal_corners` | — | A diagonal move needs both adjacent orthogonal cells to be passable. `false` produces paths that cut through wall corners |
| `start_relax_radius` | m | Within this radius of the start, inscribed cost does not block the search |
| `goal_tolerance` | m | If the goal cell is blocked, a substitute cell is looked for within this radius |
| `smooth_path` | — | Reduce the 45-degree grid path to a few turning points. The result is filled in again at costmap resolution; take-off and landing points are never removed |
| `smoothing_max_passes` | — | Number of smoothing passes |
| `hold_during_flight` | — | While the mode topic reports a flight state, return the previous path instead of planning again |
| `mode_topic` | — | State topic (`std_msgs/String`) |
| `mode_stale_timeout` | s | A state older than this is ignored and the robot is taken to be on the ground |
| `publish_mode_switch_plan` | — | Publish `mode_switch_points` |
| `log_alternative` | — | On the first plan for a new goal, also compute the alternative (ground only, or with flight) once and log its cost. One extra search for that plan |
| `alternative_timeout` | s | Time budget for that extra search |
| `failure_dump_dir` | — | When a plan fails, write the map and the searched area into this folder (relative to the working directory). Empty turns it off |
| `failure_dump_max` | — | Maximum number of dumps per run |
<!-- /params:planner -->

### Energy model

Read from `planner_server.ros__parameters.energy_model` (node level, not under the plugin name). Four sets are
provided:

| File | What |
|---|---|
| `config/energy_params.yaml` | The first placeholder set (values without a basis; kept for comparison) |
| `config/energy_params_derived.yaml` | An alternative placeholder set with cheap take-off and landing (kept for comparison) |
| `config/energy_params_estimated_v0.yaml` | Estimated from the literature and physics for the v0 airframe (3.2 kg, 8-inch propellers; the same airframe as the simulation model) |
| `config/energy_params_estimated_v1.yaml` | Estimated the same way for the v1 airframe (6.5 kg, 16-inch propellers). The set our experiments use |

**All of them are estimates. None was measured on a real vehicle.** For your own robot, replace at least the
following (values of `estimated_v1`):

<!-- energy:estimated_v1 -->
| Key | Value | Meaning |
|---|---|---|
| `ground_mode.energy_per_meter` | 0.03056 | Wh/m, driving (33 W at the speed below) |
| `ground_mode.speed` | 0.3 | m/s |
| `air_mode.energy_per_meter` | 0.5694 | Wh/m, level flight (1025 W at the speed below) |
| `air_mode.speed` | 0.5 | m/s |
| `mode_switch.takeoff_energy` | 1.424 | Wh per take-off |
| `mode_switch.takeoff_time` | 5.0 | s |
| `mode_switch.landing_energy` | 1.139 | Wh per landing |
| `mode_switch.landing_time` | 4.0 | s |
| `mode_switch.transform_time` | 3.3 | s per transformation, one before take-off and one after landing. Time only: the rotors are not running |
| `mode_switch.energy_per_altitude_meter` | 0.0354 | Wh per metre of altitude gained |
| `cost_weights.w_energy` | 0.39 | Weight of the energy term (tuned) |
| `cost_weights.w_switch` | 0.20 | Weight of the mode-switch term (tuned) |
| `cost_weights.w_time` | 0.41 | Weight of the time term (tuned) |
<!-- /energy:estimated_v1 -->

With these values, one take-off plus one landing (2.563 Wh) costs as much energy as driving about 84 m. That is
why `hybrid` with `energy` flies only where the goal cannot be reached on the ground, or where the detour on the
ground is tens of metres long.

The other groups in the file:

| Group | Meaning |
|---|---|
| `step_over.*` | Driving over low steps. `heights` / `energy_wh` / `extra_time_s` form a table (linear in between) that is added once wherever the terrain rises by at least `min_rise`; going down costs nothing |
| `climb_mode.*` | Climbing over obstacles on the ground, used by `rover_climb`: height limit, energy per metre of height, speed factor |
| `air_mode.hover_power` | Total power in flight (W) |
| `ground_effect.*` | Power multiplier applied while the clearance above the surface below is at most `activation_height` |
| `vertical_motion.*` | Climb and descent energy and speeds |
| `robot.height`, `robot.ceiling_margin`, `min_flight_clearance` | Body height in flight, margin below the ceiling, minimum clearance above an obstacle. Must match the costmap layer |
| `apply_altitude_cost_to_landing`, `max_climb_angle_deg`, `idle_power.*` | Remaining switches and limits; see the comments in the file |

## Interfaces

| Direction | Name | Type | Content |
|---|---|---|---|
| in | global costmap | — | The master grid is used for collision only (INSCRIBED 253, LETHAL 254). Terrain classes come from the grid of `terrain_layer`, heights from the grid of `height_layer` |
| in | `/mode_state` (`mode_topic`) | `std_msgs/String` | While it reports a flight state the planner returns the previous path (`hold_during_flight`) |
| out | the plan (result of Nav2's `ComputePathToPose`) | `nav_msgs/Path` | See below |
| out | `mode_switch_points` | `drobot_msgs/ModeSwitchPlan` | Take-off and landing points. QoS: depth 1, transient local |

**Path.** Poses are spaced at the costmap resolution and point in the direction of travel.
`pose.position.z` is the flight altitude above the ground, and 0 on the ground. A take-off or a landing appears
as two consecutive poses at the same (x, y) with different z. Ground controllers ignore z, so keeping the ground
controller from following a flight segment on the ground is the job of `drobot_nav2_plugins` and of the flight
executor.

**Mode-switch plan.** Each flight is one `GROUND_TO_AIR` and one `AIR_TO_GROUND` point with the same `pair_id`.
`flight_altitude` is the altitude of that flight (m above the ground), `estimated_energy_cost` the energy of that
take-off or landing (Wh), and `total_flight_energy` the sum over all take-offs, landings and flight segments of
the path (Wh).

### What the flight executor must do

- Take off and land at the points in `mode_switch_points`, and fly between them at `flight_altitude`.
- Publish its state continuously on `/mode_state` as `std_msgs/String`: `GROUND`, `STOPPING` (coming to a stop at
  the take-off point), `TAKING_OFF`, `FLYING`, `LANDING`. The planner and the wrapper plugins treat the four
  states other than `GROUND` as "in flight". If no state arrives for `mode_stale_timeout` (1 s) they assume the
  robot is on the ground.
- If `max_flight_segment` is set, give the executor the same limit.

## Behaviour and limitations

- **Planning time.** The basic maps of the research repository (20 x 6 m to 27 x 17 m, 5 cm cells) were run with
  `timeout: 2.0`. Larger maps need more: the public maps (the largest is a 57 x 37 m warehouse) were run with
  8 to 12 s. It is slowest when a wall that must be flown over lies close to the goal. In one such candidate map
  a single plan took 12 to 13 s and 1.7 to 1.9 million expansions, because the heuristic does not know that at
  least one flight is unavoidable.
- **Flight altitude is not searched.** It follows from the height of the cells passed plus `flight_clearance`.
  Candidate altitudes are rounded to `air_level_step` (and pruned by `prune_air_levels`) and the distance flown
  is binned by `flight_distance_bin`; to that extent the result is approximate.
- **Length of one flight.** The example configuration limits one flight to 15 m (`max_flight_segment`). Longer
  crossings are split by landings in between.
- **Low steps.** Steps up to the heights in the `step_over` table are planned as ground travel. In simulation a
  step at the limit height (5 cm) is crossed, but the DWB controller stops several times in front of it.
- **Energy values are estimates** (see above). The energy reported in our experiments is not measured either: it
  is this model applied to the trajectory the robot actually followed.
- **Language.** Log messages, source comments and the comments in the configuration files are in Korean.
- When a plan fails, the map and the searched area at that moment can be written to `failure_dump_dir` (off by
  default).

Why the planner reads terrain from a layer and not from the master cost, and the measurements behind that
decision, are in [`COST_HEIGHT_CONTRACT.md`](COST_HEIGHT_CONTRACT.md) (Korean).

## Tests

```bash
colcon test --packages-select drobot_hybrid_planner && colcon test-result --verbose
```

| Test | What it covers |
|---|---|
| `test_energy_model` | Energy and time per mode, the step table, the cost for each objective |
| `test_state_space` | Neighbour generation, clearances, the flight-distance limit, reading terrain and heights from layers |
| `test_path_msg` | Filling in the path and its orientations, take-off and landing poses |
| `test_costmap_terrain_contract` | The cost-to-terrain contract measured against a real `InflationLayer` |
| `test_nav2_params_file` | Brings the planner up with the research repository's Nav2 parameter files (only when its `drobot_bringup` package is next to this one) |
| `test_nav2_smoke` | Runs real `planner_server` and `controller_server` with the example configuration and an 8 x 4 m prior height map crossed by a 0.5 m barricade: a ground path on the near side, a flight over the barricade with one take-off and one landing, the previous path kept during a flight, and the wrapper plugins holding during a flight and passing through on the ground. Needs only these packages and Nav2 |

## License

MIT. See `LICENSE` in the repository root.
