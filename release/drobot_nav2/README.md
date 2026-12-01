<!-- This file becomes the README of the exported repository (drobot_nav2). Its links are relative to that repository's root. -->
# drobot_nav2

Nav2 plugins for a robot that can both drive and fly. The planner plans the ground and air parts of a route in one
search, the costmap layers give it a 2.5D map, and the wrapper plugins keep Nav2's ground side quiet while the
robot is in the air.

| Package | What it is |
|---|---|
| [`drobot_hybrid_planner`](drobot_hybrid_planner) | Global planner plugin: energy-aware A\* over ground and air modes. **Start here** |
| [`drobot_costmap_2_5d`](drobot_costmap_2_5d) | Costmap layers: terrain classes and real heights from a point cloud, a LiDAR scan and a prior height map |
| [`drobot_nav2_plugins`](drobot_nav2_plugins) | Controller and progress-checker wrappers that hold during flight |
| [`drobot_msgs`](drobot_msgs) | `ModeSwitchPlan`: where to take off and where to land |

**Status.** Tested with ROS 2 Jazzy and Nav2 1.3.11 on Ubuntu 24.04, in simulation only (Gazebo Harmonic). The
energy coefficients are estimates, not measurements. The node that actually executes take-off, flight and landing
is not part of these packages; the planner README describes the contract it must follow.

## Quick start

```bash
cd ~/ws/src
git clone https://github.com/protkjj/drobot_nav2.git
cd ~/ws
rosdep install --from-paths src/drobot_nav2 --ignore-src -r -y
colcon build
source install/setup.bash
```

Then add the planner, the two costmap layers and the two wrapper plugins to your Nav2 parameters as described in
[`drobot_hybrid_planner/README.md`](drobot_hybrid_planner/README.md#configuration).

## Where this comes from

The packages are developed in the research repository
[drobot-research](https://github.com/protkjj/drobot-research), together with the simulation, the experiments and
the rest of the robot's software, and are exported from there. This repository is not edited by hand: please open
issues here, and expect fixes to arrive with the next export.

## License

MIT. See [`LICENSE`](LICENSE).
