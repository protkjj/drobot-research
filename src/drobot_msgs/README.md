# drobot_msgs

Message types for "where to take off and where to land", published by
[`drobot_hybrid_planner`](../drobot_hybrid_planner).

| Message | What it is |
|---|---|
| `drobot_msgs/ModeSwitchPoint` | One switch point: position, direction (`GROUND_TO_AIR` or `AIR_TO_GROUND`), flight altitude, estimated energy of that switch, pair number |
| `drobot_msgs/ModeSwitchPlan` | The switch points of one path, in path order, and the estimated energy of all its flights |

The planner publishes a `ModeSwitchPlan` on the `mode_switch_points` topic every time it plans (depth 1, transient
local). One flight is a `GROUND_TO_AIR` and an `AIR_TO_GROUND` point with the same `pair_id`. A path without
flights has an empty list.

| Field (`ModeSwitchPoint`) | Unit | Meaning |
|---|---|---|
| `header` | — | Time and frame (the frame of the global costmap) |
| `position` | m | Where the switch happens (z is published as 0) |
| `switch_type` | — | `GROUND_TO_AIR = 0`, `AIR_TO_GROUND = 1` |
| `flight_altitude` | m | Altitude of that flight, above the ground |
| `estimated_energy_cost` | Wh | Estimated energy of that take-off or landing |
| `pair_id` | — | Pairs a take-off with its landing |

`ModeSwitchPlan.total_flight_energy` (Wh) is the estimated energy of all take-offs, landings and flight segments
of the path.

The energies come from the planner's energy model. They are not measurements.

## License

MIT. See `LICENSE` in the repository root.
