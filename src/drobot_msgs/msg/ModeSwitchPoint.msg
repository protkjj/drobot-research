# A single mode-switch point.
# Produced by the planner (drobot_hybrid_planner), consumed by the node that executes the flight.

# Stamp and frame (the frame of the global costmap, usually "map")
std_msgs/Header header

# Where the switch happens. x and y are in the header frame; z is published as 0
geometry_msgs/Point position

# Direction of the switch
uint8 GROUND_TO_AIR=0
uint8 AIR_TO_GROUND=1
uint8 switch_type

# Altitude of the flight, in metres above the ground:
# the height of the cells passed + the planner's flight_clearance (0.8 m by default)
float64 flight_altitude

# Estimated energy of this switch (Wh), from the planner's energy model.
# Can be compared with the remaining battery to decide whether to fly
float64 estimated_energy_cost

# Pairs a take-off with its landing:
# a GROUND_TO_AIR and an AIR_TO_GROUND with the same pair_id are one flight
uint32 pair_id
