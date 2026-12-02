# The mode-switch plan of one path.
# Published by the planner every time it plans (the path itself is returned as the Nav2 plan).
# Topic: mode_switch_points

std_msgs/Header header

# Switch points in path order
ModeSwitchPoint[] switch_points

# Estimated energy of all take-offs, landings and flight segments (Wh).
# Can be used to check in one go whether the battery covers the flights of the path
float64 total_flight_energy
