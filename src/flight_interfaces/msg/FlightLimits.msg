# Limits for one mission. They may only be stricter than the vehicle's.
# A speed or radius of 0 means "use the vehicle's".
float32 max_horizontal_speed    # m/s
float32 max_climb_speed         # m/s
float32 max_descent_speed       # m/s
float32 max_yaw_rate            # rad/s
float32 max_radius              # m from the start point
bool set_heights                # false: use the vehicle's two heights
float32 min_height              # m above the start point
float32 max_height              # m above the start point
