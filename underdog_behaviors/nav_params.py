# params defined here for nav_logic.follow_trajectory and nav_logic.plan_trajectory
# this is temporary, ros params will happen at some point

params = {
    # planning:
    "robot_radius": float, # the radius of the robot in meters
    "wall_prox_weight": float, # extra cost for being within robot_radius of a wall. higher means more conservative path.
    "path_simplification_epsilon": float, # epsilon for the Ramer-Douglas-Peucker algorithm. higher means more simplified path.
    "spline_num_points": int, # the number of points to generate along each sub-spline. higher means smoother path.
    "max_linear_vel": float, # the maximum linear velocity of the robot in m/s
    "max_angular_vel": float, # the maximum angular velocity of the robot in rad/s
    "max_acceleration": float, # the maximum acceleration of the robot in m/s^2
    # following:
    "k_x": float, # Kanayama controller gain for x error. units: 1/s (to produce m/s when multiplied by p_e[0])
    "k_y": float, # Kanayama controller gain for y error. units: 1/s
    "k_theta": float, # Kanayama controller gain for theta error. units: 1/s
}