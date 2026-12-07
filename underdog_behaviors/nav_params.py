# params defined here for nav_logic.follow_trajectory and nav_logic.plan_trajectory
# this is temporary, ros params will happen at some point
from math import sqrt
params = {
    # planning:
    "robot_radius": 0.1, # the radius of the robot in meters
    "wall_prox_weight": 8.0, # extra cost for being within robot_radius of a wall. higher means more conservative path.
    "path_simplification_epsilon": 0.05, # epsilon for the Ramer-Douglas-Peucker algorithm. higher means more simplified path.
    "spline_num_points": 20, # the number of points to generate along each sub-spline. higher means smoother path.
    "max_linear_vel": 0.18, # the maximum linear velocity of the robot in m/s
    "max_angular_vel": 1.0, # the maximum angular velocity of the robot in rad/s
    "max_acceleration": 0.1, # the maximum acceleration of the robot in m/s^2
    # following:
    "k_x": 0.2, # Kanayama controller gain for x error. units: 1/s (to produce m/s when multiplied by p_e[0])
    "k_y": 0.4, # Kanayama controller gain for y error. units: 1/s
    "k_theta": 2*sqrt(0.4), # Theta gain, set to 2*sqrt(k_y), this apparently provides critical damping
}