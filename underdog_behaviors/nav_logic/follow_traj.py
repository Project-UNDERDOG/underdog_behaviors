from .plan_traj import Trajectory
from .types import Posture, CmdVel

import numpy as np

def follow_trajectory(traj: Trajectory, current_posture: Posture, params: dict) -> CmdVel:
    """
    given a trajectory and the current state, return the velocity that best follows the trajectory.
    current_posture is in the map frame.
    expected params:
        k_x: float, Kanayama controller gain for x error. units: 1/s (to produce m/s when multiplied by p_e[0])
        k_y: float, Kanayama controller gain for y error. units: 1/s
        k_theta: float, Kanayama controller gain for theta error. units: 1/s
    """
    # Kanayama controller (https://ieeexplore.ieee.org/document/126006)
    # given a current posture (x, y, theta), reference posture, and reference velocity, finds the velocity that follows the trajectory.

    closest_point, path_error = traj.closest_point_to((current_posture[0], current_posture[1]))
    expected_time = traj.expected_time_at_point(closest_point)
    reference_vel = traj.traj_toppra(expected_time, 1)  # get the velocity at the expected time
    reference_posture: Posture = (closest_point[0], closest_point[1], traj.traj_toppra(expected_time, 0)[1])  # get the posture at the expected time

    # variable naming below this point is based on the paper and uses numpy types so math operations can be done easily

    # compute error posture
    # error posture is the difference between the current posture and the reference posture, in the reference frame of the current posture
    # (see Fig. 2 in the paper)
    p_r = np.array(reference_posture)
    p_c = np.array(current_posture)
    T_e = np.array([[np.cos(p_c[2]), np.sin(p_c[2]), 0],
                    [-np.sin(p_c[2]), np.cos(p_c[2]), 0],
                    [0, 0, 1]])
    p_e = T_e @ (p_r - p_c) # error posture in the current frame
    # if there's no error, this is zero, if the goal is ahead of us, p_e[0] is positive, if not, its negative, etc.
    print(f"p_e: {p_e}, reference_vel: {reference_vel}")
    # equation 8 in the paper gives the control law, which provides CmdVel given p_e and q_r:
    v = reference_vel[0] * np.cos(p_e[2]) + params['k_x'] * p_e[0]
    w = reference_vel[1] + reference_vel[0] * (params['k_y'] * p_e[1] + params['k_theta'] * np.sin(p_e[2]))

    return (v, w)

