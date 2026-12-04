"""
all the logic for the navigation subsystem. here because being divorced from ros constructs
allows for easier testing.
"""

from . import a_star, splines, types

from .plan_traj import plan_trajectory


def follow_trajectory(traj: AbstractGeometricPath, current_pos: Point2dMap, current_vel: CmdVel, params: dict) -> CmdVel:
    """
    given a trajectory and the current state, return the velocity that best follows the trajectory.
    expected params:
    <TODO>
    """
    pass