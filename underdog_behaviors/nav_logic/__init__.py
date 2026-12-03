"""
all the logic for the navigation subsystem. here because being divorced from ros constructs
allows for easier testing.
"""

from . import a_star, splines, types

from nav_msgs.msg import OccupancyGrid
import numpy as np
from .types import Point2dMap, CellPos, CmdVel, TrajectoryPoint

def plan_trajectory(current_pos: Point2dMap, current_vel: CmdVel, target_pos: Point2dMap, map: OccupancyGrid, params: dict) -> list[TrajectoryPoint]:
    """
    plan a trajectory from the current point to the target point, given the map.
    returns a list of poses that represent the trajectory.
    expected params:
        robot_radius: float, the radius of the robot in meters
        wall_prox_weight: float, extra cost for being near walls, m/m
    """
    # rough algorithm, inspired by https://link.springer.com/content/pdf/10.1007/978-3-642-23321-0_3.pdf:
    # 1. do an A* search on the grid, with some weight for cells close to obstacles
    # 2. simplify the path by removing waypoints that are in a straight line.
    # 2a. consider also removing waypoints with no obstacles between them (could give up wall-hugging tho)
    # 3. generate catmull-rom splines between the waypoints. this gives c1/velocity continuity.
    # 3a. make sure the spline doesn't come too close to obstacles. do _something_ if it does.
    # 4. figure out time scaling.
    # 4a. convert spline to robot frame/polar coordinates, since our velocity constraints are relative to robot orientation
    # 4b. run spline through toppra path parameterizer. inputs are sampled points along the spline, outputs are time-scaled points.
    # 5. return the time-scaled points as a list of poses and ideal CmdVels.
    pass

def follow_trajectory(trajectory: list[TrajectoryPoint], current_pos: Point2dMap, params: dict) -> CmdVel:
    """
    given a trajectory and the current pose, return the velocity that best follows the trajectory.
    expected params:
    <TODO>
    """
    pass