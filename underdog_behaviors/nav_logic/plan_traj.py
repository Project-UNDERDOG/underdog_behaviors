from nav_msgs.msg import OccupancyGrid
from toppra.interpolator import AbstractGeometricPath

from .types import Point2dMap, CmdVel
from .a_star import a_star_search
from .splines import simplify_path, generate_catmull_rom_spline
from .retiming import spline_to_polar, retime_spline
from ..occupancy_field import OccupancyField

def plan_trajectory(current_pos: Point2dMap, current_vel: CmdVel, target_pos: Point2dMap, map: OccupancyGrid, params: dict) -> tuple[AbstractGeometricPath, dict]:
    """
    plan a trajectory from the current point to the target point, given the map.
    returns a list of poses that represent the trajectory.
    expected params:
        robot_radius: float, the radius of the robot in meters
        wall_prox_weight: float, extra cost for being within robot_radius of a wall. higher means more conservative path.
        path_simplification_epsilon: float, epsilon for the Ramer-Douglas-Peucker algorithm. higher means more simplified path.
        spline_num_points: int, the number of points to generate along each sub-spline. higher means smoother path.
        max_linear_vel: float, the maximum linear velocity of the robot in m/s
        max_angular_vel: float, the maximum angular velocity of the robot in rad/s
        max_acceleration: float, the maximum acceleration of the robot in m/s^2
    NOTE: current_vel is not supported at the moment.
    returns a tuple of (trajectory, debug), where trajectory is a toppra AbstractGeometricPath object, and debug is a dictionary containing the intermediate results of the planning process.
    debug dictionary contains:
    path: list of Point2dMap, the raw path from A* search
    simplified_path (maybe): list of Point2dMap, the simplified path after Ramer-Douglas-Peucker algorithm
    spline_points: list of Point2dMap, the points along the Catmull-Rom spline generated from the simplified path
    polar_points: list of Point2dPolar, the points along the spline in polar coordinates
    """
    # rough algorithm, inspired by https://link.springer.com/content/pdf/10.1007/978-3-642-23321-0_3.pdf:
    # 1. do an A* search on the grid, with some weight for cells close to obstacles
    # 2. simplify the path using the Ramer-Douglas-Peucker algorithm.
    # 3. generate catmull-rom splines between the waypoints. this gives c1/velocity continuity.
    # 3a. make sure the spline doesn't come too close to obstacles. do _something_ if it does.
    # 4. figure out time scaling:
    # 4a. convert spline to robot frame/polar coordinates, since our velocity constraints are relative to robot orientation
    # 4b. run spline through toppra path parameterizer. inputs are sampled points along the spline, outputs are time-scaled points.
    ofield = OccupancyField(map)
    path = a_star_search(current_pos, target_pos, map, ofield, params)
    if path is None:
        raise ValueError("No path found from current position to target position.")
    if len(path) >= 4:
        # spline requires at least 4 points to generate a smooth curve, so we only do it if we have enough points.
        simplified_path = simplify_path(path, epsilon=params['path_simplification_epsilon'])
        if len(simplified_path) >= 4:
            spline_points = generate_catmull_rom_spline(simplified_path, num_points=params['spline_num_points'])
        else:
            spline_points = simplified_path
    else:
        spline_points = path
    polar_points = spline_to_polar(spline_points)
    traj = retime_spline(polar_points, params['max_linear_vel'], params['max_angular_vel'], params['max_acceleration'])
    debug = {
        'path': path,
        'simplified_path': simplified_path if len(path) >= 4 else None,
        'spline_points': spline_points,
        'polar_points': polar_points,
    }
    return traj, debug
