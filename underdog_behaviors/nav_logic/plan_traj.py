"""
Plan a smooth trajectory from a start point to a goal point, avoiding obstacles on a map.
"""

from dataclasses import dataclass
from nav_msgs.msg import OccupancyGrid
import numpy as np
from toppra.interpolator import AbstractGeometricPath

from .types import Point2dMap, Point2dPolar
from .a_star import a_star_search
from .splines import simplify_path, generate_catmull_rom_spline
from .retiming import spline_to_polar, retime_spline
from ..occupancy_field import OccupancyField

@dataclass
class Trajectory:
    """
    Class for holding the data of a planned trajectory, including a few helper functions
    """
    traj_toppra: AbstractGeometricPath # toppra trajectory, with time scaling
    spline_points: list[Point2dMap] # trajectory in cartesian coordinates, unscaled
    polar_points: list[Point2dPolar] # trajectory in polar coordinates, unscaled
    theta_initial: float # initial orientation of the robot, in radians

    def closest_point_to(self, point: Point2dMap) -> tuple[Point2dMap, float]:
        """
        given a point in map space, find the closest point on the trajectory and the distance to it.
        """
        min_dist = float('inf')
        closest_point = None
        for p in self.spline_points:
            dist = ((p[0] - point[0])**2 + (p[1] - point[1])**2)**0.5
            if dist < min_dist:
                min_dist = dist
                closest_point = p
        if closest_point is None:
            raise ValueError("Trajectory has no points.")
        return closest_point, min_dist

    def closest_point_index_to(self, point: Point2dMap) -> int:
        """
        given a point in map space, find the index of the closest point on the trajectory.
        """
        min_dist = float('inf')
        closest_index = -1
        for i, p in enumerate(self.spline_points):
            dist = ((p[0] - point[0])**2 + (p[1] - point[1])**2)**0.5
            if dist < min_dist:
                min_dist = dist
                closest_index = i
        if closest_index == -1:
            raise ValueError("Trajectory has no points.")
        return closest_index

    def _wrap_angle(self, angle: float) -> float:
        """
        wrap an angle to [-pi, pi]
        """
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle

    def expected_time_at_point(self, point: Point2dMap) -> float:
        """
        given a point in the trajectory (in map space), find the expected time at which the robot will reach that point.
        """
        closest_point, _ = self.closest_point_to(point)
        # get that point in polar
        closest_point_index = self.spline_points.index(closest_point)
        closest_point_polar = self.polar_points[closest_point_index]

        # find that point in the toppra trajectory
        # binary search for the closest point in the toppra trajectory
        t = 0.0
        t_min = 0.0
        t_max = self.traj_toppra.duration
        best_dist = float('inf')
        best_t = 0.0
        while t_max - t_min > 1e-3:
            t = (t_min + t_max) / 2
            pos = self.traj_toppra(t)
            dist = ((pos[0] - closest_point_polar[0])**2 + (pos[1] - closest_point_polar[1])**2)**0.5
            if dist < best_dist:
                best_dist = dist
                best_t = t
            if pos[0] < closest_point_polar[0]:
                t_min = t
            else:
                t_max = t
        return best_t

    def polar_to_map(self, point: Point2dPolar) -> Point2dMap:
        """
        Convert from summed polar to map coords.
        """
        # find the point in polar_points
        point = (point[0], self._wrap_angle(point[1]))
        min_dist = float('inf')
        closest_idx = 0
        for i, p in enumerate(self.polar_points):
            dist = ((p[0] - point[0])**2 + (p[1] - point[1])**2)**0.5
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        if min_dist > 0.1:
            print(f"Warning: point {point} is far from the trajectory, closest point is {self.polar_points[closest_idx]} with distance {min_dist}")
        return self.spline_points[closest_idx]

def plan_trajectory(current_pos: Point2dMap, target_pos: Point2dMap, map: OccupancyGrid, params: dict) -> tuple[Trajectory, dict]:
    """
    plan a trajectory from the current point to the target point, given the map.
    returns a list of poses that represent the trajectory.
    expected params:
        robot_radius: float, the radius of the robot in meters
        wall_prox_weight: float, extra cost for being within robot_radius of a wall. higher means more conservative path.
        path_simplification_epsilon: float, epsilon for the Ramer-Douglas-Peucker algorithm. higher means more simplified path.
        spline_num_points: int, the number of points to generate along each sub-spline. higher means smoother path.
        max_gap_between_points: float, the maximum distance between points in the spline. gaps will be filled in with linear interpolation.
        max_linear_vel: float, the maximum linear velocity of the robot in m/s
        max_angular_vel: float, the maximum angular velocity of the robot in rad/s
        max_linear_acceleration: float, the maximum linear acceleration of the robot in m/s^2
        max_angular_acceleration: float, the maximum angular acceleration of the robot in rad/s^2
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
    print(f"Built occupancy field")
    path = a_star_search(current_pos, target_pos, map, ofield, params)
    print(f"Computed A* path")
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
    print(f"Simplified path")
    # if there's too long of a gap between points (can happen w/ simplification), interpolate more points linearly
    for i in range(len(spline_points) - 1):
        p1 = spline_points[i]
        p2 = spline_points[i + 1]
        dist = ((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)**0.5
        if dist > params['max_gap_between_points']:
            num_extra_points = int(dist / (params['max_gap_between_points'])) - 1
            print(f"Adding {num_extra_points} extra points between {p1} and {p2} due to gap of {dist:.3f}m")
            for j in range(1, num_extra_points + 1):
                new_point = (
                    p1[0] + (p2[0] - p1[0]) * j / (num_extra_points + 1),
                    p1[1] + (p2[1] - p1[1]) * j / (num_extra_points + 1)
                )
                spline_points.insert(i + j, new_point)
    polar_points = spline_to_polar(spline_points)
    print(f"Retiming path...")
    traj_toppra = retime_spline(polar_points, params['max_linear_vel'], params['max_angular_vel'], params['max_linear_acceleration'], params['max_angular_acceleration'])
    debug = {
        'path': path,
        'simplified_path': simplified_path if len(path) >= 4 else None,
        'spline_points': spline_points,
        'polar_points': polar_points,
    }
    traj = Trajectory(
        traj_toppra=traj_toppra,
        spline_points=spline_points,
        polar_points=polar_points,
        theta_initial=polar_points[0][1]
    )
    print(f"Retimed path.")
    return traj, debug
