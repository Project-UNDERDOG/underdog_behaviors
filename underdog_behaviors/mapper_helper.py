""" Contains the mapper helper class. """

from typing import NamedTuple
import math
import numpy as np

# Define two dimensional vector and index types.
class Vector2(NamedTuple):
    """ A 2D vector. """
    x: float
    y: float
class Index2(NamedTuple):
    """ A 2D array index. """
    x: int
    y: int

class MapperHelper():
    """
    Store and update a 2D map of the area around the robot.

    Attributes:
        camera_to_map_transform (TransformStamped): The tf transform
            from the camera frame to the map frame
        camera_pos (Vector3): The position of the camera in the map frame.
        map_grid (ndarray): Where obstacles are on the map.
        map_center (Vector2): Which grid lines on the map are at the origin of the map frame.
        map_scale (float): The size of each cell on the map in meters.
        floor_level (float): The height of the floor in the map frame.
        head_level (float): The height of the highest point on the robot.
    """
    def __init__(self, map_params):
        """
        Initialize the map attributes.

        Args:
            map_params (dict): The configuration of the attributes.
        """
        self.map_grid = np.zeros((2, 2))
        self.map_center = Index2(1, 1)
        self.map_scale = map_params["map_scale"]
        self.camera_to_map_transform = None
        self.camera_pos = None
        self.floor_level = map_params["floor_level"]
        self.head_level = map_params["head_level"]

    def update_map(self, points):
        """
        Update the map with a list of points.

        Args:
            points (list<Point>): The locations of points on surfaces in the world.
        """
        # Find out which points the robot might collide with.
        points_at_robot_level = []
        for point in points:
            if self.floor_level <= point <= self.head_level:
                points_at_robot_level.append(point)

        # Expand the map to fit the camera and all the points.
        self.expand_map(points_at_robot_level)

        # Empty the map grid cells on a line segment between the camera and a point.
        for point in points_at_robot_level:
            self.clear_sight_line(point)

        # Fill in grid cells with points in them.
        for point in points_at_robot_level:
            index = self.project_to_grid(point)
            self.map_grid[index.x, index.y] = 100

    def project_to_grid(self, point):
        """
        Project a point in 3D space onto the map grid.

        Args:
            point (Point | Vector2): The point to project.
        
        Returns:
            A Index2 representing which cell on the grid the point projects to.
        """
        x = (point.x // self.map_scale) + self.map_center.x
        y = (point.y // self.map_scale) + self.map_center.y
        return Index2(x, y)

    def expand_map(self, points):
        """
        Expand the map to fit the camera and a set of points.

        Args:
            points (list<Point>): The points that need to fit on the map.
        """
        # Find the bounds of the grid.
        map_shape = self.map_grid.shape
        map_min = Index2(
            -self.map_center.x,
            -self.map_center.y
        )
        map_max = Index2(
            map_shape[0] - self.map_center.x,
            map_shape[1] - self.map_center.y
        )

        # Find out how much to pad to the map.
        pad_plus = Index2(0, 0)
        pad_minus = Index2(0, 0)

        # For each point and the camera position:
        for point in points + [self.camera_pos]:
            # Find where it is on the map grid.
            map_index = self.project_to_grid(point)

            # If it's outside of the map, remember by how much
            # if there hasn't been a point that far out yet.
            if map_index.x > map_max.x:
                pad_plus.x = max(map_index.x - map_max.x, pad_plus.x)
            if map_index.y > map_max.y:
                pad_plus.y = max(map_index.y - map_max.y, pad_plus.y)
            if map_index.x < map_min.x:
                pad_minus.x = max(map_min.x - map_index.x, pad_minus.x)
            if map_index.y < map_min.y:
                pad_minus.y = max(map_min.y - map_index.y, pad_minus.y)

        # Pad the map accordingly.
        self.map_grid = np.pad(
            self.map_grid,
            pad_width=((pad_plus.x, pad_minus.x), (pad_plus.y, pad_minus.y)),
            mode='constant', constant_values=-1
        )

    def clear_sight_line(self, point):
        """
        Empty the map grid cells on a line segment between the camera and a point.

        Args:
            point (Point): A point on the map where everything
            between it and the camera is open space.
        """
        # Find the vector pointing from the camera to the point,
        # with a magnitude of the size of each map cell, projected onto the map plane.
        camera_to_point = Vector2(
            point.x - self.camera_pos.x,
            point.y - self.camera_pos.y
        )
        magnitude = math.sqrt(camera_to_point.x ** 2, camera_to_point.y ** 2)
        scale = self.map_scale / magnitude
        step = Vector2(camera_to_point.x * scale, camera_to_point.y * scale)

        # At points evenly spaced one cell apart from the camera to the point:
        for i in range(magnitude):
            # Mark the cell it's in as empty.
            index = self.project_to_grid(
                Vector2(
                    self.camera_pos.x + step.x * i,
                    self.camera_pos.y + step.y * i
                )
            )
            self.map_grid[index.x, index.y] = 0
