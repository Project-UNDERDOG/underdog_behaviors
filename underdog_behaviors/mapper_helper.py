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
    i: int
    j: int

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
        max_depth (float): The maximum distance from the camera that valid obstacles can be.
        camera_height (float): The height of the camera in the map frame.
        re_mark_fraction (float): The fraction of the difference between a cell's value
            and the value it's updated with that the cell's value changes by when re-marked.
        pad_buffer (float): The distance from the furthest out marked cells
            to the edge of the map grid in cells.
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
        self.max_depth = map_params["max_depth"]
        self.camera_height = map_params["camera_height"]
        self.re_mark_fraction = map_params["re_mark_fraction"]
        self.pad_buffer = int(map_params["pad_buffer"] / self.map_scale)

    def update_map(self, points):
        """
        Update the map with a list of points.

        Args:
            points (list<Point>): The locations of points on surfaces in the world.
        """
        # Find out which points the robot might collide with.
        depths = [
            math.sqrt((point.x - self.camera_pos.x) ** 2
                   + (point.y - self.camera_pos.y) ** 2)
            for point in points
        ]
        points_at_robot_level = []
        depths_at_robot_level = []
        for point, depth in zip(points, depths):
            if(self.floor_level <= point.z <= self.head_level
                and depth <= self.max_depth
            ):
                points_at_robot_level.append(point)
                depths_at_robot_level.append(depth)

        # Expand the map to fit the camera and all the points.
        self.expand_map(points_at_robot_level)

        # Empty the map grid cells on a line segment between the camera and a point.
        for point, depth in zip(points_at_robot_level, depths_at_robot_level):
            self.clear_sight_line(point, depth)

        # Fill in grid cells with points in them.
        for point in points_at_robot_level:
            index = self.project_to_grid(point)
            self.mark_obstacle(index)

    def project_to_grid(self, point):
        """
        Project a point in 3D space onto the map grid.

        Args:
            point (Point | Vector2): The point to project.
        
        Returns:
            A Index2 representing which cell on the grid the point projects to.
        """
        j = (point.x // self.map_scale) + self.map_center.j
        i = (point.y // self.map_scale) + self.map_center.i
        return Index2(int(i), int(j))

    def expand_map(self, points):
        """
        Expand the map to fit the camera and a set of points.

        Args:
            points (list<Point>): The points that need to fit on the map.
        """
        # Find the bounds of the grid.
        map_shape = self.map_grid.shape

        # Find out how much to pad to the map.
        pad_plus_j = 0
        pad_plus_i = 0
        pad_minus_j = 0
        pad_minus_i = 0

        # For each point and the camera position:
        for point in points + [self.camera_pos]:
            # Find where it is on the map grid.
            map_index = self.project_to_grid(point)

            # If it's outside of the map, remember by how much
            # if there hasn't been a point that far out yet.
            if map_index.j + self.pad_buffer >= map_shape[1]:
                pad_plus_j = max(map_index.j + self.pad_buffer - map_shape[1] + 1, pad_plus_j)
            if map_index.i + self.pad_buffer >= map_shape[0]:
                pad_plus_i = max(map_index.i + self.pad_buffer - map_shape[0] + 1, pad_plus_i)
            if map_index.j - self.pad_buffer < 0:
                pad_minus_j = max(-map_index.j + self.pad_buffer, pad_minus_j)
            if map_index.i - self.pad_buffer < 0:
                pad_minus_i = max(-map_index.i + self.pad_buffer, pad_minus_i)

        # Pad the map accordingly.
        self.map_grid = np.pad(
            self.map_grid,
            pad_width=(
                (int(pad_minus_i), int(pad_plus_i)),
                (int(pad_minus_j), int(pad_plus_j))),
            mode='constant', constant_values=-1
        )

        # Reset the map center.
        self.map_center = Index2(
            self.map_center.i + pad_minus_i,
            self.map_center.j + pad_minus_j
        )

    def clear_sight_line(self, point, distance):
        """
        Empty the map grid cells on a line segment between the camera and a point.

        Args:
            point (Point): A point on the map where everything
            between it and the camera is open space.
            distance (float): The distance from the camera to the point.
        """
        # Find the vector pointing from the camera to the point,
        # with a magnitude of the size of each map cell, projected onto the map plane.
        camera_to_point = Vector2(
            point.x - self.camera_pos.x,
            point.y - self.camera_pos.y
        )
        scale = self.map_scale / distance
        step = Vector2(camera_to_point.x * scale, camera_to_point.y * scale)

        # At points evenly spaced one cell apart from the camera to the point:
        for i in range(int(distance / self.map_scale) - 1):
            # Mark the cell it's in as empty.
            index = self.project_to_grid(
                Vector2(
                    self.camera_pos.x + step.x * i,
                    self.camera_pos.y + step.y * i
                )
            )
            self.mark_empty(index)

    def set_camera_to_map_transform(self, transform):
        """
        Set the camera to map transform and clamp it.

        Args:
            transform (TransformStamped): The unclamped camera to map transform.
        """
        self.camera_to_map_transform = transform
        self.camera_to_map_transform.transform.translation.z = self.camera_height

    def mark_obstacle(self, cell):
        """
        Mark a cell in the map grid as containing an obstacle.

        Args:
            cell (Index2): The cell to mark.
        """
        # If the cell has never been marked, set its value to 100.
        if self.map_grid[cell.i, cell.j] < 0:
            self.map_grid[cell.i, cell.j] = 100

        # Otherwise, decrease the difference between its value and 100 by a fraction of itself.
        else:
            difference = (100 - self.map_grid[cell.i, cell.j])
            self.map_grid[cell.i, cell.j] += math.ceil(difference * self.re_mark_fraction)
            self.map_grid[cell.i, cell.j] = min(
                self.map_grid[cell.i, cell.j], 100
            )

    def mark_empty(self, cell):
        """
        Mark a cell in the map grid as not containing any obstacles.

        Args:
            cell (Index2): The cell to mark.
        """
        # If the cell has never been marked, set its value to 0.
        if self.map_grid[cell.i, cell.j] < 0:
            self.map_grid[cell.i, cell.j] = 0

        # Otherwise, decrease the difference between its value and 0 by a fraction of itself.
        else:
            self.map_grid[cell.i, cell.j] -= math.ceil(
                self.map_grid[cell.i, cell.j] * self.re_mark_fraction)
            self.map_grid[cell.i, cell.j] = max(
                self.map_grid[cell.i, cell.j], 0
            )
