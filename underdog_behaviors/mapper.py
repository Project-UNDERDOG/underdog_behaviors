""" Contains the mapper node. """

from typing import NamedTuple
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from ament_index_python.packages import get_package_share_directory
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud
from nav_msgs.msg import OccupancyGrid
from .mapper_helper import MapperHelper

# Define two dimensional vector and index types.
class Vector2(NamedTuple):
    """ A 2D vector. """
    x: float
    y: float
class Index2(NamedTuple):
    """ A 2D array index. """
    i: int
    j: int

class Mapper(Node):
    """
    Store, update, and publish a 2D map of the area around the robot.

    Attributes:
        helper (MapperHelper): The state of the map.
        unprocessed_point_cloud (PointCloud2 | None):
            The latest point cloud reading from the ZED SDK, None if already processed.
    """
    def __init__(self, map_params):
        """
        Initialize the map, tf2 buffer & listener, subscriber, and publisher.
        """
        super().__init__("mapper")

        # Initialize the helper
        self.helper = MapperHelper(map_params)

        # Subscribe to latest point cloud of camera data.
        self.unprocessed_point_cloud = None
        self.create_subscription(
            PointCloud2, "zed/zed_node/point_cloud/cloud_registered", self.read_point_cloud, 10
        )

        # Initialize the transform buffer and listener.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Initialize the temporary point cloud publisher for debugging.
        self.temp_point_cloud_pub = self.create_publisher(
            PointCloud2, "transformed_point_cloud", 10
        )

        # Initialize the map publisher.
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )
        self.map_publisher = self.create_publisher(OccupancyGrid, "map", map_qos)

        # Initialize the timer.
        self.timer = self.create_timer(0.5, self.run_loop)

    def read_point_cloud(self, msg):
        """
        Take in a PointCloud store it to be processed.
        """
        # Save the point cloud.
        self.unprocessed_point_cloud = msg

        # Find the transformation from the point cloud to the map frame.
        self.helper.camera_to_map_transform = self.tf_buffer.lookup_transform(
            "map",
            msg.header.frame_id,
            rclpy.time.Time()
        )

        # Calculate the position of the camera in the map frame.
        self.helper.camera_pos = self.helper.camera_to_map_transform.transform.translation

    def run_loop(self):
        """
        Extract a list of Points from the latest point cloud if it hasn't been processed yet.
        Publish the Points as a PointCloud.
        """
        # If there is no point cloud to process, don't update the map.
        if self.unprocessed_point_cloud is None:
            return

        # Transform the unprocessed point cloud to the map frame.
        transformed_cloud = do_transform_cloud(
            self.unprocessed_point_cloud,
            self.helper.camera_to_map_transform
        )
        self.unprocessed_point_cloud = None

        # Publish the transformed point cloud to validate the transformation.
        self.temp_point_cloud_pub.publish(transformed_cloud)

        # Read the points from the message
        points = point_cloud2.read_points_list(
            transformed_cloud,
            field_names=("x", "y", "z"),
            skip_nans=True
        )

        # Update and publish the map.
        self.helper.update_map(points)
        map_msg = OccupancyGrid()
        map_msg.header.stamp = self.get_clock().now().to_msg()
        map_msg.header.frame_id = 'map'
        map_msg.info.resolution = self.helper.map_scale
        height, width = self.helper.map_grid.shape
        map_msg.info.width = width
        map_msg.info.height = height
        map_msg.info.origin.position.x = -self.helper.map_center.j * self.helper.map_scale
        map_msg.info.origin.position.y = -self.helper.map_center.i * self.helper.map_scale
        map_msg.info.origin.orientation.w = 1.0
        map_msg.data = self.helper.map_grid.astype(int).flatten().tolist()
        self.map_publisher.publish(map_msg)

def main():
    """
    Run the mapper node.
    """
    share_dir = get_package_share_directory('underdog_behaviors')
    config_path = share_dir + '/config/map_config.yaml'
    with open(config_path, "r", encoding="utf-8") as file:
        map_params = yaml.safe_load(file)

    rclpy.init()
    mapper_node = Mapper(map_params)
    rclpy.spin(mapper_node)
    mapper_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
