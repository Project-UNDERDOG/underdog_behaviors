import rclpy
from rclpy.node import Node

import numpy as np

from std_msgs.msg import Header
from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion, TransformStamped, Vector3
import tf2_geometry_msgs
from underdog_interfaces.msg import Gesture
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from scipy.spatial.transform import Rotation
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from rclpy.time import Time
from rclpy.duration import Duration

class OrchestratorNode(Node):
    """This node is responsible for handle interfacing between the gesture recognition node and the path planning node.
    If we implemented additional behaviors this node would be responsible for calling the correct node/action"""
    def __init__(self):
        super().__init__('orchestrator_node')
        print("Started")

        self.gesture_subscriber = self.create_subscription(Gesture, "/gesture", self.gesture_callback, 10)
        self.goal_pose_publisher = self.create_publisher(PoseStamped, "goal_pose", 10)

        self.tf_static_broadcaster = StaticTransformBroadcaster(self)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.tf_publish_timer = self.create_timer(2, self.publish_static_transform) # wait to publish to let buffer fill
        

    def publish_static_transform(self):
        """This function establishes a static transform between the neato's odom frame and the map frame.
        We known the transform between the neato baselink and the camera baselink by taking measurements of our system. 
        Additionally the transform between the zed_odom and map frame is published on tf. We find the odom to map transform
        by running a pose starting at 0 position and rotation and and moving it to map frame through the known transforms"""
        self.tf_publish_timer.cancel() # only run this once

        # Tracks the transform to odom from whatever frame this is in
        odom_origin = Pose()

        # Defines the translation and rotation from neato baselink to zed baselink
        t = np.array([
            0.075,
            0,
            0.135,
        ])
        q = np.array([
            0,
            -0.1088669,
            0,
            0.9940563,
        ])

        # At t=0 baselink=odom so we can use the difference between baselinks to set the relationship of odometry
        odom_to_zed_odom = TransformStamped()
        odom_to_zed_odom.header.stamp = self.get_clock().now().to_msg()
        odom_to_zed_odom.header.frame_id = 'odom'
        odom_to_zed_odom.child_frame_id = 'zed_odom'

        # We have to invert the translation we measure to be in the correct basis
        rot = Rotation.from_quat(q)
        rot_inv = rot.inv()
        t_inv = -rot_inv.apply(t)
        q_inv = rot_inv.as_quat()

        odom_to_zed_odom.transform.translation.x, odom_to_zed_odom.transform.translation.y, odom_to_zed_odom.transform.translation.z = (
            t_inv
        )
        odom_to_zed_odom.transform.rotation.x, odom_to_zed_odom.transform.rotation.y, odom_to_zed_odom.transform.rotation.z, odom_to_zed_odom.transform.rotation.w = (
            q_inv
        )

        # Transform the odom origin to zed_odom
        odom_origin_in_zed_odom = tf2_geometry_msgs.do_transform_pose(odom_origin, odom_to_zed_odom)

        # Get the zed_odom to map transform
        zed_odom_to_map = self.tf_buffer.lookup_transform("map", "zed_odom", Time(), Duration(seconds=2))

        # Transform the odom origin from zed_odom to map frame
        odom_origin_in_map = tf2_geometry_msgs.do_transform_pose(odom_origin_in_zed_odom, zed_odom_to_map)

        # Construct the map -> odom tranformation from the pose's position
        map_to_odom = TransformStamped()
        map_to_odom.header.frame_id = "map"
        map_to_odom.header.stamp = self.get_clock().now().to_msg()
        map_to_odom.child_frame_id = "odom"
        map_to_odom.transform.translation = odom_origin_in_map.position
        map_to_odom.transform.rotation = odom_origin_in_map.orientation

        self.tf_static_broadcaster.sendTransform(map_to_odom)



    def gesture_callback(self, msg: Gesture):
        """This callback handles new gestures being published"""
        gesture_type = msg.type
        match (gesture_type):
            case Gesture.ATTENTION:
                # We don't do anything on attention gestures
                pass
            case Gesture.POINTING:
                # When we receive a pointing gesture 
                self.publish_goal_pose(msg.target, msg.header)

    def publish_goal_pose(self, target: Point, header: Header):
        """Helper function to publish goal poses
        
        Parameters:
            target (Point): the target point
            header (Header): The header containing frame information on the point"""
        pose = PoseStamped()
        pose.header = header
        pose.pose.position = target
        self.goal_pose_publisher.publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = OrchestratorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
