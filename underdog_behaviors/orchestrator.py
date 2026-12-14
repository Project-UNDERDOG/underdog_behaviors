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
        """Austin came up with this ask him if you have questions :)"""
        self.tf_publish_timer.cancel() # only run this once

        odom_origin = Pose()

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

        odom_to_zed_odom = TransformStamped()
        odom_to_zed_odom.header.stamp = self.get_clock().now().to_msg()
        odom_to_zed_odom.header.frame_id = 'odom'
        odom_to_zed_odom.child_frame_id = 'zed_odom'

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

        odom_origin_in_zed_odom = tf2_geometry_msgs.do_transform_pose(odom_origin, odom_to_zed_odom)

        zed_odom_to_map = self.tf_buffer.lookup_transform("map", "zed_odom", Time(), Duration(seconds=2))

        odom_origin_in_map = tf2_geometry_msgs.do_transform_pose(odom_origin_in_zed_odom, zed_odom_to_map)

        map_to_odom = TransformStamped()
        map_to_odom.header.frame_id = "map"
        map_to_odom.header.stamp = self.get_clock().now().to_msg()
        map_to_odom.child_frame_id = "odom"
        map_to_odom.transform.translation = odom_origin_in_map.position
        map_to_odom.transform.rotation = odom_origin_in_map.orientation

        self.tf_static_broadcaster.sendTransform(map_to_odom)



    def gesture_callback(self, msg: Gesture):
        gesture_type = msg.type
        match (gesture_type):
            case Gesture.ATTENTION:
                pass
            case Gesture.POINTING:
                self.publish_goal_pose(msg.target, msg.header)

    def publish_goal_pose(self, target: Point, header: Header):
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
