import rclpy
from rclpy.node import Node

import numpy as np

from std_msgs.msg import Header
from geometry_msgs.msg import PoseStamped, Point, TransformStamped
from underdog_interfaces.msg import Gesture
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from scipy.spatial.transform import Rotation

class ActionRecognitionNode(Node):
    def __init__(self):
        super().__init__('orchestrator_node')
        print("Started")

        self.gesture_subscriber = self.create_subscription(Gesture, "/gesture", self.gesture_callback, 10)
        self.goal_pose_publisher = self.create_publisher(PoseStamped, "goal_pose", 10)

        self.tf_static_broadcaster = StaticTransformBroadcaster(self)
        self.publish_static_transform()

    def publish_static_transform(self):
        """Austin came up with this ask him if you have questions :)"""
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

        rot = Rotation.from_quat(q)
        rot_inv = rot.inv()
        t_inv = -rot_inv.apply(t)
        q_inv = rot_inv.as_quat()

        inv = TransformStamped()
        inv.header.stamp = self.get_clock().now().to_msg()
        inv.header.frame_id = 'zed_odom'
        inv.child_frame_id = 'odom'

        inv.transform.translation.x, inv.transform.translation.y, inv.transform.translation.z = (
            t_inv
        )
        inv.transform.rotation.x, inv.transform.rotation.y, inv.transform.rotation.z, inv.transform.rotation.w = (
            q_inv
        )

        self.tf_static_broadcaster.sendTransform(inv)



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
    node = ActionRecognitionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
