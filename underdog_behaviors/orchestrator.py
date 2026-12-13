import rclpy
from rclpy.node import Node

import numpy as np

from std_msgs.msg import Header
from geometry_msgs.msg import PoseStamped, Point
from underdog_interfaces.msg import Gesture

class ActionRecognitionNode(Node):
    def __init__(self):
        super().__init__('orchestrator_node')
        print("Started")

        self.gesture_subscriber = self.create_subscription(Gesture, "/gesture", self.gesture_callback, 10)
        self.goal_pose_publisher = self.create_publisher(PoseStamped, "goal_pose", 10)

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
