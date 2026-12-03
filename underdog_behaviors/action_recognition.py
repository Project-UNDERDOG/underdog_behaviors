from typing import List

import rclpy
from rclpy.node import Node

from zed_msgs.msg import Keypoint3D, ObjectsStamped, Object
from underdog_interfaces.msg import Gesture

class ActionRecognitionNode(Node):
    def __init__(self):
        super().__init__('action_recognition_node')

        self.at_attention = False
        self.watching_id = -1
        self.watching_start_time = 0

        self.gesture_timeout = 5e9 #in nano seconds

        self.keypoint_labels = {
            "head_point": 26,
            "left_hand": 8,
            "right_hand": 15
        }

        self.skeleton_subscriber = self.create_subscription(
            ObjectsStamped,
            'zed/body_trk/skeletons',
            self.detected_skeleton_callback,
            10 # TODO Set QOS
        )

        self.gesture_publisher = self.create_publisher(
            Gesture,
            "/gesture",
            10
        )

    def detected_skeleton_callback(self, message: ObjectsStamped):
        for detected_object in message.objects:
            detected_object: Object
            if not detected_object.skeleton_available:
                continue
            if self.at_attention:
                if detected_object.label_id == self.watching_id:
                    if self.detect_gesture(detected_object):
                        self.at_attention = False
                        self.watching_id = -1
                    else:
                        time = self.get_clock().now().nanoseconds
                        if time - self.watching_start_time > self.gesture_timeout:
                            self.at_attention = False
                            self.watching_id = -1
                            self.get_logger().info(f"Timed out waiting for a gesture from id: {self.watching_id}")
                    return
            else:
                if self.is_attention_gesture(detected_object):
                    self.at_attention = True
                    self.watching_id = detected_object.label_id
                    time = self.get_clock().now().nanoseconds
                    self.watching_start_time = time
                    self.get_logger().info(f"At attention on id: {self.watching_id} ({time})")


    def is_attention_gesture(self, detected_object: Object):
        skeleton = detected_object.skeleton_3d
        keypoints: List[Keypoint3D] = skeleton.keypoints # pyright: ignore[reportAssignmentType]
        head_point = keypoints[self.keypoint_labels["head_point"]].kp
        left_hand = keypoints[self.keypoint_labels["left_hand"]].kp
        right_hand = keypoints[self.keypoint_labels["right_hand"]].kp
        if left_hand[2] > head_point[2] and right_hand[2] > head_point[2]:
            return True
        else:
            return False 

    def detect_gesture(self, detected_object: Object):
        return False


def main(args=None):
    rclpy.init(args=args)
    node = ActionRecognitionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
