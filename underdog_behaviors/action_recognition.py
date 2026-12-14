from typing import List, LiteralString, Tuple

import rclpy
from rclpy.node import Node
from rclpy.time import Time

import numpy as np

from std_msgs.msg import Header
from geometry_msgs.msg import Point, PointStamped
import tf2_geometry_msgs
from zed_msgs.msg import Keypoint3D, ObjectsStamped, Object, Skeleton3D
from underdog_interfaces.msg import Gesture
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class ActionRecognitionNode(Node):
    def __init__(self):
        super().__init__('action_recognition_node')
        print("Started")

        self.at_attention = False
        self.watching_id = -1
        self.watching_start_time = 0

        self.gesture_timeout = 5e9 #in nano seconds

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.keypoint_labels = {
            "head_point": 26,
            "left_hand": 8,
            "right_hand": 15,
            "chest": 2,
            "right_shoulder": 12,
            "right_elbow": 13,
            "right_wrist": 14
        }

        self.skeleton_subscriber = self.create_subscription(
            ObjectsStamped,
            '/zed/zed_node/body_trk/skeletons',
            self.detected_skeleton_callback,
            10 # TODO Set QOS
        )

        self.gesture_publisher = self.create_publisher(
            Gesture,
            "/gesture",
            10
        )

        self.source_publisher = self.create_publisher(
            PointStamped,
            "/debug/source",
            10
        )

        self.target_publisher = self.create_publisher(
            PointStamped,
            "/debug/target",
            10
        )

    def detected_skeleton_callback(self, message: ObjectsStamped):
        for detected_object in message.objects:
            detected_object: Object
            if not detected_object.skeleton_available:
                continue
            # print("I SEE SKELETONS")
            skeleton_3d_map = self.transform_skeleton_3d(detected_object.skeleton_3d, message.header, "map")
            if self.at_attention:
                if detected_object.label_id == self.watching_id:
                    if self.detect_gesture(skeleton_3d_map):
                        self.at_attention = False
                        self.watching_id = -1
                    else:
                        time = self.get_clock().now().nanoseconds
                        if time - self.watching_start_time > self.gesture_timeout:
                            self.get_logger().info(f"Timed out waiting for a gesture from id: {self.watching_id}")
                            self.at_attention = False
                            self.watching_id = -1
                    return
            else:
                if self.is_attention_gesture(skeleton_3d_map):
                    self.at_attention = True
                    self.watching_id = detected_object.label_id
                    time = self.get_clock().now().nanoseconds
                    self.watching_start_time = time
                    self.get_logger().info(f"At attention on id: {self.watching_id} ({time})")


    def is_attention_gesture(self, skeleton: Skeleton3D):
        """Returns wether or not a detected object is a skeleton preforming the attention gesture.
          This function will also publish a gesture with the center of the detected object as the center"""
        keypoints: List[Keypoint3D] = skeleton.keypoints # pyright: ignore[reportAssignmentType]
        head_point = keypoints[self.keypoint_labels["head_point"]].kp
        left_hand = keypoints[self.keypoint_labels["left_hand"]].kp
        right_hand = keypoints[self.keypoint_labels["right_hand"]].kp
        center = keypoints[self.keypoint_labels["chest"]].kp
        if left_hand[2] > head_point[2] and right_hand[2] > head_point[2]:
            self.publish_gesture(Gesture.ATTENTION, tuple(center))
            return True
        else:
            return False 

    def publish_gesture(self,  type_name:str, source:Tuple[float, float, float], target:(Tuple[float, float, float]|None)=None):
        """Helper function to publish a gesture to the gesture topic.
        
        Parameters:
            type_name (str): The type string (which should be a constant from the type).
            source (Tuple): A x,y,z tuple representing the source of the gesture (usually the chest).
            target (Tuple): An optional x,y,z representing the target of a gesture (the point being pointed at for instance).
        """
        header = Header(
            frame_id = "map",
            stamp = self.get_clock().now().to_msg()
        )
        source_p = Point(x = float(source[0]), y=float(source[1]), z=float(source[2]))
        target = target or (0, 0, 0)
        target_p = Point(x = float(target[0]), y=float(target[1]), z=float(target[2]))
        gesture = Gesture(header=header, source=source_p, target=target_p, type=type_name)
        self.gesture_publisher.publish(gesture)
        self.source_publisher.publish(PointStamped(header=header, point=source_p))
        self.get_logger().info(f"Published Gesture: {type_name}")
        if target != (0,0,0):
            self.get_logger().info(f"Target: {target}")
            self.target_publisher.publish(PointStamped(header=header, point=target_p))

    def detect_gesture(self, skeleton: Skeleton3D):
        """This function handles detecting any of the gestures we look for while at attention
        
        Parameters:
            detected_object (Object): A detected object skeleton
            
        Returns:
            True if a gesture has been detected and published and False if not
        """

        # Get skeleton keypoints
        keypoints: List[Keypoint3D] = skeleton.keypoints # pyright: ignore[reportAssignmentType]
        shoulder = tuple(keypoints[self.keypoint_labels["right_shoulder"]].kp)
        elbow = tuple(keypoints[self.keypoint_labels["right_elbow"]].kp)
        wrist = tuple(keypoints[self.keypoint_labels["right_wrist"]].kp)
        chest = tuple(keypoints[self.keypoint_labels["chest"]].kp)
        head_point = tuple(keypoints[self.keypoint_labels["head_point"]].kp)
        left_hand = tuple(keypoints[self.keypoint_labels["left_hand"]].kp)
        right_hand = tuple(keypoints[self.keypoint_labels["right_hand"]].kp)

        # Make sure we are not still in the attention gesture
        if left_hand[2] > head_point[2] and right_hand[2] > head_point[2]:
            return False

        # Pointing Gesture
        
        # print(f"{shoulder=}, {elbow=}, {wrist=}")

        zed_odom_to_map = self.tf_buffer.lookup_transform("map", "zed_odom", Time()) # type: ignore
        camera_height_in_map = zed_odom_to_map.transform.translation.z
        camera_height_over_ground = 0.135
        ground_height_in_map = camera_height_in_map - camera_height_over_ground;
        # print(f"{camera_height=}")

        colinear_threshold = 0.02

        points = np.array([
            [*shoulder],
            [*elbow],
            [*wrist]
        ])
        # print(points)

        centroid = np.mean(points, axis=0)
        # print(f"{centroid=}")
        mean_centered = points - centroid
        # print(f"{mean_centered=}")

        _, _, V = np.linalg.svd(mean_centered)

        d = V[0]

        proj = np.dot(mean_centered, d)[:, np.newaxis] * d

        res = np.linalg.norm(mean_centered - proj, axis=1)
        err = np.mean(res)
        # print(f"{err}")

        if err < colinear_threshold:
            t = (ground_height_in_map - centroid[2]) / d[2]
            # print(f"z_val: {centroid[2]+V[0][2]*t}")
            target_x = float(centroid[0]+d[0]*t)
            target_y = float(centroid[1]+d[1]*t)
            # print(f"{target_x=}, {target_y=}")
            if (centroid[0]-target_x)**2+(centroid[1]-target_y)**2 < 10**2:
                # print(f"{d=}")
                self.publish_gesture(Gesture.POINTING, chest, (target_x, target_y, ground_height_in_map))
                return True

        # No gestures recognized
        return False

    def transform_skeleton_3d(self, skeleton: Skeleton3D, header: Header, target: str):
        transform = self.tf_buffer.lookup_transform(target, header.frame_id, Time())
        skeleton_out = Skeleton3D()
        keypoints_list = []
        for keypoint in skeleton.keypoints:
            p = PointStamped()
            p.point.x = keypoint.kp[0]
            p.point.y = keypoint.kp[1]
            p.point.z = keypoint.kp[2]
            p_map = tf2_geometry_msgs.do_transform_point(p, transform)
            keypoint_map = Keypoint3D()
            keypoint_map.kp[0] = p_map.point.x
            keypoint_map.kp[1] = p_map.point.y
            keypoint_map.kp[2] = p_map.point.z
            keypoints_list.append(keypoint_map)
        skeleton_out.keypoints = keypoints_list
        return skeleton_out
            
def main(args=None):
    rclpy.init(args=args)
    node = ActionRecognitionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
