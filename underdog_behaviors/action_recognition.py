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
    """This Node is responsible for recognition gestures and actions using body tracking data from the zed stero node"""
    def __init__(self):
        super().__init__('action_recognition_node')
        print("Started")

        # Setup state machine state
        self.at_attention = False # Tracks if we are watching a skeleton
        self.watching_id = -1 # tracks the id of the skeleton we are watching
        self.watching_start_time = 0 # tracks the time we started watching at

        self.gesture_timeout = 5e9 #in nano seconds; the length of time to watch for a gesture

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Keypoints used in the program. Taken from the body 34 definition published by ZED
        self.keypoint_labels = {
            "head_point": 26,
            "left_hand": 8,
            "right_hand": 15,
            "chest": 2,
            "right_shoulder": 12,
            "right_elbow": 13,
            "right_wrist": 14
        }

        # Setup subscribers and publishers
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

        # Setup debugging publishers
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

        # Setup ros params
        self.declare_parameter("fit_tolerance", 0.02)

    def detected_skeleton_callback(self, message: ObjectsStamped):
        """This callback handels every new skeleton (or set of skeletons) published by the ZED stereo node
        This callback receives a list of detected objects, this list contains each skeleton as an object with additional data"""
        for detected_object in message.objects:
            detected_object: Object
            if not detected_object.skeleton_available:
                continue # If a skeleton is not available simply skip the object
            # gets the keypoints of the skeleton in map frame
            skeleton_3d_map = self.transform_skeleton_3d(detected_object.skeleton_3d, message.header, "map") 
            if self.at_attention: # If we are already watching a skeleton for a gesture
                if detected_object.label_id == self.watching_id: # Only watch the skeleton we are at attention to
                    if self.detect_gesture(skeleton_3d_map): # Detect and gestures in the skeleton.
                        self.at_attention = False # If a gesture was detected we leave attention
                        self.watching_id = -1 # and forget the tracked id
                    else:
                        # If no gesture was detected we check for timeout
                        time = self.get_clock().now().nanoseconds
                        if time - self.watching_start_time > self.gesture_timeout:
                            self.get_logger().info(f"Timed out waiting for a gesture from id: {self.watching_id}")
                            self.at_attention = False # Same reset code as above on timeout
                            self.watching_id = -1
                    return
            else:
                # If we are not at attention check if any skeleton is preforming the attention gesture
                if self.is_attention_gesture(skeleton_3d_map):
                    # If it is set the at_attention flag to true and store the id
                    self.at_attention = True
                    self.watching_id = detected_object.label_id # Store initial attention time for timeout
                    time = self.get_clock().now().nanoseconds
                    self.watching_start_time = time
                    self.get_logger().info(f"At attention on id: {self.watching_id} ({time})")


    def is_attention_gesture(self, skeleton: Skeleton3D):
        """Returns wether or not a detected object is a skeleton preforming the attention gesture.
          This function will also publish a gesture with the center of the detected object as the center"""
        keypoints: List[Keypoint3D] = skeleton.keypoints # pyright: ignore[reportAssignmentType]
        # Get the keypoints we need
        head_point = keypoints[self.keypoint_labels["head_point"]].kp
        left_hand = keypoints[self.keypoint_labels["left_hand"]].kp
        right_hand = keypoints[self.keypoint_labels["right_hand"]].kp
        center = keypoints[self.keypoint_labels["chest"]].kp
        # Check if both hand keypoints are above the head keypoint
        if left_hand[2] > head_point[2] and right_hand[2] > head_point[2]:
            # We publish the chest as the center of the source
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
        # Explicitly cast to float because this data type will not be handled by publisher otherwise
        source_p = Point(x = float(source[0]), y=float(source[1]), z=float(source[2]))
        target = target or (0, 0, 0)
        target_p = Point(x = float(target[0]), y=float(target[1]), z=float(target[2]))
        gesture = Gesture(header=header, source=source_p, target=target_p, type=type_name)
        self.gesture_publisher.publish(gesture)
        self.source_publisher.publish(PointStamped(header=header, point=source_p))
        self.get_logger().info(f"Published Gesture: {type_name}")
        if target != (0,0,0): # If we have a target point publish that
            self.get_logger().info(f"Target: {target}")
            self.target_publisher.publish(PointStamped(header=header, point=target_p))

    def detect_gesture(self, skeleton: Skeleton3D):
        """This function handles detecting any of the gestures we look for while at attention.
        This script was intended to check for several gestures however we only ended up
        implementing one (pointing.)
        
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

        #  ---- Pointing Gesture ----
        
        # Get the height of the zed_odom frame in the map frame. From this we can get the height of the camera,
        # as the camera never changes height.
        zed_odom_to_map = self.tf_buffer.lookup_transform("map", "zed_odom", Time()) # type: ignore
        camera_height_in_map = zed_odom_to_map.transform.translation.z
        camera_height_over_ground = 0.135 # This is set by our design and measured
        ground_height_in_map = camera_height_in_map - camera_height_over_ground; # Find the height of the ground plane

        colinear_threshold = self.get_parameter("fit_tolerance").value # get the tolerance value to use to determine 
        # if points are colinear

        # extract points into np array
        points = np.array([
            [*shoulder],
            [*elbow],
            [*wrist]
        ])

        centroid = np.mean(points, axis=0) # find the average of points
        mean_centered = points - centroid # get the mean centered points for svd

        _, _, V = np.linalg.svd(mean_centered) # the V matrix contains the vectors capturing greatest variation first

        d = V[0] # First vector captures the most of the variation possible (best fit)

        proj = np.dot(mean_centered, d)[:, np.newaxis] * d # project each point onto this vector

        # find the reprojection error
        res = np.linalg.norm(mean_centered - proj, axis=1)
        err = np.mean(res)

        # If error is below our threshold we assume we are pointing
        if err < colinear_threshold:
            # The line is considered a parametric function (p = centroid+d*t) where p is the output position vector
            # We solve for the "time" when the line will intersect the ground
            t = (ground_height_in_map - centroid[2]) / d[2]
            target_x = float(centroid[0]+d[0]*t) # use the found time to find the point of intersection
            target_y = float(centroid[1]+d[1]*t)
            if (centroid[0]-target_x)**2+(centroid[1]-target_y)**2 < 10**2: # Check the point is not to far away
                # If it is not it is a valid point and we publish it and return true
                self.publish_gesture(Gesture.POINTING, chest, (target_x, target_y, ground_height_in_map))
                return True

        # No gestures recognized
        return False

    def transform_skeleton_3d(self, skeleton: Skeleton3D, header: Header, target: str):
        """Helper function to convert a skeleton to a target frame.
        
        Parameters:
            skeleton (Skeleton3D): the skeleton to convert
            header (Header): the header of the object used to get source frame
            target (str): target frame to convert to"""
        transform = self.tf_buffer.lookup_transform(target, header.frame_id, Time()) # get transform to target frame
        skeleton_out = Skeleton3D() # Create a place to store the result
        keypoints_list = [] # list of keypoints in target frame
        for keypoint in skeleton.keypoints:
            p = PointStamped() # We convert to a point so I don't need to implement the transform myself
            p.point.x = keypoint.kp[0]
            p.point.y = keypoint.kp[1]
            p.point.z = keypoint.kp[2]
            p_map = tf2_geometry_msgs.do_transform_point(p, transform)
            keypoint_map = Keypoint3D() # Create a new keypoint in the target frame
            keypoint_map.kp[0] = p_map.point.x
            keypoint_map.kp[1] = p_map.point.y
            keypoint_map.kp[2] = p_map.point.z
            keypoints_list.append(keypoint_map) # add it to the running list
        # Add the keypoints of the new skeleton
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
