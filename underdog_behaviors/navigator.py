import time

import tf2_geometry_msgs
from .angle_helpers import pose_to_tuple, quaternion_from_euler
from rclpy.duration import Duration as RDuration
from rclpy.time import Time as RTime
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, Twist, Quaternion, PointStamped, PoseStamped
from nav_msgs.srv import GetMap, GetMap_Response
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from .nav_logic import plan_trajectory, follow_trajectory
from .nav_logic.plan_traj import Trajectory
from .nav_params import params
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster, Buffer, TransformListener, TransformStamped


class NavigatorNode(Node):
    def __init__(self):
        super().__init__("navigator")

        self.map: OccupancyGrid = None

        self.initial_pose: Pose | None = None
        self.goal_pose: Pose | None = None

        # these poses come from the rviz tools
        # self.initial_pose_sub = self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.set_initial_pose, 10)
        self.goal_pose_sub = self.create_subscription(PoseStamped, 'goal_pose', self.set_goal_pose, 10)
        self.map_sub = self.create_subscription(OccupancyGrid, 'map', self.map_callback, 10)
        # for broadcasting the map->odom transform
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        # self.tf_timer = self.create_timer(0.1, self.broadcast_tf)
        self.tf = None
        self.get_logger().info("Map fetched, waiting for goal pose...")

        # setup for later
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)

        self.planned_trajectory: Trajectory | None = None
        self.pointing_correct_direction = False
        self.traj_start_time = None
        self.executed_trajectory: list[PoseStamped] = []

        # debug publishers
        self.target_point_pub = self.create_publisher(PointStamped, 'target_point', 10)
        self.closest_point_pub = self.create_publisher(PointStamped, 'closest_point', 10)
        self.planned_path_pub = self.create_publisher(Path, 'planned_path', 10)
        self.executed_path_pub = self.create_publisher(Path, 'executed_path', 10)
        # parameters
        self.declare_parameter("target_dist_forward", 0.2)
        self.declare_parameter("linear_kp", 0.5)
        self.declare_parameter("angular_kp", 1)

    # def broadcast_tf(self):
    #     """
    #     just constantly broadcast the map->odom transform so that rviz knows about it
    #     """
    #     if self.tf is not None:
    #         self.tf.header.stamp = (self.get_clock().now()).to_msg()
    #         self.tf_broadcaster.sendTransform(self.tf)

    # def set_initial_pose(self, msg: PoseWithCovarianceStamped):
    #     """
    #     given an initial pose, set the map->odom transform appropriately
    #     also plan a trajectory if we already have a goal pose
    #     """
    #     self.get_logger().info(f"Received initial pose: {msg.pose.pose}")
    #     self.initial_pose = msg.pose.pose

    #     # broadcast a new tf for map->odom
    #     current_odom = None
    #     try:
    #         current_odom = self.tf_buffer.lookup_transform("", "base_link", RTime(), timeout=RDuration(seconds=1))
    #     except Exception as e:
    #         # there's no odom yet, assume it's at the origin
    #         self.get_logger().warn(f"Could not get current odom transform: {e}, assuming odom is at the origin")
    #     if current_odom is not None:
    #         # we want to set the map->odom origin transform such that the initial pose is at the current odom
    #         x_init, y_init, theta_init = pose_to_tuple(self.initial_pose)
    #         x_odom, y_odom, theta_odom = pose_to_tuple(current_odom.transform)
    #         init_matrix_map = np.array([[np.cos(theta_init), -np.sin(theta_init), x_init],
    #                                     [np.sin(theta_init), np.cos(theta_init), y_init],
    #                                     [0, 0, 1]])
    #         odom_matrix_odom = np.array([[np.cos(theta_odom), -np.sin(theta_odom), x_odom],
    #                                      [np.sin(theta_odom), np.cos(theta_odom), y_odom],
    #                                      [0, 0, 1]])
    #         map_to_odom_matrix = init_matrix_map @ np.linalg.inv(odom_matrix_odom)
    #         x_map_to_odom, y_map_to_odom = map_to_odom_matrix[0, 2], map_to_odom_matrix[1, 2]
    #         theta_map_to_odom = np.arctan2(map_to_odom_matrix[1, 0], map_to_odom_matrix[0, 0])
    #         transform = TransformStamped()
    #         transform.header.stamp = self.get_clock().now().to_msg()
    #         transform.header.frame_id = "map"
    #         transform.child_frame_id = "odom"
    #         transform.transform.translation.x = x_map_to_odom
    #         transform.transform.translation.y = y_map_to_odom
    #         transform.transform.translation.z = 0.0
    #         q = quaternion_from_euler(0, 0, theta_map_to_odom)
    #         transform.transform.rotation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
    #     else:
    #         # assume odom is at the origin, so map->odom is just the initial pose
    #         transform = TransformStamped()
    #         transform.header.stamp = self.get_clock().now().to_msg()
    #         transform.header.frame_id = "map"
    #         transform.child_frame_id = "odom"
    #         transform.transform.translation.x = self.initial_pose.position.x
    #         transform.transform.translation.y = self.initial_pose.position.y
    #         transform.transform.translation.z = self.initial_pose.position.z
    #         transform.transform.rotation = self.initial_pose.orientation
    #     self.tf = transform

    #     if self.goal_pose is not None:
    #         self.get_logger().info("Initial and goal poses received, planning trajectory...")
    #         self.plan_trajectory()

    def map_callback(self, msg: OccupancyGrid):
        """
        store the map for later use in trajectory planning
        """
        self.map = msg
        if self.planned_trajectory is not None:
            # check if the part of the trajectory we haven't executed yet would collide w/ this map
            if self.traj_start_time is None:
                # we haven't started executing the traj
                return
            elapsed_time = (self.get_clock().now() - self.traj_start_time).nanoseconds / 1e9
            current_traj_point = self.planned_trajectory.traj_toppra(elapsed_time)
            current_traj_point_map = self.planned_trajectory.polar_to_map((current_traj_point[0], current_traj_point[1]))
            closest_idx = self.planned_trajectory.closest_point_index_to(current_traj_point_map)
            remaining_traj_points = self.planned_trajectory.spline_points[closest_idx:]
            for i, p in enumerate(remaining_traj_points):
                # check if this point is in a wall
                map_x = int((p[0] - self.map.info.origin.position.x) / self.map.info.resolution)
                map_y = int((p[1] - self.map.info.origin.position.y) / self.map.info.resolution)
                if map_x < 0 or map_x >= self.map.info.width or map_y < 0 or map_y >= self.map.info.height:
                    continue # out of bounds, ignore
                map_idx = map_y * self.map.info.width + map_x
                if self.map.data[map_idx] > 50: # occupancy grid values > 50 are considered occupied
                    self.get_logger().warn("Planned trajectory would collide with new map, stopping robot")
                    self.get_logger().info(f"Collision occurs at point {i}/{len(remaining_traj_points)} remaining points")
                    self.cmd_vel_pub.publish(Twist()) # stop the robot
                    self.planned_trajectory = None
                    self.pointing_correct_direction = False
                    self.traj_start_time = None

                    # back up for a little bit so we have a little perspective
                    twist = Twist()
                    twist.linear.x = -0.1
                    self.cmd_vel_pub.publish(twist)
                    time.sleep(1)
                    self.cmd_vel_pub.publish(Twist())

                    # recalculate new trajectory from current position to goal
                    self.get_logger().info("Replanning trajectory...")
                    self.get_initial_pose()
                    self.plan_trajectory()
                    self.get_logger().info("Trajectory replanned.")

    def get_initial_pose(self):
        """
        get our position from tf, in the map frame
        """
        current_map_tf = None
        try:
            current_map_tf = self.tf_buffer.lookup_transform("map", "base_link", RTime(), timeout=RDuration(seconds=0))
        except Exception as e:
            # there's no odom yet, assume it's at the origin
            self.get_logger().warn(f"Could not get current map transform: {e}, assuming we're at the origin")

        if current_map_tf is None:
            self.get_logger().error("Could not get initial pose, aborting...")
            return

        self.initial_pose = Pose()
        self.initial_pose.position.x = current_map_tf.transform.translation.x
        self.initial_pose.position.y = current_map_tf.transform.translation.y
        self.initial_pose.position.z = current_map_tf.transform.translation.z

        self.initial_pose.orientation = current_map_tf.transform.rotation
        self.get_logger().info(f"Got initial pose {self.initial_pose}")

    def set_goal_pose(self, msg: PoseStamped):
        """
        store the goal pose given to us by rviz, and plan a trajectory if we already have an initial pose
        """
        self.get_logger().info(f"Received goal pose: {msg.pose}")
        if self.planned_trajectory is not None:
            self.get_logger().warn("Already have an active trajectory, ignoring new goal")
            return
        if self.map is None:
            self.get_logger().error("No map received yet, cannot plan trajectory")
            return
        self.goal_pose = msg.pose
        self.get_initial_pose()
        self.get_logger().info("Goal pose received, planning trajectory...")
        self.plan_trajectory()

    def plan_trajectory(self):
        """
        plan a trajectory from the initial pose to the goal pose
        """
        self.get_logger().info("in planning trajectory")
        current_pos = (self.initial_pose.position.x, self.initial_pose.position.y)
        target_pos = (self.goal_pose.position.x, self.goal_pose.position.y)
        target_dist = np.sqrt((current_pos[0]-target_pos[0])**2+(current_pos[1]-target_pos[1])**2)
        if target_dist > 4:
            self.get_logger().warn(f"Target point too far away ({target_dist:.2} m)")
            return
        try:
            self.planned_trajectory, _ = plan_trajectory(current_pos, target_pos, self.map, params)
        except Exception as e:
            self.get_logger().error("...trajectory planning failed :(")
            self.get_logger().error(str(e))
            self.planned_trajectory = None
            self.cmd_vel_pub.publish(Twist()) # stop, in case we were moving
            return
        
        self.get_logger().info(f"Planned trajectory lasting {self.planned_trajectory.traj_toppra.duration:.2f} seconds with {len(self.planned_trajectory.spline_points)} points.")
        # convert the list of poses to PoseStamped for Path
        path_msg = Path()
        path_msg.header.frame_id = "map"
        poses = []
        for p in self.planned_trajectory.spline_points:
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = "map"
            pose_stamped.pose.position.x = p[0]
            pose_stamped.pose.position.y = p[1]
            pose_stamped.pose.position.z = 0.0
            pose_stamped.pose.orientation = Quaternion(x=0, y=0, z=0, w=1)
            poses.append(pose_stamped)
        path_msg.poses = poses
        self.planned_path_pub.publish(path_msg)
        
    def odom_callback(self, msg: Odometry):
        """
        if we have a planned trajectory, compute the appropriate cmd_vel to follow it
        """
        if self.planned_trajectory is None:
            return # no trajectory to follow yet

        transform = self.tf_buffer.lookup_transform("map", "odom", RTime())
        pose_map =tf2_geometry_msgs.do_transform_pose(transform=transform, pose=msg.pose.pose)

        # convert odom message from odom frame to map frame
        # odom_pose_stamped = PoseStamped()
        # header = Header()
        # header.frame_id = msg.header.frame_id
        # header.stamp = (RTime.from_msg(msg.header.stamp) - RDuration(seconds=1)).to_msg()
        # odom_pose_stamped.header = header
        # odom_pose_stamped.pose = msg.pose.pose
        # pose_map = self.tf_buffer.transform(odom_pose_stamped, "map")
        x_map_frame, y_map_frame, theta_map_frame = pose_to_tuple(pose_map) # pyright: ignore[reportAttributeAccessIssue, reportArgumentType]
        current_posture = (x_map_frame, y_map_frame, theta_map_frame)

        if not self.pointing_correct_direction:
            # first, turn to face the direction of the trajectory
            angular_error = self.planned_trajectory.theta_initial - current_posture[2]
            # wrap the angular error to [-pi, pi]
            angular_error = (angular_error + np.pi) % (2 * np.pi) - np.pi
            if abs(angular_error) < 0.1:
                self.pointing_correct_direction = True
                self.traj_start_time = self.get_clock().now()
                self.get_logger().info("Pointing in the correct direction, starting to follow trajectory")
            else:
                # turn in place to face the direction of the trajectory
                cmd_vel_msg = Twist()
                cmd_vel_msg.linear.x = 0.0
                cmd_vel_msg.angular.z = params['k_theta'] * angular_error
                self.cmd_vel_pub.publish(cmd_vel_msg)
                return

        elapsed_time = (self.get_clock().now() - self.traj_start_time).nanoseconds / 1e9
        
        linear, angular = follow_trajectory(self.planned_trajectory, current_posture, elapsed_time, params)
        
        # self.get_logger().info(f"Current posture: {current_posture}, cmd_vel: linear={linear:.2f}, angular={angular:.2f}")
        if linear > 0.2 or abs(angular) > 1.5:
            self.get_logger().warn(f"Commanded velocity is too high: linear={linear:.2f}, angular={angular:.2f}")

        # debug publishing
        target_point_msg = PointStamped()
        target_point_msg.header.frame_id = "map"
        target_point_msg.point.x = self.planned_trajectory.spline_points[-1][0]
        target_point_msg.point.y = self.planned_trajectory.spline_points[-1][1]
        traj_point_msg = PointStamped()
        traj_point_msg.header.frame_id = "map"
        ref_point_polar = self.planned_trajectory.traj_toppra(elapsed_time)
        ref_point_map = self.planned_trajectory.polar_to_map((ref_point_polar[0], ref_point_polar[1]))
        traj_point_msg.point.x = ref_point_map[0]
        traj_point_msg.point.y = ref_point_map[1]
        self.target_point_pub.publish(target_point_msg)
        self.closest_point_pub.publish(traj_point_msg)

        self.executed_trajectory.append(PoseStamped(pose=msg.pose.pose, header=msg.header))
        executed_path_msg = Path()
        executed_path_msg.header.frame_id = "odom"
        executed_path_msg.poses = self.executed_trajectory
        self.executed_path_pub.publish(executed_path_msg)

        # check if we're at the end of the trajectory
        if elapsed_time > self.planned_trajectory.traj_toppra.duration:
            self.get_logger().info("Reached the end of the trajectory")
            self.cmd_vel_pub.publish(Twist()) # stop the robot
            self.planned_trajectory = None
            self.pointing_correct_direction = False
            self.traj_start_time = None
            self.initial_pose = None
            self.goal_pose = None
            return

        # if we've gotten this far, we have a linear and angular velocity to publish
        cmd_vel_msg = Twist()
        cmd_vel_msg.linear.x = linear
        cmd_vel_msg.angular.z = angular
        self.cmd_vel_pub.publish(cmd_vel_msg)
        
def main():
    rclpy.init()
    node = NavigatorNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()