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
from tf2_ros import TransformBroadcaster, Buffer, TransformListener, TransformStamped


class NavigatorNode(Node):
    def __init__(self):
        super().__init__("navigator")

        self.get_logger().info("Fetching map...")
        self.map_client = self.create_client(GetMap, 'map_server/map')
        while not self.map_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for map server to become available...")
        self.get_logger().info("Map server available, requesting map...")
        future = self.map_client.call_async(GetMap.Request()) # the synchronous call doesn't work for some reason
        rclpy.spin_until_future_complete(self, future)
        response: GetMap_Response = future.result() # pyright: ignore[reportAssignmentType]
        self.map: OccupancyGrid = response.map

        self.initial_pose: Pose | None = None
        self.goal_pose: Pose | None = None

        # these poses come from the rviz tools
        self.initial_pose_sub = self.create_subscription(PoseWithCovarianceStamped, 'initialpose', self.set_initial_pose, 10)
        self.goal_pose_sub = self.create_subscription(PoseStamped, 'goal_pose', self.set_goal_pose, 10)

        # for broadcasting the map->odom transform
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_timer = self.create_timer(0.1, self.broadcast_tf)
        self.tf = None
        self.get_logger().info("Map fetched, waiting for initial and goal poses...")

        # setup for later
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)

        self.planned_trajectory: Trajectory | None = None
        self.pointing_correct_direction = False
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

    def broadcast_tf(self):
        """
        just constantly broadcast the map->odom transform so that rviz knows about it
        """
        if self.tf is not None:
            self.tf.header.stamp = (self.get_clock().now()).to_msg()
            self.tf_broadcaster.sendTransform(self.tf)

    def set_initial_pose(self, msg: PoseWithCovarianceStamped):
        """
        given an initial pose, set the map->odom transform appropriately
        also plan a trajectory if we already have a goal pose
        """
        self.get_logger().info(f"Received initial pose: {msg.pose.pose}")
        self.initial_pose = msg.pose.pose

        # broadcast a new tf for map->odom
        current_odom = None
        try:
            current_odom = self.tf_buffer.lookup_transform("odom", "base_link", RTime(), timeout=RDuration(seconds=0))
        except Exception as e:
            # there's no odom yet, assume it's at the origin
            self.get_logger().warn(f"Could not get current odom transform: {e}, assuming odom is at the origin")
        if current_odom is not None:
            # we want to set the map->odom origin transform such that the initial pose is at the current odom
            x_init, y_init, theta_init = pose_to_tuple(self.initial_pose)
            x_odom, y_odom, theta_odom = pose_to_tuple(current_odom.transform)
            init_matrix_map = np.array([[np.cos(theta_init), -np.sin(theta_init), x_init],
                                        [np.sin(theta_init), np.cos(theta_init), y_init],
                                        [0, 0, 1]])
            odom_matrix_odom = np.array([[np.cos(theta_odom), -np.sin(theta_odom), x_odom],
                                         [np.sin(theta_odom), np.cos(theta_odom), y_odom],
                                         [0, 0, 1]])
            map_to_odom_matrix = init_matrix_map @ np.linalg.inv(odom_matrix_odom)
            x_map_to_odom, y_map_to_odom = map_to_odom_matrix[0, 2], map_to_odom_matrix[1, 2]
            theta_map_to_odom = np.arctan2(map_to_odom_matrix[1, 0], map_to_odom_matrix[0, 0])
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = "map"
            transform.child_frame_id = "odom"
            transform.transform.translation.x = x_map_to_odom
            transform.transform.translation.y = y_map_to_odom
            transform.transform.translation.z = 0.0
            q = quaternion_from_euler(0, 0, theta_map_to_odom)
            transform.transform.rotation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
        else:
            # assume odom is at the origin, so map->odom is just the initial pose
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = "map"
            transform.child_frame_id = "odom"
            transform.transform.translation.x = self.initial_pose.position.x
            transform.transform.translation.y = self.initial_pose.position.y
            transform.transform.translation.z = self.initial_pose.position.z
            transform.transform.rotation = self.initial_pose.orientation
        self.tf = transform

        if self.goal_pose is not None:
            self.get_logger().info("Initial and goal poses received, planning trajectory...")
            self.plan_trajectory()

    def set_goal_pose(self, msg: PoseStamped):
        """
        store the goal pose given to us by rviz, and plan a trajectory if we already have an initial pose
        """
        self.get_logger().info(f"Received goal pose: {msg.pose}")
        self.goal_pose = msg.pose
        if self.initial_pose is not None:
            self.get_logger().info("Initial and goal poses received, planning trajectory...")
            self.plan_trajectory()

    def plan_trajectory(self):
        """
        plan a trajectory from the initial pose to the goal pose
        """
        current_pos = (self.initial_pose.position.x, self.initial_pose.position.y)
        target_pos = (self.goal_pose.position.x, self.goal_pose.position.y)
        self.planned_trajectory, _ = plan_trajectory(current_pos, target_pos, self.map, params)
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

        if self.tf is None:
            self.get_logger().warn("No map->odom transform available, cannot follow path")
            return
        x_odom, y_odom, theta_odom = pose_to_tuple(msg.pose.pose)
        x_map, y_map, theta_map = pose_to_tuple(self.tf.transform)

        # convert the odom pose to map frame
        x_map_frame = x_odom * np.cos(theta_map) - y_odom * np.sin(theta_map) + x_map
        y_map_frame = x_odom * np.sin(theta_map) + y_odom * np.cos(theta_map) + y_map
        theta_map_frame = theta_odom + theta_map
        current_posture = (x_map_frame, y_map_frame, theta_map_frame)

        if not self.pointing_correct_direction:
            # first, turn to face the direction of the trajectory
            angular_error = self.planned_trajectory.theta_initial - current_posture[2]
            # wrap the angular error to [-pi, pi]
            angular_error = (angular_error + np.pi) % (2 * np.pi) - np.pi
            if abs(angular_error) < 0.1:
                self.pointing_correct_direction = True
                self.get_logger().info("Pointing in the correct direction, starting to follow trajectory")
            else:
                # turn in place to face the direction of the trajectory
                cmd_vel_msg = Twist()
                cmd_vel_msg.linear.x = 0.0
                cmd_vel_msg.angular.z = params['k_theta'] * angular_error
                self.cmd_vel_pub.publish(cmd_vel_msg)
                return

        closest_point, dist_to_traj = self.planned_trajectory.closest_point_to((current_posture[0], current_posture[1]))
        
        linear, angular = follow_trajectory(self.planned_trajectory, current_posture, params)

        self.get_logger().info(f"Current posture: {current_posture}, closest point on trajectory: {closest_point}, distance to trajectory: {dist_to_traj:.2f}, cmd_vel: linear={linear:.2f}, angular={angular:.2f}")

        # debug publishing
        target_point_msg = PointStamped()
        target_point_msg.header.frame_id = "map"
        target_point_msg.point.x = self.planned_trajectory.spline_points[-1][0]
        target_point_msg.point.y = self.planned_trajectory.spline_points[-1][1]
        closest_point_msg = PointStamped()
        closest_point_msg.header.frame_id = "map"
        closest_point_msg.point.x = closest_point[0]
        closest_point_msg.point.y = closest_point[1]
        self.target_point_pub.publish(target_point_msg)
        self.closest_point_pub.publish(closest_point_msg)

        self.executed_trajectory.append(PoseStamped(pose=msg.pose.pose, header=msg.header))
        executed_path_msg = Path()
        executed_path_msg.header.frame_id = "odom"
        executed_path_msg.poses = self.executed_trajectory
        self.executed_path_pub.publish(executed_path_msg)

        # check if we're at the end of the trajectory
        if dist_to_traj < 0.1 and np.linalg.norm(np.array(closest_point) - np.array(self.planned_trajectory.spline_points[-1])) < 0.1:
            self.get_logger().info("Reached the end of the trajectory")
            self.cmd_vel_pub.publish(Twist()) # stop the robot
            self.planned_trajectory = None
            self.pointing_correct_direction = False
            self.initial_pose = None
            self.goal_pose = None
            return

        # override: if we're at the start of the trajectory, we'll have zero speed
        # so give us a nudge forward if we aren't moving
        if dist_to_traj < 0.1 and np.linalg.norm(np.array(closest_point) - np.array(self.planned_trajectory.spline_points[0])) < 0.1:
            if np.linalg.norm(np.array((msg.twist.twist.linear.x, msg.twist.twist.linear.y))) < 0.01:
                self.get_logger().info("At the start of the trajectory and not moving, going forward")
                linear = 0.1
                angular = 0.0

        # if we've gotten this far, we have a linear and angular velocity to publish
        cmd_vel_msg = Twist()
        cmd_vel_msg.linear.x = linear
        cmd_vel_msg.angular.z = angular
        self.cmd_vel_pub.publish(cmd_vel_msg)
        
def main():
    np.set_printoptions(precision=3, suppress=True)
    rclpy.init()
    node = NavigatorNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()