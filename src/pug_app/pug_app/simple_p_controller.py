#!/usr/bin/env python3
"""
simple_p_controller.py

Standalone Proportional (P) Controller for Pug quadruped mobile base in Gazebo.
Drives the robot towards a 2D goal pose (x, y, yaw) using direct odometry feedback.

Subscribes:
    /odom (nav_msgs/msg/Odometry) - Current robot pose in odom frame
    /goal_pose (geometry_msgs/msg/PoseStamped) - Target goal pose

Publishes:
    /cmd_vel (geometry_msgs/msg/Twist) - Velocity command sent to pug_gait_controller
    /p_controller/path (nav_msgs/msg/Path) - Straight line from robot to goal for RViz
"""

# Import standard mathematical functions (sin, cos, atan2, hypot, degrees, pi)
import math

# Import ROS 2 Python client library
import rclpy
from rclpy.node import Node

# Import ROS 2 message types for velocity commands and 3D poses
from geometry_msgs.msg import Twist, PoseStamped

# Import ROS 2 message types for odometry state and visual path display
from nav_msgs.msg import Odometry, Path


def normalize_angle(angle):
    """
    Wraps an angle in radians to stay strictly within the [-pi, +pi] interval (-180° to +180°).
    Prevents the robot from spinning 350° when a 10° turn in the opposite direction is shorter.
    """
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def quat_to_yaw(q):
    """
    Extracts the 2D planar heading angle (yaw in radians) from a 3D quaternion orientation (q.x, q.y, q.z, q.w).
    Uses the standard Z-axis rotation formula of Euler angles.
    """
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(val, min_val, max_val):
    """
    Restricts a numerical value so it does not drop below min_val or exceed max_val.
    Used for velocity safety limits (preventing overspeeding or stalling).
    """
    return max(min_val, min(max_val, val))


class SimplePController(Node):
    """
    Main ROS 2 Node for Closed-Loop Proportional Position and Heading Control.
    """
    def __init__(self):
        # Initialize the ROS 2 node named 'simple_p_controller'
        super().__init__('simple_p_controller')

        # =========================================================================
        # 1. PARAMETERS (Tunable Gains, Limits, and Tolerances)
        # =========================================================================

        # Proportional Gain (Kp) for Linear Velocity: vx = kp_dist * distance_error
        self.declare_parameter('kp_dist', 0.25)

        # Proportional Gain (Kp) for Steering Angular Velocity: wz = kp_yaw * heading_error
        self.declare_parameter('kp_yaw', 2.5)

        # Maximum linear velocity ceiling (m/s) to keep quadruped trot stable
        self.declare_parameter('max_linear_speed', 0.35)

        # Minimum creeping speed (m/s) to keep stepping above gait controller deadband (0.02 m/s)
        self.declare_parameter('min_linear_speed', 0.022)

        # Maximum angular steering velocity ceiling (rad/s)
        self.declare_parameter('max_angular_speed', 0.80)

        # Goal arrival distance tolerance in meters (0.012 m = ~1.2 cm high precision target)
        self.declare_parameter('xy_tolerance', 0.012)

        # Yaw orientation tolerance in radians (~4.6 deg, matching footstep trot resolution)
        self.declare_parameter('yaw_tolerance', 0.08)

        # Heading angle threshold (radians) where robot focuses on turning before full forward drive
        self.declare_parameter('heading_threshold', 0.35)

        # Execution frequency of the control loop (20 Hz = updates every 50 ms)
        self.declare_parameter('control_rate_hz', 20.0)

        # Optional default goal coordinates for autonomous simulation testing
        self.declare_parameter('default_goal_x', 0.0)
        self.declare_parameter('default_goal_y', 0.0)
        self.declare_parameter('default_goal_yaw', 0.0)

        # Flag to automatically start navigation without waiting for RViz goal click
        self.declare_parameter('auto_start_default_goal', False)

        # Flag to enable/disable final yaw alignment (default False avoids leg slip on spot turn)
        self.declare_parameter('align_final_yaw', False)

        # Read all parameters from ROS 2 parameter server and store in typed member variables
        self.kp_dist = float(self.get_parameter('kp_dist').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.min_v = float(self.get_parameter('min_linear_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.xy_tol = float(self.get_parameter('xy_tolerance').value)
        self.yaw_tol = float(self.get_parameter('yaw_tolerance').value)
        self.heading_thresh = float(self.get_parameter('heading_threshold').value)
        self.align_final_yaw = bool(self.get_parameter('align_final_yaw').value)

        # Track timestamp for periodic terminal logging (avoids terminal spam)
        self.last_log_time = self.get_clock().now()

        # =========================================================================
        # 2. INTERNAL STATE VARIABLES
        # =========================================================================

        # Current robot pose updated live from /odom topic
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_received = False  # Set to True once first odometry message is received

        # Target goal coordinates received from /goal_pose topic
        self.goal_x = 0.0
        self.goal_y = 0.0
        self.goal_yaw = 0.0
        self.has_goal = False        # True when active goal is assigned
        self.xy_reached = False      # True when robot is inside xy_tolerance of goal
        self.goal_reached = False    # True when entire navigation task is completed

        # Starting pose when goal was received (used to measure total distance & progress %)
        self.start_x = 0.0
        self.start_y = 0.0
        self.initial_dist = 0.0

        # =========================================================================
        # 3. SUBSCRIBERS, PUBLISHERS, AND TIMERS
        # =========================================================================

        # Subscribe to robot odometry topic (published by Gazebo / robot state estimator)
        self.sub_odom = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)

        # Subscribe to RViz 2D Nav Goal pose topic
        self.sub_goal = self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 10)

        # Publisher for velocity commands sent to pug_gait_controller
        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)

        # Publisher for visual trajectory path displayed in RViz
        self.pub_path = self.create_publisher(Path, '/p_controller/path', 10)

        # Main periodic timer triggering the control calculation loop at 20 Hz
        rate = self.get_parameter('control_rate_hz').value
        self.timer = self.create_timer(1.0 / rate, self.control_loop)

        # If auto_start is true, load default goal immediately
        if self.get_parameter('auto_start_default_goal').value:
            self.goal_x = self.get_parameter('default_goal_x').value
            self.goal_y = self.get_parameter('default_goal_y').value
            self.goal_yaw = self.get_parameter('default_goal_yaw').value
            self.has_goal = True
            self.get_logger().info(
                f"[Simple-P-Controller] Auto-started with goal: x={self.goal_x:.2f}, y={self.goal_y:.2f}, yaw={self.goal_yaw:.2f}")
        else:
            self.get_logger().info("[Simple-P-Controller] Ready! Click 2D Goal Pose in RViz to send a goal.")

    def odom_callback(self, msg: Odometry):
        """
        Callback executed whenever a new /odom message arrives.
        Updates the robot's current (x, y, yaw) coordinates.
        """
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.odom_received = True

    def goal_callback(self, msg: PoseStamped):
        """
        Callback executed whenever a new goal is sent (e.g. from RViz 2D Goal Pose tool).
        Computes the initial total Euclidean distance and resets progress tracking.
        """
        # Store goal coordinates
        self.goal_x = msg.pose.position.x
        self.goal_y = msg.pose.position.y
        self.goal_yaw = quat_to_yaw(msg.pose.orientation)

        # Reset state flags for new goal
        self.has_goal = True
        self.xy_reached = False
        self.goal_reached = False

        # Record starting position
        self.start_x = self.current_x
        self.start_y = self.current_y

        # Calculate straight-line total goal distance using Euclidean formula: sqrt(dx^2 + dy^2)
        dx = self.goal_x - self.current_x
        dy = self.goal_y - self.current_y
        self.initial_dist = math.hypot(dx, dy)

        # Print structured new goal banner to terminal
        self.get_logger().info(
            f"[Simple-P-Controller] ========================================\n"
            f"  [NEW GOAL RECEIVED]\n"
            f"  Target Goal Pose:       x = {self.goal_x:.2f} m, y = {self.goal_y:.2f} m (yaw = {math.degrees(self.goal_yaw):.1f}°)\n"
            f"  Current Robot Pose:     x = {self.current_x:.2f} m, y = {self.current_y:.2f} m\n"
            f"  Total Goal Distance:    {self.initial_dist:.2f} m  (Δx = {dx:.2f} m, Δy = {dy:.2f} m)\n"
            f"========================================")

    def publish_visual_path(self):
        """
        Publishes a straight-line Path message from the robot's current position to the goal.
        Visualized as a line in RViz.
        """
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'odom'

        p_start = PoseStamped()
        p_start.header = path.header
        p_start.pose.position.x = self.current_x
        p_start.pose.position.y = self.current_y

        p_goal = PoseStamped()
        p_goal.header = path.header
        p_goal.pose.position.x = self.goal_x
        p_goal.pose.position.y = self.goal_y

        path.poses = [p_start, p_goal]
        self.pub_path.publish(path)

    def stop_robot(self):
        """
        Publishes zero velocity (vx=0, vy=0, wz=0) to stop all quadruped leg motion immediately.
        """
        cmd = Twist()
        self.pub_cmd_vel.publish(cmd)

    def control_loop(self):
        """
        Main Control Loop (Runs 20 times per second / 20 Hz).
        Computes Proportional (P) error signals and publishes /cmd_vel.
        """
        # Safety check: do not execute if odometry is not ready or no goal is set
        if not self.odom_received or not self.has_goal:
            return

        # -------------------------------------------------------------------------
        # A. ERROR CALCULATION
        # -------------------------------------------------------------------------
        # Position error vector from robot to goal in global odom frame:
        dx = self.goal_x - self.current_x
        dy = self.goal_y - self.current_y

        # Euclidean distance error = sqrt(dx^2 + dy^2) [in meters]
        dist = math.hypot(dx, dy)

        # Update visual path line in RViz
        self.publish_visual_path()

        cmd = Twist()
        now = self.get_clock().now()
        should_log = (now - self.last_log_time).nanoseconds > 800_000_000  # Log throttle: every 0.8 seconds

        # Calculate distance covered and progress percentage:
        traveled = max(0.0, self.initial_dist - dist)
        pct = clamp((traveled / self.initial_dist) * 100.0, 0.0, 100.0) if self.initial_dist > 0.01 else 100.0

        # =========================================================================
        # STEP 1: APPROACHING THE TARGET POSITION (X, Y)
        # =========================================================================
        if not self.xy_reached:
            # Calculate angle from current robot position to target point
            target_angle = math.atan2(dy, dx)

            # Heading error = difference between target direction and where robot nose is pointing
            heading_err = normalize_angle(target_angle - self.current_yaw)

            # Check arrival condition:
            # 1. Distance <= tolerance (e.g. 1.2 cm), OR
            # 2. Overshoot guard: within 1.8 cm and target angle flipped behind the robot (> 90 deg)
            if dist <= self.xy_tol or (dist < 0.018 and abs(heading_err) > (math.pi / 2.0)):
                # Latch position reached state and command zero velocity
                self.xy_reached = True
                self.stop_robot()
                self.get_logger().info(
                    f"[Driving to goal (P-Control)] Total Goal: {self.initial_dist:.2f} m | Reached: {traveled:.2f} m ({pct:.1f}%) | "
                    f"Remaining: {dist:.3f} m ({dist*100:.1f} cm) | ARRIVED AT POSITION!")

                # If final yaw alignment is disabled (default), conclude goal reached immediately:
                if not self.align_final_yaw:
                    self.goal_reached = True
                    self.has_goal = False
                    pos_err_cm = dist * 100.0
                    yaw_err = normalize_angle(self.goal_yaw - self.current_yaw)
                    final_yaw_err_deg = abs(math.degrees(yaw_err))
                    pct_completed = clamp((traveled / self.initial_dist) * 100.0, 0.0, 100.0) if self.initial_dist > 0.01 else 100.0

                    # Print final goal reached report box
                    self.get_logger().info(
                        f"[Simple-P-Controller] ========================================\n"
                        f"  *** GOAL REACHED! ***\n"
                        f"  Target Goal Pose:       x = {self.goal_x:.2f} m, y = {self.goal_y:.2f} m\n"
                        f"  Final Robot Pose:       x = {self.current_x:.2f} m, y = {self.current_y:.2f} m\n"
                        f"  ------------------------------------------------\n"
                        f"  Total Goal Distance:    {self.initial_dist:.2f} m\n"
                        f"  Total Distance Reached: {traveled:.2f} m ({pct_completed:.1f}% reached)\n"
                        f"  Final Position Error:   {dist:.3f} m ({pos_err_cm:.1f} cm)\n"
                        f"  Final Yaw Error:        {final_yaw_err_deg:.1f}°\n"
                        f"========================================")
                    return

            else:
                # -----------------------------------------------------------------
                # B. PROPORTIONAL STEERING CONTROLLER: wz = kp_yaw * heading_error
                # -----------------------------------------------------------------
                # When very close (< 8 cm), clamp max steering rate to 0.20 rad/s to avoid swinging hips
                curr_max_w = 0.20 if dist < 0.08 else self.max_w
                wz = self.kp_yaw * heading_err
                cmd.angular.z = clamp(wz, -curr_max_w, curr_max_w)

                # -----------------------------------------------------------------
                # C. PROPORTIONAL LINEAR CONTROLLER: vx = kp_dist * distance_error
                # -----------------------------------------------------------------
                # cos_factor slows down forward speed when heading error is large, ensuring robot turns first
                cos_factor = max(0.2, math.cos(heading_err))

                # Raw proportional velocity = Kp * distance * cos_factor
                raw_vx = self.kp_dist * dist * cos_factor

                # Clamp linear speed between min creeping speed (0.022 m/s) and max speed (0.35 m/s)
                cmd.linear.x = clamp(raw_vx, self.min_v, self.max_v)
                state_str = "Driving to goal (P-Control)"

                # Publish velocity command to robot gait controller
                self.pub_cmd_vel.publish(cmd)

                # Periodic terminal progress logger
                if should_log:
                    self.last_log_time = now
                    self.get_logger().info(
                        f"[{state_str}] Total Goal: {self.initial_dist:.2f} m | Reached: {traveled:.2f} m ({pct:.1f}%) | "
                        f"Remaining: {dist:.2f} m | Heading Err: {math.degrees(heading_err):.1f}° | cmd_vel: vx={cmd.linear.x:.2f} m/s, wz={cmd.angular.z:.2f} rad/s")

        # =========================================================================
        # STEP 2: OPTIONAL FINAL ORIENTATION ALIGNMENT (YAW)
        # =========================================================================
        else:
            # Calculate final orientation error
            yaw_err = normalize_angle(self.goal_yaw - self.current_yaw)

            # Only pivot if yaw error exceeds tolerance AND robot hasn't slipped outside position tolerance
            if abs(yaw_err) > self.yaw_tol and dist <= (self.xy_tol + 0.01):
                # Micro-pivot on the spot at max 0.20 rad/s
                wz = clamp(self.kp_yaw * yaw_err, -0.20, 0.20)
                cmd.linear.x = 0.0
                cmd.angular.z = wz
                self.pub_cmd_vel.publish(cmd)

                if should_log:
                    self.last_log_time = now
                    self.get_logger().info(
                        f"[Aligning Final Yaw] Total Goal: {self.initial_dist:.2f} m | Reached: {traveled:.2f} m ({pct:.1f}%) | "
                        f"Remaining Error: {dist:.3f} m ({dist*100:.1f} cm) | Yaw Error: {math.degrees(yaw_err):.1f}° | wz={cmd.angular.z:.2f} rad/s")
            else:
                # Step 3: Complete arrival! Stop robot and print report
                if not self.goal_reached:
                    self.stop_robot()
                    self.goal_reached = True
                    self.has_goal = False
                    pos_err_cm = dist * 100.0
                    final_yaw_err_deg = abs(math.degrees(yaw_err))
                    pct_completed = clamp((traveled / self.initial_dist) * 100.0, 0.0, 100.0) if self.initial_dist > 0.01 else 100.0
                    self.get_logger().info(
                        f"[Simple-P-Controller] ========================================\n"
                        f"  *** GOAL REACHED! ***\n"
                        f"  Target Goal Pose:       x = {self.goal_x:.2f} m, y = {self.goal_y:.2f} m\n"
                        f"  Final Robot Pose:       x = {self.current_x:.2f} m, y = {self.current_y:.2f} m\n"
                        f"  ------------------------------------------------\n"
                        f"  Total Goal Distance:    {self.initial_dist:.2f} m\n"
                        f"  Total Distance Reached: {traveled:.2f} m ({pct_completed:.1f}% reached)\n"
                        f"  Final Position Error:   {dist:.3f} m ({pos_err_cm:.1f} cm)\n"
                        f"  Final Yaw Error:        {final_yaw_err_deg:.1f}°\n"
                        f"========================================")


def main(args=None):
    """
    Standard ROS 2 Node Entrypoint.
    """
    rclpy.init(args=args)
    node = SimplePController()
    try:
        # Keep node spinning to process callbacks
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Stop robot if user presses Ctrl+C in terminal
        node.stop_robot()
    finally:
        # Destroy node and release ROS resources
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
