#!/usr/bin/env python3
"""
p_controller.py

Upgraded Proportional (P) Controller for Pug quadruped navigation.
Supports both:
  1. Full Path Following (/plan): Tracks Nav2 global plans around obstacles/walls
     using lookahead Pure Pursuit proportional steering.
  2. Point-to-Point (/goal_pose): Direct goal tracking in standalone mode.

Subscribes:
    /plan (nav_msgs/msg/Path) - Nav2 global path to follow around walls/obstacles
    /goal_pose (geometry_msgs/msg/PoseStamped) - Direct target pose
    /odom (nav_msgs/msg/Odometry) - Current robot pose in odom frame
    /scan (sensor_msgs/msg/LaserScan) - Front obstacle safety collision check

Publishes:
    /cmd_vel (geometry_msgs/msg/Twist) - Velocity commands to pug_gait_controller
    /p_controller/path (nav_msgs/msg/Path) - Visual path to current lookahead point
    /p_controller/lookahead_marker (visualization_msgs/msg/Marker) - Visual target sphere
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from nav2_msgs.action import ComputePathToPose
from tf2_ros import Buffer, TransformListener, TransformException


def normalize_angle(angle):
    """Normalize angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def quat_to_yaw(q):
    """Extract yaw from geometry_msgs/msg/Quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(val, min_val, max_val):
    return max(min_val, min(max_val, val))


class PController(Node):
    def __init__(self):
        super().__init__('p_controller')

        # --- Parameters ---
        self.declare_parameter('kp_dist', 1.0)              # Proportional gain for distance
        self.declare_parameter('kp_yaw', 2.2)               # Proportional gain for steering
        self.declare_parameter('max_linear_speed', 0.35)    # m/s
        self.declare_parameter('min_linear_speed', 0.05)    # m/s
        self.declare_parameter('max_angular_speed', 0.85)   # rad/s
        self.declare_parameter('lookahead_dist', 0.35)      # Lookahead pursuit distance along path (m)
        self.declare_parameter('xy_tolerance', 0.010)       # meters (stopping radius, 1.0 cm)
        self.declare_parameter('yaw_tolerance', 0.10)       # radians (~5.7 deg)
        self.declare_parameter('heading_threshold', 0.40)   # radians (~23 deg) - turn in place if misaligned
        self.declare_parameter('safety_stop_dist', 0.18)    # meters - pause linear motion if obstacle detected in front
        self.declare_parameter('repulsion_influence_dist', 0.65) # meters - begin reactive swerving
        self.declare_parameter('control_rate_hz', 20.0)     # Control loop rate

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('default_goal_x', 0.0)
        self.declare_parameter('default_goal_y', 0.0)
        self.declare_parameter('default_goal_yaw', 0.0)
        self.declare_parameter('auto_start_default_goal', False)

        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)

        self.kp_dist = float(self.get_parameter('kp_dist').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.max_v = float(self.get_parameter('max_linear_speed').value)
        self.min_v = float(self.get_parameter('min_linear_speed').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.lookahead = float(self.get_parameter('lookahead_dist').value)
        self.xy_tol = float(self.get_parameter('xy_tolerance').value)
        self.yaw_tol = float(self.get_parameter('yaw_tolerance').value)
        self.heading_thresh = float(self.get_parameter('heading_threshold').value)
        self.safety_dist = float(self.get_parameter('safety_stop_dist').value)
        self.rep_influence = float(self.get_parameter('repulsion_influence_dist').value)

        # --- TF Buffer for Map Frame Tracking ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- Robot State ---
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_received = False

        # --- Obstacle & APF State ---
        self.latest_scan = None
        self.obstacle_blocked_time = None
        self.replanning_active = False

        # --- Path / Goal State ---
        self.path_points = []
        self.path_frame = 'odom'
        self.has_path = False
        self.goal_x = 0.0
        self.goal_y = 0.0
        self.goal_yaw = 0.0
        self.user_goal_x = 0.0
        self.user_goal_y = 0.0
        self.user_goal_yaw = 0.0
        self.has_user_goal = False
        self.has_goal = False
        self.xy_reached = False
        self.goal_reached = False
        self.final_pos_err = 0.0

        self.last_log_time = self.get_clock().now()

        # --- Action Client for Nav2 Replanning ---
        self.replan_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

        # --- Subscriptions & Publishers ---
        self.sub_plan = self.create_subscription(
            Path, '/plan', self.plan_callback, 10)
        self.sub_goal = self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.sub_odom = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.sub_scan = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)

        self.pub_cmd_vel = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.pub_path = self.create_publisher(Path, '/p_controller/path', 10)
        self.pub_marker = self.create_publisher(Marker, '/p_controller/lookahead_marker', 10)

        rate = self.get_parameter('control_rate_hz').value
        self.timer = self.create_timer(1.0 / rate, self.control_loop)

        self.get_logger().info(
            "[P-Controller] Obstacle-Aware Navigation Follower Ready (APF + Nav2 Replanner).")

    def odom_callback(self, msg: Odometry):
        # Fallback odom coordinates
        if not self.has_path or self.path_frame == 'odom':
            self.current_x = msg.pose.pose.position.x
            self.current_y = msg.pose.pose.position.y
            self.current_yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.odom_received = True

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg

    def update_robot_pose(self):
        """Update robot pose using TF in the path frame (e.g. map), fallback to odom."""
        target_frame = self.path_frame if self.has_path else 'odom'
        try:
            trans = self.tf_buffer.lookup_transform(
                target_frame, 'base_footprint', rclpy.time.Time())
            self.current_x = trans.transform.translation.x
            self.current_y = trans.transform.translation.y
            self.current_yaw = quat_to_yaw(trans.transform.rotation)
            return True
        except TransformException:
            return self.odom_received

    def plan_callback(self, msg: Path):
        """Received global path from Nav2 planner."""
        if len(msg.poses) < 2:
            return

        self.path_points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.path_frame = msg.header.frame_id if msg.header.frame_id else 'map'

        final_pose = msg.poses[-1]
        now = self.get_clock().now()
        is_recent_user_goal = (
            self.has_user_goal and hasattr(self, 'user_goal_time') and
            (now - self.user_goal_time).nanoseconds < 3_000_000_000
        )
        if is_recent_user_goal:
            d = math.hypot(self.user_goal_x - final_pose.pose.position.x,
                           self.user_goal_y - final_pose.pose.position.y)
            # If the user-clicked goal is near the path's endpoint (< 0.50m), snap to exact user goal!
            if d < 0.50:
                self.goal_x = self.user_goal_x
                self.goal_y = self.user_goal_y
                self.goal_yaw = self.user_goal_yaw
                self.path_points.append((self.goal_x, self.goal_y))
            else:
                self.goal_x = final_pose.pose.position.x
                self.goal_y = final_pose.pose.position.y
                self.goal_yaw = quat_to_yaw(final_pose.pose.orientation)
        else:
            self.goal_x = final_pose.pose.position.x
            self.goal_y = final_pose.pose.position.y
            self.goal_yaw = quat_to_yaw(final_pose.pose.orientation)

        self.has_path = True
        self.has_goal = True
        self.xy_reached = False
        self.goal_reached = False
        self.obstacle_blocked_time = None
        self.final_pos_err = 0.0

        self.get_logger().info(
            f"[P-Controller] Following Nav2 path ({len(self.path_points)} points) to target: ({self.goal_x:.2f}, {self.goal_y:.2f})")

    def goal_callback(self, msg: PoseStamped):
        """Single point goal (or Nav2 RViz goal)."""
        self.user_goal_x = msg.pose.position.x
        self.user_goal_y = msg.pose.position.y
        self.user_goal_yaw = quat_to_yaw(msg.pose.orientation)
        self.user_goal_time = self.get_clock().now()
        self.has_user_goal = True

        self.goal_x = self.user_goal_x
        self.goal_y = self.user_goal_y
        self.goal_yaw = self.user_goal_yaw
        self.path_points = [(self.goal_x, self.goal_y)]
        self.path_frame = msg.header.frame_id if msg.header.frame_id else 'map'
        self.has_path = True
        self.has_goal = True
        self.xy_reached = False
        self.goal_reached = False
        self.obstacle_blocked_time = None
        self.final_pos_err = 0.0
        self.get_logger().info(
            f"[P-Controller] Direct Target Set: ({self.goal_x:.2f}, {self.goal_y:.2f}), yaw={math.degrees(self.goal_yaw):.1f}°")

    def find_lookahead_point(self):
        """Pure Pursuit: Find lookahead point along the path ahead of the robot."""
        if not self.path_points:
            return self.goal_x, self.goal_y

        min_dist = float('inf')
        closest_idx = 0
        for i, (px, py) in enumerate(self.path_points):
            d = math.hypot(px - self.current_x, py - self.current_y)
            if d < min_dist:
                min_dist = d
                closest_idx = i

        for i in range(closest_idx, len(self.path_points)):
            px, py = self.path_points[i]
            d = math.hypot(px - self.current_x, py - self.current_y)
            if d >= self.lookahead:
                return px, py

        return self.goal_x, self.goal_y

    def compute_obstacle_repulsion(self):
        """
        Artificial Potential Field (APF):
        Computes reactive steering deflection (rad/s) and forward speed scaling factor
        from the LiDAR scan so the robot swerves around obstacles.
        """
        if not self.latest_scan or len(self.latest_scan.ranges) == 0:
            return 0.0, 1.0, 999.0

        scan = self.latest_scan
        num_readings = len(scan.ranges)
        d_influence = self.rep_influence
        d_stop = self.safety_dist

        min_front = 999.0
        left_force = 0.0
        right_force = 0.0

        # Scan index range: angle_min (-pi) to angle_max (+pi)
        # Midpoint index corresponds to 0 rad (straight forward)
        mid_idx = num_readings // 2
        cone_idx = int(num_readings * (25.0 / 360.0))       # +-25 deg cone ahead
        semi_idx = int(num_readings * (85.0 / 360.0))       # +-85 deg forward semicircle

        # 1. Front cone clearance check
        for i in range(max(0, mid_idx - cone_idx), min(num_readings, mid_idx + cone_idx)):
            r = scan.ranges[i]
            if scan.range_min < r < scan.range_max:
                if r < min_front:
                    min_front = r

        # 2. Forward semicircle lateral repulsion
        for i in range(max(0, mid_idx - semi_idx), min(num_readings, mid_idx + semi_idx)):
            r = scan.ranges[i]
            if not (scan.range_min < r < d_influence):
                continue

            angle = scan.angle_min + i * scan.angle_increment
            force = (1.0 / r - 1.0 / d_influence) * (1.0 / (r * r))

            if angle > 0:
                # Obstacle is on LEFT -> pushes robot to the RIGHT
                left_force += force * math.sin(angle)
            else:
                # Obstacle is on RIGHT -> pushes robot to the LEFT
                right_force += force * math.sin(-angle)

        # Net repulsive steering (positive turns left, negative turns right)
        rep_w = (right_force - left_force) * 0.035

        # If an obstacle is dead ahead (symmetric), break symmetry towards clear side
        if min_front < 0.45 and abs(rep_w) < 0.10:
            rep_w = 0.35 if right_force < left_force else -0.35

        # Speed scaling: smoothly slow down as obstacle approaches
        if min_front <= d_stop:
            speed_factor = 0.0
        elif min_front < (d_stop + 0.25):
            speed_factor = (min_front - d_stop) / 0.25
        else:
            speed_factor = 1.0

        return clamp(rep_w, -self.max_w, self.max_w), speed_factor, min_front

    def trigger_replanning(self):
        """Call Nav2 ComputePathToPose to generate a new path around the obstacle."""
        if self.replanning_active or not self.replan_client.server_is_ready():
            return

        self.replanning_active = True
        self.get_logger().info("[P-Controller] Obstacle blocking forward path! Requesting new path from Nav2...")

        goal_msg = ComputePathToPose.Goal()
        goal_msg.goal.header.frame_id = self.path_frame
        goal_msg.goal.pose.position.x = self.goal_x
        goal_msg.goal.pose.position.y = self.goal_y
        goal_msg.goal.pose.orientation.z = math.sin(self.goal_yaw / 2.0)
        goal_msg.goal.pose.orientation.w = math.cos(self.goal_yaw / 2.0)
        goal_msg.use_start = False  # Start from current robot pose

        send_goal_future = self.replan_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.replan_goal_response_callback)

    def replan_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("[P-Controller] Nav2 rejected replanning request.")
            self.replanning_active = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.replan_result_callback)

    def replan_result_callback(self, future):
        self.replanning_active = False
        result = future.result().result
        if result and len(result.path.poses) > 1:
            self.path_points = [(p.pose.position.x, p.pose.position.y) for p in result.path.poses]
            self.obstacle_blocked_time = None
            self.get_logger().info(
                f"[P-Controller] New obstacle-free path received from Nav2 ({len(self.path_points)} waypoints)!")
            self.pub_path.publish(result.path)
        else:
            self.get_logger().warn("[P-Controller] Nav2 could not find a valid collision-free path.")

    def publish_visuals(self, target_x, target_y):
        now_msg = self.get_clock().now().to_msg()

        path = Path()
        path.header.stamp = now_msg
        path.header.frame_id = self.path_frame

        p1 = PoseStamped()
        p1.header = path.header
        p1.pose.position.x = self.current_x
        p1.pose.position.y = self.current_y

        p2 = PoseStamped()
        p2.header = path.header
        p2.pose.position.x = target_x
        p2.pose.position.y = target_y

        path.poses = [p1, p2]
        self.pub_path.publish(path)

        m = Marker()
        m.header.stamp = now_msg
        m.header.frame_id = self.path_frame
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.id = 0
        m.pose.position.x = target_x
        m.pose.position.y = target_y
        m.pose.position.z = 0.1
        m.scale.x = 0.15
        m.scale.y = 0.15
        m.scale.z = 0.15
        m.color.r = 0.0
        m.color.g = 1.0
        m.color.b = 0.2
        m.color.a = 0.9
        self.pub_marker.publish(m)

    def stop_robot(self):
        cmd = Twist()
        self.pub_cmd_vel.publish(cmd)

    def clear_visuals(self):
        m = Marker()
        m.header.frame_id = self.path_frame if self.path_frame else 'map'
        m.id = 0
        m.action = Marker.DELETE
        self.pub_marker.publish(m)
        path = Path()
        path.header.frame_id = self.path_frame if self.path_frame else 'map'
        self.pub_path.publish(path)

    def control_loop(self):
        if not self.has_goal or not self.update_robot_pose():
            return

        dist_to_final = math.hypot(self.goal_x - self.current_x, self.goal_y - self.current_y)
        now = self.get_clock().now()
        should_log = (now - self.last_log_time).nanoseconds > 800_000_000

        # Step 1: Latch Goal XY Position
        if not self.xy_reached:
            if dist_to_final <= self.xy_tol:
                self.xy_reached = True
                self.final_pos_err = dist_to_final
                self.get_logger().info(
                    f"[P-Controller] Reached Target Position! Error: {dist_to_final*100:.1f} cm (Target: <= {self.xy_tol*100:.1f} cm). Aligning yaw.")
            else:
                final_heading_err = normalize_angle(
                    math.atan2(self.goal_y - self.current_y, self.goal_x - self.current_x) - self.current_yaw)
                if dist_to_final <= (self.xy_tol + 0.003) and abs(final_heading_err) > (math.pi / 2.0 - 0.05):
                    self.xy_reached = True
                    self.final_pos_err = dist_to_final

        cmd = Twist()

        if not self.xy_reached:
            # --- Dynamic Obstacle Avoidance via APF ---
            rep_w, speed_factor, min_front = self.compute_obstacle_repulsion()

            # Lookahead target along path
            target_x, target_y = self.find_lookahead_point()
            self.publish_visuals(target_x, target_y)

            dx = target_x - self.current_x
            dy = target_y - self.current_y
            target_angle = math.atan2(dy, dx)
            heading_err = normalize_angle(target_angle - self.current_yaw)

            # Combined Steering: P-Controller + APF Repulsive Deflection
            combined_wz = (self.kp_yaw * heading_err) + rep_w

            # If obstacle is directly blocking within safety distance:
            # Zero out forward drive (vx = 0), but ALLOW steering (wz) so the robot can pivot away towards the path!
            if min_front < self.safety_dist:
                cmd.linear.x = 0.0
                cmd.angular.z = clamp(combined_wz, -self.max_w, self.max_w)
                self.pub_cmd_vel.publish(cmd)

                if self.obstacle_blocked_time is None:
                    self.obstacle_blocked_time = now
                else:
                    blocked_sec = (now - self.obstacle_blocked_time).nanoseconds / 1e9
                    if blocked_sec > 2.0:
                        self.trigger_replanning()

                if should_log:
                    self.last_log_time = now
                    self.get_logger().warn(
                        f"[P-Controller] Obstacle at {min_front:.2f}m! Pivoting to avoid (wz={cmd.angular.z:.2f}).")
                return

            self.obstacle_blocked_time = None

            if dist_to_final > 0.12 and abs(heading_err) > self.heading_thresh:
                # Dynamic differential curve towards path point with forward crawl so it never stalls
                cmd.linear.x = 0.10 * speed_factor
                cmd.angular.z = clamp(combined_wz, -self.max_w, self.max_w)
                state_str = "Curving to path"
            else:
                # Drive forward with proportional speed scaling and obstacle speed reduction
                cos_factor = max(0.0, math.cos(heading_err))
                raw_vx = self.kp_dist * min(dist_to_final, 1.0) * cos_factor * speed_factor

                if dist_to_final > 0.18:
                    cmd.linear.x = clamp(raw_vx, self.min_v * speed_factor, self.max_v)
                    cmd.angular.z = clamp(combined_wz, -self.max_w, self.max_w)
                else:
                    # Micro-creep into the goal (0.022 m/s forward = 1.1 mm per tick at 20 Hz)
                    cmd.linear.x = clamp(raw_vx, 0.022 * speed_factor, 0.045)
                    cmd.angular.z = clamp(combined_wz, -0.20, 0.20)

                state_str = "Avoiding Obstacle" if abs(rep_w) > 0.1 else "Following Path"

            self.pub_cmd_vel.publish(cmd)

            if should_log:
                self.last_log_time = now
                self.get_logger().info(
                    f"[{state_str}] Goal Dist: {dist_to_final:.2f}m | Heading Err: {math.degrees(heading_err):.1f}° | "
                    f"Front Obs: {min_front:.2f}m | vx={cmd.linear.x:.2f}, wz={cmd.angular.z:.2f}")

        else:
            # Step 2: Final position reached -> align to final requested yaw
            yaw_err = normalize_angle(self.goal_yaw - self.current_yaw)

            if abs(yaw_err) > self.yaw_tol:
                # Gentle micro-pivoting (max 0.20 rad/s) so legs don't cause lateral slip
                wz = clamp(self.kp_yaw * yaw_err, -0.20, 0.20)
                cmd.linear.x = 0.0
                cmd.angular.z = wz
                self.pub_cmd_vel.publish(cmd)

                if should_log:
                    self.last_log_time = now
                    curr_pos_err = min(self.final_pos_err, dist_to_final) * 100.0
                    self.get_logger().info(
                        f"[Aligning Final Yaw] Pos Error: {curr_pos_err:.1f} cm | Yaw Err: {math.degrees(yaw_err):.1f}°")
            else:
                # Step 3: Fully Reached!
                if not self.goal_reached:
                    self.stop_robot()
                    self.clear_visuals()
                    self.goal_reached = True
                    self.has_goal = False
                    self.has_path = False
                    self.has_user_goal = False
                    pos_err_cm = min(self.final_pos_err, dist_to_final) * 100.0
                    yaw_err_deg = abs(math.degrees(yaw_err))
                    self.get_logger().info(
                        f"[P-Controller] *** NAV GOAL REACHED! *** Target: ({self.goal_x:.2f}, {self.goal_y:.2f}) | "
                        f"Pos Error: {pos_err_cm:.1f} cm | Yaw Error: {yaw_err_deg:.1f}°")


def main(args=None):
    rclpy.init(args=args)
    node = PController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop_robot()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
