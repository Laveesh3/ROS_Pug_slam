#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math

class CompareSlamVsHardwareNode(Node):
    def __init__(self):
        super().__init__('compare_slam_vs_hardware_node')
        
        # --- SLAM Variables ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.slam_start_x = None
        self.slam_start_y = None
        self.slam_traveled = 0.0
        self.slam_dx = 0.0
        self.slam_dy = 0.0
        
        # --- Hardware LiDAR Variables ---
        self.hardware_start_distance = None
        self.hardware_current_distance = 0.0
        self.hardware_traveled = 0.0
        
        # Subscribe to raw LiDAR hardware
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan_raw',
            self.scan_callback,
            10)
            
        # Check SLAM tf every 0.1 seconds
        self.timer = self.create_timer(0.1, self.slam_timer_callback)
        
        self.get_logger().info("--- SLAM vs HARDWARE COMPARISON TOOL ---")
        self.get_logger().info("Please point the robot straight at a wall and DO NOT MOVE it yet.")
        self.get_logger().info("Waiting for both SLAM and Hardware to lock starting positions...")

    def scan_callback(self, msg):
        try:
            # Find the center beam pointing straight ahead
            center_index = int((0.0 - msg.angle_min) / msg.angle_increment)
        except ZeroDivisionError:
            return
            
        if center_index < 0 or center_index >= len(msg.ranges):
            return
            
        current_dist = msg.ranges[center_index]
        if math.isinf(current_dist) or math.isnan(current_dist):
            return
            
        self.hardware_current_distance = current_dist
            
        # Lock Hardware Origin
        if self.hardware_start_distance is None and current_dist > 0.1:
            self.hardware_start_distance = current_dist
            self.get_logger().info(f"[LOCKED] Hardware LiDAR distance to wall: {self.hardware_start_distance:.3f}m")
            
        if self.hardware_start_distance is not None:
            self.hardware_traveled = self.hardware_start_distance - self.hardware_current_distance
            self.print_comparison()

    def slam_timer_callback(self):
        try:
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform('map', 'base_footprint', now)
        except TransformException:
            return

        current_x = trans.transform.translation.x
        current_y = trans.transform.translation.y
        
        # Lock SLAM Origin
        if self.slam_start_x is None:
            self.slam_start_x = current_x
            self.slam_start_y = current_y
            self.get_logger().info(f"[LOCKED] SLAM Starting Position: X={self.slam_start_x:.3f}m, Y={self.slam_start_y:.3f}m")
            print("\n*** BOTH LOCKED! You can now walk the robot forward towards the wall! ***\n")
            return
            
        # Calculate SLAM distance traveled and the X, Y offsets
        self.slam_dx = current_x - self.slam_start_x
        self.slam_dy = current_y - self.slam_start_y
        self.slam_traveled = math.sqrt(self.slam_dx**2 + self.slam_dy**2)
        
        self.print_comparison()

    def print_comparison(self):
        if self.slam_start_x is not None and self.hardware_start_distance is not None:
            drift = self.hardware_traveled - self.slam_traveled
            
            # SLAM measures movement in both X and Y
            slam_str = f"SLAM: {self.slam_traveled:.3f}m (X: {self.slam_dx:.3f}m, Y: {self.slam_dy:.3f}m, Z: 0.000m)"
            
            # The hardware LiDAR beam at angle 0.0 only measures the X-axis distance straight ahead
            hw_str = f"HW LiDAR: {self.hardware_traveled:.3f}m (X: {self.hardware_traveled:.3f}m, Y: 0.000m, Z: 0.000m)"
            
            # Print side-by-side comparison
            print(f"\r{slam_str}  |  {hw_str}  |  DRIFT: {drift:.3f}m    ", end="")

def main():
    rclpy.init()
    node = CompareSlamVsHardwareNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nMeasurement stopped by user.")
        pass
    
    rclpy.shutdown()

if __name__ == '__main__':
    main()
