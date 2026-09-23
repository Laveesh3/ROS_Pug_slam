#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math

class PositionAndObstacleNode(Node):
    def __init__(self):
        super().__init__('position_obstacle_node')
        
        # Track initial starting offset
        self.init_x = None
        self.init_y = None
        self.init_z = None
        
        # Track raw robot position
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_z = 0.0
        
        # Track raw obstacle distance
        self.obstacle_dist = float('inf')
        
        # Variables to hold the 'stable' values to prevent SLAM jitter
        self.frozen_robot_x = 0.0
        self.frozen_robot_y = 0.0
        self.frozen_robot_z = 0.0
        self.frozen_obs_dist = float('inf')
        
        # Use TF instead of /odom topic for hardware compatibility!
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Subscribe to the LiDAR to get distance to the obstacle. We use QoS profile 10,
        # but on hardware you might need a different QoS. If the obstacle distance works, this is fine!
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.scan_raw_sub = self.create_subscription(LaserScan, '/scan_raw', self.scan_callback, 10)
        
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        self.get_logger().info("--- ROBOT POSITION & OBSTACLE DISTANCE TOOL ---")
        self.get_logger().info("Reporting the Robot's Position (from TF) and the distance to the obstacle directly ahead.")

    def timer_callback(self):
        # Look up the robot's position using TF (works on both Sim and Hardware)
        try:
            # First, try to get the SLAM-corrected position (map -> base_footprint)
            trans = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            
            if self.init_x is None:
                self.init_x = trans.transform.translation.x
                self.init_y = trans.transform.translation.y
                self.init_z = trans.transform.translation.z
                
            self.robot_x = trans.transform.translation.x - self.init_x
            self.robot_y = trans.transform.translation.y - self.init_y
            self.robot_z = trans.transform.translation.z - self.init_z
        except Exception:
            try:
                # Fallback to raw odometry if SLAM (map) is not running
                trans = self.tf_buffer.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
                
                if self.init_x is None:
                    self.init_x = trans.transform.translation.x
                    self.init_y = trans.transform.translation.y
                    self.init_z = trans.transform.translation.z
                    
                self.robot_x = trans.transform.translation.x - self.init_x
                self.robot_y = trans.transform.translation.y - self.init_y
                self.robot_z = trans.transform.translation.z - self.init_z
            except Exception:
                # Final fallback for simple robots without base_footprint
                try:
                    trans = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
                    if self.init_x is None:
                        self.init_x = trans.transform.translation.x
                        self.init_y = trans.transform.translation.y
                        self.init_z = trans.transform.translation.z
                        
                    self.robot_x = trans.transform.translation.x - self.init_x
                    self.robot_y = trans.transform.translation.y - self.init_y
                    self.robot_z = trans.transform.translation.z - self.init_z
                except Exception:
                    pass
                
        self.print_info()

    def scan_callback(self, msg):
        try:
            # Find the distance of the laser beam pointing straight ahead (0.0 radians)
            center_index = int((0.0 - msg.angle_min) / msg.angle_increment)
            if 0 <= center_index < len(msg.ranges):
                dist = msg.ranges[center_index]
                if not math.isinf(dist) and not math.isnan(dist):
                    self.obstacle_dist = dist
                else:
                    self.obstacle_dist = float('inf')
        except Exception:
            pass

    def print_info(self):
        # Calculate how much the robot mathematically moved since the last screen update
        dist_moved = math.sqrt((self.robot_x - self.frozen_robot_x)**2 + (self.robot_y - self.frozen_robot_y)**2)
        
        # If the robot moved more than 5 millimeters, update the display values
        # This completely ignores 1-3mm SLAM jitter when the robot is physically stopped!
        if dist_moved > 0.005:
            self.frozen_robot_x = self.robot_x
            self.frozen_robot_y = self.robot_y
            self.frozen_robot_z = self.robot_z
            self.frozen_obs_dist = self.obstacle_dist
            
        # Format the obstacle string using the frozen distance
        if math.isinf(self.frozen_obs_dist):
            obs_str = "Obstacle: NONE detected straight ahead"
        else:
            obs_str = f"Obstacle Distance: (X={self.frozen_obs_dist:.3f}m, Y=0.000m, Z=0.000m)"
            
        # Print the stable, jitter-free values
        print(f"\rRobot Position: (X={self.frozen_robot_x:.3f}m, Y={self.frozen_robot_y:.3f}m, Z={self.frozen_robot_z:.3f}m) | {obs_str}       ", end="")

def main():
    rclpy.init()
    node = PositionAndObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nMeasurement stopped.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
