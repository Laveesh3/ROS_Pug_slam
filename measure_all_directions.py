#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math

class AllDirectionsNode(Node):
    def __init__(self):
        super().__init__('all_directions_node')
        
        # Subscribe to both hardware and simulation topics
        self.subscription_raw = self.create_subscription(LaserScan, '/scan_raw', self.scan_callback, 10)
        self.subscription_sim = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
            
        self.get_logger().info("--- 4-WAY DISTANCE MEASUREMENT TOOL ---")
        self.get_logger().info("Measuring distance to obstacles Forward, Backward, Left, and Right.")

    def get_distance_at_angle(self, msg, target_angle_rad):
        try:
            # Find the index for the target angle
            index = int((target_angle_rad - msg.angle_min) / msg.angle_increment)
            
            # Wrap around if the index is out of bounds (for backward -pi / pi edge cases)
            if index < 0 or index >= len(msg.ranges):
                # Sometimes the angle_min/max doesn't perfectly align with -pi/pi
                # Let's just find the closest valid index
                index = max(0, min(len(msg.ranges) - 1, index))
                
            dist = msg.ranges[index]
            
            if math.isinf(dist) or math.isnan(dist):
                return "OUT OF RANGE"
            return f"{dist:.3f}m"
            
        except Exception:
            return "ERROR"

    def scan_callback(self, msg):
        # 0 radians = Forward
        dist_forward = self.get_distance_at_angle(msg, 0.0)
        
        # +pi/2 radians (90 degrees) = Left
        dist_left = self.get_distance_at_angle(msg, math.pi / 2.0)
        
        # -pi/2 radians (-90 degrees) = Right
        dist_right = self.get_distance_at_angle(msg, -math.pi / 2.0)
        
        # pi or -pi radians (180 degrees) = Backward
        # We check msg.angle_min to see if it starts at -pi or 0
        dist_backward = self.get_distance_at_angle(msg, math.pi if msg.angle_max >= math.pi else -math.pi)

        # Print the data explicitly grouped by X, Y, and Z axes
        x_data = f"X: (Front: {dist_forward}, Back: {dist_backward})"
        y_data = f"Y: (Left: {dist_left}, Right: {dist_right})"
        z_data = "Z: 0.000m"
        
        print(f"\r{x_data}  |  {y_data}  |  {z_data}    ", end="")

def main():
    rclpy.init()
    node = AllDirectionsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nMeasurement stopped by user.")
        pass
    
    rclpy.shutdown()

if __name__ == '__main__':
    main()
