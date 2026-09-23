import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

rclpy.init()
node = Node('test_node')
pub = node.create_publisher(LaserScan, 'test', 10)
msg = LaserScan()
msg.ranges = [1.0, 2.0, float('inf')]
try:
    pub.publish(msg)
    print("SUCCESS")
except Exception as e:
    print("CRASH:", e)
