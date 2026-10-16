import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

class OdomToTf(Node):
    def __init__(self):
        super().__init__('odom_to_tf')
        self.tf_broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10)

        # Relay MPPI controller's optimal trajectory to /local_plan so standard Nav2 RViz displays show the local planner line
        self.local_plan_pub = self.create_publisher(Path, '/local_plan', 10)
        self.create_subscription(Path, '/optimal_trajectory', self._optimal_cb, 10)
        self.create_subscription(Path, '/controller_server/optimal_trajectory', self._optimal_cb, 10)

    def _optimal_cb(self, msg: Path):
        self.local_plan_pub.publish(msg)

    def odom_callback(self, msg):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = 0.0

        # Extract yaw from quaternion and enforce 2D ground plane (REP-105)
        # to prevent trotting pitch/roll bobbing from tilting 2D LiDAR scans into the floor
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(yaw / 2.0)
        t.transform.rotation.w = math.cos(yaw / 2.0)
        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = OdomToTf()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
