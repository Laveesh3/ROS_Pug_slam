import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class JointTimeFixer(Node):
    def __init__(self):
        super().__init__('joint_time_fixer')
        self.pub = self.create_publisher(JointState, '/joint_states_fixed', 10)
        self.sub = self.create_subscription(JointState, '/joint_states', self.callback, 10)

    def callback(self, msg: JointState):
        # Override the robot's hardware timestamp with the laptop's current time
        # so RViz can render the TF tree correctly.
        msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = JointTimeFixer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
