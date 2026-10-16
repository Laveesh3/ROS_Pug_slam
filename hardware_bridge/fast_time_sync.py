#!/usr/bin/env python3
"""
Native ROS 2 Fast Time Synchronizer.

Subscribes to raw Zenoh-bridged sensor topics (which carry the robot's hardware
timestamps), corrects them to match the laptop clock, and re-publishes them so
Cartographer receives data with correct timestamps.

The offset is computed from the first 50 samples and permanently locked.
This prevents the 6-minute lag that occurs when the robot's hardware clock
drifts from the laptop.
"""
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan, Imu, JointState
from nav_msgs.msg import Odometry
import threading


class FastTimeSync(Node):
    def __init__(self):
        super().__init__('fast_time_sync')

        # QoS profiles
        sensor_qos = qos_profile_sensor_data
        odom_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        # Subscribers — raw hardware timestamps from Zenoh
        self.create_subscription(LaserScan, '/scan_raw', self.scan_cb, sensor_qos)
        self.create_subscription(Imu, '/imu_corrected', self.imu_cb, sensor_qos)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, sensor_qos)
        self.create_subscription(Odometry, '/odom', self.odom_cb, odom_qos)

        # Publishers — corrected timestamps for Cartographer & robot_state_publisher
        self.scan_pub = self.create_publisher(LaserScan, '/scan_synced', sensor_qos)
        self.imu_pub = self.create_publisher(Imu, '/imu_synced', sensor_qos)
        self.joint_pub = self.create_publisher(JointState, '/joint_states_synced', sensor_qos)
        self.odom_pub = self.create_publisher(Odometry, '/odom_synced', odom_qos)

        # Time-offset tracking
        self._lock = threading.Lock()
        self._offset_samples = []
        self._locked_offset = None  # None = not yet locked
        self._sample_count = 0

        self.get_logger().info('FastTimeSync started. Collecting offset samples...')

    # -------------------------------------------------------------------------
    # Time correction logic
    # -------------------------------------------------------------------------

    def _get_corrected_time(self, stamp):
        """Return (sec, nanosec) after applying the laptop←→hardware offset."""
        robot_t = stamp.sec + stamp.nanosec * 1e-9
        laptop_t = self.get_clock().now().nanoseconds * 1e-9

        with self._lock:
            if self._locked_offset is None:
                # Collect samples until we have enough
                self._offset_samples.append(laptop_t - robot_t)
                self._sample_count += 1
                # Use the current minimum as a running estimate
                offset = min(self._offset_samples)
                if self._sample_count >= 50:
                    self._locked_offset = offset
                    self.get_logger().info(
                        f'TIME OFFSET LOCKED: {self._locked_offset:.4f}s '
                        f'(robot clock is {-self._locked_offset:.4f}s behind laptop)')
            else:
                offset = self._locked_offset

        corrected = robot_t + offset
        sec = int(corrected)
        nanosec = int((corrected - sec) * 1e9)
        # Guard against negative nanoseconds from float rounding
        if nanosec < 0:
            sec -= 1
            nanosec += 1_000_000_000
        return sec, nanosec

    def _fix_stamp(self, msg):
        """Mutate msg.header.stamp in place and return msg."""
        sec, nanosec = self._get_corrected_time(msg.header.stamp)
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = nanosec
        return msg

    # -------------------------------------------------------------------------
    # Callbacks
    # -------------------------------------------------------------------------

    def scan_cb(self, msg):
        self.scan_pub.publish(self._fix_stamp(msg))

    def imu_cb(self, msg):
        self.imu_pub.publish(self._fix_stamp(msg))

    def joint_cb(self, msg):
        self.joint_pub.publish(self._fix_stamp(msg))

    def odom_cb(self, msg):
        self.odom_pub.publish(self._fix_stamp(msg))


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = FastTimeSync()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass  # Ignore double-shutdown errors


if __name__ == '__main__':
    main()
