#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Imu, JointState
import websocket
import json
import threading
import time

class RosbridgeProxy(Node):
    def __init__(self):
        super().__init__('rosbridge_proxy')
        
        self.scan_pub = self.create_publisher(LaserScan, '/scan_raw', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu_corrected', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        
        self.ws_url = "ws://192.168.149.1:9090"
        self.ws = None
        self.connected = False
        
        self.connect_thread = threading.Thread(target=self.ws_thread)
        self.connect_thread.daemon = True
        self.connect_thread.start()

    def ws_thread(self):
        while True:
            try:
                self.get_logger().info(f"Connecting to {self.ws_url}...")
                self.ws = websocket.WebSocketApp(self.ws_url,
                                                 on_message=self.on_message,
                                                 on_error=self.on_error,
                                                 on_close=self.on_close,
                                                 on_open=self.on_open)
                self.ws.run_forever(ping_interval=10, ping_timeout=5)
            except Exception as e:
                self.get_logger().error(f"WebSocket error: {e}")
            time.sleep(2)

    def on_open(self, ws):
        self.get_logger().info("WebSocket connected! Subscribing to topics...")
        self.connected = True
        
        # Subscribe to /scan_raw
        ws.send(json.dumps({
            "op": "subscribe",
            "topic": "/scan_raw",
            "type": "sensor_msgs/LaserScan"
        }))
        
        # Subscribe to /imu_corrected
        ws.send(json.dumps({
            "op": "subscribe",
            "topic": "/imu_corrected",
            "type": "sensor_msgs/Imu"
        }))
        
        # Subscribe to /joint_states
        ws.send(json.dumps({
            "op": "subscribe",
            "topic": "/joint_states",
            "type": "sensor_msgs/JointState"
        }))

    def on_close(self, ws, close_status_code, close_msg):
        self.get_logger().warn("WebSocket closed.")
        self.connected = False

    def on_error(self, ws, error):
        self.get_logger().error(f"WebSocket error: {error}")

    def dict_to_scan(self, msg_dict):
        scan = LaserScan()
        # header
        scan.header.stamp.sec = msg_dict['header']['stamp']['secs']
        scan.header.stamp.nanosec = msg_dict['header']['stamp']['nsecs']
        scan.header.frame_id = msg_dict['header']['frame_id']
        
        scan.angle_min = float(msg_dict['angle_min'])
        scan.angle_max = float(msg_dict['angle_max'])
        scan.angle_increment = float(msg_dict['angle_increment'])
        scan.time_increment = float(msg_dict['time_increment'])
        scan.scan_time = float(msg_dict['scan_time'])
        scan.range_min = float(msg_dict['range_min'])
        scan.range_max = float(msg_dict['range_max'])
        scan.ranges = [float(x) if x is not None else float('inf') for x in msg_dict['ranges']]
        scan.intensities = [float(x) if x is not None else 0.0 for x in msg_dict['intensities']]
        return scan

    def dict_to_imu(self, msg_dict):
        imu = Imu()
        imu.header.stamp.sec = msg_dict['header']['stamp']['secs']
        imu.header.stamp.nanosec = msg_dict['header']['stamp']['nsecs']
        imu.header.frame_id = msg_dict['header']['frame_id']
        
        imu.orientation.x = float(msg_dict['orientation']['x'])
        imu.orientation.y = float(msg_dict['orientation']['y'])
        imu.orientation.z = float(msg_dict['orientation']['z'])
        imu.orientation.w = float(msg_dict['orientation']['w'])
        imu.orientation_covariance = [float(x) if x is not None else 0.0 for x in msg_dict['orientation_covariance']]
        
        imu.angular_velocity.x = float(msg_dict['angular_velocity']['x'])
        imu.angular_velocity.y = float(msg_dict['angular_velocity']['y'])
        imu.angular_velocity.z = float(msg_dict['angular_velocity']['z'])
        imu.angular_velocity_covariance = [float(x) if x is not None else 0.0 for x in msg_dict['angular_velocity_covariance']]
        
        imu.linear_acceleration.x = float(msg_dict['linear_acceleration']['x'])
        imu.linear_acceleration.y = float(msg_dict['linear_acceleration']['y'])
        imu.linear_acceleration.z = float(msg_dict['linear_acceleration']['z'])
        imu.linear_acceleration_covariance = [float(x) if x is not None else 0.0 for x in msg_dict['linear_acceleration_covariance']]
        return imu

    def dict_to_joint_state(self, msg_dict):
        js = JointState()
        js.header.stamp.sec = msg_dict['header']['stamp']['secs']
        js.header.stamp.nanosec = msg_dict['header']['stamp']['nsecs']
        js.header.frame_id = msg_dict['header']['frame_id']
        js.name = msg_dict['name']
        js.position = [float(x) for x in msg_dict['position']]
        js.velocity = [float(x) for x in msg_dict['velocity']]
        js.effort = [float(x) for x in msg_dict['effort']]
        return js

    def on_message(self, ws, message):
        try:
            data = json.loads(message)
            if "msg" in data and "topic" in data:
                topic = data.get("topic")
                msg_dict = data.get("msg")
                
                if topic == "/scan_raw":
                    scan_msg = self.dict_to_scan(msg_dict)
                    self.scan_pub.publish(scan_msg)
                elif topic == "/imu_corrected":
                    imu_msg = self.dict_to_imu(msg_dict)
                    self.imu_pub.publish(imu_msg)
                elif topic == "/joint_states":
                    js_msg = self.dict_to_joint_state(msg_dict)
                    self.joint_pub.publish(js_msg)
        except Exception as e:
            self.get_logger().error(f"Error processing message: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = RosbridgeProxy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
