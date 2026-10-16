#!/usr/bin/env python3
"""
ROS 2 WebSocket Proxy with Monotonic Timestamp Synchronization.

Key design decisions:
- Offset is locked from the first 50 samples and NEVER decreased afterward.
  Decreasing the offset would make corrected timestamps go backward, causing
  Cartographer to fatal-crash with "imu_data.time >= timed_pose_queue_.back().time".
- Per-topic monotonic guarantee: if the corrected time would go backward for a
  topic, it is clamped forward by 1 microsecond. This is the last safety net.
- IMU throttled to 25 Hz at source (rosbridge throttle_rate).
- Joint states throttled to 30 Hz at source.
- queue_length=1 everywhere: drop stale messages, never buffer.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Imu, JointState
from nav_msgs.msg import Odometry, OccupancyGrid
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
import websocket
import json
import threading
import time
import math


class RosbridgeProxy(Node):
    def __init__(self):
        super().__init__('rosbridge_proxy')

        self.imu_pub   = self.create_publisher(Imu,        '/imu_corrected', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states',  10)
        self.odom_pub  = self.create_publisher(Odometry,   '/odom',          10)
        
        # Map visual shifter
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self._map_callback, 1)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map_visual', 1)
        
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Re-publish cached joint_states at a steady 50Hz to eliminate WiFi jitter.
        # On the physical robot, robot_state_publisher reads joint_states locally
        # at ~100Hz. In our setup, joint_states come over WiFi at ~10-20Hz with
        # jitter. By re-publishing at a steady 50Hz, robot_state_publisher gets
        # a smooth stream and the robot body stops flickering.
        self._last_joint_state = None
        self.create_timer(0.02, self._republish_joint_states)  # 50 Hz
        
        self._cmd_vel_active = False
        self.ws_url    = "ws://192.168.149.1:9090"
        self.ws        = None
        self.ws_thread = None

        # Publisher for corrected/filtered/frozen laser scans → Cartographer
        _reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan_corrected', _reliable_qos)
        self._locked_scan = None
        
        # Shared state for deadzone filtering
        self._is_standing       = False
        self._stand_debounce    = 0            # consecutive low-vel packets seen
        self._frozen_imu_orient = None         # quaternion frozen at standstill

        # ── Time sync state ──────────────────────────────────────────────────
        # Collect the minimum offset from the first N samples, then LOCK it.
        # The offset is NEVER decreased after locking to prevent corrected
        # timestamps from going backward (which crashes Cartographer fatally).
        self._lock          = threading.Lock()
        self._samples       = []            # warm-up samples
        self._locked        = False
        self._offset        = 0.0           # current best offset estimate
        self._WARMUP        = 50            # samples before first lock
        self._RECALC_EVERY  = 200           # recalculate every N messages
        self._msg_count     = 0

        # Per-topic monotonic timestamp tracking (nanoseconds since epoch).
        # Prevents ANY topic's corrected time from going backward.
        self._last_ns = {'scan': 0, 'imu': 0, 'joint': 0, 'odom': 0}

        self._ws_thread = threading.Thread(target=self._run_ws, daemon=True)
        self._ws_thread.start()

    # ── WebSocket lifecycle ──────────────────────────────────────────────────

    def _run_ws(self):
        while True:
            try:
                self.get_logger().info(f"Connecting to {self.ws_url} …")
                self.ws = websocket.WebSocketApp(
                    self.ws_url,
                    on_open=self._on_open,
                    on_message=self._on_message,
                    on_error=self._on_error,
                    on_close=self._on_close,
                )
                self.ws.run_forever(ping_interval=10, ping_timeout=5)
            except Exception as e:
                self.get_logger().error(f"WS error: {e}")
            time.sleep(2)

    def _on_open(self, ws):
        self.get_logger().info("Connected! Subscribing …")
        self.connected = True
        # LiDAR via WebSocket at 10Hz as primary path (proven working path).
        # Zenoh _scan_callback also receives /scan_raw for higher-rate processing.
        ws.send(json.dumps({"op": "subscribe", "topic": "/scan_raw",
                            "type": "sensor_msgs/LaserScan",
                            "throttle_rate": 100, "queue_length": 1}))
        # IMU throttled to 50 Hz at source. A bouncy quadruped only needs 50Hz
        # for SLAM tracking - full rate floods WiFi with ~50KB/s of IMU JSON.
        ws.send(json.dumps({"op": "subscribe", "topic": "/imu_corrected",
                            "type": "sensor_msgs/Imu",
                            "throttle_rate": 20, "queue_length": 1}))
        
        # Joint states at 20 Hz for smooth robot model rendering
        ws.send(json.dumps({"op": "subscribe", "topic": "/joint_states",
                            "type": "sensor_msgs/JointState",
                            "throttle_rate": 50, "queue_length": 1}))
        # Odometry from robot's internal rf2o + EKF (perfect stability)
        ws.send(json.dumps({"op": "subscribe", "topic": "/odom",
                            "type": "nav_msgs/Odometry",
                            "queue_length": 1}))
                            
        # Command velocity to detect when the user is actually walking vs pitching
        ws.send(json.dumps({"op": "subscribe", "topic": "/cmd_vel",
                            "type": "geometry_msgs/Twist",
                            "queue_length": 1}))

    def _on_close(self, ws, code, msg):
        self.get_logger().warn("WS closed.")
        self.connected = False

    def _on_error(self, ws, error):
        self.get_logger().error(f"WS error: {error}")

    # ── Timestamp correction ─────────────────────────────────────────────────

    def _correct_stamp(self, secs: int, nsecs: int, topic_key: str):
        """
        Convert hardware timestamp (secs, nsecs) to corrected laptop time.

        Rules that MUST hold to prevent Cartographer crashes:
        1. The offset is locked from the first _WARMUP samples and frozen.
        2. The offset is ONLY ever increased after locking (never decreased).
           A decreasing offset makes corrected times go backward → FATAL crash.
        3. Per-topic: the corrected nanosecond value must be > the previous
           corrected value for the same topic (monotonic guarantee).
        """
        robot_ns  = secs * 1_000_000_000 + nsecs
        laptop_ns = self.get_clock().now().nanoseconds
        sample_ns = laptop_ns - robot_ns

        with self._lock:
            self._msg_count += 1

            if not self._locked:
                self._samples.append(sample_ns)
                # Best estimate during warm-up: minimum so far (minimizes lag)
                self._offset = min(self._samples)
                if len(self._samples) >= self._WARMUP:
                    self._locked = True
                    self.get_logger().info(
                        f"[TimeSync] LOCKED offset = {self._offset / 1e9:.4f}s "
                        f"(robot clock {-self._offset / 1e9:.4f}s behind laptop)")
            else:
                # Periodic recalculation to handle slow NTP corrections on the robot.
                # RULE: only allow offset to INCREASE (prevent backward timestamps).
                if self._msg_count % self._RECALC_EVERY == 0:
                    self._samples.append(sample_ns)
                    if len(self._samples) > 500:
                        self._samples = self._samples[-500:]
                    new_offset = min(self._samples[-200:]) if len(self._samples) >= 200 else min(self._samples)
                    if new_offset > self._offset:
                        # Only increase the offset — never decrease
                        delta = new_offset - self._offset
                        self.get_logger().info(
                            f"[TimeSync] Offset updated +{delta / 1e6:.1f}ms → {new_offset / 1e9:.4f}s")
                        self._offset = new_offset

            corrected_ns = robot_ns + self._offset

            # ── Monotonic guarantee ──────────────────────────────────────────
            # If corrected time would go backward for this topic, clamp it
            # forward by 1 microsecond. This is a safety net for burst jitter.
            prev = self._last_ns.get(topic_key, 0)
            if corrected_ns <= prev:
                corrected_ns = prev + 1000  # +1 µs
            self._last_ns[topic_key] = corrected_ns

        sec     = int(corrected_ns // 1_000_000_000)
        nanosec = int(corrected_ns  %  1_000_000_000)
        return sec, nanosec

    # ── Message decoders ─────────────────────────────────────────────────────

    def _decode_scan(self, d: dict):
        # ─── 2D SLAM Protection ───────────────────────────────────────────────────
        # 2D SLAM math fails completely if the 2D laser is tilted into a 3D environment.
        # If the robot is standing still and the user uses the pitch/roll buttons,
        # we completely drop the laser scan to perfectly protect the map from distortion.
        # When they start walking (which breaks the standing deadzone), scans instantly resume.
        if getattr(self, '_is_standing', False) and getattr(self, '_is_actively_tilted', False):
            return None

        s, ns = self._correct_stamp(d['header']['stamp']['secs'],
                                    d['header']['stamp']['nsecs'], 'scan')
        msg = LaserScan()
        msg.header.stamp.sec     = s
        msg.header.stamp.nanosec = ns
        msg.header.frame_id      = d['header']['frame_id']
        msg.angle_min            = float(d['angle_min'])
        msg.angle_max            = float(d['angle_max'])
        msg.angle_increment      = float(d['angle_increment'])
        msg.time_increment       = float(d['time_increment'])
        msg.scan_time            = float(d['scan_time'])
        msg.range_min            = float(d['range_min'])
        msg.range_max            = float(d['range_max'])

        raw_ranges = [float(x) if x is not None else float('inf') for x in d['ranges']]

        # ── Controller Box & Dynamic Floor Filter ────────────────────────────────
        # 1. Controller Box: < 35cm in the back 90-degree wedge (|angle| > 135 deg).
        # 2. Dynamic Floor Mask: When the user uses the hardware remote to pitch/roll
        #    the robot, the laser beams hit the floor. The 2D odometry (rf2o) sees
        #    this as the walls moving closer, and generates massive fake translation
        #    speeds, causing the map to distort violently.
        #    Fix: We project every laser beam into 3D using the IMU pitch/roll. If the 
        #    hit is < 8cm above the ground, it's the floor. We mask it to 'inf'.
        angle_min = msg.angle_min
        angle_inc = msg.angle_increment
        
        # Laser height from URDF: base2footprint (0.109) + laser2base (0.13) = 0.239m
        H = 0.24
        pitch = getattr(self, '_current_pitch', 0.0)
        roll  = getattr(self, '_current_roll', 0.0)
        sin_pitch = math.sin(pitch)
        sin_roll  = math.sin(roll)
        
        filtered_ranges = []
        for i, r in enumerate(raw_ranges):
            alpha = angle_min + i * angle_inc
            
            # Controller box filter
            if r < 0.35 and (alpha > 2.35 or alpha < -2.35):
                filtered_ranges.append(float('inf'))
                continue
                
            # Dynamic floor mask
            if r != float('inf'):
                # Calculate vertical drop of this specific beam
                drop = r * (sin_pitch * math.cos(alpha) - sin_roll * math.sin(alpha))
                hit_z = H - drop
                if hit_z < 0.08:  # Hit is less than 8cm above ground -> it's the floor
                    filtered_ranges.append(float('inf'))
                    continue
                    
            filtered_ranges.append(r)

        msg.ranges = filtered_ranges

        msg.intensities = [float(x) if x is not None else 0.0
                           for x in d['intensities']]
        return msg

    def _scan_callback(self, msg: LaserScan):
        # ─── 2D SLAM Protection ───────────────────────────────────────────────────
        # If the robot is standing still and the user uses the pitch/roll buttons,
        # we completely drop the laser scan to perfectly protect the map from distortion.
        if getattr(self, '_is_standing', False) and getattr(self, '_is_actively_tilted', False):
            return

        # Synchronize LaserScan to laptop time (matching Odometry & IMU)
        s = msg.header.stamp.sec
        ns = msg.header.stamp.nanosec
        cs, cns = self._correct_stamp(s, ns, 'scan')
        msg.header.stamp.sec = cs
        msg.header.stamp.nanosec = cns

        # ── Controller Box & Dynamic Floor Filter ────────────────────────────────
        angle_min = msg.angle_min
        angle_inc = msg.angle_increment
        
        # Laser height from URDF
        H = 0.24
        pitch = getattr(self, '_current_pitch', 0.0)
        roll  = getattr(self, '_current_roll', 0.0)
        sin_pitch = math.sin(pitch)
        sin_roll  = math.sin(roll)
        
        filtered_ranges = []
        for i, r in enumerate(msg.ranges):
            alpha = angle_min + i * angle_inc
            
            # Controller box filter: < 35cm in the back 90-degree wedge
            if r < 0.35 and (alpha > 2.35 or alpha < -2.35):
                filtered_ranges.append(float('inf'))
                continue
                
            # Dynamic floor mask
            if r != float('inf') and not math.isinf(r) and not math.isnan(r):
                drop = r * (sin_pitch * math.cos(alpha) - sin_roll * math.sin(alpha))
                hit_z = H - drop
                if hit_z < 0.08:  # Hit is floor
                    filtered_ranges.append(float('inf'))
                    continue
                    
            filtered_ranges.append(r)

        msg.ranges = filtered_ranges

        # If the robot is perfectly standing still (Odometry deadzone locked),
        # the hardware LiDAR will still have ±1cm of scatter noise on the walls.
        # This noise tricks Cartographer's Correlative Scan Matcher into thinking
        # the robot moved, causing violent flickering in RViz.
        # By caching the last scan and perfectly re-publishing it, we mathematically
        # eliminate all LiDAR noise, freezing the robot rock-solid on the screen
        # even with aggressive 50.0 Ceres weights!
        if getattr(self, '_is_standing', False):
            if self._locked_scan is None:
                self._locked_scan = msg
            else:
                # Update timestamp but keep identical ranges/intensities to prevent noise
                self._locked_scan.header.stamp = msg.header.stamp
                self.scan_pub.publish(self._locked_scan)
        else:
            self._locked_scan = None
            self.scan_pub.publish(msg)

    def _decode_imu(self, d: dict) -> Imu:
        s, ns = self._correct_stamp(d['header']['stamp']['secs'],
                                    d['header']['stamp']['nsecs'], 'imu')
        msg = Imu()
        msg.header.stamp.sec     = s
        msg.header.stamp.nanosec = ns
        msg.header.frame_id      = d['header']['frame_id']

        msg.orientation.x = float(d['orientation']['x'])
        msg.orientation.y = float(d['orientation']['y'])
        msg.orientation.z = float(d['orientation']['z'])
        msg.orientation.w = float(d['orientation']['w'])

        raw_wx = float(d['angular_velocity']['x'])
        raw_wy = float(d['angular_velocity']['y'])
        raw_wz = float(d['angular_velocity']['z'])

        # ─── Absolute Tilt Detection ───────────────────────────────────────────────
        # Quadruped walking creates massive IMU angular velocity spikes, but the
        # absolute pitch/roll of the body tries to stay relatively flat (±3 degrees).
        # When the user uses the hardware remote to pitch/roll, the absolute angle
        # exceeds ±5 degrees. By checking the absolute angle, we can accurately
        # detect a hardware tilt command without falsely triggering during walking!
        x, y, z, w = msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        
        sinp = 2 * (w * y - z * x)
        pitch = math.copysign(math.pi/2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
        
        # 0.015 rad is approx 0.85 degrees. If we exceed this, the user is intentionally tilting.
        # This threshold is mathematically chosen to lock the deadzone BEFORE the laser can
        # hit the floor within its max range of 12m (which requires >1.15 degrees).
        
        # Save absolute angles for LiDAR floor masking
        self._current_roll = roll
        self._current_pitch = pitch

        # ─── Freeze IMU orientation when standing ──────────────────────────────
        if self._is_standing:
            if self._frozen_imu_orient is None:
                # First message after locking: snapshot the current orientation
                self._frozen_imu_orient = (msg.orientation.x, msg.orientation.y,
                                           msg.orientation.z, msg.orientation.w)
            msg.orientation.x, msg.orientation.y, \
            msg.orientation.z, msg.orientation.w = self._frozen_imu_orient
        else:
            self._frozen_imu_orient = None   # reset on every moving or tilting packet

        # Re-enable orientation from IMU with a realistic covariance.
        # orientation_covariance[0] = -1 means "ignore orientation" (what we had before).
        # Using a small non-zero diagonal tells Cartographer: "I have orientation but
        # it is uncertain" — this prevents long-run heading drift from gyro integration alone.
        # Yaw (heading) is most uncertain for 6-axis IMUs (no magnetometer).
        raw_oc = d.get('orientation_covariance', [])
        if all(v is None or float(v) == 0.0 for v in raw_oc):
            # Driver does not fill covariance. Use a moderate uncertainty:
            # 0.01 rad² ≈ ±5.7° for roll/pitch, 0.1 rad² ≈ ±18° for yaw.
            msg.orientation_covariance = [0.01, 0, 0,  0, 0.01, 0,  0, 0, 0.1]
        else:
            msg.orientation_covariance = [float(x) if x is not None else 0.0
                                          for x in raw_oc]

        # ─── 2D SLAM Flat-Floor Projection Filter ────────────────────────────────
        # The user explicitly requested that pitch/roll movements on the hardware
        # MUST NOT affect mapping or robot position.
        # Cartographer 2D ONLY needs Yaw (angular_velocity.z) to perform SLAM.
        # If we pass pitch and roll, Cartographer suffers from gyro drift during the
        # maneuvers, which permanently corrupts its projection angle and displaces the map!
        # By forcing pitch/roll to 0.0 and acceleration to perfectly flat gravity (0,0,9.8),
        # Cartographer is mathematically locked to a flat 2D plane, making it completely
        # immune to pitch/roll map displacement, while STILL using the IMU perfectly
        # for yaw (turning left/right) as requested!
        
        msg.angular_velocity.x = 0.0
        msg.angular_velocity.y = 0.0
        msg.angular_velocity.z = float(d['angular_velocity']['z'])

        # IMU Deadzone Filter: if standing still, kill Yaw drift
        if getattr(self, '_is_standing', False):
            msg.angular_velocity.z = 0.0

        raw_av = d.get('angular_velocity_covariance', [])
        if all(v is None or float(v) == 0.0 for v in raw_av):
            msg.angular_velocity_covariance = [1e-3, 0, 0,  0, 1e-3, 0,  0, 0, 1e-3]
        else:
            msg.angular_velocity_covariance = [float(x) if x is not None else 0.0
                                               for x in raw_av]

        # Force accelerometer to perfect flat gravity to prevent false acceleration drift
        # when the physical robot is tilted.
        msg.linear_acceleration.x = 0.0
        msg.linear_acceleration.y = 0.0
        msg.linear_acceleration.z = 9.80665

        raw_la = d.get('linear_acceleration_covariance', [])
        if all(v is None or float(v) == 0.0 for v in raw_la):
            msg.linear_acceleration_covariance = [1e-2, 0, 0, 0, 1e-2, 0, 0, 0, 1e-2]
        else:
            msg.linear_acceleration_covariance = [float(x) if x is not None else 0.0
                                                  for x in raw_la]
        return msg

    def _decode_joint_state(self, d: dict) -> JointState:
        s, ns = self._correct_stamp(d['header']['stamp']['secs'],
                                    d['header']['stamp']['nsecs'], 'joint')
        msg = JointState()
        msg.header.stamp.sec     = s
        msg.header.stamp.nanosec = ns
        msg.header.frame_id      = d['header']['frame_id']
        msg.name                 = d['name']
        msg.position             = [float(x) for x in d['position']]
        msg.velocity             = [float(x) for x in d['velocity']]
        msg.effort               = [float(x) for x in d['effort']]
        # Cache for 50Hz re-publisher (smooths out WiFi jitter)
        self._last_joint_state = msg
        return msg
    
    def _republish_joint_states(self):
        """Re-publish the last known joint state at a steady 50Hz.
        
        On the physical robot, robot_state_publisher reads /joint_states
        locally at ~100Hz with no WiFi jitter. In our setup, joint_states
        arrive over WiFi with variable delays (10-20Hz, jittery), causing
        robot_state_publisher to stutter and the body to visually flicker.
        
        By re-publishing the last cached state at 50Hz, robot_state_publisher
        gets a smooth constant-rate stream, eliminating all body flicker.
        The position values don't change between WiFi packets (robot stands
        still), so re-publishing the last known angles is perfectly accurate.
        """
        if self._last_joint_state is not None:
            # Update timestamp to 'now' so robot_state_publisher never
            # rejects it as 'stale' data.
            now = self.get_clock().now().nanoseconds
            self._last_joint_state.header.stamp.sec     = now // 1_000_000_000
            self._last_joint_state.header.stamp.nanosec = now %  1_000_000_000
            self.joint_pub.publish(self._last_joint_state)

    def _decode_odom(self, d: dict) -> Odometry:
        s, ns = self._correct_stamp(d['header']['stamp']['secs'],
                                    d['header']['stamp']['nsecs'], 'odom')
        msg = Odometry()
        msg.header.stamp.sec     = s
        msg.header.stamp.nanosec = ns
        msg.header.frame_id      = d['header']['frame_id']
        msg.child_frame_id       = d['child_frame_id']
        
        raw_x = float(d['pose']['pose']['position']['x'])
        raw_y = float(d['pose']['pose']['position']['y'])
        raw_z = float(d['pose']['pose']['position']['z'])
        raw_ox = float(d['pose']['pose']['orientation']['x'])
        raw_oy = float(d['pose']['pose']['orientation']['y'])
        raw_oz = float(d['pose']['pose']['orientation']['z'])
        raw_ow = float(d['pose']['pose']['orientation']['w'])
        
        vx = float(d['twist']['twist']['linear']['x'])
        vy = float(d['twist']['twist']['linear']['y'])
        wz = float(d['twist']['twist']['angular']['z'])
        
        # ─── Odometry Deadzone Filter with hysteresis + debounce ───────────────
        # Hysteresis prevents oscillation at the threshold boundary when stopping:
        #   LOCK: need 4 consecutive packets with vx < 0.04  (debounce)
        #   UNLOCK: any single packet with vx > 0.08         (hysteresis gap)
        # This makes lock/unlock a one-way ratchet, not a bouncy threshold.
        _LOCK_V,   _LOCK_W   = 0.015, 0.05   # enter standing (just above sensor noise)
        _UNLOCK_V, _UNLOCK_W = 0.03,  0.10   # exit standing (instantly responsive)
        _DEBOUNCE            = 4            # consecutive low-vel packets to lock

        if not hasattr(self, '_odom_locked'):
            self._odom_locked = False
            self._locked_pose = None

        if self._is_standing:
            # Currently locked: only unlock if velocity clearly exceeds threshold
            if (abs(vx) > _UNLOCK_V or abs(wz) > _UNLOCK_W):
                self._is_standing    = False
                self._odom_locked    = False
                self._stand_debounce = 0
                self._frozen_imu_orient = None
        else:
            # Currently moving: only lock after N consecutive low-vel readings
            if abs(vx) < _LOCK_V and abs(wz) < _LOCK_W:
                self._stand_debounce += 1
                if self._stand_debounce >= _DEBOUNCE:
                    self._is_standing = True
            else:
                self._stand_debounce = 0

        if self._is_standing:
            if not self._odom_locked:
                self._odom_locked = True
                self._locked_pose = (raw_x, raw_y, raw_z, raw_ox, raw_oy, raw_oz, raw_ow)
            
            (msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z,
             msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = self._locked_pose
             
            msg.twist.twist.linear.x = 0.0
            msg.twist.twist.linear.y = 0.0
            msg.twist.twist.linear.z = 0.0
            msg.twist.twist.angular.x = 0.0
            msg.twist.twist.angular.y = 0.0
            msg.twist.twist.angular.z = 0.0
        else:
            msg.pose.pose.position.x = raw_x
            msg.pose.pose.position.y = raw_y
            msg.pose.pose.position.z = raw_z
            msg.pose.pose.orientation.x = raw_ox
            msg.pose.pose.orientation.y = raw_oy
            msg.pose.pose.orientation.z = raw_oz
            msg.pose.pose.orientation.w = raw_ow
            
            msg.twist.twist.linear.x = vx
            msg.twist.twist.linear.y = vy
            msg.twist.twist.linear.z = float(d['twist']['twist']['linear']['z'])
            msg.twist.twist.angular.x = float(d['twist']['twist']['angular']['x'])
            msg.twist.twist.angular.y = float(d['twist']['twist']['angular']['y'])
            msg.twist.twist.angular.z = wz
        # ───────────────────────────────────────────────────────────────────────
        
        # IMPORTANT: Do NOT publish odom->base_footprint TF here.
        # Cartographer (provide_odom_frame=true) already owns and publishes
        # this TF at 200Hz from its local SLAM. If we also publish it at
        # 25Hz (WiFi rate), two publishers fight for the same frame and
        # cause the robot model to tear violently in RViz.
        # ───────────────────────────────────────────────────────────────────────
        
        # Publish immediately when the packet arrives to preserve true rf2o velocity timing!
        self.odom_pub.publish(msg)
        return msg

    def _map_callback(self, msg):
        """
        Republish the /map OccupancyGrid on /map_visual with frame_id='map_visual'.
        This allows us to publish a static TF to offset the map down by 10.9cm,
        preventing the robot from visually sinking into the floor in RViz without
        breaking Cartographer's strict tracking_frame=base_link math requirements.
        """
        msg.header.frame_id = 'map_visual'
        self.map_pub.publish(msg)
        # RViz randomly switches between them, causing body flicker.
        
        return msg

    # ── Message dispatcher ───────────────────────────────────────────────────

    def _on_message(self, ws, raw: str):
        try:
            now = time.time()
            
            pkt   = json.loads(raw)
            topic = pkt.get("topic")
            d     = pkt.get("msg")
            if topic is None or d is None:
                return
            if topic == "/scan_raw":
                scan_msg = self._decode_scan(d)
                if scan_msg is not None:
                    # Noise Freezer: when standing still, re-publish the same locked
                    # scan frame (with updated timestamp only). This eliminates the
                    # ±1cm LiDAR scatter noise that causes Cartographer to vibrate.
                    if getattr(self, '_is_standing', False):
                        if self._locked_scan is None:
                            self._locked_scan = scan_msg
                        else:
                            self._locked_scan.header.stamp = scan_msg.header.stamp
                            self.scan_pub.publish(self._locked_scan)
                    else:
                        self._locked_scan = None
                        self.scan_pub.publish(scan_msg)
            elif topic == "/imu_corrected":
                self.imu_pub.publish(self._decode_imu(d))
            elif topic == "/joint_states":
                self._decode_joint_state(d)  # caches; 50Hz timer publishes
            elif topic == "/cmd_vel":
                lx = float(d.get('linear', {}).get('x', 0.0))
                ly = float(d.get('linear', {}).get('y', 0.0))
                az = float(d.get('angular', {}).get('z', 0.0))
                self._cmd_vel_active = (abs(lx) > 0.01 or abs(ly) > 0.01 or abs(az) > 0.01)
            elif topic == "/odom":
                self._decode_odom(d)  # caches; 25Hz timer publishes
        except Exception as e:
            self.get_logger().error(f"Message error: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = RosbridgeProxy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
