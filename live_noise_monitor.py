#!/usr/bin/env python3
import websocket
import json
import threading
import time
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
import math
from collections import deque
import sys

# Buffer size for the scrolling window (e.g., 200 samples = a few seconds)
MAX_POINTS = 200

# Connect directly to the hardware to get RAW, UNFILTERED noise!
WS_URL = "ws://192.168.149.1:9090"

class HardwareNoiseMonitor:
    def __init__(self):
        # Data buffers
        self.times_odom = deque(maxlen=MAX_POINTS)
        self.odom_vx = deque(maxlen=MAX_POINTS)
        self.odom_wz = deque(maxlen=MAX_POINTS)
        
        self.times_imu = deque(maxlen=MAX_POINTS)
        self.imu_wx = deque(maxlen=MAX_POINTS)
        self.imu_wy = deque(maxlen=MAX_POINTS)
        self.imu_ax = deque(maxlen=MAX_POINTS)
        self.imu_ay = deque(maxlen=MAX_POINTS)
        
        self.times_scan = deque(maxlen=MAX_POINTS)
        self.scan_dist = deque(maxlen=MAX_POINTS)

        self.start_time = time.time()
        self.connected = False

    def on_message(self, ws, message):
        try:
            data = json.loads(message)
            if 'msg' not in data:
                return
            
            topic = data['topic']
            msg = data['msg']
            t = time.time() - self.start_time
            
            if topic == '/odom':
                self.times_odom.append(t)
                self.odom_vx.append(float(msg['twist']['twist']['linear']['x']))
                self.odom_wz.append(float(msg['twist']['twist']['angular']['z']))
                
            elif topic == '/imu_corrected':
                self.times_imu.append(t)
                self.imu_wx.append(float(msg['angular_velocity']['x']))
                self.imu_wy.append(float(msg['angular_velocity']['y']))
                self.imu_ax.append(float(msg['linear_acceleration']['x']))
                self.imu_ay.append(float(msg['linear_acceleration']['y']))
                
            elif topic == '/scan_raw':
                angle_min = float(msg['angle_min'])
                angle_inc = float(msg['angle_increment'])
                if angle_inc == 0:
                    return
                
                # Raw ranges direct from hardware
                ranges = msg['ranges']
                idx_zero = int(round(-angle_min / angle_inc)) % len(ranges)
                
                num_rays = int(abs(math.radians(10) / angle_inc))
                start_idx = (idx_zero - num_rays) % len(ranges)
                end_idx = (idx_zero + num_rays) % len(ranges)
                
                if start_idx < end_idx:
                    cone_ranges = ranges[start_idx:end_idx]
                else:
                    cone_ranges = ranges[start_idx:] + ranges[:end_idx]
                    
                # Parse raw JSON array values
                parsed = []
                for r in cone_ranges:
                    if r is not None:
                        val = float(r)
                        if not math.isinf(val) and not math.isnan(val) and val > 0.1:
                            parsed.append(val)
                
                if parsed:
                    self.times_scan.append(t)
                    self.scan_dist.append(sum(parsed) / len(parsed))
                    
        except Exception as e:
            pass

    def on_open(self, ws):
        print("Connected to Hardware! Getting RAW unfiltered data...")
        self.connected = True
        # Subscribe to RAW hardware topics
        ws.send(json.dumps({"op": "subscribe", "topic": "/odom"}))
        ws.send(json.dumps({"op": "subscribe", "topic": "/imu_corrected"}))
        ws.send(json.dumps({"op": "subscribe", "topic": "/scan_raw", "throttle_rate": 100, "queue_length": 1}))

    def run_ws(self):
        while True:
            try:
                ws = websocket.WebSocketApp(
                    WS_URL,
                    on_open=self.on_open,
                    on_message=self.on_message
                )
                ws.run_forever(ping_interval=10, ping_timeout=5)
            except Exception:
                pass
            time.sleep(1)


def main():
    monitor = HardwareNoiseMonitor()
    
    # Run websocket in background
    ws_thread = threading.Thread(target=monitor.run_ws, daemon=True)
    ws_thread.start()

    # --- Setup Matplotlib Figure ---
    plt.style.use('dark_background')
    fig, (ax1, ax2, ax3, ax4) = plt.subplots(4, 1, figsize=(10, 10))
    fig.canvas.manager.set_window_title('Live RAW Hardware Noise Monitor')
    fig.suptitle('RAW Unfiltered Hardware Sensor Monitor', fontsize=16, color='cyan')

    # Odometry noise (rf2o)
    line_vx, = ax1.plot([], [], label='Linear vx (rf2o)', color='#00ff00', lw=2)
    line_wz, = ax1.plot([], [], label='Angular wz (rf2o)', color='#ff00ff', lw=2)
    ax1.set_title('RAW Odometry Jitter (causes body drift)', color='white')
    ax1.set_ylabel('Velocity (m/s or rad/s)')
    ax1.grid(True, alpha=0.2)
    ax1.legend(loc='upper left')

    # IMU Gyro noise (vibration)
    line_wx, = ax2.plot([], [], label='Gyro Roll wx', color='#ff3333', lw=1.5)
    line_wy, = ax2.plot([], [], label='Gyro Pitch wy', color='#33ccff', lw=1.5)
    ax2.set_title('RAW IMU Gyroscope Noise (motor vibration)', color='white')
    ax2.set_ylabel('Rotation (rad/s)')
    ax2.grid(True, alpha=0.2)
    ax2.legend(loc='upper left')

    # IMU Accel noise
    line_ax, = ax3.plot([], [], label='Accel X', color='#ffff33', lw=1.5)
    line_ay, = ax3.plot([], [], label='Accel Y', color='#ff9933', lw=1.5)
    ax3.set_title('RAW IMU Accelerometer Noise', color='white')
    ax3.set_ylabel('Accel (m/s²)')
    ax3.grid(True, alpha=0.2)
    ax3.legend(loc='upper left')

    # LiDAR noise
    line_scan, = ax4.plot([], [], label='Forward Beam Dist', color='#ff00ff', lw=1.5)
    ax4.set_title('RAW LiDAR Measurement Noise (zoom to see ±2mm fuzziness)', color='white')
    ax4.set_ylabel('Distance (m)')
    ax4.set_xlabel('Time (s)')
    ax4.grid(True, alpha=0.2)
    ax4.legend(loc='upper left')

    def update(frame):
        # Update Odometry Plot
        if len(monitor.times_odom) > 0:
            times = list(monitor.times_odom)
            ax1.set_xlim(times[0], times[-1] + 0.1)
            ax1.set_ylim(-0.2, 0.2) 
            line_vx.set_data(times, list(monitor.odom_vx))
            line_wz.set_data(times, list(monitor.odom_wz))

        # Update IMU Gyro Plot
        if len(monitor.times_imu) > 0:
            times = list(monitor.times_imu)
            ax2.set_xlim(times[0], times[-1] + 0.1)
            ax2.set_ylim(-0.5, 0.5) 
            line_wx.set_data(times, list(monitor.imu_wx))
            line_wy.set_data(times, list(monitor.imu_wy))
            
            # Update IMU Accel Plot
            ax3.set_xlim(times[0], times[-1] + 0.1)
            ax3.set_ylim(-1.5, 1.5)
            line_ax.set_data(times, list(monitor.imu_ax))
            line_ay.set_data(times, list(monitor.imu_ay))

        # Update LiDAR Plot
        if len(monitor.times_scan) > 0:
            times = list(monitor.times_scan)
            dists = list(monitor.scan_dist)
            ax4.set_xlim(times[0], times[-1] + 0.1)
            
            current_dist = dists[-1]
            ax4.set_ylim(current_dist - 0.05, current_dist + 0.05)
            line_scan.set_data(times, dists)

        return line_vx, line_wz, line_wx, line_wy, line_ax, line_ay, line_scan

    ani = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)
    
    plt.tight_layout()
    plt.show()

if __name__ == '__main__':
    main()
