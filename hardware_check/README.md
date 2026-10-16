# Hardware Check & Diagnostics Scripts

This folder contains standalone scripts to inspect, test, and monitor hardware sensor data and SLAM measurements.

## Scripts Overview

1. **[`lidar_obstacle_map.py`](file:///home/laveesh/pug2_ws/hardware_check/lidar_obstacle_map.py)**
   - Interactive 2D LiDAR obstacle distance viewer with live Cartographer/SLAM map background.
   - Run: `python3 hardware_check/lidar_obstacle_map.py`

2. **[`live_noise_monitor.py`](file:///home/laveesh/pug2_ws/hardware_check/live_noise_monitor.py)**
   - Live visualizer connecting to hardware websocket (`ws://192.168.149.1:9090`) to monitor raw IMU and odometry noise in real time.
   - Run: `python3 hardware_check/live_noise_monitor.py`

3. **[`measure_all_directions.py`](file:///home/laveesh/pug2_ws/hardware_check/measure_all_directions.py)**
   - 4-way distance measurement tool using LiDAR (`/scan_raw` or `/scan`) to display obstacle clearance in Forward, Backward, Left, and Right directions.
   - Run: `python3 hardware_check/measure_all_directions.py`

4. **[`measure_local_position.py`](file:///home/laveesh/pug2_ws/hardware_check/measure_local_position.py)**
   - Monitors robot relative TF displacement from initial pose alongside obstacle distances.
   - Run: `python3 hardware_check/measure_local_position.py`

5. **[`measure_position_and_obstacle.py`](file:///home/laveesh/pug2_ws/hardware_check/measure_position_and_obstacle.py)**
   - Combined position tracking and obstacle distance monitor with jitter-stabilization filters.
   - Run: `python3 hardware_check/measure_position_and_obstacle.py`
