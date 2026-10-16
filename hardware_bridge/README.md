# Hardware Bridge (ROS 1 Melodic <-> ROS 2 Jazzy)

This directory contains the bridge, tunnel, and proxy scripts that connect the robot hardware (running ROS 1 Melodic on Ubuntu 18.04) to the workstation (running ROS 2 Jazzy on Ubuntu 24.04).

## Architecture Overview

```
[ Robot: ROS 1 Melodic ]
       │
       ├── rosbridge_server (port 9090) ─── WebSocket ───► rosbridge_ros2_proxy.py (ROS 2 Jazzy)
       ├── ROS Master (port 11311) ──────── SSH Tunnel ──► localhost:11312
       │                                                         │
       │                                                   zenoh-bridge-ros1
       │                                                         │
       ▼                                                         ▼
[ topic_tools relay ] ─────────────────────────────► zenoh-bridge-dds (ROS 2)
```

## Scripts & Tools

1. **[`start_mapping.sh`](file:///home/laveesh/pug2_ws/hardware_bridge/start_mapping.sh)**
   - Main orchestrator script. Performs clock check/sync on robot, frees camera nodes, establishes the SSH tunnel, starts topic relays, launches Zenoh ROS 1 & DDS bridges, and spins up Cartographer SLAM.
   - Run: `./hardware_bridge/start_mapping.sh` (or `./start_mapping.sh` from workspace root).

2. **[`rosbridge_ros2_proxy.py`](file:///home/laveesh/pug2_ws/hardware_bridge/rosbridge_ros2_proxy.py)**
   - Connects to the robot via WebSockets (`ws://192.168.149.1:9090`), receives raw IMU, joint states, and scan data, performs monotonic timestamp synchronization, and publishes corrected ROS 2 topics (`/imu_corrected`, `/joint_states`, `/odom`, etc.).

3. **[`keep_tunnel.py`](file:///home/laveesh/pug2_ws/hardware_bridge/keep_tunnel.py)**
   - Persistent SSH tunnel manager forwarding local port `11312` to robot ROS master port `11311`. Auto-reconnects if disconnected.

4. **[`fix_topics.py`](file:///home/laveesh/pug2_ws/hardware_bridge/fix_topics.py)**
   - Configures topic relays on the ROS 1 robot to bridge topics into DDS-compatible namespaces.

5. **[`run_diagnostics.sh`](file:///home/laveesh/pug2_ws/hardware_bridge/run_diagnostics.sh)**
   - Quick rate and health check for `/scan_raw`, `/imu_corrected`, and `/tf_static`.

6. **[`fast_time_sync.py`](file:///home/laveesh/pug2_ws/hardware_bridge/fast_time_sync.py)** & **[`fix_joint_time.py`](file:///home/laveesh/pug2_ws/hardware_bridge/fix_joint_time.py)**
   - Clock offset and joint state timestamp adjustment utilities.

7. **Verification & Test Scripts:**
   - **[`check_uri.py`](file:///home/laveesh/pug2_ws/hardware_bridge/check_uri.py)** & **[`check_uri.exp`](file:///home/laveesh/pug2_ws/hardware_bridge/check_uri.exp)**: Verifies ROS master connectivity.
   - **[`test_msg.py`](file:///home/laveesh/pug2_ws/hardware_bridge/test_msg.py)**: Test ROS 2 message publishing.
   - **[`test_ws.py`](file:///home/laveesh/pug2_ws/hardware_bridge/test_ws.py)**: Verifies WebSocket connection to the robot.
   - **[`test_time.py`](file:///home/laveesh/pug2_ws/hardware_bridge/test_time.py)**: Test timestamp synchronization offsets.
