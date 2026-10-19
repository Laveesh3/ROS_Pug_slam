# ROSPug_SLAM: Mapping & Navigation for Quadruped Robotics

A ROS 2 Jazzy research workspace dedicated to the **kinematics simulation, locomotion control, multi-sensor SLAM, and hardware deployment** of the **Hiwonder ROSPug** 12-DOF quadruped robot.

<p align="center">
  <img src="docs/images/rospug_robot.png" alt="ROSPug Quadruped Robot" width="380" />
</p>

---

## 🐕 Robotic Platform: ROSPug Quadruped Architecture

The physical platform is the **Hiwonder ROSPug**, an agile, open-architecture bionic quadruped robot designed for kinematics, perception, and autonomous navigation research:

- **12 Degrees of Freedom (12-DOF):** 3 active serial bus servo joints per leg (Hip, Thigh/Shoulder, Knee/Calf) allowing omnidirectional dynamic walking gaits and posture leveling.
- **Compute Architecture:** Onboard **NVIDIA Jetson Nano** handling high-level perception and network communication, paired with a dedicated real-time low-level MCU for high-frequency servo control.
- **Sensor Suite:**
  - **Planar TOF LiDAR:** 360° laser scanning for 2D real-time occupancy grid mapping and obstacle avoidance.
  - **6-Axis IMU:** High-precision accelerometer and gyroscope for posture stabilization and sensor-fusion odometry.
  - **Monocular HD Camera:** Front-facing camera for visual perception.
- **Chassis Structure:** Lightweight, rigid aluminum alloy frame with bearing-reinforced articulation for stable sensor payload hosting during gait cycles.

---

## 📂 Workspace Structure

| Directory / File | Description |
| :--- | :--- |
| **`src/pug_description/`** | Complete URDF/Xacro models, Gazebo simulation worlds (`warehouse_world.sdf`), RViz configurations, Cartographer Lua parameters, and launch files. |
| **`src/pug_app/`** | Quadruped locomotion and trajectory controllers: `pug_gait_controller.py`, `simple_p_controller.py`, `p_controller.py`, and `odom_to_tf.py`. |
| **`hardware_bridge/`** | Bridge pipeline (`rosbridge_ros2_proxy.py`, `keep_tunnel.py`, `fix_topics.py`) linking ROS 1 Melodic (Jetson Nano) to ROS 2 Jazzy via Zenoh. |
| **`hardware_check/`** | Standalone sensor diagnostics, noise monitoring, and real-time obstacle measurement utilities. |
| **`start_mapping.sh`** | Automated one-click orchestrator script to synchronize clocks, establish tunnels, start bridges, and run SLAM on hardware. |
| **`slam_research_data/`** | Experimental mapping logs, trajectory evaluation scripts, and SLAM accuracy analysis. |

---

## ⚙️ Installation & Build

Open a terminal and build the workspace from scratch:

```bash
# 1. Source ROS 2 Jazzy
source /opt/ros/jazzy/setup.bash

# 2. Navigate to workspace
cd ~/pug2_ws

# 3. Install dependencies
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 4. Build packages
colcon build --symlink-install

# 5. Source the workspace
source install/setup.bash
```

---

## 🎮 Simulation Pipeline (Gazebo Sim + RViz)

### Step 1: Launch Gazebo Sim & RViz
To bring up the Gazebo simulation environment, spawn the ROSPug robot, configure joint controllers, and open RViz2 (configured cleanly for robot inspection in the `odom` frame with LaserScan—without any mapping/SLAM displays):

```bash
cd ~/pug2_ws
source install/setup.bash
ros2 launch pug_description pug_gazebo_rviz.launch.xml
```
*(Optional: choose a specific world by passing `world:=warehouse_world_single_obstacle.sdf` or `world:=empty_world.sdf`)*.

<p align="center">
  <img src="docs/images/gazebo_rviz_simulation.png" alt="Gazebo Sim and RViz Visualization" width="85%" />
  <br><em>Figure 1: ROSPug robot spawned in Gazebo Sim and visualized in RViz2.</em>
</p>

---

### Step 2: Locomotion & Robot Control (Two Options)

You have two flexible methods to drive the robot:

#### Option A: Manual Teleoperation (Keyboard Control)
To walk the robot manually in Gazebo or during SLAM mapping:

1. **Terminal 1 — Run the Gait Controller:**
   ```bash
   cd ~/pug2_ws
   source install/setup.bash
   python3 src/pug_app/pug_app/pug_gait_controller.py
   ```
   *(Or via ROS 2: `ros2 run pug_app pug_gait_controller`)*.

2. **Terminal 2 — Run Keyboard Teleop:**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```

#### Option B: Autonomous P-Controller
The workspace provides two dedicated proportional controllers:

1. **`simple_p_controller` (Autonomous Goal Pursuit in Gazebo):**
   Drives the quadruped to a 2D target pose using direct odometry feedback. Launch with:
   ```bash
   cd ~/pug2_ws
   source install/setup.bash
   ros2 launch pug_description pug_gazebo_p_control.launch.xml
   ```

2. **`p_controller` (Nav2 Path Tracking around Obstacles):**
   Follows Nav2 global paths (`/plan`) around walls and obstacles using pure pursuit lookahead proportional steering. Launch with:
   ```bash
   cd ~/pug2_ws
   source install/setup.bash
   ros2 launch pug_description pug_navigation.launch.xml
   ```

---

### Step 3: Run Cartographer SLAM in Simulation
To run Cartographer SLAM in simulation (spawns the robot in Gazebo, launches joint & gait controllers, and visualizes the real-time 2D occupancy grid map in RViz):

```bash
cd ~/pug2_ws
source install/setup.bash
ros2 launch pug_description pug_lidar_imu_odom.launch.xml
```
*(Optional: override the default world using `world:=warehouse_world_single_obstacle.sdf` or `world:=warehouse_world.sdf`)*.

<p align="center">
  <img src="docs/images/cartographer_sim_mapping.png" alt="Cartographer 2D SLAM in Simulation" width="85%" />
  <br><em>Figure 2: Cartographer SLAM generating real-time 2D occupancy grid map in Gazebo obstacle world.</em>
</p>

---

### Step 4: Autonomous Navigation (AMCL + A* Planner + P-Controller)

The workspace features a full autonomous navigation stack configured for quadruped locomotion, integrating Nav2 with custom trajectory control:

#### Navigation Architecture Breakdown:
1. **AMCL Localization (`nav2_amcl`):**
   - Implements Adaptive Monte Carlo Localization (particle filter with 500–2000 particles) using the LiDAR likelihood field model.
   - Continuously matches real-time `/scan` readings against the pre-built map (`navigation.yaml`) to broadcast the `map -> odom` TF transform.
2. **A\* Global Path Planning (`nav2_smac_planner::SmacPlanner2D`):**
   - Uses a high-performance **2D A\* search algorithm** on the global costmap.
   - Computes smooth, collision-free shortest paths around walls and obstacles to user-defined goal targets and publishes them on `/plan`.
3. **Custom Pure-Pursuit P-Controller (`pug_app/p_controller.py`):**
   - Standard differential drive controllers often cause quadruped leg slipping. A dedicated lookahead **Proportional (P) Controller** tracks the A* path:
     - **Distance Proportional Gain (`kp_dist = 1.0`):** Regulates forward walking speed based on remaining distance to the waypoint.
     - **Heading Proportional Gain (`kp_yaw = 2.2`):** Applies dynamic rotational velocity towards the lookahead waypoint.
     - **Obstacle Safety Shield:** Monitored via real-time `/scan` data to stop motion if an unexpected obstacle enters the path.
     - Commands are forwarded to `pug_gait_controller`, which coordinates the 12-DOF leg joints.

#### Launching Autonomous Navigation:

```bash
cd ~/pug2_ws
source install/setup.bash
ros2 launch pug_description pug_navigation.launch.xml
```

#### How to Send Goals:
- RViz2 will automatically open with `pug_nav.rviz` showing the costmaps, laser scans, and AMCL particle cloud.
- Click the **"2D Goal Pose"** button in RViz2, then click and drag anywhere on the map to set the destination and target heading.
- The A* planner computes the path (`/plan`), and the P-controller autonomously guides the quadruped to the target.

---

## 🤖 Real Hardware Mapping Pipeline (ROS 1 ↔ ROS 2 Zenoh Bridge)

### ❓ Why We Connect the Hardware Bridge (Core Reasons)

1. **ROS & OS Ecosystem Incompatibility:**
   - **Physical Robot:** The official ROSPug runs an onboard **NVIDIA Jetson Nano** configured with **Ubuntu 18.04 and ROS 1 Melodic**.
   - **Workstation:** Our mapping, simulation, and modern SLAM pipeline are built on **Ubuntu 24.04 and ROS 2 Jazzy**.
   - Because ROS 1 (TCPROS/UDPROS) and ROS 2 (DDS middleware) cannot communicate natively, the **Zenoh bridge** translates topics and data packets across the two ROS generations without requiring firmware reflashing on the physical robot.

2. **Onboard Compute & Resource Limitations:**
   - Running full Cartographer SLAM, scan matching, trajectory optimization, and RViz visualization directly on the Jetson Nano maxes out its 4 CPU cores and causes severe sensor lag and dropped scans.
   - The bridge allows us to **offload heavy SLAM computation to the host workstation**, leaving the Jetson Nano dedicated purely to low-level motor control and sensor acquisition.

3. **Clock Drift & Timestamp Monotonicity:**
   - The Jetson Nano lacks a persistent battery-backed Real-Time Clock (RTC), causing severe time drift between the robot and workstation clocks.
   - Cartographer SLAM strictly requires monotonic, synchronized timestamps between `/scan`, `/imu`, and `/tf`.
   - The hardware bridge pipeline actively syncs clocks over SSH and uses a WebSocket proxy (`rosbridge_ros2_proxy.py`) to enforce monotonic timestamp alignment, eliminating `TF_OLD_DATA` warnings and frame drops.

4. **Low-Latency, High-Bandwidth Wi-Fi Streaming:**
   - Standard ROS 1 network transport over Wi-Fi is fragile and bandwidth-heavy.
   - The Zenoh network protocol provides ultra-lightweight, zero-copy DDS routing that ensures real-time LiDAR and IMU streaming with minimal jitter.

### Architecture Overview

```
[ Physical ROSPug (ROS 1 Melodic) ]
       │
       ├── rosbridge (Port 9090) ──── WebSocket ───► rosbridge_ros2_proxy.py (Time Sync)
       └── ROS Master (Port 11311) ── SSH Tunnel ──► localhost:11312 ──► Zenoh Bridge ──► ROS 2 Jazzy SLAM
```

### Running Hardware Mapping (One-Click)

1. Connect your laptop to the ROSPug robot Wi-Fi network (`192.168.149.x`).
2. Run the orchestrator script:

```bash
cd ~/pug2_ws
chmod +x start_mapping.sh
./start_mapping.sh
```

This script automatically verifies robot clocks, frees Jetson Nano CPU by stopping unused camera nodes, establishes tunnels and Zenoh bridges, and starts Cartographer hardware mapping.

<p align="center">
  <img src="docs/images/hardware_mapping_result.png" alt="Real Hardware Room Mapping in RViz" width="85%" />
  <br><em>Figure 3: Real-time room mapping result generated on the physical ROSPug quadruped using Cartographer and Zenoh bridge.</em>
</p>

---

## 🔍 Hardware Diagnostics & Checks (`hardware_check/`)

The `hardware_check/` folder provides diagnostic tools to verify sensors and noise before or during mapping:

```bash
# 1. Live IMU & Odometry noise visualizer (connects to robot websocket)
python3 hardware_check/live_noise_monitor.py

# 2. Real-time 2D LiDAR obstacle map viewer with Cartographer background
python3 hardware_check/lidar_obstacle_map.py

# 3. 4-Way obstacle clearance monitor (Front, Back, Left, Right)
python3 hardware_check/measure_all_directions.py

# 4. Relative displacement from starting pose
python3 hardware_check/measure_local_position.py
```

---

## 📡 Key Topics & Data Flow

| Topic | Type | Source | Purpose |
| :--- | :--- | :--- | :--- |
| `/scan` / `/scan_corrected` | `sensor_msgs/msg/LaserScan` | TOF LiDAR (Sim / Hardware) | 2D Cartographer scan-matching |
| `/imu` / `/imu_corrected` | `sensor_msgs/msg/Imu` | 6-Axis IMU | High-frequency posture and angular tracking |
| `/odom` | `nav_msgs/msg/Odometry` | LiDAR Odometry / Kinematic Estimator | Base trajectory tracking |
| `/joint_states` | `sensor_msgs/msg/JointState` | Servo Encoders / Controller | Robot TF frame updates |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Cartographer Node | Generated 2D occupancy grid map |
