# ROSPug_SLAM

ROSPug_SLAM is a ROS 2 workspace dedicated to the simulation, control, mapping, and navigation of a quadruped robot named **Pug**. The workspace includes URDF descriptions, Gazebo simulation setup (using Ignition/Gazebo Sim), ROS 2 control configurations, and a gait controller.

## Features
- **Robot Description:** Complete URDF/Xacro models of the Pug quadruped robot.
- **Simulation:** Integration with Gazebo Simulator (`ros_gz_sim`).
- **Control:** Actuation and joint control using `gz_ros2_control` and `joint_position_controller`.
- **Gait Control:** Custom Python node for quadruped gait generation and control.
- **Navigation & Mapping (SLAM):** Launch setups for navigating and mapping environments using `slam_toolbox` and `nav2`.

## Packages

The workspace contains two main packages:

### 1. `pug_description`
This package contains the robot description and simulation setup.
- **urdf/**: Xacro and URDF files defining the visual, collision, and inertial properties of the robot.
- **launch/**: Launch files to spawn the robot in Gazebo (`pug.launch.xml`) and start navigation (`navigation.launch.xml`).
- **config/**: Configuration files for `ros2_control`, Nav2, and SLAM parameters.
- **rviz/**: RViz2 configuration files for visualizing the robot state.
- **worlds/**: Gazebo world files for simulation environments (default: `warehouse_world.sdf`).

### 2. `pug_app`
A Python-based ROS 2 package containing the application logic for the Pug robot.
- **pug_gait_controller.py**: A ROS 2 node that implements the gait controller, publishing trajectory commands to the robot's leg joints to achieve walking and other gaits.

## Step-by-Step Build Instructions

Follow these commands to properly clone, install dependencies, and build the `pug2_ws` workspace from scratch:

```bash
# 1. Source your ROS 2 installation (assuming Humble, change if using Iron/Foxy)
source /opt/ros/humble/setup.bash

# 2. Clone the repository into a new workspace
git clone https://github.com/kumar2026/ROSPug_SLAM.git ~/pug2_ws
cd ~/pug2_ws

# 3. Install required ROS 2 dependencies using rosdep
sudo apt update
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# 4. Build the workspace packages using colcon
colcon build --symlink-install

# 5. Source the newly built workspace
source install/setup.bash
```

## Running the Project: Commands & Files Overview

Here is a detailed breakdown of the main launch files and nodes, along with the commands to run them.

### 1. Main Simulation Launch (`pug.launch.xml`)

This is the primary launch file. It performs several actions at once:
- Loads the URDF via `xacro` and starts `robot_state_publisher`.
- Starts Gazebo Sim (`ros_gz_sim`) and spawns the Pug robot.
- Bridges Gazebo topics (like `/scan`, `/imu`, `/odom`, `/tf`) to ROS 2 topics using `ros_gz_bridge`.
- Spawns the `joint_state_broadcaster` and `joint_position_controller`.
- Automatically starts the **gait controller** (`pug_gait_controller`) so the robot does not collapse.
- Opens RViz2 for visualization.

**Command:**
```bash
ros2 launch pug_description pug.launch.xml
```

**Running with SLAM (Mapping):**
You can also enable SLAM mapping (`slam_toolbox`) directly from this launch file by passing `slam:=true`.
```bash
ros2 launch pug_description pug.launch.xml slam:=true
```

**Changing the World:**
You can specify a different Gazebo world using the `world` argument (e.g., `empty.sdf`).
```bash
ros2 launch pug_description pug.launch.xml world:=empty.sdf
```

### 2. Navigation Launch (`navigation.launch.xml`)

This launch file brings up the full Nav2 (Navigation 2) stack. It requires a pre-saved map (like `my_map.yaml` provided in the workspace root). It will start the Map Server, AMCL (for localization), and Nav2 Planners/Controllers.

**Command:**
```bash
ros2 launch pug_description navigation.launch.xml map:=/home/user/pug2_ws/my_map.yaml
```
*(Make sure to update the map path to match the absolute path on your system).*

### 3. Running the Gait Controller Manually

If you launch the robot without the gait controller or need to restart it, you can run the `pug_gait_controller` node manually from the `pug_app` package.

**Command:**
```bash
ros2 run pug_app pug_gait_controller
```