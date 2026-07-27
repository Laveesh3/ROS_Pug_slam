# ROSPug_SLAM

ROSPug_SLAM is a ROS 2 workspace dedicated to the simulation, control, mapping, and navigation of a quadruped robot named **Pug**. The workspace includes URDF descriptions, Gazebo simulation setup (using Ignition/Gazebo Sim), ROS 2 control configurations, and a gait controller.

## Features
- **Robot Description:** Complete URDF/Xacro models of the Pug quadruped robot.
- **Simulation:** Integration with Gazebo Simulator (`ros_gz_sim`).
- **Control:** Actuation and joint control using `gz_ros2_control` and `joint_trajectory_controller`.
- **Gait Control:** Custom Python node for quadruped gait generation and control.
- **Navigation & Mapping (SLAM):** Launch setups for navigating and mapping environments (includes sample maps).

## Packages

The workspace contains two main packages:

### 1. `pug_description`
This package contains the robot description and simulation setup.
- **urdf/**: Xacro and URDF files defining the visual, collision, and inertial properties of the robot.
- **launch/**: Launch files to spawn the robot in Gazebo (`pug.launch.xml`) and start navigation (`navigation.launch.xml`).
- **config/**: Configuration files for `ros2_control` and other parameters.
- **rviz/**: RViz2 configuration files for visualizing the robot state.
- **worlds/**: Gazebo world files for simulation environments.

### 2. `pug_app`
A Python-based ROS 2 package containing the application logic for the Pug robot.
- **pug_gait_controller.py**: A ROS 2 node that implements the gait controller, publishing trajectory commands to the robot's leg joints to achieve walking and other gaits.

## Getting Started

### Prerequisites
- ROS 2 (e.g., Humble or Iron)
- Gazebo Sim (formerly Ignition)
- ROS 2 Gazebo packages: `ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`
- ROS 2 Control packages: `ros2_control`, `ros2_controllers`

### Building the Workspace

```bash
# Clone the repository
git clone https://github.com/kumar2026/ROSPug_SLAM.git pug2_ws
cd pug2_ws

# Build packages
colcon build --symlink-install

# Source the workspace
source install/setup.bash
```

### Launching the Simulation

To launch the Pug robot in Gazebo and start the necessary controllers:

```bash
ros2 launch pug_description pug.launch.xml
```

### Running the Gait Controller

Once the simulation is running, start the gait controller to make the robot move:

```bash
ros2 run pug_app pug_gait_controller
```

### Navigation and SLAM

To launch the navigation stack and use SLAM maps:

```bash
ros2 launch pug_description navigation.launch.xml
```