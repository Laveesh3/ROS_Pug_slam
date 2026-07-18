cmake_minimum_required(VERSION 3.8)
project(pug_description)

find_package(ament_cmake REQUIRED)
find_package(controller_manager REQUIRED)
find_package(joint_state_broadcaster REQUIRED)
find_package(effort_controllers REQUIRED)

# If these two fail, run: sudo apt install ros-jazzy-gz-ros2-control ros-jazzy-ros-gz-sim
find_package(ros_gz_sim REQUIRED)
find_package(gz_ros2_control REQUIRED)

install(DIRECTORY launch urdf meshes config rviz worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()