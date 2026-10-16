#!/bin/bash
source /opt/ros/jazzy/setup.bash
echo "=== Diagnosing Topics ===" > ~/diagnostics.log
echo "Checking /scan_raw..." >> ~/diagnostics.log
ros2 topic hz /scan_raw --window 5 >> ~/diagnostics.log &
SCAN_PID=$!
echo "Checking /imu_corrected..." >> ~/diagnostics.log
ros2 topic hz /imu_corrected --window 5 >> ~/diagnostics.log &
IMU_PID=$!
echo "Checking /tf_static..." >> ~/diagnostics.log
ros2 topic echo --once /tf_static >> ~/diagnostics.log &
TF_PID=$!

sleep 15
kill $SCAN_PID $IMU_PID $TF_PID 2>/dev/null
echo "Diagnostics complete." >> ~/diagnostics.log
