#!/bin/bash
# -------------------------------------------------------------------
# Automated script to safely start the ROS 1/ROS 2 bridges and mapping.
# -------------------------------------------------------------------

SSH_KEY="$HOME/.ssh/id_rsa_robot"
SSH_OPTS="-i $SSH_KEY -o StrictHostKeyChecking=no -o BatchMode=yes -o ConnectTimeout=5"

echo -e "\n=== Checking Robot Clock ==="
ROBOT_YEAR=$(ssh $SSH_OPTS hiwonder@192.168.149.1 "date +%Y" 2>/dev/null)
if [ -z "$ROBOT_YEAR" ]; then
    echo "WARNING: Could not get robot clock. Continuing anyway..."
elif [ "$ROBOT_YEAR" -lt 2025 ]; then
    echo "Robot clock is old. Fixing..."
    ssh -t $SSH_OPTS hiwonder@192.168.149.1 "sudo date -s '@$(date +%s)' && sudo systemctl restart --no-block pug_bringup.service"
    echo -e "\n[OK] Robot clock fixed and services restarting."
    WAIT_FOR_ROBOT=1
else
    echo "Robot clock OK ($ROBOT_YEAR)."
    SERVICE_STATUS=$(ssh $SSH_OPTS hiwonder@192.168.149.1 "systemctl is-active pug_bringup.service" 2>/dev/null)
    ROSMASTER_ALIVE=$(ssh $SSH_OPTS hiwonder@192.168.149.1 "ps -ef | grep [r]osmaster >/dev/null && echo 1 || echo 0" 2>/dev/null)
    
    if [ "$SERVICE_STATUS" != "active" ] || [ "$ROSMASTER_ALIVE" != "1" ]; then
        echo "Robot service or rosmaster is dead (Status: $SERVICE_STATUS, Master: $ROSMASTER_ALIVE). Restarting it..."
        ssh -t $SSH_OPTS hiwonder@192.168.149.1 "sudo systemctl restart pug_bringup.service"
        WAIT_FOR_ROBOT=1
    fi
fi

if [ "$WAIT_FOR_ROBOT" = "1" ]; then
    echo "Waiting for old robot service to stop (if any)..."
    for i in {1..30}; do
        if ! nc -z -w 1 192.168.149.1 9090 2>/dev/null; then
            break
        fi
        sleep 1
    done

    echo "Waiting for robot sensors to spin up (this can take ~30-40 seconds)..."
    ROBOT_READY=0
    for i in {1..60}; do
        if nc -z -w 1 192.168.149.1 9090 2>/dev/null; then
            echo -e "\n[OK] Robot sensors are ready!"
            ROBOT_READY=1
            break
        fi
        echo -n "."
        sleep 1
    done

    if [ "$ROBOT_READY" != "1" ]; then
        echo -e "\n[ERROR] Robot sensors failed to spin up in time. Please check the robot."
        exit 1
    fi
fi

echo -e "\n=== Setting up Environment ==="
unset ROS_LOCALHOST_ONLY

ROBOT_WIFI_IP=$(ip -4 addr show | grep '192.168.149' | awk '{print $2}' | cut -d/ -f1)
if [ -z "$ROBOT_WIFI_IP" ]; then
    echo "ERROR: Could not find a 192.168.149.x IP address."
    echo "Are you sure you are connected to the robot's Wi-Fi network?"
    exit 1
fi
echo "Laptop IP: $ROBOT_WIFI_IP"

cleanup() {
    echo -e "\n=== Stopping bridges, tunnel, and mapping ==="
    pkill -P $$
    pkill -9 -f "cartographer_node|cartographer_occupancy_grid_node|rviz2|ros2 launch" 2>/dev/null || true
    pkill -9 -f "rosbridge_ros2_proxy.py|keep_tunnel.py|zenoh-bridge" 2>/dev/null || true
    ssh $SSH_OPTS hiwonder@192.168.149.1 "pkill -f topic_tools" 2>/dev/null || true
    echo "Done. NOTE: Robot camera nodes were stopped for SLAM. Reboot the robot to restore them."
    exit 0
}

trap cleanup SIGINT SIGTERM

echo "=== Cleaning up previous sessions ==="
pkill -9 -f "cartographer_node|cartographer_occupancy_grid_node|rviz2|ros2 launch" 2>/dev/null || true
pkill -9 -f "rosbridge_ros2_proxy.py|keep_tunnel.py|zenoh-bridge" 2>/dev/null || true
fuser -k 11312/tcp 2>/dev/null || true
sleep 1

echo -e "\n=== Starting SSH Tunnel to Robot ROS Master ==="
# Start the persistent SSH tunnel via Python
python3 ~/pug2_ws/keep_tunnel.py > ~/keep_tunnel.log 2>&1 &
TUNNEL_PID=$!
echo "SSH tunnel manager started (PID: $TUNNEL_PID)"
sleep 3

# Verify tunnel
if curl -s --connect-timeout 2 http://localhost:11312 >/dev/null; then
    echo "[OK] SSH tunnel active - ROS master reachable at localhost:11312"
else
    echo "[WARN] Could not verify tunnel. Check if robot's rosmaster is running."
fi

echo -e "\n=== Freeing Robot CPU: Stopping Unused Camera Nodes ==="
# The camera (gscam + nvargus GPU capture + apply_calib) uses ~25% of the
# robot's CPU even during SLAM where no camera data is needed.
# Killing these frees CPU for LiDAR/IMU publishing, directly reducing lag.
ssh $SSH_OPTS hiwonder@192.168.149.1 \
    "pkill -f 'gscam' 2>/dev/null; \
     pkill -f 'apply_calib' 2>/dev/null; \
     pkill -f 'image_proc' 2>/dev/null; \
     pkill -f 'compressed_image' 2>/dev/null; \
     echo CAMERA_STOPPED" 2>/dev/null
echo "[OK] Camera nodes stopped - robot CPU freed for SLAM"

echo -e "\n=== Starting Topic Relays on Robot ==="

# These relay ROS 1 topics to rt/ names so the DDS bridge can expose them as ROS 2
python3 ~/pug2_ws/fix_topics.py

echo -e "\n=== Starting ROS 2 DDS Bridge ==="
cd ~
./zenoh-bridge-dds --listen tcp/127.0.0.1:7447 > ~/zenoh_dds.log 2>&1 &
DDS_BRIDGE_PID=$!
echo "ROS 2 DDS Bridge started (PID: $DDS_BRIDGE_PID)"

echo -e "\n=== Starting ROS 1 Zenoh Bridge ==="
# Connect via the SSH tunnel port
# Connect explicitly to DDS bridge to ensure data passes through
cd ~
ROS_MASTER_URI=http://localhost:11312 ROS_IP=$ROBOT_WIFI_IP \
    ./zenoh-bridge-ros1 -c ~/zenoh_ros1_bridge.json5 \
    --connect tcp/127.0.0.1:7447 \
    > ~/zenoh_ros1.log 2>&1 &
ROS1_BRIDGE_PID=$!
echo "ROS 1 Bridge started (PID: $ROS1_BRIDGE_PID)"

echo -e "\n=== Starting ROS WebSocket Proxy (timestamp-corrected data) ==="
bash -c "source /home/laveesh/pug2_ws/install/setup.bash && python3 /home/laveesh/pug2_ws/rosbridge_ros2_proxy.py" > ~/rosbridge_proxy.log 2>&1 &
PROXY_PID=$!
echo "WebSocket Proxy started (PID: $PROXY_PID)"

echo -e "\n=== Waiting 15s for bridges and proxy to stabilize ==="
sleep 15

echo -e "\n=== Verifying data flow (5s timeout) ==="
if timeout 5 bash -c "source /home/laveesh/pug2_ws/install/setup.bash && ros2 topic echo --qos-reliability best_effort --once /scan_corrected 2>/dev/null | head -3" 2>/dev/null; then
    echo "[OK] scan_corrected is live"
else
    echo "[WARN] scan_corrected not yet visible - launching anyway"
fi

echo -e "\n=== Starting Cartographer Mapping ==="
cd ~/pug2_ws
source install/setup.bash
ros2 launch pug_description pug_cartographer_hw_odom.launch.xml

wait $!
