#!/usr/bin/env bash
# Start simulation components without watchdog (for testing)
set +e  # don't exit on pkill failures

# Redirect all output to log file
exec > "$HOME/sim_headless.log" 2>&1

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
PX4_DIR="$HOME/PX4-Autopilot"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_SIM_RESOURCE_PATH="${PROJECT_ROOT}/simulation/models:${PX4_DIR}/Tools/simulation/gz/models"
export PX4_GZ_WORLD=warehouse_phase0
export PX4_GZ_MODEL_POSE="-9,0,0.2,0,0,0"
export QT_QPA_PLATFORM=xcb
export DISPLAY="${DISPLAY:-:0}"
unset WAYLAND_DISPLAY
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export MESA_GL_VERSION_OVERRIDE=4.5
unset PX4_GZ_STANDALONE

source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true

# Clean
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null || true
pkill -9 -f "gz sim server" 2>/dev/null || true
pkill -9 -f "gz sim gui" 2>/dev/null || true
pkill -9 -f "gz sim --verbose" 2>/dev/null || true
pkill -9 -f MicroXRCEAgent 2>/dev/null || true
pkill -9 -f parameter_bridge 2>/dev/null || true
pkill -9 -f static_transform_publisher 2>/dev/null || true
rm -f "${PX4_DIR}/build/px4_sitl_default/rootfs/parameters.bson" 2>/dev/null || true
rm -f "${PX4_DIR}/build/px4_sitl_default/rootfs/parameters_backup.bson" 2>/dev/null || true
sleep 3

echo "[1] Starting PX4 SITL + Gazebo..."
cd "$PX4_DIR"
make px4_sitl gz_x500_warehouse &>/home/imuzolev/px4_start.log &
PX4_PID=$!
echo "  PX4 PID=$PX4_PID"

echo "  Waiting for Gazebo world..."
for i in $(seq 1 60); do
    if gz topic -l 2>/dev/null | grep -q "/world/warehouse_phase0/clock"; then
        echo "  Gazebo ready after ~${i}s"
        break
    fi
    sleep 1
done
sleep 5

echo "[2] Starting Micro-XRCE-DDS Agent..."
MicroXRCEAgent udp4 -p 8888 &>/home/imuzolev/dds.log &
echo "  DDS PID=$!"
sleep 2

echo "[3] Starting ros_gz_bridge..."
ros2 run ros_gz_bridge parameter_bridge \
    "/drone/perception/lidar/raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked" \
    "/drone/camera/forward/image_raw@sensor_msgs/msg/Image[gz.msgs.Image" \
    "/drone/camera/forward/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" \
    "/drone/camera/down/image_raw@sensor_msgs/msg/Image[gz.msgs.Image" \
    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" &>/home/imuzolev/bridge.log &
echo "  Bridge PID=$!"
sleep 2

echo "[4] Starting static TF..."
ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
    --frame-id map --child-frame-id lidar_link \
    --ros-args -p use_sim_time:=true &>/dev/null &
sleep 1

echo "=== ALL STARTED ==="
echo "Processes:"
ps aux | grep -E "gz sim|px4.*bin|MicroXRCE" | grep -v grep
echo ""
echo "Ready. Keep this terminal open. Press Ctrl+C to stop all."

# Wait forever
wait
