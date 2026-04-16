#!/usr/bin/env bash
# Start everything for explore mode in one script:
# PX4 SITL + Gazebo + DDS Agent + ros_gz_bridge
# Then wait forever (Ctrl+C to stop all).
set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
PX4_DIR="${HOME}/PX4-Autopilot"
WORLD_NAME="${1:-simple_room}"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export DISPLAY="${DISPLAY:-:0}"
# Используем WSLg с аппаратным GL (d3d12) — software-render (llvmpipe) не успевал
# рендерить lidar+2 камеры и GUI замерзал статичной картинкой.
unset LIBGL_ALWAYS_SOFTWARE
unset GALLIUM_DRIVER
unset MESA_GL_VERSION_OVERRIDE
unset QT_QPA_PLATFORM
# Make project-local Gazebo models (aruco_dock, x500_warehouse) discoverable
export GZ_SIM_RESOURCE_PATH="${PROJECT_ROOT}/simulation/models:${PX4_DIR}/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"

source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true

# Cleanup
echo "=== Cleaning up old processes ==="
pkill -f px4_sitl_default 2>/dev/null || true
pkill -f 'gz sim' 2>/dev/null || true
pkill -f MicroXRCEAgent 2>/dev/null || true
pkill -f parameter_bridge 2>/dev/null || true
rm -f /tmp/px4_sitl* /tmp/px4-* 2>/dev/null || true
sleep 3

PIDS=()

cleanup() {
    echo ""
    echo "=== Shutting down ==="
    for pid in "${PIDS[@]}"; do
        kill -9 "$pid" 2>/dev/null || true
    done
    pkill -f 'gz sim' 2>/dev/null || true
    pkill -f px4_sitl_default 2>/dev/null || true
    echo "Done."
    exit 0
}
trap cleanup SIGINT SIGTERM EXIT

# Step 1: DDS Agent first (so PX4 can connect immediately)
echo "[1/3] Starting Micro-XRCE-DDS Agent..."
MicroXRCEAgent udp4 -p 8888 > /tmp/dds_agent.log 2>&1 &
DDS_PID=$!
PIDS+=("$DDS_PID")
sleep 1

# Step 2: PX4 SITL + Gazebo
echo "[2/3] Starting PX4 SITL + Gazebo (world: ${WORLD_NAME})..."
export PX4_GZ_WORLD="${WORLD_NAME}"
if [ "$WORLD_NAME" = "simple_room" ]; then
    # Старт в углу комнаты, далеко от collision-сферы R=1м в (0,0,1)
    # yaw=π (180°) — дрон развёрнут лицом к центру комнаты
    export PX4_GZ_MODEL_POSE="3,3,0.2,0,0,3.14159"
else
    export PX4_GZ_MODEL_POSE="-9,0,0.2,0,0,0"
fi
unset PX4_GZ_STANDALONE
cd "${PX4_DIR}"
make px4_sitl gz_x500_warehouse > /dev/null 2>&1 &
PX4_PID=$!
PIDS+=("$PX4_PID")

echo "  Waiting for Gazebo world..."
for i in $(seq 1 90); do
    if gz topic -l 2>/dev/null | grep -q "/world/${WORLD_NAME}/clock"; then
        echo "  Gazebo ready after ~${i}s"
        break
    fi
    if [ "$i" -eq 90 ]; then
        echo "  ERROR: Gazebo did not start in 90s"
        cleanup
    fi
    sleep 1
done
sleep 5

# Step 3: ros_gz_bridge (LiDAR + cameras + clock)
echo "[3/3] Starting ros_gz_bridge (LiDAR + cameras + clock)..."
ros2 run ros_gz_bridge parameter_bridge \
    /drone/perception/lidar/raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
    /drone/perception/lidar/raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
    /drone/camera/down/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
    /drone/camera/down/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
    /drone/camera/forward/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
    /drone/camera/forward/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
    /drone/camera/chase/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
    /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
    --ros-args -r /drone/perception/lidar/raw:=/scan > /tmp/bridge.log 2>&1 &
BRIDGE_PID=$!
PIDS+=("$BRIDGE_PID")
sleep 2

# Verify DDS connection
echo ""
echo "=== Checking ROS 2 topics ==="
for i in $(seq 1 30); do
    if ros2 topic list 2>/dev/null | grep -q "fmu"; then
        echo "  PX4 DDS connected!"
        break
    fi
    if [ "$i" -eq 30 ]; then
        echo "  WARNING: No /fmu topics after 30s"
    fi
    sleep 1
done
ros2 topic list 2>/dev/null | grep -E "fmu|drone" | head -20
echo ""
echo "=== Simulation ready ==="
echo "  PX4 PID:    ${PX4_PID}"
echo "  DDS PID:    ${DDS_PID}"
echo "  Bridge PID: ${BRIDGE_PID}"
echo ""
echo "Next: open another terminal and run:"
echo "  cd ${PROJECT_ROOT} && source install/setup.bash && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
echo "  ros2 launch drone_bringup explore.launch.py"
echo ""
echo "Press Ctrl+C to stop all..."

# Wait for any process to die
while true; do
    for pid in "${PIDS[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            echo "Process $pid died, shutting down..."
            cleanup
        fi
    done
    sleep 2
done
