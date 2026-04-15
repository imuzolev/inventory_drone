#!/usr/bin/env bash
# Launch simulation infrastructure for Explore mode.
# Only starts PX4 SITL + Gazebo + DDS Agent + ros_gz_bridge.
# No static TF (slam_toolbox provides map→odom), no RViz (launched separately).
#
# Usage:
#   Terminal 1: bash scripts/launch_sim_explore.sh
#   Terminal 2: ros2 launch drone_bringup explore.launch.py
#   Terminal 3: python3 scripts/explore_mission.py

set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
WORLD_FILE="${1:-${PROJECT_ROOT}/simulation/worlds/simple_room.sdf}"
PX4_DIR="${HOME}/PX4-Autopilot"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_SIM_RESOURCE_PATH="${PROJECT_ROOT}/simulation/models:${PX4_DIR}/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"

# WSL2/WSLg display fix
export QT_QPA_PLATFORM=xcb
export DISPLAY="${DISPLAY:-:0}"
unset WAYLAND_DISPLAY
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export MESA_GL_VERSION_OVERRIDE=4.5

set +u
source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true
set -u

echo "=== Explore Mode — Simulation Launcher ==="
echo "Project root: ${PROJECT_ROOT}"
echo ""

if [ ! -f "$WORLD_FILE" ]; then
    echo "ERROR: World file not found: ${WORLD_FILE}"
    exit 1
fi

echo "Cleaning up stale processes..."
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null || true
pkill -9 -f "PX4_SIM_MODEL=" 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f "ruby.*gz" 2>/dev/null || true
pkill -9 -f MicroXRCEAgent 2>/dev/null || true
pkill -9 -f parameter_bridge 2>/dev/null || true
rm -f /tmp/px4_sitl* /tmp/px4-* 2>/dev/null || true
sleep 3

PIDS=()

# Step 1a: Gazebo standalone with our world
echo "[1a/3] Starting Gazebo with ${WORLD_FILE}..."
WORLD_NAME="$(basename "${WORLD_FILE}" .sdf)"
if [ "$WORLD_NAME" = "simple_room" ]; then
    export PX4_GZ_MODEL_POSE="-4,0,0.2,0,0,0"
else
    export PX4_GZ_MODEL_POSE="-9,0,0.2,0,0,0"
fi
setsid gz sim -r -s "${WORLD_FILE}" >/tmp/gz_server.log 2>&1 &
GZ_PID=$!
PIDS+=("$GZ_PID")

echo "  Waiting for Gazebo server..."
for i in $(seq 1 60); do
    if gz topic -l 2>/dev/null | grep -q "/world/${WORLD_NAME}/clock"; then
        echo "  Gazebo server ready after ~${i}s"
        break
    fi
    sleep 1
done

# GUI disabled — software rendering kills RTF in WSL2.
# Use RViz2 (started by explore.launch.py) for visualization instead.
sleep 2

# Step 1b: PX4 SITL in standalone mode (attaches to running gz)
echo "[1b/3] Starting PX4 SITL (standalone, attaches to gz)..."
export PX4_GZ_STANDALONE=1
export PX4_GZ_WORLD="${WORLD_NAME}"
export PX4_SIM_MODEL=gz_x500_lidar_2d
cd "${PX4_DIR}"
setsid make px4_sitl gz_x500_lidar_2d </dev/null >/tmp/px4_sitl.log 2>/tmp/px4_sitl.err &
PX4_PID=$!
PIDS+=("$PX4_PID")
sleep 8

# Step 2: DDS Agent
echo "[2/3] Starting Micro-XRCE-DDS Agent..."
setsid MicroXRCEAgent udp4 -p 8888 &
DDS_PID=$!
PIDS+=("$DDS_PID")
sleep 2

# Step 3: ros_gz_bridge (LiDAR PointCloud2 + LaserScan + clock + GT pose)
echo "[3/3] Starting ros_gz_bridge..."
GZ_LIDAR_PTS="/world/${WORLD_NAME}/model/x500_lidar_2d_0/link/link/sensor/lidar_2d_v2/scan/points"
GZ_LIDAR_SCAN="/world/${WORLD_NAME}/model/x500_lidar_2d_0/link/link/sensor/lidar_2d_v2/scan"
GZ_POSE="/world/${WORLD_NAME}/pose/info"
GZ_ODOM="/model/x500_lidar_2d_0/odometry_with_covariance"
setsid ros2 run ros_gz_bridge parameter_bridge \
    "${GZ_LIDAR_PTS}@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked" \
    "${GZ_LIDAR_SCAN}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan" \
    "${GZ_POSE}@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V" \
    "${GZ_ODOM}@nav_msgs/msg/Odometry[gz.msgs.OdometryWithCovariance" \
    /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
    --ros-args \
    -r "${GZ_LIDAR_PTS}:=/drone/perception/lidar/raw/points" \
    -r "${GZ_LIDAR_SCAN}:=/scan" \
    -r "${GZ_POSE}:=/gz/pose_info" \
    -r "${GZ_ODOM}:=/gz/gt_odom" \
    >/tmp/ros_gz_bridge.log 2>&1 &
BRIDGE_PID=$!
PIDS+=("$BRIDGE_PID")
sleep 2

echo ""
echo "=== Simulation ready for Explore mode ==="
echo "  PX4 PID:    ${PX4_PID}"
echo "  DDS PID:    ${DDS_PID}"
echo "  Bridge PID: ${BRIDGE_PID}"
echo ""
echo "Next steps:"
echo "  Terminal 2: source install/setup.bash && ros2 launch drone_bringup explore.launch.py"
echo "  Terminal 3: python3 scripts/explore_mission.py"
echo ""
echo "Press Ctrl+C to stop all..."

# Watchdog: if any process dies, kill all
cleanup() {
    echo ""
    echo "Shutting down..."
    for pid in "${PIDS[@]}"; do
        kill -9 "$pid" 2>/dev/null || true
    done
    pkill -9 -f "gz sim" 2>/dev/null || true
    echo "Done."
    exit 0
}
trap cleanup SIGINT SIGTERM

while true; do
    for pid in "${PIDS[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            echo "Process $pid died, shutting down..."
            cleanup
        fi
    done
    sleep 2
done
