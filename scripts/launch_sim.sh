#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
WORLD_FILE="${PROJECT_ROOT}/simulation/worlds/warehouse_phase0.sdf"
PX4_DIR="${HOME}/PX4-Autopilot"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_SIM_RESOURCE_PATH="${PROJECT_ROOT}/simulation/models:${PX4_DIR}/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"

# WSL2/WSLg fix: force X11 backend for mouse input
export QT_QPA_PLATFORM=xcb
export DISPLAY="${DISPLAY:-:0}"
# Prevent Qt from using Wayland (breaks mouse in WSLg)
unset WAYLAND_DISPLAY
# Software rendering for WSLg (llvmpipe)
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export MESA_GL_VERSION_OVERRIDE=4.5

set +u
source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true
set -u

echo "=== Drone New Method Phase 0 — Simulation Launcher ==="
echo "Project root: ${PROJECT_ROOT}"
echo "World file:   ${WORLD_FILE}"
echo "GZ resources: ${GZ_SIM_RESOURCE_PATH}"
echo ""

if [ ! -f "$WORLD_FILE" ]; then
    echo "ERROR: World file not found: ${WORLD_FILE}"
    exit 1
fi

echo "Cleaning up any stale processes..."
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null || true
pkill -9 -f "PX4_SIM_MODEL=" 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f "ruby.*gz" 2>/dev/null || true
pkill -9 -f MicroXRCEAgent 2>/dev/null || true
pkill -9 -f parameter_bridge 2>/dev/null || true
pkill -9 -f static_transform_publisher 2>/dev/null || true
pkill -9 -f rviz2 2>/dev/null || true
rm -f /tmp/px4_sitl* /tmp/px4-* 2>/dev/null || true

echo "Resetting PX4 saved parameters (so airframe defaults apply)..."
rm -f "${PX4_DIR}/build/px4_sitl_default/rootfs/parameters.bson" 2>/dev/null || true
rm -f "${PX4_DIR}/build/px4_sitl_default/rootfs/parameters_backup.bson" 2>/dev/null || true
sleep 3

PIDS=()

# ── Step 1: Start PX4 SITL (default split mode: PX4 manages gz sim -s + gz sim -g) ──
# Split mode gives RTF ~80-100%. Unified mode gives RTF ~21% (unusable).
# LiDAR visualization is handled by RViz2 (step 5), not Gazebo GUI.
echo "[1/6] Starting PX4 SITL + Gazebo (split mode — PX4 manages server+GUI)..."
export PX4_GZ_WORLD=warehouse_phase0
export PX4_GZ_MODEL_POSE="-9,0,0.2,0,0,0"
# Ensure PX4_GZ_STANDALONE is NOT set (PX4 launches Gazebo itself)
unset PX4_GZ_STANDALONE
cd "${PX4_DIR}"
setsid make px4_sitl gz_x500_warehouse &
PX4_PID=$!
PIDS+=("$PX4_PID")

# Wait for Gazebo world to be ready
echo "  Waiting for Gazebo world to be ready..."
for i in $(seq 1 60); do
    if gz topic -l 2>/dev/null | grep -q "/world/warehouse_phase0/clock"; then
        echo "  Gazebo world ready after ~${i}s"
        break
    fi
    sleep 1
done
# Extra time for PX4 initialization + sensor warmup
sleep 8

echo "[2/6] Starting Micro-XRCE-DDS Agent..."
setsid MicroXRCEAgent udp4 -p 8888 &
DDS_PID=$!
PIDS+=("$DDS_PID")
sleep 2

echo "[3/6] Starting ros_gz_bridge (Gazebo Transport → ROS 2)..."
ros2 run ros_gz_bridge parameter_bridge \
    /drone/perception/lidar/raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
    /drone/camera/side/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
    /drone/camera/side/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
    /drone/camera/down/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
    /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock &
BRIDGE_PID=$!
PIDS+=("$BRIDGE_PID")
sleep 2

echo "[4/6] Publishing static TF (map → lidar_link) for RViz2..."
# Static identity transform so RViz2 can display PointCloud2 in fixed frame.
# In Phase D with SLAM, this will be replaced by real TF from FAST-LIO2.
ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
    --frame-id map --child-frame-id lidar_link \
    --ros-args -p use_sim_time:=true &
TF_PID=$!
PIDS+=("$TF_PID")
sleep 1

echo "[5/6] Starting RViz2 (LiDAR + Side Camera + Down Camera)..."
RVIZ_CONFIG="${PROJECT_ROOT}/config/lidar_viz.rviz"
if [ -f "$RVIZ_CONFIG" ]; then
    rviz2 -d "$RVIZ_CONFIG" --ros-args -p use_sim_time:=true &
else
    echo "  WARNING: RViz config not found at ${RVIZ_CONFIG}, starting with defaults"
    rviz2 --ros-args -p use_sim_time:=true &
fi
RVIZ_PID=$!
PIDS+=("$RVIZ_PID")
sleep 2

echo "[6/6] Verifying ROS 2 topics..."
echo "  Topics:"
ros2 topic list 2>/dev/null | grep -E "drone|clock|tf" || echo "  (waiting for topics...)"

echo ""
echo "=== All processes started ==="
echo "  PX4 SITL PID:  ${PX4_PID}"
echo "  DDS Agent PID: ${DDS_PID}"
echo "  GZ Bridge PID: ${BRIDGE_PID}"
echo "  Static TF PID: ${TF_PID}"
echo "  RViz2 PID:     ${RVIZ_PID}"
echo ""
echo "RViz2 dashboard (single window):"
echo "  - LiDAR PointCloud (green dots)"
echo "  - Side Camera (barcode scanning)"
echo "  - Down Camera (dock landing)"
echo ""
echo "Press Ctrl+C to stop all processes."

cleanup() {
    echo ""
    echo "Shutting down all processes..."
    # Prevent re-entrant cleanup
    trap - SIGINT SIGTERM EXIT
    for pid in "${PIDS[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    pkill -f "gz sim" 2>/dev/null || true
    pkill -f "ruby.*gz" 2>/dev/null || true
    pkill -f rviz2 2>/dev/null || true
    pkill -f parameter_bridge 2>/dev/null || true
    pkill -f static_transform_publisher 2>/dev/null || true
    pkill -f MicroXRCEAgent 2>/dev/null || true
    sleep 1
    for pid in "${PIDS[@]}"; do
        kill -9 "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null
    echo "All processes stopped."
}

trap cleanup SIGINT SIGTERM EXIT

# ── Watchdog: if any critical process dies, shut down everything ──
# Critical processes: PX4 (includes Gazebo), RViz2
WATCH_PIDS=("$PX4_PID" "$RVIZ_PID")
WATCH_NAMES=("PX4/Gazebo" "RViz2")

while true; do
    for i in "${!WATCH_PIDS[@]}"; do
        if ! kill -0 "${WATCH_PIDS[$i]}" 2>/dev/null; then
            echo ""
            echo "*** ${WATCH_NAMES[$i]} (PID ${WATCH_PIDS[$i]}) exited — shutting down all processes ***"
            cleanup
            exit 0
        fi
    done
    sleep 2
done
