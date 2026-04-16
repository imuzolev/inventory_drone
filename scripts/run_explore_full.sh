#!/usr/bin/env bash
# Full explore mission: kill everything → PX4/Gazebo → explore launch → mission.
# Usage: bash scripts/run_explore_full.sh [world_name]
set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
PX4_DIR="${HOME}/PX4-Autopilot"
WORLD="${1:-simple_room}"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export QT_QPA_PLATFORM=xcb
export DISPLAY="${DISPLAY:-:0}"
unset WAYLAND_DISPLAY
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export MESA_GL_VERSION_OVERRIDE=4.5

source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true

PIDS=()
cleanup() {
    echo ""
    echo "=== Shutting down everything ==="
    for pid in "${PIDS[@]}"; do kill -9 "$pid" 2>/dev/null || true; done
    pkill -9 -f 'gz sim' 2>/dev/null || true
    pkill -9 -f px4_sitl 2>/dev/null || true
    pkill -9 -f MicroXRCE 2>/dev/null || true
    pkill -9 -f parameter_bridge 2>/dev/null || true
    pkill -9 -f explore_mission 2>/dev/null || true
    echo "Done."
    exit 0
}
trap cleanup SIGINT SIGTERM EXIT

# === Step 0: Clean slate ===
echo "=== Cleaning up old processes ==="
pkill -9 -f px4_sitl 2>/dev/null || true
pkill -9 -f 'gz sim' 2>/dev/null || true
pkill -9 -f MicroXRCE 2>/dev/null || true
pkill -9 -f parameter_bridge 2>/dev/null || true
pkill -9 -f slam_toolbox 2>/dev/null || true
pkill -9 -f gt_to 2>/dev/null || true
pkill -9 -f triptych 2>/dev/null || true
pkill -9 -f 'rviz2|presentation_viewer' 2>/dev/null || true
pkill -9 -f twist_mux 2>/dev/null || true
pkill -9 -f explore_mission 2>/dev/null || true
pkill -9 -f scan_level 2>/dev/null || true
pkill -9 -f gt_world 2>/dev/null || true
pkill -9 -f static_transform 2>/dev/null || true
rm -f /tmp/px4_sitl* /tmp/px4-* 2>/dev/null || true
sleep 3

# === Step 1: DDS Agent ===
echo "[1/5] Starting Micro-XRCE-DDS Agent..."
MicroXRCEAgent udp4 -p 8888 > /tmp/dds_agent.log 2>&1 &
PIDS+=("$!")
sleep 1

# === Step 2: PX4 SITL + Gazebo ===
echo "[2/5] Starting PX4 SITL + Gazebo (world: ${WORLD})..."
export PX4_GZ_WORLD="${WORLD}"
if [ "$WORLD" = "simple_room" ]; then
    export PX4_GZ_MODEL_POSE="3,3,0.2,0,0,3.14159"
else
    export PX4_GZ_MODEL_POSE="-9,0,0.2,0,0,0"
fi
unset PX4_GZ_STANDALONE
cd "${PX4_DIR}"
make px4_sitl gz_x500_warehouse > /dev/null 2>&1 &
PX4_PID=$!
PIDS+=("$PX4_PID")

echo "  Waiting for Gazebo..."
for i in $(seq 1 90); do
    if gz topic -l 2>/dev/null | grep -q "/world/${WORLD}/clock"; then
        echo "  Gazebo ready after ~${i}s"
        break
    fi
    [ "$i" -eq 90 ] && { echo "ERROR: Gazebo timeout"; exit 1; }
    sleep 1
done
sleep 5

# === Step 3: ros_gz_bridge (PointCloud2 + LaserScan + clock) ===
echo "[3/5] Starting ros_gz_bridge..."
ros2 run ros_gz_bridge parameter_bridge \
    /drone/perception/lidar/raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
    /drone/perception/lidar/raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
    /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
    --ros-args -r /drone/perception/lidar/raw:=/scan > /tmp/bridge.log 2>&1 &
PIDS+=("$!")
sleep 2

# Wait for PX4 DDS
echo "  Waiting for PX4 DDS..."
for i in $(seq 1 30); do
    if ros2 topic list 2>/dev/null | grep -q fmu; then
        echo "  PX4 DDS connected!"
        break
    fi
    [ "$i" -eq 30 ] && echo "  WARNING: No /fmu topics after 30s"
    sleep 1
done

# === Step 4: Explore launch (SLAM + TF + triptych) ===
echo "[4/5] Starting explore stack (SLAM + TF + triptych)..."
cd "${PROJECT_ROOT}"
ros2 launch drone_bringup explore.launch.py > /tmp/explore_launch.log 2>&1 &
LAUNCH_PID=$!
PIDS+=("$LAUNCH_PID")

# Wait for /map topic (SLAM is publishing)
echo "  Waiting for SLAM (/map topic)..."
for i in $(seq 1 60); do
    if ros2 topic list 2>/dev/null | grep -q "^/map$"; then
        echo "  SLAM /map topic ready!"
        break
    fi
    [ "$i" -eq 60 ] && echo "  WARNING: No /map topic after 60s"
    sleep 1
done
sleep 3  # extra settle time for SLAM

# === Step 5: Explore mission ===
echo "[5/5] Starting exploration mission..."
echo ""
python3 -u scripts/explore_mission.py --use-sim-time > /tmp/explore_mission_stdout.log 2>&1 &
MISSION_PID=$!
PIDS+=("$MISSION_PID")

echo "=== All running. Press Ctrl+C to stop. ==="
echo "  Mission PID: ${MISSION_PID}"
echo "  Launch PID:  ${LAUNCH_PID}"
echo "  PX4 PID:     ${PX4_PID}"
echo ""

# Wait for mission to finish
wait "$MISSION_PID" 2>/dev/null
MISSION_EXIT=$?
echo "=== Mission ended (exit=$MISSION_EXIT) ==="
echo "--- Mission stdout/stderr ---"
tail -60 /tmp/explore_mission_stdout.log 2>/dev/null
echo "--- Mission planner log ---"
tail -40 /tmp/explore_mission.log 2>/dev/null

# Keep alive for triptych recording
echo "Press Ctrl+C to stop all..."
while true; do sleep 2; done
