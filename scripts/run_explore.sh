#!/usr/bin/env bash
# Full exploration cycle: start simulation → SLAM stack → explore mission → save map.
# Usage: bash scripts/run_explore.sh [world_name]
set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
WORLD_NAME="${1:-simple_room}"
MAP_DIR="${PROJECT_ROOT}/maps"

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
    echo "=== Shutting down ==="
    for pid in "${PIDS[@]}"; do
        kill -9 "$pid" 2>/dev/null || true
    done
    pkill -f 'gz sim' 2>/dev/null || true
    pkill -f px4_sitl_default 2>/dev/null || true
    pkill -f MicroXRCEAgent 2>/dev/null || true
    pkill -f parameter_bridge 2>/dev/null || true
    pkill -f explore_mission 2>/dev/null || true
    pkill -f pc2_to_scan 2>/dev/null || true
    pkill -f slam_toolbox 2>/dev/null || true
    echo "Done."
    exit 0
}
trap cleanup SIGINT SIGTERM EXIT

echo "============================================"
echo "  EXPLORE MISSION — Full Cycle"
echo "  World: ${WORLD_NAME}"
echo "============================================"
echo ""

# ---- Step 1: Simulation ----
echo "[1/4] Starting simulation (PX4 + Gazebo + DDS + bridge)..."
bash "${PROJECT_ROOT}/scripts/start_all_explore.sh" "${WORLD_NAME}" &
SIM_PID=$!
PIDS+=("$SIM_PID")

# Wait for simulation to be ready (check for /fmu topics)
echo "  Waiting for simulation ready..."
for i in $(seq 1 120); do
    if ros2 topic list 2>/dev/null | grep -q "fmu"; then
        echo "  Simulation ready after ~${i}s"
        break
    fi
    if [ "$i" -eq 120 ]; then
        echo "  ERROR: Simulation not ready in 120s"
        cleanup
    fi
    sleep 1
done
sleep 5

# ---- Step 2: SLAM stack ----
echo ""
echo "[2/4] Starting SLAM stack (pc2_to_scan + slam_toolbox + px4_bridge + rviz2)..."
cd "${PROJECT_ROOT}"
ros2 launch drone_bringup explore.launch.py > /tmp/explore_stack.log 2>&1 &
SLAM_PID=$!
PIDS+=("$SLAM_PID")

echo "  Waiting for SLAM stack to initialize..."
for i in $(seq 1 30); do
    if ros2 topic list 2>/dev/null | grep -q "/scan"; then
        echo "  SLAM stack running after ~${i}s"
        break
    fi
    sleep 1
done
sleep 5

# ---- Step 3: Explore mission ----
echo ""
echo "[3/4] Starting explore mission..."
python3 "${PROJECT_ROOT}/scripts/explore_mission.py" --use-sim-time \
    --area-x 10.0 --area-y 10.0 --altitude 1.2 --spacing 3.0

MISSION_RC=$?
if [ "$MISSION_RC" -ne 0 ]; then
    echo "  WARNING: Mission exited with code ${MISSION_RC}"
fi

echo ""
echo "  Mission complete. Waiting 3s for final SLAM updates..."
sleep 3

# ---- Step 4: Save map ----
echo ""
echo "[4/4] Saving map..."
mkdir -p "${MAP_DIR}"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
MAP_NAME="explore_map_${TIMESTAMP}"

ros2 run nav2_map_server map_saver_cli -f "${MAP_DIR}/${MAP_NAME}" --ros-args -p use_sim_time:=true 2>&1 || {
    echo "  WARNING: map_saver_cli failed. Trying with lifecycle..."
    # Fallback: try the service directly
    ros2 service call /map_saver/save_map nav2_msgs/srv/SaveMap \
        "{map_topic: '/map', map_url: '${MAP_DIR}/${MAP_NAME}', image_format: 'pgm', map_mode: 'trinary', free_thresh: 0.25, occupied_thresh: 0.65}" 2>&1 || true
}

echo ""
echo "============================================"
echo "  EXPLORATION COMPLETE"
echo "============================================"
if [ -f "${MAP_DIR}/${MAP_NAME}.pgm" ]; then
    echo "  Map saved: ${MAP_DIR}/${MAP_NAME}.pgm"
    echo "  Config:    ${MAP_DIR}/${MAP_NAME}.yaml"
    ls -la "${MAP_DIR}/${MAP_NAME}".*
else
    echo "  WARNING: Map file not found at ${MAP_DIR}/${MAP_NAME}.pgm"
    echo "  Check /tmp/explore_stack.log for errors"
fi
echo ""
echo "Press Ctrl+C to stop all processes..."

# Keep alive until user stops
while true; do sleep 5; done
