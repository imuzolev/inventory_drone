#!/usr/bin/env bash
# Presentation mode — одной командой поднимает чистую сцену для демо.
#
# После запуска на экране остаются только:
#   • одно окно presentation RViz2 с сохранённым layout'ом
#     (Gazebo Scene + Camera Down + Camera Forward слева, 3D SLAM-сцена справа)
# Gazebo GUI, default-RViz2, triptych_viz, camera_viz — не поднимаются вообще.
#
# Usage:  bash scripts/present.sh [world]
#   world — simple_room (default) | warehouse_phase0
#
# Ctrl+C чтобы остановить всё.

set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
WORLD_NAME="${1:-simple_room}"
shift || true
RECORD_FLAG=""
for arg in "$@"; do
    case "$arg" in
        --record*) RECORD_FLAG="$arg" ;;
    esac
done
RVIZ_CFG="${PROJECT_ROOT}/config/presentation.rviz"
LAUNCH_PY="${PROJECT_ROOT}/src/bringup/drone_bringup/launch/presentation.launch.py"

source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export DISPLAY="${DISPLAY:-:0}"

# === 1. Full cleanup ==========================================================
echo "=== Cleanup: killing any existing stack ==="
pkill -9 -f 'px4_sitl|px4-default|gz sim|MicroXRCEAgent|parameter_bridge' 2>/dev/null || true
pkill -9 -f 'slam_toolbox|rviz2|triptych_viz|camera_viz|presentation_viewer' 2>/dev/null || true
pkill -9 -f 'scan_level_filter|gt_to_tf|gt_to_px4_vio|gt_world_publisher|aruco_detector_node|drone_icon_marker|known_map_view' 2>/dev/null || true
rm -f /tmp/px4_sitl* /tmp/px4-* /tmp/px4_lock* 2>/dev/null || true
sleep 2

PIDS=()
cleanup() {
    echo ""
    echo "=== Presentation stop ==="
    for pid in "${PIDS[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    sleep 0.5
    pkill -9 -f 'gz sim|px4_sitl|MicroXRCEAgent|parameter_bridge|slam_toolbox|rviz2|presentation_viewer' 2>/dev/null || true
    pkill -9 -f 'scan_level_filter|gt_to_tf|gt_to_px4_vio|aruco_detector_node|drone_icon_marker|known_map_view|slam_map_view' 2>/dev/null || true
    exit 0
}
trap cleanup INT TERM EXIT

# === 2. Start sim (PX4 + Gazebo server + DDS + bridge) ========================
# HEADLESS=1 tells PX4 build system not to launch `gz sim -g` (GUI client).
# The server `gz sim -s` still renders camera sensors via WSLg.
# This replaces the old GUI killer loop that pkill'd `gz sim -g` every 0.5s —
# that loop was starving the chase camera of rendering budget.
export HEADLESS=1
echo "=== Starting simulation (world: ${WORLD_NAME}, headless) ==="
bash "${PROJECT_ROOT}/scripts/start_all_explore.sh" "${WORLD_NAME}" \
    > /tmp/present_sim.log 2>&1 &
SIM_PID=$!
PIDS+=("$SIM_PID")

# === 3. Wait until ROS topics are up ==========================================
echo "=== Waiting for ROS topics ==="
for i in $(seq 1 90); do
    if ros2 topic list 2>/dev/null | grep -q '/fmu/out'; then
        echo "  sim topics ready (~$((i*2))s)"
        break
    fi
    if [ "$i" -eq 90 ]; then
        echo "  ERROR: sim did not come up in 180s"
        tail -30 /tmp/present_sim.log
        cleanup
    fi
    sleep 2
done

# === 4. Start slim SLAM stack (no visualisation nodes) ========================
echo "=== Starting SLAM stack (presentation.launch.py) ==="
ros2 launch "${LAUNCH_PY}" > /tmp/present_slam.log 2>&1 &
SLAM_PID=$!
PIDS+=("$SLAM_PID")
sleep 5

# === 5. Start presentation viewer =============================================
echo "=== Launching presentation viewer ==="
# Python OpenCV viewer replaces RViz2 for presentation mode:
#   • 2x2 grid: Gazebo Scene | Known Map / Camera Down | Camera Forward
#   • Click on Known Map → navigate drone (publishes /clicked_point)
#   • R key → RTH (publishes /drone/goto/rth)
#   • No GLSL crashes, no dock layout issues
python3 "${PROJECT_ROOT}/scripts/presentation_viewer.py" \
    --use-sim-time ${RECORD_FLAG} \
    > /tmp/present_viewer.log 2>&1 &
VIEWER_PID=$!
PIDS+=("$VIEWER_PID")

echo ""
echo "=== Presentation mode is live ==="
echo "  Sim log    : /tmp/present_sim.log"
echo "  SLAM log   : /tmp/present_slam.log"
echo "  Viewer log : /tmp/present_viewer.log"
echo ""
echo "Управление (в окне viewer):"
echo "  Click на Known Map (правый верхний) — лететь в точку"
echo "  R — вернуться на док (RTH)"
echo "  F — fullscreen/window"
echo "  ESC — выход"
echo ""
echo "В другом терминале — миссия:"
echo "  python3 ${PROJECT_ROOT}/scripts/goto_mission.py --use-sim-time"
echo ""
echo "Ctrl+C чтобы остановить все процессы."

# Watchdog — если viewer закрыли, погасить всё
while kill -0 "$VIEWER_PID" 2>/dev/null; do
    sleep 2
done
echo "Viewer closed — shutting down stack."
cleanup
