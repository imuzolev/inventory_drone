#!/usr/bin/env bash
# Presentation mode — одной командой поднимает чистую сцену для демо.
#
# После запуска на экране остаются только:
#   • одно окно presentation RViz2 с сохранённым layout'ом
#     (Gazebo Scene + Camera Down + Camera Side слева, 3D SLAM-сцена справа)
# Gazebo GUI, default-RViz2, triptych_viz, camera_viz — не поднимаются вообще.
#
# Usage:  bash scripts/present.sh [world]
#   world — simple_room (default) | warehouse_phase0
#
# Ctrl+C чтобы остановить всё.

set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
WORLD_NAME="${1:-simple_room}"
RVIZ_CFG="${PROJECT_ROOT}/config/presentation.rviz"
LAUNCH_PY="${PROJECT_ROOT}/src/bringup/drone_bringup/launch/presentation.launch.py"

source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export DISPLAY="${DISPLAY:-:0}"

# === 1. Full cleanup ==========================================================
echo "=== Cleanup: killing any existing stack ==="
pkill -9 -f 'px4_sitl|px4-default|gz sim|MicroXRCEAgent|parameter_bridge' 2>/dev/null || true
pkill -9 -f 'slam_toolbox|rviz2|triptych_viz|camera_viz'                    2>/dev/null || true
pkill -9 -f 'scan_level_filter|gt_to_tf|gt_to_px4_vio|gt_world_publisher|aruco_detector_node|drone_icon_marker|known_map_view' 2>/dev/null || true
rm -f /tmp/px4_sitl* /tmp/px4-* /tmp/px4_lock* 2>/dev/null || true
sleep 2

PIDS=()
cleanup() {
    echo ""
    echo "=== Presentation stop ==="
    for pid in "${PIDS[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    sleep 0.5
    pkill -9 -f 'gz sim|px4_sitl|MicroXRCEAgent|parameter_bridge|slam_toolbox|rviz2' 2>/dev/null || true
    pkill -9 -f 'scan_level_filter|gt_to_tf|gt_to_px4_vio|aruco_detector_node|drone_icon_marker|known_map_view' 2>/dev/null || true
    exit 0
}
trap cleanup INT TERM EXIT

# === 2. Start sim (PX4 + Gazebo server + DDS + bridge) ========================
echo "=== Starting simulation (world: ${WORLD_NAME}) ==="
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

# === 4. Kill Gazebo GUI (hide the gz window) ==================================
# `gz sim -g` is a separate process from `gz sim -s`; killing GUI keeps the
# server/physics running. PX4 Makefile иногда стартует GUI с задержкой —
# kill-loop на 12 секунд гарантированно ловит и режет его.
echo "  Hiding Gazebo GUI..."
(
    for _ in $(seq 1 24); do
        pkill -9 -f '^gz sim -g' 2>/dev/null || true
        sleep 0.5
    done
) &
GUI_KILLER_PID=$!
PIDS+=("$GUI_KILLER_PID")

# === 5. Start slim SLAM stack (no visualisation nodes) ========================
echo "=== Starting SLAM stack (presentation.launch.py) ==="
ros2 launch "${LAUNCH_PY}" > /tmp/present_slam.log 2>&1 &
SLAM_PID=$!
PIDS+=("$SLAM_PID")
sleep 5

# === 6. Start presentation RViz2 ==============================================
echo "=== Launching presentation RViz2 ==="
# WSLg workaround для зависания Qt event loop в RViz2:
#   GLSL-линк Map display ('active samplers with a different type refer to the
#   same texture image unit') вешал Ogre render loop на mesa/WSLg — курсор
#   становился "wait", окно не реагировало на клики.
# Решение: software GL (llvmpipe) только для RViz2. Чуть медленнее рендер,
# но стабильно, и Ogre не падает на indexed_8bit_image.vert/frag.
# Gazebo GUI/сервер рендерятся отдельно и не затрагиваются.
env LIBGL_ALWAYS_SOFTWARE=1 MESA_GL_VERSION_OVERRIDE=3.3 \
    ros2 run rviz2 rviz2 -d "${RVIZ_CFG}" --ros-args -p use_sim_time:=true \
    > /tmp/present_rviz.log 2>&1 &
RVIZ_PID=$!
PIDS+=("$RVIZ_PID")

echo ""
echo "=== Presentation mode is live ==="
echo "  Sim log   : /tmp/present_sim.log"
echo "  SLAM log  : /tmp/present_slam.log"
echo "  RViz log  : /tmp/present_rviz.log"
echo ""
echo "В другом терминале — миссия:"
echo "  python3 ${PROJECT_ROOT}/scripts/goto_mission.py --use-sim-time"
echo ""
echo "Ctrl+C чтобы остановить все процессы."

# Watchdog — если RViz2 закрыли, погасить всё
while kill -0 "$RVIZ_PID" 2>/dev/null; do
    sleep 2
done
echo "RViz2 closed — shutting down stack."
cleanup
