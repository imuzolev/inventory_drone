#!/usr/bin/env bash
# Единый запуск exploration миссии поверх presentation-стека.
#
# Поднимает scripts/present.sh в фоне (sim + slim SLAM + presentation RViz2),
# ждёт пока /map живой, затем запускает explore_mission.py. После завершения
# миссии RViz2 остаётся живым — чтобы показать итоговую карту/траекторию.
# Закрытие RViz2 (или Ctrl+C) гасит весь стек.
#
# Usage:  bash scripts/run_explore.sh [world] [--record] [-- <extra args for explore_mission>]
#   world    — simple_room (default) | warehouse_phase0
#   --record — record presentation viewer to recordings/explore_DDMM_HHMM.mp4

set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
WORLD_NAME="${1:-simple_room}"
shift || true
PRESENT_FLAGS=()
while [[ "${1:-}" == --* ]]; do
    case "${1}" in
        --record=*)
            PRESENT_FLAGS+=("$1") ; shift ;;
        --record)
            # Bare --record: auto-name recordings/explore_DDMM_HHMM.mp4 so the
            # file always begins with the mission name, not the hardcoded
            # default in presentation_viewer.py. Use --record=PATH form because
            # present.sh only recognises a single --record* token.
            mkdir -p "${PROJECT_ROOT}/recordings"
            REC_PATH="${PROJECT_ROOT}/recordings/explore_$(date +%d%m_%H%M).mp4"
            PRESENT_FLAGS+=("--record=${REC_PATH}") ; shift ;;
        --) shift ; break ;;
        *) break ;;
    esac
done
# allow `-- <extra>` passthrough for explore_mission
if [ "${1:-}" = "--" ]; then shift; fi
EXTRA_ARGS=("$@")

TS="$(date +%Y%m%d_%H%M%S)"
LOG="/tmp/run_explore_${TS}.log"

source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export DISPLAY="${DISPLAY:-:0}"

echo "=== run_explore.sh — world=${WORLD_NAME} ==="
echo "    log: ${LOG}"

# --- 1. Presentation stack в фоне ---
bash "${PROJECT_ROOT}/scripts/present.sh" "${WORLD_NAME}" "${PRESENT_FLAGS[@]}" > "${LOG}" 2>&1 &
PRESENT_PID=$!

cleanup() {
    echo ""
    echo "=== run_explore stop ==="
    kill -TERM "${MISSION_PID:-0}" 2>/dev/null || true
    kill -INT  "${PRESENT_PID}"    2>/dev/null || true
    sleep 2
    kill -KILL "${PRESENT_PID}"    2>/dev/null || true
    # Backup: present.sh trap might not catch everything — hit the full list.
    pkill -9 -f 'px4_sitl|px4-default|gz sim|MicroXRCEAgent|parameter_bridge|slam_toolbox|rviz2|triptych_viz|camera_viz|presentation_viewer|scan_level_filter|gt_to_tf|gt_to_px4_vio|gt_world_publisher|aruco_detector|drone_icon_marker|explore_mission|make px4_sitl|px4_sitl_default/bin/px4' 2>/dev/null || true
    rm -f /tmp/px4_sitl* /tmp/px4-* /tmp/px4_lock* 2>/dev/null || true
    exit 0
}
trap cleanup INT TERM

# --- 2. Ждём пока /map живой (slam_toolbox поднялся) ---
echo "=== Waiting for /map topic ==="
MAP_READY=0
for i in $(seq 1 120); do
    if ! kill -0 "${PRESENT_PID}" 2>/dev/null; then
        echo "  ERROR: present.sh died early — смотри ${LOG}"
        tail -30 "${LOG}"
        exit 1
    fi
    if ros2 topic list 2>/dev/null | grep -q '^/map$'; then
        echo "  /map topic up (~$((i*2))s)"
        MAP_READY=1
        break
    fi
    sleep 2
done
if [ "${MAP_READY}" -eq 0 ]; then
    echo "  ERROR: /map не появился за 240s"
    cleanup
fi
sleep 3  # let RViz latch /map

# --- 3. Миссия исследования ---
echo "=== Starting explore_mission.py ==="
python3 -u "${PROJECT_ROOT}/scripts/explore_mission.py" \
    --use-sim-time "${EXTRA_ARGS[@]}" 2>&1 | tee -a "${LOG}" &
MISSION_PID=$!

wait "${MISSION_PID}" || true
MISSION_RC=$?
echo ""
echo "=== Explore mission finished (rc=${MISSION_RC}) ==="
echo "    RViz2 остаётся живым — закрой окно чтобы погасить стек."

# --- 4. Ждём пока пользователь не закроет RViz2 ---
wait "${PRESENT_PID}" || true
echo "=== Presentation stack exited ==="
