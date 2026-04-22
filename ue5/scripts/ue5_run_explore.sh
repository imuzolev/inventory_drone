#!/usr/bin/env bash
# UE5 explore — presentation stack + explore_mission.py.
#
# UE-аналог scripts/run_explore.sh. Gazebo/World-аргумент отсутствует — карта
# фиксирована (`factory.umap`). Миссия вызывается без изменений.
#
# Usage:  bash ue5/scripts/ue5_run_explore.sh [--record] [-- <extra args for explore_mission>]
#   --record — ue5_present.sh пишет в recordings/explore_ue5_DDMM_HHMM.mp4
set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
UE5_ROOT="${PROJECT_ROOT}/ue5"
PRESENT_SH="${UE5_ROOT}/scripts/ue5_present.sh"

PRESENT_FLAGS=()
while [[ "${1:-}" == --* ]]; do
    case "${1}" in
        --record=*) PRESENT_FLAGS+=("$1"); shift ;;
        --record)
            mkdir -p "${PROJECT_ROOT}/recordings"
            PRESENT_FLAGS+=("--record=${PROJECT_ROOT}/recordings/explore_ue5_$(date +%d%m_%H%M).mp4")
            shift ;;
        --no-autostart) PRESENT_FLAGS+=("$1"); shift ;;
        --) shift; break ;;
        *) break ;;
    esac
done
if [ "${1:-}" = "--" ]; then shift; fi
EXTRA_ARGS=("$@")

TS="$(date +%Y%m%d_%H%M%S)"
LOG="/tmp/ue5_run_explore_${TS}.log"

# Fast DDS with default transports (Task 8.5). See ue5_bringup.sh.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-17}"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${UE5_ROOT}/Cosys-AirSim/ros2/install/setup.bash"
# shellcheck disable=SC1091
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true
set -u

echo "=== ue5_run_explore — log=${LOG} ==="
bash "${PRESENT_SH}" "${PRESENT_FLAGS[@]}" > "${LOG}" 2>&1 &
PRESENT_PID=$!

cleanup() {
    echo ""
    echo "=== ue5_run_explore stop ==="
    kill -TERM "${MISSION_PID:-0}" 2>/dev/null || true
    kill -INT  "${PRESENT_PID}"    2>/dev/null || true
    sleep 2
    kill -KILL "${PRESENT_PID}"    2>/dev/null || true
    pkill -9 -f presentation_viewer 2>/dev/null || true
    pkill -9 -f explore_mission 2>/dev/null || true
    pkill -9 -f MicroXRCEAgent 2>/dev/null || true
    tmux kill-session -t ue5_slam 2>/dev/null || true
    tmux kill-session -t ue5_uxrce 2>/dev/null || true
    exit 0
}
trap cleanup INT TERM

# Wait for present.sh to bring /map up before launching mission.
# ue5_present.sh already waits for /map internally; we just need to give
# it time to start viewer and latch everything.
echo "=== Waiting for /map (via ue5_present.sh) ==="
for i in $(seq 1 180); do
    if ! kill -0 "${PRESENT_PID}" 2>/dev/null; then
        echo "  ERROR: ue5_present.sh died — see ${LOG}"
        tail -30 "${LOG}"
        exit 1
    fi
    if grep -q '=== UE5 presentation live ===' "${LOG}" 2>/dev/null; then
        echo "  present stack live (~${i}s)"
        break
    fi
    sleep 1
done
sleep 3  # viewer warmup

echo "=== Starting explore_mission.py ==="
python3 -u "${PROJECT_ROOT}/scripts/explore_mission.py" \
    --use-sim-time "${EXTRA_ARGS[@]}" 2>&1 | tee -a "${LOG}" &
MISSION_PID=$!

wait "${MISSION_PID}" || true
MISSION_RC=$?
echo ""
echo "=== explore_mission finished (rc=${MISSION_RC}) ==="
echo "    Viewer остаётся открытым — закрой его чтобы погасить стек."

wait "${PRESENT_PID}" || true
echo "=== UE5 present exited ==="
