#!/usr/bin/env bash
# UE5 goto — presentation stack + goto_mission.py (ручной RViz-клик + RTH).
#
# UE-аналог scripts/run_goto.sh. Gazebo/World-аргумент отсутствует — карта
# фиксирована (`factory.umap`). Миссия вызывается без изменений.
#
# Управление: клик на Known Map в viewer → полёт в точку; кнопка [DOC] (или
# `ros2 topic pub -1 /drone/goto/rth std_msgs/msg/Empty`) → RTH + посадка.
# После посадки миссия печатает «mission complete: drone disarmed» — скрипт
# это замечает, финализирует запись (SIGINT viewer-у) и выходит с rc=0.
#
# Usage:  bash ue5/scripts/ue5_run_goto.sh [--record] [-- <extra args for goto_mission>]
#   env: UE5_MISSION_TIMEOUT_MIN (default 30)
set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
UE5_ROOT="${PROJECT_ROOT}/ue5"
PRESENT_SH="${UE5_ROOT}/scripts/ue5_present.sh"
MISSION_TIMEOUT_MIN="${UE5_MISSION_TIMEOUT_MIN:-30}"

PRESENT_FLAGS=()
while [[ "${1:-}" == --* ]]; do
    case "${1}" in
        --record=*) PRESENT_FLAGS+=("$1"); shift ;;
        --record)
            mkdir -p "${PROJECT_ROOT}/recordings"
            PRESENT_FLAGS+=("--record=${PROJECT_ROOT}/recordings/goto_ue5_$(date +%d%m_%H%M).mp4")
            shift ;;
        --no-autostart) PRESENT_FLAGS+=("$1"); shift ;;
        --) shift; break ;;
        *) break ;;
    esac
done
if [ "${1:-}" = "--" ]; then shift; fi
EXTRA_ARGS=("$@")

TS="$(date +%Y%m%d_%H%M%S)"
LOG="/tmp/ue5_run_goto_${TS}.log"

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

echo "=== ue5_run_goto — log=${LOG} ==="
bash "${PRESENT_SH}" "${PRESENT_FLAGS[@]}" > "${LOG}" 2>&1 &
PRESENT_PID=$!

# Останов стека (см. ue5_run_explore.sh — тот же каскад ради целого mp4).
teardown() {
    echo ""
    echo "=== ue5_run_goto stop ==="
    pkill -INT -f goto_mission.py 2>/dev/null || true
    if pgrep -f presentation_viewer.py >/dev/null 2>&1; then
        pkill -INT -f presentation_viewer.py 2>/dev/null || true
        for _ in $(seq 1 12); do
            pgrep -f presentation_viewer.py >/dev/null 2>&1 || break
            sleep 1
        done
    fi
    kill -TERM "${PRESENT_PID}" 2>/dev/null || true
    for _ in $(seq 1 10); do
        kill -0 "${PRESENT_PID}" 2>/dev/null || break
        sleep 1
    done
    pkill -9 -f presentation_viewer.py 2>/dev/null || true
    pkill -9 -f goto_mission 2>/dev/null || true
    pkill -9 -f MicroXRCEAgent 2>/dev/null || true
    tmux kill-session -t ue5_slam 2>/dev/null || true
    tmux kill-session -t ue5_uxrce 2>/dev/null || true
}
on_interrupt() {
    teardown
    exit 130
}
trap on_interrupt INT TERM

echo "=== Waiting for presentation stack ==="
STACK_LIVE=0
for i in $(seq 1 240); do
    if ! kill -0 "${PRESENT_PID}" 2>/dev/null; then
        echo "  ERROR: ue5_present.sh died — see ${LOG}"
        tail -30 "${LOG}"
        exit 1
    fi
    if grep -q '=== UE5 presentation live ===' "${LOG}" 2>/dev/null; then
        echo "  present stack live (~${i}s)"
        STACK_LIVE=1
        break
    fi
    sleep 1
done
if [ "${STACK_LIVE}" -eq 0 ]; then
    echo "  ERROR: presentation stack not live in 240s — see ${LOG}"
    tail -30 "${LOG}"
    teardown
    exit 1
fi
sleep 3

echo "=== Starting goto_mission.py (altitude=${UE5_GOTO_ALT:-1.5}m) ==="
echo "    Клик на Known Map в viewer → navigate"
echo "    [DOC] кнопка на Known Map → RTH + посадка"
# 1.5 м — как в ue5_run_explore.sh (срез LiDAR выше диванов у спавна).
python3 -u "${PROJECT_ROOT}/scripts/goto_mission.py" \
    --use-sim-time --altitude "${UE5_GOTO_ALT:-1.5}" \
    "${EXTRA_ARGS[@]}" 2>&1 | tee -a "${LOG}" &

echo "=== Mission running (timeout ${MISSION_TIMEOUT_MIN} min) ==="
MISSION_RESULT="unknown"
DEADLINE=$(( $(date +%s) + MISSION_TIMEOUT_MIN * 60 ))
sleep 5
while :; do
    if grep -q 'mission complete: drone disarmed' "${LOG}" 2>/dev/null; then
        MISSION_RESULT="complete"
        break
    fi
    if ! pgrep -f goto_mission.py >/dev/null 2>&1; then
        MISSION_RESULT="died"
        break
    fi
    if [ "$(date +%s)" -ge "${DEADLINE}" ]; then
        MISSION_RESULT="timeout"
        break
    fi
    sleep 3
done

case "${MISSION_RESULT}" in
    complete)
        echo ""
        echo "=== GOTO MISSION COMPLETE (drone disarmed) ==="
        sleep 8
        teardown
        echo "=== done (rc=0) ==="
        exit 0
        ;;
    died)
        echo ""
        echo "=== ERROR: goto_mission.py умер до завершения миссии ==="
        tail -40 "${LOG}"
        teardown
        exit 1
        ;;
    timeout)
        echo ""
        echo "=== ERROR: миссия не завершилась за ${MISSION_TIMEOUT_MIN} мин ==="
        tail -40 "${LOG}"
        teardown
        exit 1
        ;;
esac
