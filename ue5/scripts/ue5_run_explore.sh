#!/usr/bin/env bash
# UE5 explore — presentation stack + explore_mission.py.
#
# UE-аналог scripts/run_explore.sh. Gazebo/World-аргумент отсутствует — карта
# фиксирована (`factory.umap`). Миссия вызывается без изменений.
#
# Отличие от Gazebo-версии: скрипт сам замечает завершение миссии (строка
# «mission complete: drone disarmed» в логе), даёт видео дописать хвост,
# гасит viewer СИГИНТ-ом (ffmpeg финализирует mp4) и возвращает rc=0 только
# при реально завершённой миссии.
#
# Usage:  bash ue5/scripts/ue5_run_explore.sh [--record] [-- <extra args for explore_mission>]
#   --record — пишет recordings/explore_ue5_DDMM_HHMM.mp4
#   env: UE5_MISSION_TIMEOUT_MIN (default 40)
set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
UE5_ROOT="${PROJECT_ROOT}/ue5"
PRESENT_SH="${UE5_ROOT}/scripts/ue5_present.sh"
MISSION_TIMEOUT_MIN="${UE5_MISSION_TIMEOUT_MIN:-40}"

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
# ArduPilot-пивот (PLAN_UE5_SIMPLE_LAUNCH.md S3/S4): миссия берёт MAVLink-базу
# guided_takeoff_mavlink вместо PX4 offboard; SITL наш instance 1 → tcp:5770.
export DRONE_AUTOPILOT=ardupilot
export UE5_MAVLINK_URL="${UE5_MAVLINK_URL:-tcp:127.0.0.1:5770}"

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

# Останов стека. Порядок важен для целого mp4:
#   1. миссия (SIGINT — прекращает offboard-heartbeat),
#   2. viewer (SIGINT — финализирует ffmpeg, present.sh выходит из foreground
#      и сам гасит slam/uxrce через свой EXIT-trap),
#   3. страховочные pkill -9 по остаткам.
teardown() {
    echo ""
    echo "=== ue5_run_explore stop ==="
    pkill -INT -f explore_mission.py 2>/dev/null || true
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
    # Страховка — если что-то пережило штатный каскад.
    pkill -9 -f presentation_viewer.py 2>/dev/null || true
    pkill -9 -f explore_mission 2>/dev/null || true
    pkill -9 -f MicroXRCEAgent 2>/dev/null || true
    tmux kill-session -t ue5_slam 2>/dev/null || true
    tmux kill-session -t ue5_uxrce 2>/dev/null || true
}
on_interrupt() {
    teardown
    exit 130
}
trap on_interrupt INT TERM

# Ждём готовности presentation-стека (lidar pipeline + viewer).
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
sleep 3  # viewer warmup

echo "=== Starting explore_mission.py (altitude=${UE5_EXPLORE_ALT:-2.0}m) ==="
# 2.0 м EKF-высоты (07.07.26): EKF ArduPilot на AirSim-GPS завышает набор
# (~1.4 EKF на 1.0 физ.) — цель 2.0 даёт ~1.3-1.4 м физических, выше порога
# scan_altitude_gate (1.0 м AGL) и мебели, срез LiDAR — стены и стеллажи.
# argparse миссии отдаёт приоритет последнему аргументу — extra args
# пользователя (`-- --altitude X`) перекрывают наш дефолт.
python3 -u "${PROJECT_ROOT}/scripts/explore_mission.py" \
    --use-sim-time --altitude "${UE5_EXPLORE_ALT:-2.0}" \
    "${EXTRA_ARGS[@]}" 2>&1 | tee -a "${LOG}" &

# Миссия сама процесс не завершает (держит hover-loop после disarm) —
# завершение детектируем по её финальной строке в логе.
echo "=== Mission running (timeout ${MISSION_TIMEOUT_MIN} min) ==="
MISSION_RESULT="unknown"
DEADLINE=$(( $(date +%s) + MISSION_TIMEOUT_MIN * 60 ))
sleep 5  # give the interpreter time to appear in pgrep
while :; do
    if grep -q 'mission complete: drone disarmed' "${LOG}" 2>/dev/null; then
        MISSION_RESULT="complete"
        break
    fi
    if ! pgrep -f explore_mission.py >/dev/null 2>&1; then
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
        echo "=== EXPLORE MISSION COMPLETE (drone disarmed) ==="
        echo "    Карта: ${PROJECT_ROOT}/maps/explored_* (см. лог миссии)"
        sleep 8   # видео дописывает приземлившийся дрон
        teardown
        echo "=== done (rc=0) ==="
        exit 0
        ;;
    died)
        echo ""
        echo "=== ERROR: explore_mission.py умер до завершения миссии ==="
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
