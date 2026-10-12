#!/usr/bin/env bash
# UE5 presentation stack — airsim + SLAM + presentation viewer одной командой.
#
# Это UE5-аналог scripts/present.sh. Обязательные внешние штуки (поднимает
# пользователь перед запуском или авто-стартует этот скрипт):
#   - UE5 в Play с factory.umap (через ue5/scripts/ue5_launch_game.sh)
#   - ArduCopter SITL в tmux (через ue5/scripts/ue5_arducopter_sitl.sh) —
#     пивот с PX4, PLAN_UE5_SIMPLE_LAUNCH.md. MicroXRCEAgent больше не нужен:
#     миссии ходят в SITL напрямую по MAVLink tcp:5770 (DRONE_AUTOPILOT=ardupilot).
#
#   ВАЖНО (порядок против отравления UDP-сокета AirSim, 06.07.26): SITL
#   стартует ДО UE и биндит 9013 — тогда сенсорные пакеты UE не получают
#   ICMP unreachable и сокет не ловит вечный WSAECONNRESET 10054.
#
# Что поднимает сам:
#   - ue5_slam.sh (airsim_node + frame_adapter + pc2_to_scan + scan_filter +
#     slam_toolbox + wall_clock_publisher) в фоне
#   - presentation_viewer.py (5-panel OpenCV viewer — Forward/Down камеры,
#     SLAM map, Known Map с кликом). Gazebo Scene cell будет пустой —
#     в UE5 chase-камеры нет, штатно.
#
# Gate: viewer открыт, `/map` живой, клик на Known Map → /clicked_point,
# [DOC] кнопка → /drone/goto/rth.
#
# Usage:  bash ue5/scripts/ue5_present.sh [--record[=PATH]] [--no-autostart]
set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
UE5_ROOT="${PROJECT_ROOT}/ue5"
LAUNCH_GAME="${UE5_ROOT}/scripts/ue5_launch_game.sh"
ARDU_SITL="${UE5_ROOT}/scripts/ue5_arducopter_sitl.sh"
SITL_PIDFILE="${UE5_ROOT}/logs/sitl_session/arducopter.pid"
SLAM_SH="${UE5_ROOT}/scripts/ue5_slam.sh"
WS="${UE5_ROOT}/Cosys-AirSim/ros2"

RECORD_FLAG=""
AUTOSTART="1"
for arg in "$@"; do
    case "$arg" in
        --record=*) RECORD_FLAG="$arg" ;;
        --record)
            mkdir -p "${PROJECT_ROOT}/recordings"
            RECORD_FLAG="--record=${PROJECT_ROOT}/recordings/ue5_present_$(date +%d%m_%H%M).mp4"
            ;;
        --no-autostart) AUTOSTART="0" ;;
        *) echo "unknown arg: $arg" >&2; exit 2 ;;
    esac
done

# Fast DDS with default transports (Task 8.5). See ue5_bringup.sh.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-17}"
export DISPLAY="${DISPLAY:-:0}"
# ArduPilot-пивот: миссии, запущенные поверх этого стека, берут MAVLink-базу.
export DRONE_AUTOPILOT=ardupilot
export UE5_MAVLINK_URL="${UE5_MAVLINK_URL:-tcp:127.0.0.1:5770}"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${WS}/install/setup.bash"
# project install (for twist_mux_config and any other ROS 2 packages used by
# the viewer / downstream). Safe to skip if not built.
# shellcheck disable=SC1091
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true
set -u

# === 1. Pre-flight checks =====================================================
# NAT-режим (07.07.26): Windows-хост из WSL — это IP шлюза default route.
WIN_HOST_IP="$(ip route show default 2>/dev/null | awk '{print $3}')"
WIN_HOST_IP="${WIN_HOST_IP:-127.0.0.1}"

check_ue() {
    # UE AirSim API on Windows side (NAT: gw IP). Use python3 instead of nc —
    # nc behaviour varies across WSL distros, python3 always available.
    python3 - "${WIN_HOST_IP}" <<'PY' 2>/dev/null
import socket, sys
s = socket.socket()
s.settimeout(1.0)
try:
    s.connect((sys.argv[1], 41451))
    s.close()
    sys.exit(0)
except Exception:
    sys.exit(1)
PY
}

check_sitl() {
    # Наш ArduCopter instance — по pidfile от ue5_arducopter_sitl.sh
    # (interceptor гоняет тот же бинарь instance 0 — по имени не различить).
    local pid
    pid="$(cat "${SITL_PIDFILE}" 2>/dev/null || true)"
    [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null
}

start_sitl() {
    tmux kill-session -t ue5_sitl 2>/dev/null || true
    local old
    old="$(cat "${SITL_PIDFILE}" 2>/dev/null || true)"
    [ -n "${old}" ] && kill -9 "${old}" 2>/dev/null || true
    rm -f "${SITL_PIDFILE}"
    sleep 1
    echo "  Starting ArduCopter SITL (tmux ue5_sitl)..."
    tmux new-session -d -s ue5_sitl "bash ${ARDU_SITL}"
    # Готовность = слушает tcp:5770. Сим-цикл стартует при первом
    # MAVLink-подключении (гейт/миссия) — «Waiting for connection» штатно.
    local i
    for i in $(seq 1 30); do
        if ss -tln 2>/dev/null | grep -q ':5770 '; then
            echo "  SITL listening tcp:5770 (~${i}s)"
            return 0
        fi
        sleep 1
    done
    echo "  ERROR: ArduCopter SITL not listening in 30s. Log tail:" >&2
    tail -15 "${UE5_ROOT}/logs/sitl_session/arducopter.log" >&2 2>/dev/null || true
    return 1
}

echo "=== UE5 presentation — pre-flight ==="

# --- 0. Чистый лист: добить остатки прошлых запусков --------------------------
# Недобитые процессы прошлой сессии держат Fast DDS SHM-сегменты; смесь старых
# и новых участников в одном домене — источник «полуживых» графов (топики
# видны, данные не идут). Убираем всё наше, кроме UE (его статус проверяем
# отдельно) и SITL — его перезапустит start_sitl ниже.
pkill -9 -f airsim_ros_pkgs/lib/airsim_ros_pkgs/airsim_node 2>/dev/null || true
pkill -9 -f ue5_frame_adapter.py 2>/dev/null || true
pkill -9 -f pc2_to_scan.py 2>/dev/null || true
pkill -9 -f scan_level_filter.py 2>/dev/null || true
pkill -9 -f scan_altitude_gate.py 2>/dev/null || true
pkill -9 -f wall_clock_publisher.py 2>/dev/null || true
pkill -9 -f async_slam_toolbox_node 2>/dev/null || true
pkill -9 -f known_map_view.py 2>/dev/null || true
pkill -9 -f slam_map_view.py 2>/dev/null || true
pkill -9 -f presentation_viewer.py 2>/dev/null || true
pkill -9 -f explore_mission.py 2>/dev/null || true
pkill -9 -f goto_mission.py 2>/dev/null || true
pkill -9 -f ros2cli.daemon 2>/dev/null || true
tmux kill-session -t ue5_slam 2>/dev/null || true
sleep 1

# --- SITL ПЕРВЫМ, до UE (анти-отравление UDP-сокета AirSim, см. шапку) -------
# Живой здоровый SITL переиспользуем: его рестарт под живым UE отравляет
# UDP-сокет AirSim (ICMP unreachable → вечный WSAECONNRESET) и потребовал бы
# рестарта UE (~5-8 мин). Принудительно свежий: UE5_FRESH_SITL=1.
if [ "$AUTOSTART" = "1" ]; then
    if [ "${UE5_FRESH_SITL:-0}" != "1" ] && check_sitl \
       && ss -tln 2>/dev/null | grep -q ':5770 '; then
        echo "  ArduCopter SITL alive (pid $(cat "${SITL_PIDFILE}")) — переиспользуем"
        SITL_RESTARTED=0
    else
        start_sitl || exit 2
        SITL_RESTARTED=1
    fi
else
    if ! check_sitl; then
        echo "  ERROR: ArduCopter SITL not running (--no-autostart). Start it:" >&2
        echo "         tmux new-session -d -s ue5_sitl 'bash ue5/scripts/ue5_arducopter_sitl.sh'" >&2
        exit 2
    fi
    echo "  ArduCopter SITL OK (pidfile alive)"
fi

if ! check_ue; then
    if [ "$AUTOSTART" = "1" ]; then
        echo "  UE not running on 127.0.0.1:41451 — auto-starting factory..."
        bash "$LAUNCH_GAME" factory &
        LG_PID=$!
        for i in $(seq 1 120); do
            if check_ue; then
                echo "  UE ready after ${i}s"
                break
            fi
            sleep 1
        done
        if ! check_ue; then
            echo "  ERROR: UE did not come up in 120s." >&2
            tail -20 "${UE5_ROOT}/logs/ue5_game.log" 2>/dev/null || true
            exit 2
        fi
    else
        echo "  ERROR: UE not reachable at 127.0.0.1:41451. Start it first:" >&2
        echo "         bash ue5/scripts/ue5_launch_game.sh" >&2
        exit 2
    fi
else
    if [ "${SITL_RESTARTED:-0}" = "1" ] && [ "$AUTOSTART" = "1" ]; then
        echo "  UE жив, но SITL перезапущен — сокет AirSim отравлен (10054), рестарт UE..."
        # launch_game сам убивает старый UE и ждёт готовности API
        if ! bash "$LAUNCH_GAME" factory; then
            echo "  ERROR: UE restart failed." >&2
            exit 2
        fi
    else
        echo "  UE on 127.0.0.1:41451 OK"
    fi
fi


# === 2. Start SLAM stack in tmux ==============================================
echo "=== Starting SLAM stack (tmux session 'ue5_slam') ==="
tmux kill-session -t ue5_slam 2>/dev/null || true
tmux new-session -d -s ue5_slam \
    "bash ${SLAM_SH} 2>&1 | tee ${UE5_ROOT}/logs/slam.log"

# Wait for /scan_filtered — the last pre-takeoff stage of the LiDAR pipeline
# (lidar -> pc2_to_scan -> scan_level_filter). /map is NOT a valid readiness
# signal any more: scan_altitude_gate holds SLAM input until the drone climbs
# above 0.6 m, so /map appears only after mission takeoff.
# rclpy probe (no ros2 CLI daemon) avoids the WSL2 mirrored-net XML-RPC hang.
echo "=== Waiting for /scan_filtered (lidar pipeline) ==="
SCAN_READY=0
for i in $(seq 1 60); do
    if python3 - <<'PY' 2>/dev/null
import sys
import rclpy
from sensor_msgs.msg import LaserScan
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
SCAN_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)
rclpy.init()
got = [False]
def _cb(m): got[0] = True
n = rclpy.create_node("scan_wait")
n.create_subscription(LaserScan, "/scan_filtered", _cb, SCAN_QOS)
import time
deadline = time.time() + 3.0
while time.time() < deadline and not got[0]:
    rclpy.spin_once(n, timeout_sec=0.3)
n.destroy_node()
rclpy.shutdown()
sys.exit(0 if got[0] else 1)
PY
    then
        echo "  /scan_filtered up after ~${i} tries"
        SCAN_READY=1
        break
    fi
    sleep 1
done
if [ "$SCAN_READY" -eq 0 ]; then
    echo "  ERROR: /scan_filtered not seen in ~4 min. SLAM log tail:" >&2
    tail -40 "${UE5_ROOT}/logs/slam.log" 2>/dev/null || true
    exit 3
fi

# === 3. Presentation viewer (foreground) ======================================
cleanup() {
    echo ""
    echo "=== UE5 present stop ==="
    tmux kill-session -t ue5_slam 2>/dev/null || true
    tmux kill-session -t ue5_uxrce 2>/dev/null || true
    # Viewer first, and gently: SIGINT lets it close the ffmpeg pipe so the
    # recorded MP4 gets its moov atom. pkill -9 here produced unplayable
    # recordings (Task 9, 23.04 explore video had no moov atom).
    if pgrep -f presentation_viewer.py >/dev/null 2>&1; then
        pkill -INT -f presentation_viewer.py 2>/dev/null || true
        for _ in $(seq 1 10); do
            pgrep -f presentation_viewer.py >/dev/null 2>&1 || break
            sleep 1
        done
        pkill -9 -f presentation_viewer.py 2>/dev/null || true
    fi
    pkill -9 -f known_map_view 2>/dev/null || true
    pkill -9 -f slam_map_view 2>/dev/null || true
    tmux kill-session -t ue5_sitl 2>/dev/null || true
    local_pid="$(cat "${SITL_PIDFILE}" 2>/dev/null || true)"
    [ -n "${local_pid}" ] && kill -9 "${local_pid}" 2>/dev/null || true
    rm -f "${SITL_PIDFILE}"
    exit 0
}
trap cleanup INT TERM EXIT

# Known/SLAM map viewers — presentation_viewer subscribes to their outputs.
# They're normally in presentation.launch.py but that's Gazebo-coupled;
# spawn directly. Known Map — UE5-вариант (нейтральная сетка, а не план
# simple_room: чужая карта в factory-стенде путала оператора).
python3 "${UE5_ROOT}/nodes/ue5_known_map_view.py" \
    --ros-args -p use_sim_time:=true \
    > /tmp/ue5_known_map.log 2>&1 &
python3 "${PROJECT_ROOT}/scripts/slam_map_view.py" \
    --ros-args -p use_sim_time:=true \
    > /tmp/ue5_slam_map.log 2>&1 &
sleep 2

echo "=== UE5 presentation live ==="
echo "  SLAM log     : ${UE5_ROOT}/logs/slam.log"
echo "  Known map log: /tmp/ue5_known_map.log"
echo "  SLAM map log : /tmp/ue5_slam_map.log"
echo "Controls (viewer window):"
echo "  Click on Known Map — navigate drone"
echo "  [DOC] button — RTH"
echo "  F — fullscreen, ESC — quit"
echo ""
# shellcheck disable=SC2086
python3 "${PROJECT_ROOT}/scripts/presentation_viewer.py" \
    --use-sim-time ${RECORD_FLAG}
