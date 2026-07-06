#!/usr/bin/env bash
# UE5 presentation stack — airsim + SLAM + presentation viewer одной командой.
#
# Это UE5-аналог scripts/present.sh. Обязательные внешние штуки (поднимает
# пользователь перед запуском или авто-стартует этот скрипт):
#   - UE5 в Play с factory.umap (через ue5/scripts/ue5_launch_game.sh)
#   - PX4 SITL в tmux (через ue5/scripts/ue5_px4_sitl.sh)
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
PX4_SITL="${UE5_ROOT}/scripts/ue5_px4_sitl.sh"
SLAM_SH="${UE5_ROOT}/scripts/ue5_slam.sh"
# Preferred MicroXRCEAgent binary. Must be linked against Fast DDS 2.x
# (matching rmw_fastrtps_cpp in ROS Humble). The v2.4.3 user-built copy
# below links libfastrtps.so.2.14; the previous v3.0.1 at /usr/local/bin
# pulled Fast DDS 3.5 — wire-incompatible with Humble's 2.6.
AGENT_BIN="${MICRO_XRCE_AGENT:-${HOME}/Micro-XRCE-DDS-Agent/build_v243/MicroXRCEAgent}"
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
check_ue() {
    # UE AirSim API on Windows side, reachable through mirrored loopback
    # from WSL. Use python3 instead of nc — nc behaviour varies across WSL
    # distros, while python3 is always available.
    python3 - <<'PY' 2>/dev/null
import socket, sys
s = socket.socket()
s.settimeout(1.0)
try:
    s.connect(("127.0.0.1", 41451))
    s.close()
    sys.exit(0)
except Exception:
    sys.exit(1)
PY
}

check_px4() {
    # Real PX4 indicator: px4 SITL binary itself (PX4-Autopilot/build/.../bin/px4).
    # Don't probe TCP 4560 — UE binds/listens that port and can leave it in
    # CLOSE_WAIT after a prior PX4 disconnected, making the check falsely positive.
    # uxrce_dds_client is a module running inside PX4's NSH — not a standalone
    # process — so pgrep won't see it.
    pgrep -af 'px4_sitl_default/bin/px4' >/dev/null 2>&1
}

echo "=== UE5 presentation — pre-flight ==="

# --- 0. Чистый лист: добить остатки прошлых запусков --------------------------
# Недобитые процессы прошлой сессии держат Fast DDS SHM-сегменты; смесь старых
# и новых участников в одном домене — источник «полуживых» графов (топики
# видны, данные не идут). Убираем всё наше, кроме UE (его статус проверяем
# отдельно) и, в autostart-режиме, кроме агента/PX4 — их перезапустит
# start_px4_bridge ниже.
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
    echo "  UE on 127.0.0.1:41451 OK"
fi

# === PX4 + uXRCE bridge: детерминированный свежий bringup =====================
# Порядок ЖЁСТКИЙ и проверенный (05.07.26): свежий агент → свежий PX4 →
# writers зарегистрированы → probe видит РЕАЛЬНЫЕ данные /fmu. Любое
# переиспользование живого агента или PX4 (или рестарт одного без другого)
# давало полуживой мост: writers создавались, но данные до ROS-подписчиков
# не доходили, и миссия висела на "Waiting for PX4 status and local position".
# Рестарт пары стоит ~15 с — дешевле любого дебага.
#
# CRITICAL: setsid-агент наследует текущий env (ROS_DOMAIN_ID/RMW). Если
# когда-нибудь переносить в tmux — реэкспортировать env внутри команды tmux.
if [ ! -x "${AGENT_BIN}" ]; then
    echo "  ERROR: MicroXRCEAgent not executable: ${AGENT_BIN}" >&2
    echo "         Override via MICRO_XRCE_AGENT=<path> or rebuild v2.4.3:" >&2
    echo "         cd ~/Micro-XRCE-DDS-Agent && git checkout v2.4.3 && \\" >&2
    echo "           mkdir -p build_v243 && cd build_v243 && cmake .. && make -j4" >&2
    exit 2
fi

start_px4_bridge() {
    pkill -9 -f 'MicroXRCEAgent udp4' 2>/dev/null || true
    tmux kill-session -t ue5_px4 2>/dev/null || true
    pkill -9 -f 'px4_sitl_default/bin/px4' 2>/dev/null || true
    sleep 1
    # Fast DDS SHM-гигиена: после pkill -9 остаются зомби-сегменты, из-за
    # которых свежие участники могут молча не доставлять данные. В этой
    # точке ни один наш DDS-процесс не жив (стек добит в блоке 0, агент и
    # PX4 — строками выше), чистка безопасна.
    rm -f /dev/shm/fastrtps_* /dev/shm/fast_datasharing* 2>/dev/null || true
    echo "  Starting ${AGENT_BIN} on UDP 8888 (domain=${ROS_DOMAIN_ID})..."
    # setsid + </dev/null — отвязка от терминала, иначе WSL interop может
    # убить ребёнка при выходе запускающего шелла.
    setsid "${AGENT_BIN}" udp4 -p 8888 </dev/null \
        > "${UE5_ROOT}/logs/uxrce.log" 2>&1 &
    echo "  MicroXRCEAgent pid=$!"
    sleep 1
    echo "  Starting PX4 SITL (tmux ue5_px4)..."
    tmux new-session -d -s ue5_px4 \
        "bash ${PX4_SITL} 2>&1 | tee ${UE5_ROOT}/logs/px4.log"
    # Готовность: EKF сошёлся (Ready for takeoff — значит и AirSim 4560
    # подключён) + uXRCE-клиент создал datawriters.
    local i w
    for i in $(seq 1 90); do
        w=$(grep -c 'successfully created rt/fmu/out' "${UE5_ROOT}/logs/px4.log" 2>/dev/null || true)
        if grep -q 'Ready for takeoff' "${UE5_ROOT}/logs/px4.log" 2>/dev/null \
           && [ "${w:-0}" -ge 20 ]; then
            echo "  PX4 ready + ${w} uXRCE writers (~${i}s)"
            return 0
        fi
        sleep 1
    done
    echo "  WARN: PX4 not ready in 90s (writers=${w:-0}). px4.log tail:" >&2
    tail -15 "${UE5_ROOT}/logs/px4.log" 2>/dev/null >&2 || true
    return 1
}

probe_fmu() {
    # Гейт по РЕАЛЬНОМУ потоку данных, не по наличию топика: подписка на
    # /fmu/out/vehicle_status_v2 + vehicle_local_position_v1 (то, чего ждёт
    # миссия) и требование живых сообщений за 15 с.
    python3 - <<'PY'
import sys, time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import VehicleStatus, VehicleLocalPosition

qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                 durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
rclpy.init()
n = rclpy.create_node("fmu_gate_probe")
counts = {"s": 0, "p": 0}
n.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v2",
                      lambda m: counts.__setitem__("s", counts["s"] + 1), qos)
n.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1",
                      lambda m: counts.__setitem__("p", counts["p"] + 1), qos)
deadline = time.time() + 15.0
while time.time() < deadline and (counts["s"] < 4 or counts["p"] < 4):
    rclpy.spin_once(n, timeout_sec=0.2)
print(f"  fmu probe: status_v2={counts['s']} lpos_v1={counts['p']}")
ok = counts["s"] >= 4 and counts["p"] >= 4
n.destroy_node()
rclpy.shutdown()
sys.exit(0 if ok else 1)
PY
}

if [ "$AUTOSTART" = "1" ]; then
    BRIDGE_OK=0
    for attempt in 1 2; do
        if start_px4_bridge && probe_fmu; then
            BRIDGE_OK=1
            break
        fi
        echo "  WARN: PX4↔ROS bridge unhealthy (attempt ${attempt})." >&2
        if [ "$attempt" = "1" ]; then
            # Accept-петля AirSim на 4560 может заклинить после жёстких
            # обрывов PX4 (TcpClientPort error 10004) — лечится рестартом UE.
            echo "  Restarting UE and retrying bridge bringup..."
            bash "$LAUNCH_GAME" factory
        fi
    done
    if [ "$BRIDGE_OK" != "1" ]; then
        echo "  ERROR: PX4↔ROS bridge dead after 2 attempts." >&2
        echo "  --- px4.log tail:" >&2
        tail -20 "${UE5_ROOT}/logs/px4.log" 2>/dev/null >&2 || true
        echo "  --- uxrce.log tail:" >&2
        tail -10 "${UE5_ROOT}/logs/uxrce.log" 2>/dev/null >&2 || true
        exit 2
    fi
    echo "  PX4↔ROS bridge OK (live /fmu data confirmed)"
else
    if ! check_px4; then
        echo "  ERROR: PX4 SITL not running (--no-autostart). Start it first:" >&2
        echo "         tmux new-session -d -s ue5_px4 'bash ue5/scripts/ue5_px4_sitl.sh'" >&2
        exit 2
    fi
    if ! probe_fmu; then
        echo "  ERROR: PX4 запущен, но /fmu-данные не текут. Перезапусти пару" >&2
        echo "         агент+PX4 (или сними --no-autostart)." >&2
        exit 2
    fi
    echo "  PX4 SITL OK (live /fmu data confirmed)"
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
    pkill -9 -f MicroXRCEAgent 2>/dev/null || true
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
