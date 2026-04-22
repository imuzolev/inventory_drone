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

# Micro XRCE-DDS Agent — bridges PX4 uxrce_dds_client (UDP 8888) to ROS 2
# DDS. Without it, /fmu/out/vehicle_local_position and friends never appear,
# and mission scripts hang at "Waiting for PX4 status and local position".
# Safe to start before or after PX4 — client retries until agent responds.
#
# CRITICAL: a backgrounded child started here inherits the current env
# including ROS_DOMAIN_ID/RMW/FASTRTPS_DEFAULT_PROFILES_FILE. If you
# ever move this to `tmux new-session`, remember tmux runs a fresh
# shell — re-export those three vars inside the tmux command.
if ! pgrep -af 'MicroXRCEAgent +udp4' >/dev/null 2>&1; then
    if [ ! -x "${AGENT_BIN}" ]; then
        echo "  ERROR: MicroXRCEAgent not executable: ${AGENT_BIN}" >&2
        echo "         Override via MICRO_XRCE_AGENT=<path> or rebuild v2.4.3:" >&2
        echo "         cd ~/Micro-XRCE-DDS-Agent && git checkout v2.4.3 && \\" >&2
        echo "           mkdir -p build_v243 && cd build_v243 && cmake .. && make -j4" >&2
        exit 2
    fi
    echo "  Starting ${AGENT_BIN} on UDP 8888 (domain=${ROS_DOMAIN_ID})..."
    # setsid + </dev/null detaches from the controlling terminal; without
    # it WSL interop can lose the child when the launching shell exits.
    setsid "${AGENT_BIN}" udp4 -p 8888 </dev/null \
        > "${UE5_ROOT}/logs/uxrce.log" 2>&1 &
    UXRCE_PID=$!
    echo "  MicroXRCEAgent pid=${UXRCE_PID}"
    sleep 1
else
    echo "  MicroXRCEAgent already running"
fi

if ! check_px4; then
    if [ "$AUTOSTART" = "1" ]; then
        echo "  PX4 SITL not running — auto-starting in tmux..."
        tmux kill-session -t ue5_px4 2>/dev/null || true
        tmux new-session -d -s ue5_px4 \
            "bash ${PX4_SITL} 2>&1 | tee ${UE5_ROOT}/logs/px4.log"
        for i in $(seq 1 60); do
            if check_px4; then
                echo "  PX4 connected after ${i}s"
                break
            fi
            sleep 1
        done
        if ! check_px4; then
            echo "  ERROR: PX4 did not bind 4560 in 60s." >&2
            tail -20 "${UE5_ROOT}/logs/px4.log" 2>/dev/null || true
            exit 2
        fi
    else
        echo "  ERROR: PX4 SITL not reachable. Start it first:" >&2
        echo "         tmux new-session -d -s ue5_px4 'bash ue5/scripts/ue5_px4_sitl.sh'" >&2
        exit 2
    fi
else
    echo "  PX4 SITL on 127.0.0.1:4560 OK"
fi

# === 2. Start SLAM stack in tmux ==============================================
echo "=== Starting SLAM stack (tmux session 'ue5_slam') ==="
tmux kill-session -t ue5_slam 2>/dev/null || true
tmux new-session -d -s ue5_slam \
    "bash ${SLAM_SH} 2>&1 | tee ${UE5_ROOT}/logs/slam.log"

# Wait for /map to appear — use rclpy probe (no ros2 CLI daemon) to
# avoid WSL2 mirrored-networking XML-RPC 60s hang.
echo "=== Waiting for /map ==="
MAP_READY=0
for i in $(seq 1 60); do
    if python3 - <<'PY' 2>/dev/null
import os, sys
os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
os.environ.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
MAP_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
rclpy.init()
got = [False]
def _cb(m): got[0] = True
n = rclpy.create_node("map_wait")
n.create_subscription(OccupancyGrid, "/map", _cb, MAP_QOS)
import time
deadline = time.time() + 3.0
while time.time() < deadline and not got[0]:
    rclpy.spin_once(n, timeout_sec=0.3)
n.destroy_node()
rclpy.shutdown()
sys.exit(0 if got[0] else 1)
PY
    then
        echo "  /map up after ~$((i*4))s"
        MAP_READY=1
        break
    fi
    sleep 1
done
if [ "$MAP_READY" -eq 0 ]; then
    echo "  ERROR: /map not seen in ~240s. SLAM log tail:" >&2
    tail -40 "${UE5_ROOT}/logs/slam.log" 2>/dev/null || true
    exit 3
fi

# === 3. Presentation viewer (foreground) ======================================
cleanup() {
    echo ""
    echo "=== UE5 present stop ==="
    tmux kill-session -t ue5_slam 2>/dev/null || true
    tmux kill-session -t ue5_uxrce 2>/dev/null || true
    pkill -9 -f presentation_viewer 2>/dev/null || true
    pkill -9 -f known_map_view 2>/dev/null || true
    pkill -9 -f slam_map_view 2>/dev/null || true
    pkill -9 -f MicroXRCEAgent 2>/dev/null || true
    exit 0
}
trap cleanup INT TERM EXIT

# Known/SLAM map viewers — presentation_viewer subscribes to their outputs.
# They're normally in presentation.launch.py but that's Gazebo-coupled;
# spawn directly.
python3 "${PROJECT_ROOT}/scripts/known_map_view.py" \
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
