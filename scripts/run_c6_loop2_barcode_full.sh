#!/usr/bin/env bash
# C.6 — полная приёмка по tasks.md: Gazebo + PX4 + loop2_barcode (rack_follower + FSM + ZXing)
# + взлёт через twist_mux + счётчик: --wait-done (FSM DONE) и верхняя граница по времени.
#
# Требования: WSL2, ROS 2 Humble, ~/PX4-Autopilot, colcon build, warehouse_phase0.sdf синхронизирован с PX4 при необходимости.
#
# Выход: 0 если unique_reads >= 10 (по умолчанию), иначе 1.
#
# Env:
#   C6_LOOP2_TIMEOUT_SEC   — макс. секунд ожидания (по умолчанию 600); остановка по DONE или по таймауту
#   C6_LOOP2_TAKEOFF_ALT, C6_LOOP2_HOVER_HANDOFF_SEC — как раньше
#
# set +u
# set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
WORLD_FILE="${PROJECT_ROOT}/simulation/worlds/warehouse_phase0.sdf"
PX4_DIR="${HOME}/PX4-Autopilot"
REPORT_DIR="${PROJECT_ROOT}/reports"
REPORT_FILE="${REPORT_DIR}/c6_loop2_latest.log"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_SIM_RESOURCE_PATH="${PROJECT_ROOT}/simulation/models:${PX4_DIR}/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"

: "${C6_LOOP2_TAKEOFF_ALT:=1.05}"
: "${C6_LOOP2_HOVER_HANDOFF_SEC:=5.0}"
: "${C6_LOOP2_TIMEOUT_SEC:=600}"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ERROR: ROS 2 Humble not found." >&2
  exit 2
fi
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
if [[ -f "${PROJECT_ROOT}/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "${PROJECT_ROOT}/install/setup.bash"
else
  echo "ERROR: colcon build first (install/setup.bash missing)." >&2
  exit 2
fi

if [[ ! -f "$WORLD_FILE" ]] || [[ ! -d "$PX4_DIR" ]]; then
  echo "ERROR: world or PX4 missing." >&2
  exit 1
fi

mkdir -p "${REPORT_DIR}"

echo "=== C.6 loop2_barcode + FSM (приёмка ≥10/24) ===" | tee "${REPORT_FILE}"
echo "    takeoff ${C6_LOOP2_TAKEOFF_ALT} m  |  handoff hover ${C6_LOOP2_HOVER_HANDOFF_SEC}s  |  counter --wait-done --timeout ${C6_LOOP2_TIMEOUT_SEC}s" | tee -a "${REPORT_FILE}"

cleanup() {
  echo "" | tee -a "${REPORT_FILE}"
  echo "Stopping..." | tee -a "${REPORT_FILE}"
  kill "${LOOP_PID:-}" 2>/dev/null || true
  kill "${TO_PID:-}" 2>/dev/null || true
  pkill -f "ros2 launch drone_bringup loop2_barcode" 2>/dev/null || true
  pkill -f "offboard_takeoff_via_twist_mux" 2>/dev/null || true
  local pid
  for pid in "${PIDS[@]:-}"; do
    kill -TERM "$pid" 2>/dev/null || true
  done
  pkill -f "gz sim" 2>/dev/null || true
  sleep 1
  echo "Stopped." | tee -a "${REPORT_FILE}"
}

trap cleanup SIGINT SIGTERM EXIT

echo "Cleaning stale sim processes..." | tee -a "${REPORT_FILE}"
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null || true
pkill -9 -f "PX4_SIM_MODEL=" 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f MicroXRCEAgent 2>/dev/null || true
pkill -9 -f "parameter_bridge.*drone" 2>/dev/null || true
pkill -f "ros2 launch drone_bringup loop2_barcode" 2>/dev/null || true
rm -f /tmp/px4_sitl* /tmp/px4-* 2>/dev/null || true
sleep 2

rm -f "${PX4_DIR}/build/px4_sitl_default/rootfs/parameters.bson" 2>/dev/null || true
rm -f "${PX4_DIR}/build/px4_sitl_default/rootfs/parameters_backup.bson" 2>/dev/null || true
sleep 1

PIDS=()

echo "[1/5] PX4 SITL + Gazebo…" | tee -a "${REPORT_FILE}"
export PX4_GZ_WORLD=warehouse_phase0
export PX4_GZ_MODEL_POSE="-9,0,0.2,0,0,0"
cd "${PX4_DIR}"
setsid make px4_sitl gz_x500_warehouse >> /tmp/c6_loop2_px4.log 2>&1 &
PIDS+=("$!")
sleep 18

echo "[2/5] Micro-XRCE-DDS Agent…" | tee -a "${REPORT_FILE}"
setsid MicroXRCEAgent udp4 -p 8888 >> /tmp/c6_loop2_dds.log 2>&1 &
PIDS+=("$!")
sleep 2

echo "[3/5] ros_gz_bridge…" | tee -a "${REPORT_FILE}"
ros2 run ros_gz_bridge parameter_bridge \
  /drone/perception/lidar/raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
  /drone/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
  /drone/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock >> /tmp/c6_loop2_bridge.log 2>&1 &
PIDS+=("$!")
sleep 2

RACK_C6="$(ros2 pkg prefix rack_follower)/share/rack_follower/config/rack_follower_params_c6.yaml"
echo "[4/5] loop2_barcode (rack C6)… ${RACK_C6}" | tee -a "${REPORT_FILE}"
ros2 launch drone_bringup loop2_barcode.launch.py \
  rack_follower_config:="${RACK_C6}" >> /tmp/c6_loop2_launch.log 2>&1 &
LOOP_PID=$!
sleep 12

echo "[5/5] Takeoff (safety→twist_mux→px4_bridge), then read-rate --wait-done…" | tee -a "${REPORT_FILE}"
python3 "${PROJECT_ROOT}/scripts/offboard_takeoff_via_twist_mux.py" \
  --use-sim-time \
  --use-bridge \
  --settle-sec 8 \
  --target-alt "${C6_LOOP2_TAKEOFF_ALT}" \
  --climb-speed 0.5 \
  --command-timeout-sec 60 \
  --cruise-forward-sec 0 \
  --exit-after-hover-sec "${C6_LOOP2_HOVER_HANDOFF_SEC}" \
  >> /tmp/c6_loop2_takeoff.log 2>&1
TO_RC=$?
if [[ "${TO_RC}" -ne 0 ]]; then
  echo "ERROR: takeoff failed (exit ${TO_RC}). See /tmp/c6_loop2_takeoff.log" | tee -a "${REPORT_FILE}"
  exit "${TO_RC}"
fi

set +e
python3 "${PROJECT_ROOT}/scripts/test_c6_read_rate.py" \
  --use-sim-time \
  --wait-done \
  --timeout "${C6_LOOP2_TIMEOUT_SEC}" \
  --min-reads 10 \
  2>&1 | tee -a "${REPORT_FILE}"
C6_RC="${PIPESTATUS[0]}"
set -e

echo "" | tee -a "${REPORT_FILE}"
echo "=== C.6 loop2_barcode exit code: ${C6_RC} ===" | tee -a "${REPORT_FILE}"

# On success, stop launch to return shell (trap cleanup)
exit "${C6_RC}"
