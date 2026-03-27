#!/usr/bin/env bash
# C.6 full run: Gazebo + PX4 + ros_gz_bridge + camera + barcode_scanner (ZXing) + read-rate counter.
#
# Same architecture as demo_barcode_in_gazebo.sh: offboard cruise (TrajectorySetpoint),
# no rack_follower/px4_bridge (conflicts with OFFBOARD).
#
# Optional env:
#   C6_GAZEBO_CRUISE_SEC   horizontal cruise seconds (default 120 — ~18 m at 0.15 m/s)
#   C6_GAZEBO_TIMEOUT_SEC  test_c6_read_rate.py timeout (default 300)
#   BARCODE_DEMO_TARGET_ALT  altitude m (default 1.05 — between QR rows z=0.8/1.6)
#   BARCODE_DEMO_CRUISE_SPEED m/s (default 0.15) — cruise along current yaw (safe for aisle spawn)
#   C6_USE_FIXED_NED=1     optional: add --cruise-ned-vn / --cruise-ned-ve (DANGEROUS if NED axes ≠ aisle)
#
# Report: reports/c6_gazebo_latest.log
#
set +u
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
WORLD_FILE="${PROJECT_ROOT}/simulation/worlds/warehouse_phase0.sdf"
PX4_DIR="${HOME}/PX4-Autopilot"
REPORT_DIR="${PROJECT_ROOT}/reports"
REPORT_FILE="${REPORT_DIR}/c6_gazebo_latest.log"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_SIM_RESOURCE_PATH="${PROJECT_ROOT}/simulation/models:${PX4_DIR}/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"

# Default: cruise along vehicle heading (same as demo_barcode). Do NOT set fixed NED unless you verified
# PX4 local NED vs warehouse axes — wrong vn/ve flies off the map.
: "${C6_GAZEBO_CRUISE_SEC:=120}"
: "${C6_GAZEBO_TIMEOUT_SEC:=300}"
: "${BARCODE_DEMO_TARGET_ALT:=1.05}"
: "${BARCODE_DEMO_CRUISE_SPEED:=0.15}"
: "${C6_USE_FIXED_NED:=0}"
: "${C6_CRUISE_NED_VN:=0.15}"
: "${C6_CRUISE_NED_VE:=0.0}"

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

if [[ ! -f "$WORLD_FILE" ]]; then
  echo "ERROR: World file not found: $WORLD_FILE" >&2
  exit 1
fi

if [[ ! -d "$PX4_DIR" ]]; then
  echo "ERROR: PX4-Autopilot not at $PX4_DIR" >&2
  exit 1
fi

mkdir -p "${REPORT_DIR}"

echo "=== C.6 Gazebo full: PX4 + Gazebo + camera + ZXing + read-rate ===" | tee "${REPORT_FILE}"
echo "    cruise ${C6_GAZEBO_CRUISE_SEC}s @ ${BARCODE_DEMO_CRUISE_SPEED} m/s  |  counter timeout ${C6_GAZEBO_TIMEOUT_SEC}s" | tee -a "${REPORT_FILE}"
echo "" | tee -a "${REPORT_FILE}"

echo "Cleaning stale sim processes..."
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null || true
pkill -9 -f "PX4_SIM_MODEL=" 2>/dev/null || true
pkill -9 -f "gz sim" 2>/dev/null || true
pkill -9 -f "ruby.*gz" 2>/dev/null || true
pkill -9 -f MicroXRCEAgent 2>/dev/null || true
pkill -9 -f "parameter_bridge.*drone" 2>/dev/null || true
pkill -9 -f "offboard_takeoff_via_twist_mux" 2>/dev/null || true
rm -f /tmp/px4_sitl* /tmp/px4-* 2>/dev/null || true
sleep 2

rm -f "${PX4_DIR}/build/px4_sitl_default/rootfs/parameters.bson" 2>/dev/null || true
rm -f "${PX4_DIR}/build/px4_sitl_default/rootfs/parameters_backup.bson" 2>/dev/null || true
sleep 1

PIDS=()

cleanup() {
  echo "" | tee -a "${REPORT_FILE}"
  echo "Stopping..." | tee -a "${REPORT_FILE}"
  kill "${FLIGHT_PID:-}" 2>/dev/null || true
  pkill -f "offboard_takeoff_via_twist_mux" 2>/dev/null || true
  local pid
  for pid in "${PIDS[@]:-}"; do
    kill -TERM "$pid" 2>/dev/null || true
  done
  pkill -f "barcode_scanner_node" 2>/dev/null || true
  pkill -f "gz sim" 2>/dev/null || true
  sleep 1
  for pid in "${PIDS[@]:-}"; do
    kill -9 "$pid" 2>/dev/null || true
  done
  echo "Stopped." | tee -a "${REPORT_FILE}"
}

trap cleanup SIGINT SIGTERM EXIT

echo "[1/6] PX4 SITL + Gazebo (x500_warehouse) → /tmp/c6_px4_gazebo.log ..." | tee -a "${REPORT_FILE}"
export PX4_GZ_WORLD=warehouse_phase0
export PX4_GZ_MODEL_POSE="-9,0,0.2,0,0,0"
cd "${PX4_DIR}"
setsid make px4_sitl gz_x500_warehouse >> /tmp/c6_px4_gazebo.log 2>&1 &
PIDS+=("$!")
sleep 18

echo "[2/6] Micro-XRCE-DDS Agent → /tmp/c6_microxrce.log ..." | tee -a "${REPORT_FILE}"
setsid MicroXRCEAgent udp4 -p 8888 >> /tmp/c6_microxrce.log 2>&1 &
PIDS+=("$!")
sleep 2

echo "[3/6] ros_gz_bridge → /tmp/c6_ros_gz_bridge.log ..." | tee -a "${REPORT_FILE}"
ros2 run ros_gz_bridge parameter_bridge \
  /drone/perception/lidar/raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
  /drone/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
  /drone/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock >> /tmp/c6_ros_gz_bridge.log 2>&1 &
PIDS+=("$!")
sleep 2

BC_YAML="$(ros2 pkg prefix barcode_scanner)/share/barcode_scanner/config/barcode_scanner_params.yaml"
echo "[4/6] barcode_scanner_node (ZXing, ${BC_YAML}) → /tmp/c6_barcode_scanner.log ..." | tee -a "${REPORT_FILE}"
ros2 run barcode_scanner barcode_scanner_node --ros-args \
  --params-file "${BC_YAML}" \
  -p use_sim_time:=true >> /tmp/c6_barcode_scanner.log 2>&1 &
PIDS+=("$!")
sleep 3

echo "[5/6] Offboard takeoff + cruise (background)..." | tee -a "${REPORT_FILE}"
OFFBOARD_ARGS=(
  --use-sim-time
  --settle-sec 8
  --target-alt "${BARCODE_DEMO_TARGET_ALT}"
  --climb-speed 0.5
  --command-timeout-sec 60
  --cruise-forward-sec "${C6_GAZEBO_CRUISE_SEC}"
  --cruise-speed "${BARCODE_DEMO_CRUISE_SPEED}"
)
if [[ "${C6_USE_FIXED_NED}" == "1" ]]; then
  echo "WARNING: fixed NED cruise — verify axes match aisle (or drone may leave the world)." | tee -a "${REPORT_FILE}"
  OFFBOARD_ARGS+=(--cruise-ned-vn "${C6_CRUISE_NED_VN}" --cruise-ned-ve "${C6_CRUISE_NED_VE}")
fi
python3 "${PROJECT_ROOT}/scripts/offboard_takeoff_via_twist_mux.py" \
  "${OFFBOARD_ARGS[@]}" \
  >> /tmp/c6_gazebo_flight.log 2>&1 &
FLIGHT_PID=$!

echo "[6/6] C.6 read-rate counter (timeout ${C6_GAZEBO_TIMEOUT_SEC}s, no --wait-done)..." | tee -a "${REPORT_FILE}"
set +e
python3 "${PROJECT_ROOT}/scripts/test_c6_read_rate.py" \
  --use-sim-time \
  --timeout "${C6_GAZEBO_TIMEOUT_SEC}" \
  --min-reads 10 \
  2>&1 | tee -a "${REPORT_FILE}"
C6_RC="${PIPESTATUS[0]}"
set -e

echo "" | tee -a "${REPORT_FILE}"
echo "=== C.6 counter exit code: ${C6_RC} ===" | tee -a "${REPORT_FILE}"
echo "Flight log: /tmp/c6_gazebo_flight.log" | tee -a "${REPORT_FILE}"

exit "${C6_RC}"
