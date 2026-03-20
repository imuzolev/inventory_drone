#!/usr/bin/env bash
# Demo: PX4 + Gazebo + bridge + barcode_scanner + automatic takeoff/cruise + barcode hits in terminal.
# Requires WSLg, ~/PX4-Autopilot, colcon build. Stop: Ctrl+C (stops sim + flight + watch).
#
# Why cruise duration is configurable (not "magic"):
#   BARCODE_DEMO_CRUISE_SEC — seconds of forward motion at BARCODE_DEMO_CRUISE_SPEED (default 0.15 m/s).
#   Rough corridor length ~18 m → full pass at 0.15 m/s ≈ 120 s; shorten for a quick demo.
#
# QR visibility (see simulation/models/x500_warehouse/model.sdf):
#   Camera looks LEFT (+Y) at the L rack only; R rack (y<0) is outside FOV.
#   Barcodes sit near z≈0.8 m — use target altitude ~1.0 m + camera pitch down so codes land in frame.
set +u
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"
WORLD_FILE="${PROJECT_ROOT}/simulation/worlds/warehouse_phase0.sdf"
PX4_DIR="${HOME}/PX4-Autopilot"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_SIM_RESOURCE_PATH="${PROJECT_ROOT}/simulation/models:${PX4_DIR}/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH:-}"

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

: "${BARCODE_DEMO_TARGET_ALT:=1.0}"
: "${BARCODE_DEMO_CRUISE_SEC:=50}"
: "${BARCODE_DEMO_CRUISE_SPEED:=0.15}"

echo "=== Demo: Gazebo + flight + barcode_scanner ==="
echo "    BARCODE_DEMO_TARGET_ALT=${BARCODE_DEMO_TARGET_ALT} m  cruise ${BARCODE_DEMO_CRUISE_SEC}s @ ${BARCODE_DEMO_CRUISE_SPEED} m/s"
echo ""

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

echo "[1/6] PX4 SITL + Gazebo (x500_warehouse)..."
export PX4_GZ_WORLD=warehouse_phase0
export PX4_GZ_MODEL_POSE="-9,0,0.2,0,0,0"
cd "${PX4_DIR}"
setsid make px4_sitl gz_x500_warehouse &
PIDS+=("$!")
sleep 18

echo "[2/6] Micro-XRCE-DDS Agent..."
setsid MicroXRCEAgent udp4 -p 8888 &
PIDS+=("$!")
sleep 2

echo "[3/6] ros_gz_bridge..."
ros2 run ros_gz_bridge parameter_bridge \
  /drone/perception/lidar/raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
  /drone/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
  /drone/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
  /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock &
PIDS+=("$!")
sleep 2

echo "[4/6] barcode_scanner_node (use_sim_time=true)..."
ros2 run barcode_scanner barcode_scanner_node --ros-args -p use_sim_time:=true &
PIDS+=("$!")
sleep 2

echo "[5/6] Offboard takeoff + cruise (background, log: /tmp/barcode_demo_flight.log)..."
python3 "${PROJECT_ROOT}/scripts/offboard_takeoff_via_twist_mux.py" \
  --use-sim-time \
  --settle-sec 5 \
  --target-alt "${BARCODE_DEMO_TARGET_ALT}" \
  --climb-speed 0.5 \
  --command-timeout-sec 30 \
  --cruise-forward-sec "${BARCODE_DEMO_CRUISE_SEC}" \
  --cruise-speed "${BARCODE_DEMO_CRUISE_SPEED}" \
  > /tmp/barcode_demo_flight.log 2>&1 &
FLIGHT_PID=$!

cleanup() {
  echo ""
  echo "Stopping..."
  kill "${FLIGHT_PID}" 2>/dev/null || true
  pkill -f "offboard_takeoff_via_twist_mux" 2>/dev/null || true
  local pid
  for pid in "${PIDS[@]}"; do
    kill -TERM "$pid" 2>/dev/null || true
  done
  pkill -f "barcode_scanner_node" 2>/dev/null || true
  pkill -f "gz sim" 2>/dev/null || true
  sleep 1
  for pid in "${PIDS[@]}"; do
    kill -9 "$pid" 2>/dev/null || true
  done
  echo "Stopped."
}

trap cleanup SIGINT SIGTERM EXIT

echo "[6/6] Barcode hits (foreground). Flight log: tail -f /tmp/barcode_demo_flight.log"
echo "----------------------------------------------------------------"
echo " Gazebo: Follow x500_0. Arm → climb ~${BARCODE_DEMO_TARGET_ALT}m → cruise ${BARCODE_DEMO_CRUISE_SEC}s (left rack L in camera FOV)."
echo " Ctrl+C here stops everything."
echo "----------------------------------------------------------------"
echo ""

python3 "${PROJECT_ROOT}/scripts/watch_barcode_nonempty.py"
