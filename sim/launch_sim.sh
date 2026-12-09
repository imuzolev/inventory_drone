#!/usr/bin/env bash
# Единый лаунчер 3D-симуляции inventory_drone в WSL Ubuntu 22.04.
#
# Примеры:
#   ./sim/launch_sim.sh                  # Gazebo GUI (WSLg) + ArduCopter SITL S1 + видеомост + интерактивный пульт
#   ./sim/launch_sim.sh --headless       # Headless автопрогон Этапа S1 (run_s1_shelf.py)
#   ./sim/launch_sim.sh --s2 --headless  # Headless автопрогон Этапа S2 (1 секция + ветер + защита < 1.0 м)
#   ./sim/launch_sim.sh --s3 --headless  # Headless автопрогон 3 секций «змейкой» + ArUco + Excel (run_s3_warehouse.py)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

ARDUPILOT_DIR="${ARDUPILOT_DIR:-/home/imuzolev/ardupilot}"
ARDUPILOT_GZ_DIR="${ARDUPILOT_GZ_DIR:-/home/imuzolev/ardupilot_gazebo}"
SITL_BIN="${ARDUPILOT_DIR}/build/sitl/bin/arducopter"
WORLD_SDF="${REPO_ROOT}/sim/worlds/warehouse_inventory.sdf"

HEADLESS=0
STAGE="s1"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --headless) HEADLESS=1; shift ;;
    --s1) STAGE="s1"; shift ;;
    --s2) STAGE="s2"; shift ;;
    --s3) STAGE="s3"; shift ;;
    *) EXTRA_ARGS+=("$1"); shift ;;
  esac
done

export PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python
export GZ_SIM_SYSTEM_PLUGIN_PATH="${ARDUPILOT_GZ_DIR}/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export GZ_SIM_RESOURCE_PATH="${REPO_ROOT}/sim/models:${REPO_ROOT}/sim/worlds:${ARDUPILOT_GZ_DIR}/models:${GZ_SIM_RESOURCE_PATH:-}"

if [[ ! -x "${SITL_BIN}" ]]; then
  echo "ERROR: не найден ArduCopter SITL: ${SITL_BIN}" >&2
  exit 2
fi

if [[ "${HEADLESS}" -eq 1 ]]; then
  if [[ "${STAGE}" == "s3" ]]; then
    exec python3 "${REPO_ROOT}/sim/scenarios/run_s3_warehouse.py" --headless "${EXTRA_ARGS[@]}"
  elif [[ "${STAGE}" == "s2" ]]; then
    exec python3 "${REPO_ROOT}/sim/scenarios/run_s2_gps_denied.py" --headless "${EXTRA_ARGS[@]}"
  else
    exec python3 "${REPO_ROOT}/sim/scenarios/run_s1_shelf.py" --headless "${EXTRA_ARGS[@]}"
  fi
fi

# --- Интерактивный GUI-режим ---
STAMP="$(date +%Y%m%d_%H%M%S)"
RUN_DIR="${REPO_ROOT}/sim/out/gui_${STAGE}_${STAMP}"
SITL_WORK="${RUN_DIR}/sitl_work"
mkdir -p "${SITL_WORK}"

DEFAULTS="${ARDUPILOT_DIR}/Tools/autotest/default_params/copter.parm,${ARDUPILOT_DIR}/Tools/autotest/default_params/gazebo-iris.parm,${REPO_ROOT}/sim/configs/sitl_s1_base.parm"
if [[ "${STAGE}" == "s2" || "${STAGE}" == "s3" ]]; then
  DEFAULTS="${DEFAULTS},${REPO_ROOT}/sim/configs/sitl_s2_sensors.parm"
fi

PIDS=()
cleanup() {
  for pid in "${PIDS[@]:-}"; do
    kill "${pid}" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[launch_sim] Gazebo GUI: ${WORLD_SDF}"
gz sim -r "${WORLD_SDF}" >"${RUN_DIR}/gazebo.log" 2>&1 &
PIDS+=($!)
sleep 2

echo "[launch_sim] ArduCopter SITL (${STAGE}): tcp:127.0.0.1:5760 / 5762 / 5763"
(
  cd "${SITL_WORK}"
  exec "${SITL_BIN}" -S -I0 --model JSON --speedup 1 --wipe \
    --defaults "${DEFAULTS}" --rc-in-port 5501
) >"${RUN_DIR}/sitl.log" 2>&1 &
PIDS+=($!)

if [[ "${STAGE}" == "s3" ]]; then
  echo "[launch_sim] gz_cam_bridge left -> tcp://127.0.0.1:5601, right -> tcp://127.0.0.1:5602"
  python3 "${REPO_ROOT}/sim/bridges/gz_cam_bridge.py" --topic /iris_inventory/cam_left/image --port 5601 >"${RUN_DIR}/cam_bridge_left.log" 2>&1 &
  PIDS+=($!)
  python3 "${REPO_ROOT}/sim/bridges/gz_cam_bridge.py" --topic /iris_inventory/cam_right/image --port 5602 >"${RUN_DIR}/cam_bridge_right.log" 2>&1 &
  PIDS+=($!)
else
  echo "[launch_sim] gz_cam_bridge -> tcp://127.0.0.1:5600"
  python3 "${REPO_ROOT}/sim/bridges/gz_cam_bridge.py" --port 5600 >"${RUN_DIR}/cam_bridge.log" 2>&1 &
  PIDS+=($!)
fi

if [[ "${STAGE}" == "s2" || "${STAGE}" == "s3" ]]; then
  echo "[launch_sim] gz_sensors_bridge (MTF-01 + TF-Luna) -> tcp:127.0.0.1:5763"
  python3 "${REPO_ROOT}/sim/bridges/gz_sensors_bridge.py" --mavlink tcp:127.0.0.1:5763 >"${RUN_DIR}/sensors_bridge.log" 2>&1 &
  PIDS+=($!)
fi
if [[ "${STAGE}" == "s3" ]]; then
  echo "[launch_sim] gz_aruco_bridge (down_camera) -> /dev/shm/inventory-aruco-target.json"
  python3 "${REPO_ROOT}/sim/bridges/gz_aruco_bridge.py" >"${RUN_DIR}/aruco_bridge.log" 2>&1 &
  PIDS+=($!)
fi

echo ""
echo "Симуляция запущена (${RUN_DIR}). В отдельных терминалах WSL можно запустить:"
echo "  1) DRONE_FC=tcp:127.0.0.1:5762 python3 ${REPO_ROOT}/real/flight/ardupilot/fpv_handoff.py --do shelf --go-ch 0 --shelf-top 1.85 --log ${RUN_DIR}/fpv_0001.csv"
echo "  2) python3 ${REPO_ROOT}/real/onboard/barcode_reader.py --config ${REPO_ROOT}/sim/configs/barcode_reader_sim_dv20.yaml --source stream --input tcp://127.0.0.1:5600 --log-dir ${RUN_DIR}/scan_logs --pause-marker /dev/shm/inventory-barcode-pause"
echo ""

python3 "${REPO_ROOT}/sim/bridges/virtual_rc.py" --port 5501 --interactive
