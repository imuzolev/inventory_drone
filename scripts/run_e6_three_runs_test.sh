#!/bin/bash
# run_e6_three_runs_test.sh — E.6 Three Full Mission Runs
#
# Runs mission_manager_node 3 times in sequence against a running D.5 stack.
# Each run monitors /drone/mission/state for MISSION_COMPLETE and verifies
# a KPI CSV was written.
#
# Prerequisites (start before running this script):
#   Terminal 1: bash scripts/launch_sim.sh        (Gazebo + PX4 SITL)
#   Terminal 2: MicroXRCEAgent udp4 -p 8888
#   Terminal 3: ros2 launch drone_bringup d5_full_mission.launch.py \
#                   use_sim_time:=true kpi_output_dir:=/tmp/e6_kpi
#
# Usage (WSL):
#   bash scripts/run_e6_three_runs_test.sh
#   bash scripts/run_e6_three_runs_test.sh --timeout 600
#
# Exit: 0 = 3/3 PASS, 1 = any run FAILED or timed out

set -euo pipefail

PROJ=/mnt/c/CORTEXIS/Drone_new_method
KPI_DIR=/tmp/e6_kpi
TIMEOUT_SEC=600
INTER_RUN_WAIT=20   # seconds between runs (let kpi_recorder flush + drone settle)

while [[ $# -gt 0 ]]; do
    case "$1" in
        --timeout) TIMEOUT_SEC="$2"; shift 2 ;;
        --kpi-dir) KPI_DIR="$2"; shift 2 ;;
        *) echo "Unknown arg: $1"; exit 1 ;;
    esac
done

set +u
source /opt/ros/humble/setup.bash
source "${PROJ}/install/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

BT_XML="${PROJ}/install/mission_manager/share/mission_manager/bt_xml/mission.xml"
PARAMS="${PROJ}/install/mission_manager/share/mission_manager/config/mission_manager_params.yaml"

mkdir -p "${KPI_DIR}"

echo "============================================================"
echo " E.6 Three Full Mission Runs"
echo " KPI dir  : ${KPI_DIR}"
echo " Timeout  : ${TIMEOUT_SEC}s per run"
echo " BT XML   : ${BT_XML}"
echo "============================================================"

PASS_COUNT=0
FAIL_COUNT=0

for RUN in 1 2 3; do
    echo ""
    echo "────────────────────────────────────────────"
    echo " RUN ${RUN}/3"
    echo "────────────────────────────────────────────"

    # Start mission_manager_node in background
    echo "[E6 Run ${RUN}] Starting mission_manager_node..."
    ros2 run mission_manager mission_manager_node \
        --ros-args \
        --params-file "${PARAMS}" \
        -p bt_xml_file:="${BT_XML}" \
        -p tick_rate_hz:=10.0 \
        -p use_sim_time:=true \
        &
    MM_PID=$!
    echo "[E6 Run ${RUN}] mission_manager PID=${MM_PID}"

    # Give mission_manager time to initialize BT and start ticking
    sleep 5

    # Monitor this run
    python3 "${PROJ}/scripts/test_e6_three_runs.py" \
        --run-number "${RUN}" \
        --kpi-dir "${KPI_DIR}" \
        --timeout "${TIMEOUT_SEC}"
    RUN_RESULT=$?

    # Stop mission_manager before next run
    echo "[E6 Run ${RUN}] Stopping mission_manager (PID=${MM_PID})..."
    kill "${MM_PID}" 2>/dev/null || true
    wait "${MM_PID}" 2>/dev/null || true

    if [ "${RUN_RESULT}" -eq 0 ]; then
        echo "[E6 Run ${RUN}] ✓ PASS"
        PASS_COUNT=$((PASS_COUNT + 1))
    else
        echo "[E6 Run ${RUN}] ✗ FAIL"
        FAIL_COUNT=$((FAIL_COUNT + 1))
    fi

    # Wait between runs — drone lands, kpi_recorder flushes, stack settles
    if [ "${RUN}" -lt 3 ]; then
        echo "[E6] Waiting ${INTER_RUN_WAIT}s before next run..."
        sleep "${INTER_RUN_WAIT}"
    fi
done

# ── Final report ──────────────────────────────────────────────────────────────
echo ""
echo "============================================================"
echo " E.6 Results: ${PASS_COUNT}/3 PASS, ${FAIL_COUNT}/3 FAIL"
echo "============================================================"

echo ""
echo "--- KPI CSV files ---"
ls -lh "${KPI_DIR}"/*.csv 2>/dev/null || echo "(no CSV files)"

if [ "${PASS_COUNT}" -eq 3 ]; then
    echo ""
    echo "[E6] ✓ ALL 3 RUNS PASSED — E.6 acceptance criterion met"
    echo "[E6]   dock→transit→scan→return→land: 3/3 without crash"
    exit 0
else
    echo ""
    echo "[E6] ✗ FAILED: only ${PASS_COUNT}/3 runs succeeded"
    exit 1
fi
