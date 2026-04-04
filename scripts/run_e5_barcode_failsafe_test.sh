#!/bin/bash
# run_e5_barcode_failsafe_test.sh — E.5 Barcode Unreadable Failsafe Test
#
# Starts scan_policy_fsm_node with an accelerated short-aisle config (3 slots),
# then runs test_e5_barcode_failsafe.py which:
#   1. Lets FSM reach SCANNING (rack OK)
#   2. Injects low-quality detections → verifies HOVER_SCAN is triggered
#   3. Eventually injects good reads so FSM finishes → DONE
#   4. Confirms FSM never emitted FAILED (WaitForScanDone in BT would succeed)
#
# Usage (WSL):
#   bash scripts/run_e5_barcode_failsafe_test.sh
#
# Exit: 0 = PASS, 1 = FAIL

set -euo pipefail

PROJ=/mnt/c/CORTEXIS/Drone_new_method

source /opt/ros/humble/setup.bash
source "${PROJ}/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "[E5] Starting scan_policy_fsm_node (accelerated config: 3 slots, fast timers)..."
ros2 run barcode_scanner scan_policy_fsm_node \
    --ros-args \
    -p scan_quality_threshold:=0.6 \
    -p max_attempts:=4 \
    -p hover_attempts_before_adjust:=2 \
    -p hover_duration_sec:=1.0 \
    -p stable_duration_sec:=1.0 \
    -p min_slot_dwell_sec:=0.5 \
    -p aisle_length_m:=4.5 \
    -p section_step_m:=1.5 \
    -p fsm_rate_hz:=10.0 \
    -p kpi_output_dir:=/tmp/e5_test_kpi \
    &
FSM_PID=$!

sleep 2

echo "[E5] Running barcode failsafe test..."
python3 "${PROJ}/scripts/test_e5_barcode_failsafe.py"
TEST_RESULT=$?

echo "[E5] Stopping scan_policy_fsm_node (PID=${FSM_PID})..."
kill "${FSM_PID}" 2>/dev/null || true

if [ "${TEST_RESULT}" -eq 0 ]; then
    echo "[E5] ✓ PASS: FSM handled low-quality barcodes, reached DONE without FAILED"
    echo "[E5]   → WaitForScanDone in BT would succeed (MANUAL_REVIEW does not abort mission)"
else
    echo "[E5] ✗ FAIL: FSM stuck or emitted FAILED — check scan_policy_fsm parameters"
fi

exit "${TEST_RESULT}"
