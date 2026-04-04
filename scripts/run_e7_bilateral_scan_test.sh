#!/bin/bash
# run_e7_bilateral_scan_test.sh — E.7 Bilateral Scanning Static Validation
#
# Starts scan_policy_fsm_node with scan_side="BOTH" and an accelerated config,
# then runs test_e7_bilateral_scan.py which:
#   1. Lets FSM reach SCANNING (rack OK)
#   2. Injects good-quality detections + forward motion → all 12 slots traversed
#   3. Verifies slot_result topic received L_N + R_N entries for both sides
#   4. Verifies FSM reached DONE, never emitted FAILED
#
# Acceptance: ≥10 L-side + ≥10 R-side slots successfully recorded
#
# Usage (WSL):
#   bash scripts/run_e7_bilateral_scan_test.sh
#
# Exit: 0 = PASS, 1 = FAIL

set -euo pipefail

PROJ=/mnt/c/CORTEXIS/Drone_new_method

source /opt/ros/humble/setup.bash
source "${PROJ}/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "[E7] Starting scan_policy_fsm_node (scan_side=BOTH, accelerated config: 12 slots)..."
ros2 run barcode_scanner scan_policy_fsm_node \
    --ros-args \
    -p scan_quality_threshold:=0.6 \
    -p max_attempts:=6 \
    -p hover_attempts_before_adjust:=3 \
    -p hover_duration_sec:=1.0 \
    -p stable_duration_sec:=1.0 \
    -p min_slot_dwell_sec:=0.3 \
    -p aisle_length_m:=6.0 \
    -p section_step_m:=0.5 \
    -p fsm_rate_hz:=10.0 \
    -p scan_side:=BOTH \
    -p kpi_output_dir:=/tmp/e7_test_kpi \
    &
FSM_PID=$!

sleep 2

echo "[E7] Running bilateral scan test..."
python3 "${PROJ}/scripts/test_e7_bilateral_scan.py"
TEST_RESULT=$?

echo "[E7] Stopping scan_policy_fsm_node (PID=${FSM_PID})..."
kill "${FSM_PID}" 2>/dev/null || true

echo ""
echo "--- KPI CSV files ---"
ls -lh /tmp/e7_test_kpi/*.csv 2>/dev/null || echo "(no CSV files)"

if [ "${TEST_RESULT}" -eq 0 ]; then
    echo "[E7] ✓ PASS: scan_side=BOTH → L+R slot KPIs recorded, FSM reached DONE"
    echo "[E7]   → ≥10 L-side + ≥10 R-side slots per pass — Phase 0c bilateral criterion met"
else
    echo "[E7] ✗ FAIL: insufficient L/R slots or FSM stuck — check scan_policy_fsm BOTH logic"
fi

exit "${TEST_RESULT}"
