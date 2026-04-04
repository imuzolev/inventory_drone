#!/bin/bash
# run_e4_battery_failsafe_test.sh — E.4 Battery Critical Failsafe Test
#
# Starts mission_manager_node (with BT) + test script that drops battery_pct
# to 5% and checks for BATTERY_LOW response on /drone/mission/state.
#
# Usage (WSL):
#   bash scripts/run_e4_battery_failsafe_test.sh
#
# Exit: 0 = PASS, 1 = FAIL

set -euo pipefail

PROJ=/mnt/c/CORTEXIS/Drone_new_method
BT_XML="${PROJ}/install/mission_manager/share/mission_manager/bt_xml/mission.xml"

source /opt/ros/humble/setup.bash
source "${PROJ}/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "[E4] Starting mission_manager_node in background..."
ros2 run mission_manager mission_manager_node \
    --ros-args \
    -p bt_xml_file:="${BT_XML}" \
    -p tick_rate_hz:=10.0 \
    &
MM_PID=$!

sleep 2

echo "[E4] Running battery failsafe test..."
python3 "${PROJ}/scripts/test_e4_battery_failsafe.py"
TEST_RESULT=$?

echo "[E4] Stopping mission_manager_node (PID=${MM_PID})..."
kill "${MM_PID}" 2>/dev/null || true

if [ "${TEST_RESULT}" -eq 0 ]; then
    echo "[E4] ✓ PASS: Battery critical failsafe works correctly"
else
    echo "[E4] ✗ FAIL: Battery critical failsafe did not trigger"
fi

exit "${TEST_RESULT}"
