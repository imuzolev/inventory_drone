#!/bin/bash
# run_e3_aisle_blocked_test.sh — E.3 Aisle Blocked Failsafe Test
#
# Starts mission_manager_node (with BT) + test script that injects an
# obstacle into the LiDAR topic and checks for AISLE_BLOCKED response.
#
# Usage (WSL):
#   bash scripts/run_e3_aisle_blocked_test.sh
#
# Exit: 0 = PASS, 1 = FAIL

set -euo pipefail

PROJ=/mnt/c/CORTEXIS/Drone_new_method
BT_XML="${PROJ}/install/mission_manager/share/mission_manager/bt_xml/mission.xml"

source /opt/ros/humble/setup.bash
source "${PROJ}/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "[E3] Starting mission_manager_node in background..."
ros2 run mission_manager mission_manager_node \
    --ros-args \
    -p bt_xml_file:="${BT_XML}" \
    -p tick_rate_hz:=10.0 \
    &
MM_PID=$!

# Give node time to start
sleep 2

echo "[E3] Running aisle blocked test..."
python3 "${PROJ}/scripts/test_e3_aisle_blocked.py"
TEST_RESULT=$?

echo "[E3] Stopping mission_manager_node (PID=${MM_PID})..."
kill "${MM_PID}" 2>/dev/null || true

if [ "${TEST_RESULT}" -eq 0 ]; then
    echo "[E3] ✓ PASS: Aisle blocked failsafe works correctly"
else
    echo "[E3] ✗ FAIL: Aisle blocked failsafe did not trigger"
fi

exit "${TEST_RESULT}"
