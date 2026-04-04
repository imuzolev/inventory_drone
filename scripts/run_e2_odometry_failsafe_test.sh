#!/bin/bash
# run_e2_odometry_failsafe_test.sh — E.2 Odometry Loss Failsafe Test
#
# Runs mission_manager_node (with BT) + test script that simulates pose staleness.
# Checks that LIDAR_LOST is emitted on /drone/mission/state.
#
# Usage (WSL):
#   bash scripts/run_e2_odometry_failsafe_test.sh
#
# Exit: 0 = PASS, 1 = FAIL

set -euo pipefail

PROJ=/mnt/c/CORTEXIS/Drone_new_method
BT_XML="${PROJ}/install/mission_manager/share/mission_manager/bt_xml/mission.xml"

source /opt/ros/humble/setup.bash
source "${PROJ}/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "[E2] Starting mission_manager_node in background..."
ros2 run mission_manager mission_manager_node \
    --ros-args \
    -p bt_xml_file:="${BT_XML}" \
    -p tick_rate_hz:=10.0 \
    &
MM_PID=$!

# Give node time to start
sleep 2

echo "[E2] Running failsafe test..."
python3 "${PROJ}/scripts/test_e2_odometry_failsafe.py"
TEST_RESULT=$?

echo "[E2] Stopping mission_manager_node (PID=${MM_PID})..."
kill "${MM_PID}" 2>/dev/null || true

if [ "${TEST_RESULT}" -eq 0 ]; then
    echo "[E2] ✓ PASS: Odometry loss failsafe works correctly"
else
    echo "[E2] ✗ FAIL: Odometry loss failsafe did not trigger"
fi

exit "${TEST_RESULT}"
