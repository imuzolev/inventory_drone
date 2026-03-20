#!/bin/bash
# B.5 — twist_mux priority test launcher
# Starts twist_mux in background, runs the Python test, then cleans up.
#
# Usage (from WSL2 Ubuntu-22.04):
#   bash /mnt/c/CORTEXIS/Drone_new_method/scripts/run_b5_twist_mux_test.sh

echo "=== B.5 twist_mux Priority Test ==="

echo "Step 1: Kill any stale twist_mux..."
pkill -x "twist_mux" 2>/dev/null || true
sleep 1

echo "Step 2: Source ROS 2 + workspace..."
set +u
source /opt/ros/humble/setup.bash
source /mnt/c/CORTEXIS/Drone_new_method/install/setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "Step 3: Launch twist_mux in background..."
ros2 launch twist_mux_config twist_mux.launch.py &
TWIST_MUX_PID=$!
echo "  twist_mux PID=$TWIST_MUX_PID"
sleep 2

echo "Step 4: Run priority test..."
cd /mnt/c/CORTEXIS/Drone_new_method
python3 scripts/test_twist_mux_b5.py
TEST_EXIT=$?

echo "Step 5: Cleanup..."
kill "$TWIST_MUX_PID" 2>/dev/null || true
wait "$TWIST_MUX_PID" 2>/dev/null || true

echo ""
if [ "$TEST_EXIT" -eq 0 ]; then
    echo "B.5 RESULT: PASS"
else
    echo "B.5 RESULT: FAIL (exit code $TEST_EXIT)"
fi
exit "$TEST_EXIT"
