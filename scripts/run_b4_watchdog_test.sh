#!/bin/bash
# B.4 Watchdog Test — clean environment run
# Run from WSL: bash /mnt/c/CORTEXIS/Drone_new_method/scripts/run_b4_watchdog_test.sh

echo "=== B.4 Watchdog Test ==="

echo "Step 1: Kill all existing loop2 / cmd_vel processes..."
pkill -f "loop2.launch" 2>/dev/null || true
pkill -f "rack_follower_node" 2>/dev/null || true
pkill -f "lidar_preprocessor_node" 2>/dev/null || true
pkill -f "twist_mux" 2>/dev/null || true
pkill -f "px4_bridge_node" 2>/dev/null || true
sleep 2

echo "Step 2: Source workspace..."
set +u
source /opt/ros/humble/setup.bash
source /mnt/c/CORTEXIS/Drone_new_method/install/setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "Step 3: Start px4_bridge standalone (use_sim_time=false)..."
ros2 run px4_bridge px4_bridge_node --ros-args -p use_sim_time:=false &
PX4B_PID=$!
echo "px4_bridge_node PID: $PX4B_PID"
sleep 3

echo "Step 4: Run watchdog test..."
cd /mnt/c/CORTEXIS/Drone_new_method
python3 scripts/test_watchdog_b4.py
TEST_EXIT=$?

echo "Step 5: Cleanup..."
kill "$PX4B_PID" 2>/dev/null || true
wait "$PX4B_PID" 2>/dev/null || true

echo ""
if [ "$TEST_EXIT" -eq 0 ]; then
    echo "B.4 RESULT: PASS"
else
    echo "B.4 RESULT: FAIL (exit code $TEST_EXIT)"
fi
exit "$TEST_EXIT"
