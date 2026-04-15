#!/usr/bin/env bash
# Test SLAM by moving drone forward and checking map growth
set -e
source /opt/ros/humble/setup.bash
source /mnt/c/CORTEXIS/Drone_new_method/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "=== Before moving ==="
timeout 3 ros2 topic echo /map_metadata --once 2>/dev/null | grep -E 'width|height'

echo ""
echo "Publishing forward velocity for 20s at 10Hz..."
ros2 topic pub -r 10 /drone/mission/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5, y: 0.0, z: 0.0}}" &>/dev/null &
PUB_PID=$!

sleep 3
echo "=== cmd_vel_out rate ==="
timeout 5 ros2 topic hz /cmd_vel_out --window 5 2>&1 | head -3

sleep 15
kill $PUB_PID 2>/dev/null || true

echo ""
echo "=== After moving ==="
timeout 3 ros2 topic echo /map_metadata --once 2>/dev/null | grep -E 'width|height'

echo ""
echo "=== Drone position in map ==="
timeout 5 ros2 run tf2_ros tf2_echo map base_link 2>&1 | grep 'Translation' | head -2

echo ""
echo "Done."
