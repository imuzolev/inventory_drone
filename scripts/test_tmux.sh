#!/bin/bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

CONFIG=/mnt/c/CORTEXIS/Drone_new_method/src/control/twist_mux_config/config/twist_mux.yaml
echo "=== Starting mux with --params-file ==="
ros2 run twist_mux twist_mux \
  --ros-args \
  --params-file "$CONFIG" \
  -r cmd_vel_out:=/cmd_vel_out \
  -p use_sim_time:=true &
MUX_PID=$!
echo "PID=$MUX_PID"
sleep 4

echo ""
echo "=== Node info ==="
ros2 node info /twist_mux 2>&1 || echo "NODE NOT FOUND"

echo ""
echo "=== Param dump ==="
ros2 param dump /twist_mux 2>&1 || echo "DUMP FAILED"

kill $MUX_PID 2>/dev/null || true
echo ""
echo "=== Done ==="
