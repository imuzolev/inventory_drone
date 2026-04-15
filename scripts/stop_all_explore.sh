#!/usr/bin/env bash
# Stop the entire explore pipeline.
# Patterns are written so they don't match this script's own cmdline.
set +e

PATTERNS=(
  "triptych_viz"
  "offboard_takeoff_via_twist_mux"
  "gt_world_publisher"
  "drone_bringup explore"
  "async_slam_toolbox_node"
  "pc2_to_scan.py"
  "px4_bridge_node"
  "twist_mux_node"
  "rviz2"
  "ros_gz_bridge"
  "parameter_bridge"
  "MicroXRCEAgent"
  "px4_sitl_default"
  "px4_sitl"
  "ruby.*gz"
)

for p in "${PATTERNS[@]}"; do
  pkill -TERM -f "$p" 2>/dev/null
done
sleep 4
for p in "${PATTERNS[@]}"; do
  pkill -KILL -f "$p" 2>/dev/null
done
sleep 1

rm -f /tmp/px4_sitl* /tmp/px4-* \
      /tmp/dds_agent.log /tmp/bridge.log \
      /tmp/pc2_to_scan.log /tmp/slam_toolbox.log /tmp/viz.log 2>/dev/null

echo "=== Survivors ==="
SURVIVORS=$(ps -eo pid,cmd 2>/dev/null | grep -E \
  "px4_sitl|MicroXRCE|parameter_bridge|async_slam_toolbox|pc2_to_scan|triptych|gt_world|offboard|drone_bringup|px4_bridge_node|twist_mux_node|rviz2" \
  | grep -v grep | grep -v stop_all_explore)
if [ -z "$SURVIVORS" ]; then
  echo "(clean)"
else
  echo "$SURVIVORS"
fi
exit 0
