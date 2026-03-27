#!/usr/bin/env bash
# Stop PX4 SITL, Gazebo, MicroXRCE, ros_gz_bridge, C.6 / flight nodes (WSL/Linux).
# Usage: bash scripts/stop_drone_sim.sh
set +e
echo "Stopping drone sim stack..."
pkill -TERM -f "offboard_takeoff_via_twist_mux" 2>/dev/null
pkill -TERM -f "barcode_scanner_node" 2>/dev/null
pkill -TERM -f "ros2 launch drone_bringup loop2_barcode" 2>/dev/null
pkill -TERM -f "parameter_bridge.*drone" 2>/dev/null
pkill -TERM -f MicroXRCEAgent 2>/dev/null
pkill -TERM -f "px4_sitl_default/bin/px4" 2>/dev/null
pkill -TERM -f "PX4_SIM_MODEL=" 2>/dev/null
pkill -TERM -f "gz sim" 2>/dev/null
pkill -TERM -f "ruby.*gz" 2>/dev/null
sleep 2
pkill -9 -f "offboard_takeoff_via_twist_mux" 2>/dev/null
pkill -9 -f "parameter_bridge.*drone" 2>/dev/null
pkill -9 -f MicroXRCEAgent 2>/dev/null
pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null
pkill -9 -f "gz sim" 2>/dev/null
echo "Done."
