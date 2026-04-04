#!/usr/bin/env bash
# Run lawnmower mission with output to log
exec > "$HOME/mission.log" 2>&1
source /opt/ros/humble/setup.bash
source /mnt/c/CORTEXIS/Drone_new_method/install/setup.bash 2>/dev/null || true
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
cd /mnt/c/CORTEXIS/Drone_new_method
timeout 300 python3 scripts/lawnmower_mission.py --use-sim-time --use-bridge
echo "EXIT=$?"
