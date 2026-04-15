#!/usr/bin/env bash
# Launch triptych_viz.py with the proper environment for WSLg + sim time.
set -e

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"

source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export DISPLAY="${DISPLAY:-:0}"
export QT_QPA_PLATFORM=xcb
unset WAYLAND_DISPLAY

exec python3 -u "${PROJECT_ROOT}/scripts/triptych_viz.py" --ros-args -p use_sim_time:=true
