#!/usr/bin/env bash
# Start PX4 SITL + Gazebo in background, survive parent exit
set -e

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export QT_QPA_PLATFORM=xcb
export DISPLAY="${DISPLAY:-:0}"
unset WAYLAND_DISPLAY
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export MESA_GL_VERSION_OVERRIDE=4.5
export PX4_GZ_WORLD="${1:-simple_room}"
export PX4_GZ_MODEL_POSE="${2:--4,0,0.2,0,0,0}"
unset PX4_GZ_STANDALONE

cd ~/PX4-Autopilot
exec make px4_sitl gz_x500_warehouse > /tmp/px4_sim.log 2>&1
