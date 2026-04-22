#!/usr/bin/env bash
# Launch PX4 SITL (none_iris) in WSL, wired to AirSim on Windows via TCP 4560.
#
# Prereqs:
#   - WSL2 mirrored networking ON (C:/Users/<user>/.wslconfig, networkingMode=mirrored)
#     → then 127.0.0.1 inside WSL reaches Windows localhost → AirSim.
#   - UE running with Cosys-AirSim plugin, PX4Multirotor in settings.json,
#     TcpPort=4560, LockStep=true, UseTcp=true.
#
# Usage (inside WSL):  bash ue5/scripts/ue5_px4_sitl.sh
# Usage (from Windows git-bash): wsl -d Ubuntu-22.04 -u imuzolev bash /mnt/c/CORTEXIS/Drone_new_method/ue5/scripts/ue5_px4_sitl.sh
#
# The script replaces the current shell so you get the native `pxh>` prompt
# (commander takeoff, listener ..., etc.).
set -euo pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
if [ ! -d "$PX4_DIR" ]; then
    echo "ERR: PX4-Autopilot not at $PX4_DIR" >&2
    exit 2
fi

# Cross-project guard: Drone_Interceptor (ArduCopter SITL + MAVProxy on UDP 14550)
# collides with our PX4 MAVLink 14550. Stop theirs before starting ours.
if pgrep -f 'build/sitl/bin/arducopter' >/dev/null 2>&1; then
    echo "ERR: ArduCopter SITL is running (Drone_Interceptor). Stop it first:" >&2
    echo "     pkill -f 'build/sitl/bin/arducopter'" >&2
    exit 3
fi
if pgrep -f 'open_field.sdf' >/dev/null 2>&1; then
    echo "ERR: Gazebo with open_field.sdf is running (Drone_Interceptor). Stop it first." >&2
    exit 3
fi

# Kill any prior SITL to free port 4560 binding attempt on next connect
pkill -9 -f 'build/px4_sitl_default/bin/px4' 2>/dev/null || true
pkill -9 -f 'px4_sitl_default' 2>/dev/null || true
sleep 1

# ROS graph isolation: Drone_new_method UE5 stack uses domain 17.
# Drone_Interceptor uses 42. Default 0 is reserved for scratch.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-17}"

# AirSim TCP server is on Windows localhost. With mirrored networking
# localhost inside WSL == Windows localhost.
export PX4_SIM_HOSTNAME="${PX4_SIM_HOSTNAME:-localhost}"

cd "$PX4_DIR"
echo "[px4] cwd=$PWD  PX4_SIM_HOSTNAME=$PX4_SIM_HOSTNAME  target=none_iris"
echo "[px4] AirSim must be listening on $PX4_SIM_HOSTNAME:4560 (TCP) before PX4 connects."
echo "[px4] launching via: make px4_sitl_default none_iris"
echo
exec make px4_sitl_default none_iris
