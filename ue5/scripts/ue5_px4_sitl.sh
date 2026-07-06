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

# Launch the prebuilt binary DIRECTLY — exactly what `make px4_sitl_default
# none_iris` runs after its dependency checks (see build.ninja custom command:
# `cd .../simulator_mavlink && env PX4_SYS_AUTOSTART=10016 bin/px4`).
# Going through make broke on 05.07.26: apt upgraded libgz-math7 7.5.1→7.6.0
# and ninja refuses to run any target until gz_bridge (a Gazebo-only module we
# don't use here) relinks. The binary itself is fine and needs no rebuild.
PX4_BIN="$PX4_DIR/build/px4_sitl_default/bin/px4"
PX4_CWD="$PX4_DIR/build/px4_sitl_default/src/modules/simulation/simulator_mavlink"
if [ ! -x "$PX4_BIN" ]; then
    echo "ERR: PX4 binary not found: $PX4_BIN" >&2
    echo "     Build once inside WSL: cd $PX4_DIR && make px4_sitl_default" >&2
    exit 2
fi
mkdir -p "$PX4_CWD"
cd "$PX4_CWD"
echo "[px4] bin=$PX4_BIN  cwd=$PWD"
echo "[px4] PX4_SIM_HOSTNAME=$PX4_SIM_HOSTNAME  PX4_SYS_AUTOSTART=10016 (none_iris)"
echo "[px4] AirSim must be listening on $PX4_SIM_HOSTNAME:4560 (TCP) before PX4 connects."
echo
export PX4_SYS_AUTOSTART=10016
exec "$PX4_BIN"
