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

# Kill any prior SITL to free port 4560 binding attempt on next connect
pkill -9 -f 'build/px4_sitl_default/bin/px4' 2>/dev/null || true
pkill -9 -f 'px4_sitl_default' 2>/dev/null || true
sleep 1

# AirSim TCP server is on Windows localhost. With mirrored networking
# localhost inside WSL == Windows localhost.
export PX4_SIM_HOSTNAME="${PX4_SIM_HOSTNAME:-localhost}"

cd "$PX4_DIR"
echo "[px4] cwd=$PWD  PX4_SIM_HOSTNAME=$PX4_SIM_HOSTNAME  target=none_iris"
echo "[px4] AirSim must be listening on $PX4_SIM_HOSTNAME:4560 (TCP) before PX4 connects."
echo "[px4] launching via: make px4_sitl_default none_iris"
echo
exec make px4_sitl_default none_iris
