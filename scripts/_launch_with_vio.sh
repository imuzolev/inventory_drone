#!/usr/bin/env bash
# Helper: spawn run_all.sh with ENABLE_VIO=1 and detach fully.
cd /mnt/c/CORTEXIS/Drone_new_method
export ENABLE_VIO=1
rm -f /tmp/run_all_*.log /tmp/px4_sitl* /tmp/gz_server.log /tmp/ros_gz_bridge.log 2>/dev/null || true
setsid bash scripts/run_all.sh >/tmp/run_all_stdout.log 2>&1 </dev/null &
echo "spawned PID=$!"
