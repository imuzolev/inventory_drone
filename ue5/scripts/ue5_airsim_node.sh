#!/usr/bin/env bash
# Launch Cosys-AirSim ROS 2 wrapper (`airsim_node`) in WSL2.
#
# Prereqs:
#   - UE running with Cosys-AirSim plugin in Play mode (RPC on TCP 41451).
#   - PX4 SITL already running (or about to) — not strictly required for
#     airsim_node startup, but you need it for the vehicle to publish odom.
#   - `ue5/Cosys-AirSim/ros2/install/` built once via colcon:
#         cd ue5/Cosys-AirSim/ros2
#         colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
#
# Rate caveat (DO NOT BUMP BLINDLY):
#   Img / LiDAR timers call slow RPCs (simGetImages, getLidarData). With
#   Reentrant callback group + MultiThreadedExecutor, too-frequent firing
#   saturates the AirSim server and the rates collapse to 0 Hz.
#   Known-good conservative rates:
#       update_airsim_img_response_every_n_sec = 0.5  (2 Hz cameras)
#       update_lidar_every_n_sec               = 0.1  (10 Hz lidar, observed ~1-2 Hz)
#       update_airsim_control_every_n_sec      = 0.01 (100 Hz odom/IMU)
#
# Usage (inside WSL):  bash ue5/scripts/ue5_airsim_node.sh
set -euo pipefail

ROOT="${ROOT:-/mnt/c/CORTEXIS/Drone_new_method}"
WS="$ROOT/ue5/Cosys-AirSim/ros2"
CYCLONE_CFG="$ROOT/ue5/config/cyclonedds_loopback.xml"

if [ ! -d "$WS/install/airsim_ros_pkgs" ]; then
    echo "ERR: $WS/install/airsim_ros_pkgs not found. Build first:" >&2
    echo "     cd $WS && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release" >&2
    exit 2
fi

if [ ! -f "$CYCLONE_CFG" ]; then
    echo "ERR: CycloneDDS config missing: $CYCLONE_CFG" >&2
    exit 2
fi

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$CYCLONE_CFG"
# ROS graph isolation — see ue5/scripts/ue5_px4_sitl.sh for rationale.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-17}"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"

# Kill any previous airsim_node
pkill -9 -f airsim_ros_pkgs/lib/airsim_ros_pkgs/airsim_node 2>/dev/null || true
sleep 1

echo "[airsim_node] RMW=$RMW_IMPLEMENTATION"
echo "[airsim_node] CYCLONEDDS_URI=$CYCLONEDDS_URI"
echo "[airsim_node] host_ip=localhost  host_port=41451"

exec ros2 run airsim_ros_pkgs airsim_node --ros-args \
    -p host_ip:=localhost \
    -p host_port:=41451 \
    -p update_airsim_img_response_every_n_sec:=0.5 \
    -p update_lidar_every_n_sec:=0.1 \
    -p update_airsim_control_every_n_sec:=0.01
