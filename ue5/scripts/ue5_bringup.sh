#!/usr/bin/env bash
# UE5 bringup — airsim_node + frame_adapter + Gazebo-compatible static TFs.
#
# Run in WSL. Prereqs:
#   - UE in Play mode with Cosys-AirSim plugin (RPC on 127.0.0.1:41451).
#   - PX4 SITL already up (ue5/scripts/ue5_px4_sitl.sh in a separate tmux session).
#   - Cosys-AirSim ROS 2 workspace built (ue5/Cosys-AirSim/ros2/install/).
#
# Output (Gazebo-compatible contract):
#   Topics: /drone/perception/lidar/raw/points, /drone/camera/{forward,down}/image_raw
#   TF tree: map -> odom -> base_link -> {lidar_link, camera_forward_link,
#                                         camera_down_link, camera_down_optical_frame}
#
# Usage:   bash ue5/scripts/ue5_bringup.sh [--no-map-odom]
set -euo pipefail

ROOT="${ROOT:-/mnt/c/CORTEXIS/Drone_new_method}"
WS="$ROOT/ue5/Cosys-AirSim/ros2"
LAUNCH_PY="$ROOT/ue5/launch/ue5_bringup.launch.py"

if [ ! -d "$WS/install/airsim_ros_pkgs" ]; then
    echo "ERR: $WS/install/airsim_ros_pkgs not found. Build first:" >&2
    echo "     cd $WS && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release" >&2
    exit 2
fi

if [ ! -f "$LAUNCH_PY" ]; then
    echo "ERR: launch file missing: $LAUNCH_PY" >&2
    exit 2
fi

PUBLISH_MAP_ODOM="true"
for arg in "$@"; do
    case "$arg" in
        --no-map-odom) PUBLISH_MAP_ODOM="false" ;;
        *) echo "unknown arg: $arg" >&2; exit 2 ;;
    esac
done

# Cross-project guard (symmetric with Drone_Interceptor/scripts/run_sim.sh).
# С пивота на ArduPilot наш стек САМ гоняет arducopter (instance 1, pidfile
# ue5/logs/sitl_session/arducopter.pid) — отказ только на ЧУЖОЙ instance.
OUR_SITL_PID="$(cat /mnt/c/CORTEXIS/Drone_new_method/ue5/logs/sitl_session/arducopter.pid 2>/dev/null || true)"
for _pid in $(pgrep -f 'build/sitl/bin/arducopter' 2>/dev/null); do
    if [ "${_pid}" != "${OUR_SITL_PID}" ]; then
        echo "ERR: чужой ArduCopter SITL (pid ${_pid}, Drone_Interceptor?). Stop it first." >&2
        exit 3
    fi
done
if pgrep -f 'open_field.sdf' >/dev/null 2>&1; then
    echo "ERR: Gazebo with open_field.sdf is running (Drone_Interceptor). Stop it first." >&2
    exit 3
fi

# Fast DDS with default transports (Task 8.5). Same-host traffic goes
# through SHM automatically; UDPv4 multicast + unicast for discovery.
# No custom profile — a hand-tuned userTransports config broke discovery
# between rmw_fastrtps_cpp (Fast DDS 2.6) and MicroXRCEAgent's Fast DDS
# 2.14 participants. Defaults work.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
# ROS graph isolation: UE5 stack on domain 17 (interceptor uses 42, 0 is scratch).
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-17}"

# ROS setup scripts reference unset vars; relax nounset while sourcing.
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

# Kill any previous airsim_node / adapter
pkill -9 -f airsim_ros_pkgs/lib/airsim_ros_pkgs/airsim_node 2>/dev/null || true
pkill -9 -f ue5_frame_adapter.py 2>/dev/null || true
sleep 1

echo "[ue5_bringup] RMW=$RMW_IMPLEMENTATION (default profile)"
echo "[ue5_bringup] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "[ue5_bringup] publish_map_odom_identity=$PUBLISH_MAP_ODOM"

# NAT-режим WSL (07.07.26): UE RPC на Windows-хосте = IP шлюза default route.
WIN_HOST_IP="$(ip route show default | awk '{print $3}')"
exec ros2 launch "$LAUNCH_PY" \
    publish_map_odom_identity:="$PUBLISH_MAP_ODOM" \
    host_ip:="${WIN_HOST_IP}"
