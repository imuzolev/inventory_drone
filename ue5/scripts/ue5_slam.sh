#!/usr/bin/env bash
# UE5 SLAM — airsim_node + frame_adapter + pc2_to_scan + scan_level_filter + slam_toolbox.
#
# Run in WSL. Prereqs (запускает пользователь):
#   - UE5 в Play с Cosys-AirSim (factory.umap): bash ue5/scripts/ue5_launch_game.sh
#   - PX4 SITL: bash ue5/scripts/ue5_px4_sitl.sh (в tmux)
#   - Cosys-AirSim ROS 2 workspace собран (ue5/Cosys-AirSim/ros2/install/).
#
# Output:
#   Topics: /drone/perception/lidar/raw/points, /scan, /scan_filtered,
#           /scan_gated (только выше 0.6 м), /map (появляется после взлёта)
#   TF tree: map -> odom -> base_link -> {lidar_link, camera_forward_link,
#                                         camera_down_link, camera_down_optical_frame}
#
# Usage:   bash ue5/scripts/ue5_slam.sh
set -euo pipefail

ROOT="${ROOT:-/mnt/c/CORTEXIS/Drone_new_method}"
WS="$ROOT/ue5/Cosys-AirSim/ros2"
LAUNCH_PY="$ROOT/ue5/launch/ue5_slam.launch.py"

if [ ! -d "$WS/install/airsim_ros_pkgs" ]; then
    echo "ERR: $WS/install/airsim_ros_pkgs not found. Build first:" >&2
    echo "     cd $WS && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release" >&2
    exit 2
fi

if [ ! -f "$LAUNCH_PY" ]; then
    echo "ERR: launch file missing: $LAUNCH_PY" >&2
    exit 2
fi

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

# Fast DDS with default transports (Task 8.5). See ue5_bringup.sh for rationale.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-17}"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

# Kill any previous stack (bringup or slam)
pkill -9 -f airsim_ros_pkgs/lib/airsim_ros_pkgs/airsim_node 2>/dev/null || true
pkill -9 -f ue5_frame_adapter.py 2>/dev/null || true
pkill -9 -f pc2_to_scan.py 2>/dev/null || true
pkill -9 -f scan_level_filter.py 2>/dev/null || true
pkill -9 -f scan_altitude_gate.py 2>/dev/null || true
pkill -9 -f wall_clock_publisher.py 2>/dev/null || true
pkill -9 -f async_slam_toolbox_node 2>/dev/null || true
sleep 1

echo "[ue5_slam] RMW=$RMW_IMPLEMENTATION (default profile)"
echo "[ue5_slam] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "[ue5_slam] launching $LAUNCH_PY"

# NAT-режим WSL (07.07.26): UE RPC на Windows-хосте доступен по IP шлюза
# default route, не по 127.0.0.1 (mirrored отключён — его loopback-UDP
# ломался под VPN TUN; см. ue5/nodes/servo_udp2tcp.py).
WIN_HOST_IP="$(ip route show default | awk '{print $3}')"
exec ros2 launch "$LAUNCH_PY" "host_ip:=${WIN_HOST_IP}"
