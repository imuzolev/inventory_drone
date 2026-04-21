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
CYCLONE_CFG="$ROOT/ue5/config/cyclonedds_loopback.xml"
LAUNCH_PY="$ROOT/ue5/launch/ue5_bringup.launch.py"

if [ ! -d "$WS/install/airsim_ros_pkgs" ]; then
    echo "ERR: $WS/install/airsim_ros_pkgs not found. Build first:" >&2
    echo "     cd $WS && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release" >&2
    exit 2
fi

if [ ! -f "$CYCLONE_CFG" ]; then
    echo "ERR: CycloneDDS config missing: $CYCLONE_CFG" >&2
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

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$CYCLONE_CFG}"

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

echo "[ue5_bringup] RMW=$RMW_IMPLEMENTATION"
echo "[ue5_bringup] CYCLONEDDS_URI=$CYCLONEDDS_URI"
echo "[ue5_bringup] publish_map_odom_identity=$PUBLISH_MAP_ODOM"

exec ros2 launch "$LAUNCH_PY" \
    publish_map_odom_identity:="$PUBLISH_MAP_ODOM"
