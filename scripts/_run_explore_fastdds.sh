#!/usr/bin/env bash
# One-off explore launcher — Fast DDS instead of Cyclone.
# Reason: MicroXRCEAgent v3.0.1 (rebuilt Apr 22 for UE5) publishes via Fast DDS
# (likely SHM-first); Cyclone DDS no longer matches /fmu/* topics. Fast DDS sees them all.
# Untracked workaround until DDS interop is restored on the Cyclone path.
set -eo pipefail

PROJECT_ROOT=/mnt/c/CORTEXIS/Drone_new_method
PX4_DIR=$HOME/PX4-Autopilot
WORLD_NAME=simple_room

source /opt/ros/humble/setup.bash
source $PROJECT_ROOT/install/setup.bash 2>/dev/null || true

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export DISPLAY=${DISPLAY:-:0}
unset CYCLONEDDS_URI
unset LIBGL_ALWAYS_SOFTWARE GALLIUM_DRIVER MESA_GL_VERSION_OVERRIDE QT_QPA_PLATFORM
export GZ_SIM_RESOURCE_PATH=$PROJECT_ROOT/simulation/models:$PX4_DIR/Tools/simulation/gz/models
export HEADLESS=1
export PX4_GZ_WORLD=$WORLD_NAME
export PX4_GZ_MODEL_POSE='3,3,0.2,0,0,3.14159'
unset PX4_GZ_STANDALONE

PIDS=()
cleanup() {
    echo '=== shutting down ==='
    for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null || true; done
    sleep 2
    pkill -9 -f 'px4_sitl|px4-default|gz sim|MicroXRCEAgent|parameter_bridge|slam_toolbox|rviz2|presentation_viewer|explore_mission|make px4_sitl' 2>/dev/null || true
    rm -f /tmp/px4_sitl* /tmp/px4-* /tmp/px4_lock* 2>/dev/null || true
    exit 0
}
trap cleanup INT TERM EXIT

echo '=== cleanup pre-flight ==='
pkill -9 -f 'px4_sitl|px4-default|gz sim|MicroXRCEAgent|parameter_bridge|slam_toolbox|rviz2|presentation_viewer|explore_mission|make px4_sitl' 2>/dev/null || true
rm -f /tmp/px4_sitl* /tmp/px4-* /tmp/px4_lock* 2>/dev/null || true
sleep 3

echo '=== [1/5] MicroXRCEAgent ==='
MicroXRCEAgent udp4 -p 8888 > /tmp/dds_agent.log 2>&1 &
PIDS+=($!)
sleep 1

echo '=== [2/5] PX4 SITL + Gazebo ==='
cd $PX4_DIR
make px4_sitl gz_x500_warehouse < /dev/null > /dev/null 2>&1 &
PIDS+=($!)
for i in $(seq 1 90); do
    if gz topic -l 2>/dev/null | grep -q "/world/${WORLD_NAME}/clock"; then
        echo "  Gazebo ready (~${i}s)"
        break
    fi
    sleep 1
done
sleep 5

echo '=== [3/5] ros_gz_bridge ==='
ros2 run ros_gz_bridge parameter_bridge \
    /drone/perception/lidar/raw/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked \
    /drone/perception/lidar/raw@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
    /drone/camera/down/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
    /drone/camera/down/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
    /drone/camera/forward/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
    /drone/camera/forward/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
    /drone/camera/chase/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
    /clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock \
    --ros-args -r /drone/perception/lidar/raw:=/scan > /tmp/bridge.log 2>&1 &
PIDS+=($!)
sleep 3

echo '=== Waiting 25s for PX4 to finish boot and create dds writers ==='
sleep 25
ros2 daemon stop 2>/dev/null || true
sleep 1
ros2 daemon start
sleep 4
echo '  daemon restarted; current /fmu/out topics:'
timeout 8 ros2 topic list 2>/dev/null | grep -E '^/fmu/out/' | head -10 || true

echo '=== [4/5] presentation.launch.py (slam + viewer) ==='
ros2 launch $PROJECT_ROOT/src/bringup/drone_bringup/launch/presentation.launch.py > /tmp/present_slam.log 2>&1 &
PIDS+=($!)

echo '=== Waiting 20s for slam_toolbox to publish /map ==='
sleep 20
echo '  current /map related topics:'
timeout 8 ros2 topic list 2>/dev/null | grep -E '^/map' | head -5 || true

echo '=== [5/5] presentation_viewer + explore_mission ==='
mkdir -p $PROJECT_ROOT/recordings
REC=$PROJECT_ROOT/recordings/explore_$(date +%d%m_%H%M).mp4
python3 $PROJECT_ROOT/scripts/presentation_viewer.py --record=$REC > /tmp/viewer.log 2>&1 &
PIDS+=($!)
sleep 3

echo '=== explore_mission.py starting ==='
python3 -u $PROJECT_ROOT/scripts/explore_mission.py --use-sim-time 2>&1 | tee /tmp/explore_mission.log &
MISSION_PID=$!
PIDS+=($MISSION_PID)
wait $MISSION_PID || true
echo '=== explore_mission finished ==='
echo 'viewer remains alive — Ctrl+C to shut down'
wait
