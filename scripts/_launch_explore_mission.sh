#!/usr/bin/env bash
# Orchestrator: SLAM stack + triptych + frontier explore mission (no Gazebo GUI).
# Mirror of _launch_coverage_demo.sh; the only difference is the mission script.
PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
cd "$PROJECT_ROOT"

source /opt/ros/humble/setup.bash
source "$PROJECT_ROOT/install/setup.bash" 2>/dev/null || true
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export QT_QPA_PLATFORM=xcb
export DISPLAY="${DISPLAY:-:0}"
unset WAYLAND_DISPLAY

echo "[explore] starting gt_to_px4_vio"
python3 scripts/gt_to_px4_vio.py >/tmp/gt_to_px4_vio.log 2>&1 &
sleep 2

echo "[explore] starting scan_level_filter"
python3 scripts/scan_level_filter.py >/tmp/scan_filter.log 2>&1 &

echo "[explore] starting gt_to_tf"
python3 scripts/gt_to_tf.py >/tmp/gt_to_tf.log 2>&1 &

echo "[explore] starting gt_world_publisher"
python3 scripts/gt_world_publisher.py --world simple_room >/tmp/gt_world.log 2>&1 &

echo "[explore] starting static_tf base_link->link"
ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0.06 --frame-id base_link --child-frame-id link \
    --ros-args -p use_sim_time:=true >/tmp/static_tf.log 2>&1 &

echo "[explore] starting slam_toolbox"
ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
    --params-file "$PROJECT_ROOT/config/slam_toolbox_online_async.yaml" \
    -p use_sim_time:=true >/tmp/slam.log 2>&1 &

sleep 6

echo "[explore] starting triptych_viz (record)"
python3 scripts/triptych_viz.py --record >/tmp/triptych.log 2>&1 &

sleep 4

echo "[explore] starting explore_mission"
python3 scripts/explore_mission.py --use-sim-time >/tmp/explore_mission.log 2>&1 &

echo "[explore] all started"
