#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
for i in $(seq 1 60); do
    if ros2 topic list 2>/dev/null | grep -q '/fmu/out'; then
        echo "sim ready after ${i}*2s"
        ros2 topic list | grep -E 'drone/camera|^/scan|^/map|fmu/out' | head -20
        exit 0
    fi
    sleep 2
done
echo "TIMEOUT waiting for /fmu/out topics"
ros2 topic list | head -30
exit 1
