#!/usr/bin/env bash
# After stack is up and TF is ready, run mission while capturing live gz pose
# samples. The pose log proves the drone physically moved in Gazebo.
set -uo pipefail
cd /mnt/c/CORTEXIS/Drone_new_method

# Wait for px4 to be ready by polling vehicle_status
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Capture gz pose in background, parsing the Pose_V protobuf text dump
(
  timeout 70 gz topic -e -t /world/simple_room/pose/info 2>/dev/null | python3 -c '
import sys, re, time
in_drone = False
buf = []
last_print = 0.0
print("# t_wall x y z", flush=True)
t0 = time.time()
for line in sys.stdin:
    if "name: \"x500_lidar_2d_0\"" in line:
        in_drone = True
        buf = []
    elif in_drone:
        buf.append(line)
        if line.strip() == "}" and len(buf) > 4:
            txt = "".join(buf)
            m = re.search(r"x: (-?[\d.e+-]+).*?y: (-?[\d.e+-]+).*?z: (-?[\d.e+-]+)", txt, re.DOTALL)
            if m:
                x, y, z = float(m.group(1)), float(m.group(2)), float(m.group(3))
                t = time.time() - t0
                if t - last_print > 0.5:
                    print(f"{t:6.2f} {x:+7.3f} {y:+7.3f} {z:+7.3f}", flush=True)
                    last_print = t
            in_drone = False
            buf = []
'
) > /tmp/gz_flight.log 2>&1 &
GZ_PID=$!
sleep 1

# Run mission and tee its log
python3 scripts/explore_mission.py --use-sim-time 2>&1 | tee /tmp/mission_clean.log

# Wait for gz capture to finish
wait $GZ_PID 2>/dev/null
echo "=== MISSION DONE ==="
echo "=== gz_flight.log ==="
wc -l /tmp/gz_flight.log
head -1 /tmp/gz_flight.log
echo "..."
awk 'NR%5==0' /tmp/gz_flight.log
