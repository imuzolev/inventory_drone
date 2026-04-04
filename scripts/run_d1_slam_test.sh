#!/usr/bin/env bash
# run_d1_slam_test.sh — D.1 FAST-LIO2 SLAM verification in Gazebo simulation.
#
# Prerequisites (start in separate terminals BEFORE running this script):
#   Terminal 1:  bash scripts/launch_sim.sh        (Gazebo + PX4 SITL)
#   Terminal 2:  MicroXRCEAgent udp4 -p 8888
#
# Usage (WSL):
#   bash scripts/run_d1_slam_test.sh
#   bash scripts/run_d1_slam_test.sh --timeout 120 --with-loop2
#
# What this script does:
#   1. Launches fast_lio2_wrapper with launch_fast_lio:=true
#   2. (optional) Launches Loop2 to make the drone move along the aisle
#   3. Runs test_d1_slam.py to verify /drone/slam/pose updates
#
# Exit: 0 = SLAM pose is publishing + updating, 1 = FAILED

set -euo pipefail

PROJ=/mnt/c/CORTEXIS/Drone_new_method
TIMEOUT_SEC=120
WITH_LOOP2=false

while [[ $# -gt 0 ]]; do
    case "$1" in
        --timeout)   TIMEOUT_SEC="$2"; shift 2 ;;
        --with-loop2) WITH_LOOP2=true; shift ;;
        *) echo "Unknown arg: $1"; exit 1 ;;
    esac
done

set +u
source /opt/ros/humble/setup.bash
source "${PROJ}/install/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "================================================================"
echo " D.1 FAST-LIO2 SLAM Test"
echo " Timeout : ${TIMEOUT_SEC}s"
echo " Loop2   : ${WITH_LOOP2}"
echo "================================================================"

echo ""
echo "[D1] Launching fast_lio2_wrapper (launch_fast_lio:=true)..."
ros2 launch fast_lio2_wrapper fast_lio2.launch.py \
    use_sim_time:=true \
    launch_fast_lio:=true \
    &
SLAM_PID=$!
echo "[D1] SLAM stack PID=${SLAM_PID}"

# Give SLAM time to initialize
sleep 5

# Optional: launch Loop2 so the drone starts moving (makes SLAM more interesting)
LOOP2_PID=""
if [ "${WITH_LOOP2}" = true ]; then
    echo "[D1] Launching Loop2 (rack_follower + barcode)..."
    ros2 launch drone_bringup loop2_barcode.launch.py \
        use_sim_time:=true \
        scan_side:=L \
        &
    LOOP2_PID=$!
    echo "[D1] Loop2 PID=${LOOP2_PID}"
    sleep 3

    echo "[D1] Sending takeoff command..."
    python3 "${PROJ}/scripts/offboard_takeoff_via_twist_mux.py" &
    TAKEOFF_PID=$!
    sleep 5
fi

echo ""
echo "[D1] Running SLAM verification (timeout=${TIMEOUT_SEC}s)..."
python3 "${PROJ}/scripts/test_d1_slam.py" \
    --timeout "${TIMEOUT_SEC}"
TEST_RESULT=$?

# Cleanup
echo ""
echo "[D1] Stopping SLAM stack (PID=${SLAM_PID})..."
kill "${SLAM_PID}" 2>/dev/null || true
wait "${SLAM_PID}" 2>/dev/null || true

if [ -n "${LOOP2_PID}" ]; then
    kill "${LOOP2_PID}" 2>/dev/null || true
    wait "${LOOP2_PID}" 2>/dev/null || true
fi

if [ "${TEST_RESULT}" -eq 0 ]; then
    echo ""
    echo "================================================================"
    echo " [D1] ✓ PASS — /drone/slam/pose is publishing and updating"
    echo " SLAM is working in Gazebo simulation"
    echo "================================================================"
    exit 0
else
    echo ""
    echo "================================================================"
    echo " [D1] ✗ FAIL — /drone/slam/pose not received or not updating"
    echo " Check: ros2 topic echo /drone/slam/pose"
    echo "        ros2 topic echo /drone/slam/health"
    echo "        ros2 topic echo /drone/slam/imu"
    echo "================================================================"
    exit 1
fi
