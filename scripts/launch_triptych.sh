#!/usr/bin/env bash
# Launch 3 RViz2 windows side-by-side: Ground Truth | SLAM Map | Accumulated Hits.
# Also starts the GT world publisher (MarkerArray of warehouse/room geometry).
#
# Prereqs (run in another terminal first):
#   bash scripts/start_all_explore.sh [simple_room|warehouse_phase0]
#   ros2 launch drone_bringup explore.launch.py
#
# Usage:
#   bash scripts/launch_triptych.sh [simple_room|warehouse_phase0]
set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
WORLD="${1:-simple_room}"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export QT_QPA_PLATFORM=xcb
export DISPLAY="${DISPLAY:-:0}"
unset WAYLAND_DISPLAY

source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash" 2>/dev/null || true

PIDS=()
cleanup() {
    echo ""
    echo "=== Stopping triptych ==="
    for pid in "${PIDS[@]}"; do kill -9 "$pid" 2>/dev/null || true; done
    pkill -f "gt_world_publisher.py" 2>/dev/null || true
    exit 0
}
trap cleanup SIGINT SIGTERM EXIT

echo "[1/4] Starting ground-truth world publisher (world=${WORLD})..."
python3 "${PROJECT_ROOT}/scripts/gt_world_publisher.py" --world "${WORLD}" \
    > /tmp/gt_world.log 2>&1 &
PIDS+=("$!")
sleep 1

echo "[2/4] Opening RViz2: Ground Truth..."
ros2 run rviz2 rviz2 -d "${PROJECT_ROOT}/config/explore_gt.rviz" \
    > /tmp/rviz_gt.log 2>&1 &
PIDS+=("$!")
sleep 2

echo "[3/4] Opening RViz2: SLAM Map..."
ros2 run rviz2 rviz2 -d "${PROJECT_ROOT}/config/explore_slam.rviz" \
    > /tmp/rviz_slam.log 2>&1 &
PIDS+=("$!")
sleep 2

echo "[4/4] Opening RViz2: Accumulated Hits..."
ros2 run rviz2 rviz2 -d "${PROJECT_ROOT}/config/explore_hits.rviz" \
    > /tmp/rviz_hits.log 2>&1 &
PIDS+=("$!")

echo ""
echo "=== Triptych is up ==="
echo "  GT     PID: ${PIDS[1]}"
echo "  SLAM   PID: ${PIDS[2]}"
echo "  HITS   PID: ${PIDS[3]}"
echo ""
echo "Tip: drag the 3 windows side-by-side. Press Ctrl+C here to close all."

while true; do
    for pid in "${PIDS[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            echo "Process $pid died, shutting down..."
            cleanup
        fi
    done
    sleep 2
done
