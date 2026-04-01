#!/usr/bin/env bash
# =============================================================================
# D.5 Full Mission Runner
# Nav2 transit → aisle scan → return to dock → KPI CSV
#
# Usage (in WSL):
#   bash scripts/run_d5_mission.sh
#   bash scripts/run_d5_mission.sh --timeout 300
#   bash scripts/run_d5_mission.sh --scan-side R
#
# Requirements:
#   - Gazebo + PX4 SITL running in separate terminal (bash scripts/launch_sim.sh)
#   - MicroXRCEAgent running in separate terminal (MicroXRCEAgent udp4 -p 8888)
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(dirname "$SCRIPT_DIR")"

# ── defaults ──────────────────────────────────────────────────────────────────
TIMEOUT_SEC=600
SCAN_SIDE="L"
KPI_DIR="/tmp/Drone_new_method/kpi"
MISSION_LOG="/tmp/Drone_new_method/d5_mission.log"

# ── parse args ────────────────────────────────────────────────────────────────
while [[ $# -gt 0 ]]; do
    case "$1" in
        --timeout) TIMEOUT_SEC="$2"; shift 2 ;;
        --scan-side) SCAN_SIDE="$2"; shift 2 ;;
        *) echo "Unknown arg: $1"; exit 1 ;;
    esac
done

# ── setup ─────────────────────────────────────────────────────────────────────
set +u  # ROS setup.bash uses unset vars internally
source /opt/ros/humble/setup.bash
source "$PROJECT_ROOT/install/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

mkdir -p "$KPI_DIR"
mkdir -p "$(dirname "$MISSION_LOG")"

echo "=============================================="
echo " D.5 Full Mission"
echo " Scan side : $SCAN_SIDE"
echo " Timeout   : ${TIMEOUT_SEC}s"
echo " KPI dir   : $KPI_DIR"
echo "=============================================="

# ── launch all nodes ──────────────────────────────────────────────────────────
echo "[$(date +%T)] Launching D.5 stack..."

ros2 launch drone_bringup d5_full_mission.launch.py \
    use_sim_time:=true \
    scan_side:="$SCAN_SIDE" \
    kpi_output_dir:="$KPI_DIR" \
    &>> "$MISSION_LOG" &
LAUNCH_PID=$!

echo "[$(date +%T)] Launch PID: $LAUNCH_PID"
echo "[$(date +%T)] Waiting 15s for nodes to initialize..."
sleep 15

# ── verify key nodes are up ───────────────────────────────────────────────────
echo "[$(date +%T)] Checking nodes..."
NODES=$(ros2 node list 2>/dev/null || true)

REQUIRED_NODES=(
    "/rack_follower_node"
    "/px4_bridge_node"
    "/aisle_entry_controller_node"
    "/kpi_recorder_node"
)

ALL_OK=true
for NODE in "${REQUIRED_NODES[@]}"; do
    if echo "$NODES" | grep -q "$NODE"; then
        echo "  ✓ $NODE"
    else
        echo "  ✗ $NODE — NOT FOUND"
        ALL_OK=false
    fi
done

if [ "$ALL_OK" = false ]; then
    echo "[$(date +%T)] ERROR: Some nodes failed to start. Check $MISSION_LOG"
    kill "$LAUNCH_PID" 2>/dev/null || true
    exit 1
fi

# ── send Nav2 goal to aisle entry ─────────────────────────────────────────────
echo "[$(date +%T)] Sending Nav2 goal to aisle entry (-1.0, 0.0)..."

ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map, stamp: {sec: 0, nanosec: 0}},
      pose: {position: {x: -1.0, y: 0.0, z: 0.0},
             orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}" \
    --feedback \
    &>> "$MISSION_LOG" &
GOAL_PID=$!

echo "[$(date +%T)] Nav2 goal sent (PID: $GOAL_PID)"
echo "[$(date +%T)] Monitoring mission completion (timeout: ${TIMEOUT_SEC}s)..."

# ── wait for MISSION_COMPLETE ─────────────────────────────────────────────────
ELAPSED=0
POLL_INTERVAL=5
MISSION_DONE=false

while [ "$ELAPSED" -lt "$TIMEOUT_SEC" ]; do
    sleep "$POLL_INTERVAL"
    ELAPSED=$((ELAPSED + POLL_INTERVAL))

    # Check aisle_entry_controller status
    STATUS=$(ros2 topic echo /drone/control/aisle_entry_controller/status \
        std_msgs/msg/String --once --timeout 2 2>/dev/null | grep '"data"' | head -1 || true)

    if echo "$STATUS" | grep -q "MISSION_COMPLETE"; then
        MISSION_DONE=true
        break
    fi

    # Check kpi_recorder status
    KPI_STATUS=$(ros2 topic echo /drone/telemetry/kpi_recorder/status \
        std_msgs/msg/String --once --timeout 2 2>/dev/null | grep '"data"' | head -1 || true)

    if echo "$KPI_STATUS" | grep -q "MISSION_COMPLETE"; then
        MISSION_DONE=true
        break
    fi

    # Progress update
    SCAN_STATE=$(ros2 topic echo /drone/perception/barcode/status \
        std_msgs/msg/String --once --timeout 1 2>/dev/null | grep '"data"' | head -1 || true)
    AEC_STATE=$(echo "$STATUS" | grep -o '".*"' | tr -d '"' || echo "unknown")
    echo "[$(date +%T)] t=${ELAPSED}s | AEC: ${AEC_STATE} | Scan: ${SCAN_STATE:-unknown}"
done

# ── results ───────────────────────────────────────────────────────────────────
echo ""
if [ "$MISSION_DONE" = true ]; then
    echo "[$(date +%T)] MISSION COMPLETE"
    EXIT_CODE=0
else
    echo "[$(date +%T)] TIMEOUT after ${TIMEOUT_SEC}s — mission incomplete"
    EXIT_CODE=1
fi

# Print latest KPI
echo ""
echo "--- Final KPI ---"
ros2 topic echo /drone/telemetry/kpi std_msgs/msg/String --once --timeout 3 2>/dev/null || true

# List generated CSV files
echo ""
echo "--- KPI CSV files ---"
ls -lh "$KPI_DIR"/*.csv 2>/dev/null || echo "(no CSV files yet)"

# Cleanup
kill "$LAUNCH_PID" 2>/dev/null || true
kill "$GOAL_PID" 2>/dev/null || true

echo ""
echo "[$(date +%T)] Done. Full log: $MISSION_LOG"
exit "$EXIT_CODE"
