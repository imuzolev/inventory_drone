#!/usr/bin/env bash
# run_all.sh — single-command launcher for the explore stack:
#   sim (gz server + PX4 SITL + DDS + ros_gz_bridge + gt_to_px4_vio)
#   gz GUI (live camera inside the room)
#   ROS stack (slam_toolbox + gt_to_tf + gt_world + triptych --record + rviz)
#   explore_mission.py (TF-based localization)
# Watchdog: if any component dies, the whole stack is torn down.
set -uo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
cd "${PROJECT_ROOT}"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export QT_QPA_PLATFORM=xcb
export DISPLAY="${DISPLAY:-:0}"
unset WAYLAND_DISPLAY
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
export MESA_GL_VERSION_OVERRIDE=4.5

set +u
source /opt/ros/humble/setup.bash
source "${PROJECT_ROOT}/install/setup.bash"
set -u

PIDS=()

cleanup() {
  echo ""
  echo "=== run_all.sh: shutting down stack ==="
  for pid in "${PIDS[@]}"; do kill -9 "$pid" 2>/dev/null || true; done
  pkill -9 -f "gz sim"          2>/dev/null || true
  pkill -9 -f px4_sitl_default  2>/dev/null || true
  pkill -9 -f MicroXRCEAgent    2>/dev/null || true
  pkill -9 -f parameter_bridge  2>/dev/null || true
  pkill -9 -f gt_to_px4_vio     2>/dev/null || true
  pkill -9 -f gt_to_tf          2>/dev/null || true
  pkill -9 -f gt_world          2>/dev/null || true
  pkill -9 -f triptych_viz      2>/dev/null || true
  pkill -9 -f explore_mission   2>/dev/null || true
  pkill -9 -f slam_toolbox      2>/dev/null || true
  pkill -9 -f "ffmpeg.*triptych" 2>/dev/null || true
  exit 0
}
trap cleanup SIGINT SIGTERM EXIT

# 1) Sim infrastructure (server + PX4 + DDS + bridge)
echo "[1/5] Starting simulation infrastructure..."
setsid bash scripts/launch_sim_explore.sh >/tmp/run_all_sim.log 2>&1 &
SIM_PID=$!
PIDS+=("$SIM_PID")

# Wait for /clock topic in ROS as readiness signal
echo "  waiting for /clock..."
for i in $(seq 1 90); do
  if ros2 topic list 2>/dev/null | grep -q '^/clock$'; then
    echo "  /clock ready (~${i}s)"; break
  fi
  sleep 1
done

# 2) GT-VIO injection into PX4 EKF (optional — set ENABLE_VIO=0 to disable)
ENABLE_VIO="${ENABLE_VIO:-0}"
if [ "${ENABLE_VIO}" = "1" ]; then
  echo "[2/5] Starting gt_to_px4_vio..."
  setsid python3 scripts/gt_to_px4_vio.py >/tmp/run_all_vio.log 2>&1 &
  VIO_PID=$!
  PIDS+=("$VIO_PID")
  sleep 2
else
  echo "[2/5] gt_to_px4_vio DISABLED (ENABLE_VIO=0). PX4 will use native EKF (GPS+IMU+baro)."
fi

# 3) Gazebo GUI (camera pose embedded in simple_room.sdf <gui> block).
# WSL2 software-rendered GUI is unstable and tends to die mid-mission, which
# would trip the watchdog and tear down the whole stack. Keep it OFF the
# watchdog PID list so its crash does not abort the mission. Use ENABLE_GUI=0
# to skip launching it entirely (default: on, since visual verification is
# valuable when the GUI manages to stay alive).
ENABLE_GUI="${ENABLE_GUI:-1}"
if [ "${ENABLE_GUI}" = "1" ]; then
  echo "[3/5] Starting gz sim GUI (not in watchdog)..."
  setsid gz sim -g >/tmp/run_all_gui.log 2>&1 &
  GUI_PID=$!
  sleep 3
else
  echo "[3/5] gz sim GUI DISABLED (ENABLE_GUI=0). Use triptych_viz/RViz instead."
fi

# 4) ROS exploration stack (slam + tf + triptych + rviz)
echo "[4/5] Launching explore.launch.py..."
setsid ros2 launch drone_bringup explore.launch.py use_sim_time:=true record:=true \
  >/tmp/run_all_explore.log 2>&1 &
EXPLORE_PID=$!
PIDS+=("$EXPLORE_PID")

# Wait for map->base_link TF before starting mission.
# tf2_echo needs ~6s to init + receive its first transform; 5s is too short.
# Use 10s timeout per attempt; loop max ~20 iters → ~3.5min ceiling.
echo "  waiting for TF map->base_link..."
for i in $(seq 1 20); do
  if timeout 10 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | grep -q 'Translation'; then
    echo "  TF ready (~${i} attempts)"; break
  fi
done

# 5) Mission
echo "[5/5] Starting explore_mission.py..."
setsid python3 scripts/explore_mission.py --use-sim-time >/tmp/run_all_mission.log 2>&1 &
MIS_PID=$!
# NOTE: mission PID intentionally NOT added to PIDS — watchdog must keep
# Gazebo + stack alive after mission DONE so the user can visually verify.

echo ""
echo "=== Stack up. Tail logs: ==="
echo "  tail -f /tmp/run_all_sim.log /tmp/run_all_vio.log /tmp/run_all_explore.log /tmp/run_all_mission.log"
echo "Press Ctrl+C to stop everything."

# Watchdog
while true; do
  for pid in "${PIDS[@]}"; do
    if ! kill -0 "$pid" 2>/dev/null; then
      echo "[watchdog] PID $pid died — tearing down."
      cleanup
    fi
  done
  sleep 2
done
