#!/usr/bin/env bash
# C.5 — Integration test: real scan_policy_fsm + mock rack_follower I/O (no Gazebo).
# Full stack with sim: ros2 launch drone_bringup loop2_barcode.launch.py (after launch_sim.sh).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${WS}"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck source=/dev/null
  source /opt/ros/humble/setup.bash
else
  echo "ERROR: /opt/ros/humble/setup.bash not found (ROS 2 Humble in WSL/Linux only)" >&2
  exit 2
fi

if [[ -f "${WS}/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "${WS}/install/setup.bash"
else
  echo "ERROR: workspace not built — colcon build (install/setup.bash missing)" >&2
  exit 2
fi

exec python3 "${WS}/scripts/test_c5_scan_fsm_integration.py" "$@"
