#!/usr/bin/env bash
# C.6 — полный smoke-тест счётчика read-rate (mock detections + DONE, без Gazebo).
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${WS}"

if [[ -f /opt/ros/humble/setup.bash ]]; then
  # shellcheck source=/dev/null
  source /opt/ros/humble/setup.bash
else
  echo "ERROR: /opt/ros/humble/setup.bash not found (WSL/Linux only)" >&2
  exit 2
fi

if [[ -f "${WS}/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "${WS}/install/setup.bash"
else
  echo "ERROR: workspace not built — colcon build" >&2
  exit 2
fi

exec python3 "${WS}/scripts/test_c6_full_integration.py" "$@"
