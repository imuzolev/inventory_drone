#!/usr/bin/env bash
# C.4 — Run barcode_scanner_node + synthetic camera publisher; check detections topic.
# Note: no `set -u` — ROS setup.bash references unset vars with defaults.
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

PNG="${WS}/simulation/models/barcodes/textures/barcode_L_01_1.png"
if [[ ! -f "${PNG}" ]]; then
  echo "Generating QR textures (barcode_L_01_1.png missing)..."
  python3 "${WS}/scripts/generate_barcodes.py"
fi

ros2 run barcode_scanner barcode_scanner_node &
SCAN_PID=$!
cleanup() { kill "${SCAN_PID}" 2>/dev/null || true; }
trap cleanup EXIT

# Allow node to subscribe before first frame
sleep 1

python3 "${WS}/scripts/test_barcode_pipeline_c4.py" --png "${PNG}" "$@"
