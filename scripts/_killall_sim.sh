#!/usr/bin/env bash
# Hard-kill the whole sim+mission stack. Names are split so that pgrep -f
# can't match the killer script itself.
set +e
PATTERNS=(
  "scripts/exp""lore_mission.py"
  "launch_sim""_explore.sh"
  "px4_sitl_default/bin/p""x4"
  "gz s""im"
  "Micro""XRCEAgent"
  "parameter_b""ridge"
  "gt_world_p""ublisher"
  "tript""ych_viz"
)
for pat in "${PATTERNS[@]}"; do
  pids=$(pgrep -f "$pat")
  for p in $pids; do kill -9 "$p" 2>/dev/null; done
done
sleep 3
echo "--- survivors ---"
pgrep -af "px4_sitl|gz sim|MicroXRCE|explore_mission|launch_sim_explore" || echo CLEAN
