# D.3 Integration & Testing Guide

## Quick Start

### 1. Build in WSL

```bash
cd /mnt/c/cortexis/drone_new_method
colcon build --packages-select aisle_entry_controller
source install/setup.bash
```

### 2. Launch with Simulator

**Full integration (recommended):**
```bash
# Terminal 1: Gazebo + PX4 SITL
cd ~/PX4-Autopilot && make px4_sitl gz_x500

# Terminal 2: Micro-XRCE-DDS Agent
MicroXRCEAgent udp4 -p 8888

# Terminal 3: Nav2 + Loop2 + Barcode + AisleEntryController
cd /mnt/c/cortexis/drone_new_method && source install/setup.bash
ros2 launch nav2_config nav2.launch.py &
sleep 2
ros2 launch drone_bringup loop2_barcode.launch.py

# Terminal 4: Monitor FSM transitions
ros2 topic echo /drone/control/aisle_entry_controller/status
```

### 3. Send Navigation Goal

**Terminal 5:** Send Nav2 goal to aisle entry

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "pose: {header: {frame_id: 'map'}, pose: {position: {x: -1.0, y: 0.0, z: 1.0}}}"
```

**Expected sequence:**
```
[aisle_entry_controller_node] [IDLE]
[aisle_entry_controller_node] [TRANSIT_TO_AISLE]        ← Nav2 flying to entry zone
[aisle_entry_controller_node] [ENTRY_ZONE]              ← X reaches -2.5m, handover starts
[aisle_entry_controller_node] RackFollower activated
[aisle_entry_controller_node] twist_mux priority switched to: rack_follower
[aisle_entry_controller_node] [RACK_FOLLOWING]          ← X reaches -1.0m, wall-following active
[barcode_scanner_node] Transitioning to SCANNING
[aisle_entry_controller_node] [EXIT_ZONE]               ← X exceeds 9.0m, aisle end detected
[aisle_entry_controller_node] RackFollower deactivated
[aisle_entry_controller_node] twist_mux priority switched to: nav2
[aisle_entry_controller_node] [RETURN_TO_DOCK]          ← ready for return trajectory
```

---

## Detailed Testing Checklist

### Phase 1: Unit Tests (No Simulator)

#### 1.1 Package Installation
```bash
# Check package is discoverable
ros2 pkg find aisle_entry_controller
# Output: /mnt/c/cortexis/drone_new_method/install/aisle_entry_controller

# Check executable is available
ros2 run aisle_entry_controller aisle_entry_controller_node --help
```

#### 1.2 Parameter Loading
```bash
# Launch without simulator, check parameters load
ros2 launch aisle_entry_controller aisle_entry_controller.launch.py

# In another terminal, verify parameters
ros2 param list | grep aisle_entry_controller_node

# Check specific parameters
ros2 param get aisle_entry_controller_node aisle_entry_x
# Expected: -1.0

ros2 param get aisle_entry_controller_node entry_zone_depth
# Expected: 1.5
```

#### 1.3 Topic Publishing
```bash
# While node is running, check it creates publishers
ros2 topic list | grep aisle_entry

# Expected topics:
# /drone/control/aisle_entry_controller/status
# /drone/control/aisle_entry_controller/rack_follower_enable
# /drone/control/aisle_entry_controller/mux_priority_switch
```

### Phase 2: Simulation Tests

#### 2.1 Position-Triggered State Transitions

```bash
# Terminal 1: Start node (with parameters visible)
ros2 launch aisle_entry_controller aisle_entry_controller.launch.py

# Terminal 2: Monitor state
ros2 topic echo /drone/control/aisle_entry_controller/status

# Terminal 3: Publish fake SLAM poses (simulating flight path)
# Initial: far from aisle
ros2 topic pub /drone/slam/pose geometry_msgs/msg/PoseWithCovarianceStamped -1 -- \
  '{pose: {pose: {position: {x: -9.0, y: 0.0}}}}'

# Observe: IDLE → TRANSIT_TO_AISLE (when pose received)

# Move into entry zone
ros2 topic pub /drone/slam/pose geometry_msgs/msg/PoseWithCovarianceStamped -1 -- \
  '{pose: {pose: {position: {x: -2.5, y: 0.0}}}}'

# Observe: TRANSIT_TO_AISLE → ENTRY_ZONE (at X = -2.5)
```

#### 2.2 Stability Monitoring

```bash
# Terminal 1: Node running
ros2 launch aisle_entry_controller aisle_entry_controller.launch.py

# Terminal 2: Monitor status
ros2 topic echo /drone/control/aisle_entry_controller/status

# Terminal 3: Publish health signals
# Activate rack_follower (simulating detection)
ros2 topic pub /drone/control/rack_follower/status std_msgs/msg/String -1 -- \
  'data: "OK"'

# Publish position in entry zone
ros2 topic pub /drone/slam/pose geometry_msgs/msg/PoseWithCovarianceStamped -1 -- \
  '{pose: {pose: {position: {x: -2.0, y: 0.0}}}}'

# Terminal 4: Publish unstable lateral error (high)
ros2 topic pub /drone/control/rack_follower/lateral_error std_msgs/msg/Float32 -r 10 -- \
  'data: 0.3'

# Observe: Stays in ENTRY_ZONE (error > 0.05m)

# Then publish stable error (low)
ros2 topic pub /drone/control/rack_follower/lateral_error std_msgs/msg/Float32 -r 20 -- \
  'data: 0.02'

# Observe: After ~1 second, ENTRY_ZONE → RACK_FOLLOWING
```

#### 2.3 Exit Detection

```bash
# Publish position at aisle end
ros2 topic pub /drone/slam/pose geometry_msgs/msg/PoseWithCovarianceStamped -1 -- \
  '{pose: {pose: {position: {x: 9.5, y: 0.0}}}}'

# Observe: RACK_FOLLOWING → EXIT_ZONE
```

#### 2.4 Integration with RackFollower + Nav2

```bash
# Full simulation setup
cd ~/PX4-Autopilot && make px4_sitl gz_x500 &  # Terminal 1
MicroXRCEAgent udp4 -p 8888 &                  # Terminal 2

# Launch all nodes
ros2 launch nav2_config nav2.launch.py &       # Terminal 3
sleep 2
ros2 launch drone_bringup loop2_barcode.launch.py  # Terminal 4

# Monitor FSM
ros2 topic echo /drone/control/aisle_entry_controller/status  # Terminal 5

# Send Nav2 goal to aisle entry
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "pose: {header: {frame_id: 'map'}, pose: {position: {x: -1.0, y: 0.0, z: 1.0}}}"  # Terminal 6

# Expected:
# - Drone flies to entry zone via Nav2
# - Handover triggers at X = -2.5m
# - RackFollower takes over
# - Barcode scanning continues
# - Exit at X = 9.0m
# - Nav2 resumes for return
```

### Phase 3: Gazebo Simulation Validation

**Success Metrics:**

✅ **Entry Transition (smooth, no jerks):**
- [ ] Drone arrives at entry zone (X ≈ -2.5m)
- [ ] No sudden direction change when switching control
- [ ] RackFollower takes over within 2-3 seconds
- [ ] Lateral error < 0.05m maintained

✅ **Wall-Following Phase:**
- [ ] Drone maintains 0.8m distance from shelf
- [ ] Movement is smooth (no oscillations)
- [ ] Barcodes are scanned continuously
- [ ] No velocity spikes in /cmd_vel_out

✅ **Exit Transition:**
- [ ] Drone detects aisle end (X > 9.0m)
- [ ] Smooth deceleration and direction change
- [ ] Nav2 resumes control
- [ ] Drone returns to dock without collision

✅ **KPI Recording (D.4 integration):**
- [ ] CSV file created after mission
- [ ] One row per barcode slot
- [ ] Timestamps match actual flight time
- [ ] Success rates ≥80% for left side

---

## Debugging Tips

### Enable Debug Logging

```bash
# Option 1: Launch with debug enabled
ros2 launch aisle_entry_controller aisle_entry_controller.launch.py \
  config_file:=$(find /mnt/c/cortexis/drone_new_method/install/aisle_entry_controller -name "*.yaml") \
  --ros-args --log-level aisle_entry_controller_node:=DEBUG

# Option 2: Modify YAML to enable debug
# Edit config/aisle_entry_controller_params.yaml:
# debug_enabled: true
```

### Monitor All Topics

```bash
# Watch all aisle_entry_controller topics in one command
ros2 topic list | grep aisle_entry | xargs -I {} sh -c \
  'echo "=== {} ==="; ros2 topic echo -n 3 {}'
```

### Check Action Status

```bash
# Monitor Nav2 action cancellation
ros2 action list
# Should show: /navigate_to_pose [nav2_msgs/NavigateToPose]

# Check if goal is being cancelled
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "pose: {header: {frame_id: 'map'}, pose: {position: {x: -1.0}}}" \
  --feedback

# Then, in another terminal, publish position in entry zone
ros2 topic pub /drone/slam/pose ...  # as above
# Observe: action should report cancelled status
```

### Verify twist_mux Priority Switching

```bash
# Monitor twist_mux selected input
ros2 topic echo /cmd_vel_out -n 1

# Check which cmd_vel is being used
rostopic hz /drone/control/rack_follower/cmd_vel
rostopic hz /cmd_vel  # Nav2's output

# When priority switches:
# - ENTRY_ZONE: rack_follower topic should be used
# - EXIT_ZONE: nav2 topic should be used
```

---

## Troubleshooting Common Issues

### Issue 1: "Stuck in ENTRY_ZONE"

**Symptom:** State doesn't transition to RACK_FOLLOWING after 2-3 seconds

**Diagnosis:**
```bash
# Check lateral error
ros2 topic echo /drone/control/rack_follower/lateral_error -n 10
# Values should be < 0.05m for stability

# Check rack_follower status
ros2 topic echo /drone/control/rack_follower/status -n 5
# Should be "OK"
```

**Solutions:**
1. RackFollower not converging:
   - Check `rack_follower_params.yaml`: Kp/Kd tuning
   - Verify LiDAR data: `ros2 topic echo /drone/perception/lidar/filtered -n 1`

2. Entry zone geometry wrong:
   - Verify drone is actually in [-2.5, -1.0] X range
   - Check `aisle_entry_x` and `entry_zone_depth` in YAML

### Issue 2: "Nav2 Not Cancelling"

**Symptom:** Drone continues toward old goal instead of switching to rack-follow

**Diagnosis:**
```bash
# Check nav2 is running
ros2 action list | grep navigate_to_pose

# Send a test goal and check status
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "pose: {header: {frame_id: 'map'}, pose: {position: {x: -1.0}}}" \
  --feedback
```

**Solutions:**
1. Nav2 not running:
   - `ros2 launch nav2_config nav2.launch.py`

2. Goal handle not set:
   - Check logs for action client connection errors
   - Verify aisle_entry_controller is running

### Issue 3: "Priority Not Switching"

**Symptom:** Drone still follows Nav2 after RACK_FOLLOWING

**Diagnosis:**
```bash
# Check if topic is being published
ros2 topic echo /drone/control/aisle_entry_controller/mux_priority_switch

# Check twist_mux subscriptions
ros2 node info /twist_mux_node | grep Subscriptions
```

**Solutions:**
1. twist_mux not listening to control signal:
   - Verify twist_mux configuration subscribes to this topic
   - Check topic names match exactly (case-sensitive)

2. Priority values conflict:
   - Ensure aisle_entry_controller priorities (10, 50) match twist_mux config

---

## Expected Performance

### Timing (full cycle)
| Phase | Duration | Notes |
|-------|----------|-------|
| Transit to entry | 2-3 sec | Nav2 A* planning + DWB controller |
| Entry handover | 2-3 sec | Stabilization wait |
| Wall-following | 30-40 sec | Depends on speed (0.3 m/s = 18m aisle) |
| Exit handling | 0.5-1.0 sec | Deactivation + priority switch |
| **Total** | **35-45 sec** | One full aisle cycle |

### Accuracy (exit detection)
- Position threshold: 9.0m (end of aisle)
- Tolerance: ±0.5m (system error budget)
- Detection: should trigger within 0.5 sec after crossing

### Robustness
- Entry zone timeout: 30 sec (prevents infinite loops)
- Stability threshold: 0.05m (tight to ensure safe transition)
- Priority override: scan_policy (60) > rack_follower (50) > nav2 (10)

---

## Next Phase (D.4)

Once D.3 is validated in simulation, D.4 will integrate:
- **kpi_recorder_node**: capture barcode reads
- **CSV output**: per-slot metrics
- **Success rate calculation**: ≥80% threshold for Phase 0 MVP

Expected integration:
```
Nav2 (D.2) → Entry (D.3) → RackFollower (B.3) + Barcode (C.6) →
Scan Policy (C.5) → Exit (D.3) → kpi_recorder (D.4)
```

---

## References

- **Implementation:** `docs/D3_AISLE_ENTRY_CONTROLLER.md`
- **Code:** `src/control/aisle_entry_controller/`
- **Configuration:** `src/control/aisle_entry_controller/config/aisle_entry_controller_params.yaml`
- **Launch:** `src/bringup/drone_bringup/launch/loop2.launch.py` (with `enable_aisle_entry_controller` arg)

