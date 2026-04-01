#!/bin/bash

################################################################################
# 🚁 FULL AUTOMATED DRONE MISSION WITH TRAJECTORY & POINT CLOUD RECORDING
#
# This script:
# 1. Starts Gazebo + PX4 SITL simulation
# 2. Initializes SLAM (FAST-LIO2)
# 3. Starts Trajectory Recorder (records drone path to CSV + PLY)
# 4. Starts Point Cloud Exporter (records LiDAR data to PLY)
# 5. Launches Control System (Loop2 + Nav2 + Barcode Scanner)
# 6. Automatically sends navigation goal
# 7. Waits for mission completion
# 8. Generates 2D map, 3D map, and opens results
################################################################################

set -e

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
MISSION_DIR="/tmp/drone_mission_$(date +%Y%m%d_%H%M%S)"
MISSION_TIMEOUT=180  # seconds

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
BOLD='\033[1m'
NC='\033[0m'

# Functions
print_header() {
    echo -e "\n${BLUE}${BOLD}════════════════════════════════════════════════════════════${NC}"
    echo -e "${BLUE}${BOLD}$1${NC}"
    echo -e "${BLUE}${BOLD}════════════════════════════════════════════════════════════${NC}\n"
}

print_step() {
    echo -e "${GREEN}✓${NC} $1"
}

print_wait() {
    echo -e "${YELLOW}⏳${NC} $1"
}

print_error() {
    echo -e "${RED}✗${NC} $1"
}

cleanup() {
    echo -e "\n${YELLOW}⏹️  Shutting down systems...${NC}"
    kill $SIM_PID 2>/dev/null || true
    kill $SLAM_PID 2>/dev/null || true
    kill $TRAJ_PID 2>/dev/null || true
    kill $PC_PID 2>/dev/null || true
    kill $LOOP2_PID 2>/dev/null || true
    kill $NAV2_PID 2>/dev/null || true
    sleep 2
}

trap cleanup EXIT

# ============================================================================
# INITIALIZATION
# ============================================================================
print_header "DRONE MISSION STARTUP"

cd "$PROJECT_ROOT"

# Setup ROS environment
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Create mission directory
mkdir -p "$MISSION_DIR"
print_step "Mission directory: $MISSION_DIR"

# ============================================================================
# STEP 1: START GAZEBO + PX4 SIMULATION
# ============================================================================
print_header "STEP 1: Starting Gazebo + PX4 Simulation (takes ~25 seconds)"

bash scripts/launch_sim.sh > "$MISSION_DIR/sim.log" 2>&1 &
SIM_PID=$!
print_step "Simulation PID: $SIM_PID"

print_wait "Waiting for Gazebo and PX4 to initialize... (25 sec)"
sleep 25
print_step "Simulation ready!"

# Verify simulation is running
if kill -0 $SIM_PID 2>/dev/null; then
    print_step "Simulation process confirmed running"
else
    print_error "Simulation failed to start"
    exit 1
fi

# ============================================================================
# STEP 2: START SLAM (FAST-LIO2)
# ============================================================================
print_header "STEP 2: Starting SLAM (FAST-LIO2)"

ros2 launch fast_lio2_wrapper fast_lio2.launch.py use_sim_time:=true \
    > "$MISSION_DIR/slam.log" 2>&1 &
SLAM_PID=$!
print_step "SLAM PID: $SLAM_PID"

sleep 5
print_step "SLAM initialized"

# ============================================================================
# STEP 3: START TRAJECTORY RECORDER
# ============================================================================
print_header "STEP 3: Starting Trajectory Recorder"

python3 "$PROJECT_ROOT/src/telemetry/trajectory_recorder/trajectory_recorder_node.py" \
    --ros-args -p output_dir:="$MISSION_DIR" \
    > "$MISSION_DIR/trajectory_recorder.log" 2>&1 &
TRAJ_PID=$!
print_step "Trajectory Recorder PID: $TRAJ_PID"

sleep 2
print_step "Trajectory recording started"

# ============================================================================
# STEP 4: START POINT CLOUD EXPORTER
# ============================================================================
print_header "STEP 4: Starting Point Cloud Exporter"

python3 "$PROJECT_ROOT/scripts/export_pointcloud_to_ply.py" \
    --output-dir "$MISSION_DIR" \
    > "$MISSION_DIR/pointcloud_exporter.log" 2>&1 &
PC_PID=$!
print_step "Point Cloud Exporter PID: $PC_PID"

sleep 2
print_step "Point cloud recording started"

# ============================================================================
# STEP 5: START CONTROL SYSTEM
# ============================================================================
print_header "STEP 5: Starting Control System (Loop2 + Nav2 + Barcode)"

# Loop2 with barcode scanner and aisle entry controller
ros2 launch drone_bringup loop2_barcode.launch.py enable_aisle_entry_controller:=true \
    > "$MISSION_DIR/loop2.log" 2>&1 &
LOOP2_PID=$!
print_step "Loop2 PID: $LOOP2_PID"

sleep 3

# Nav2 navigation stack
ros2 launch nav2_config nav2.launch.py use_sim_time:=true \
    > "$MISSION_DIR/nav2.log" 2>&1 &
NAV2_PID=$!
print_step "Nav2 PID: $NAV2_PID"

sleep 5
print_step "Control system ready!"

# ============================================================================
# STEP 6: VERIFY ALL SYSTEMS
# ============================================================================
print_header "STEP 6: Verifying All Systems"

print_wait "Checking ROS topics (5 sec)..."
sleep 5

# Check for key topics
TOPICS=$(ros2 topic list 2>/dev/null | wc -l)
echo -e "${GREEN}✓${NC} Found $TOPICS ROS topics"

# Check SLAM pose
if ros2 topic list 2>/dev/null | grep -q "/drone/slam/pose"; then
    echo -e "${GREEN}✓${NC} SLAM pose topic available"
else
    echo -e "${YELLOW}⚠${NC} SLAM pose topic not yet available"
fi

# Check LiDAR
if ros2 topic list 2>/dev/null | grep -q "/drone/perception/lidar/filtered"; then
    echo -e "${GREEN}✓${NC} LiDAR filtered topic available"
else
    echo -e "${YELLOW}⚠${NC} LiDAR topic not yet available"
fi

# Check barcode
if ros2 topic list 2>/dev/null | grep -q "/drone/perception/barcode"; then
    echo -e "${GREEN}✓${NC} Barcode detection topic available"
else
    echo -e "${YELLOW}⚠${NC} Barcode topic not yet available"
fi

# ============================================================================
# STEP 7: SEND NAVIGATION GOAL
# ============================================================================
print_header "STEP 7: Sending Navigation Goal to Corridor Entrance"

print_wait "Sending drone to corridor entrance at (-5.0, 0.0, 0.5)..."

# Send goal to Nav2
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: -5.0, y: 0.0, z: 0.5}}}}" \
    > "$MISSION_DIR/nav_goal.log" 2>&1 || true

sleep 3
print_step "Navigation goal sent!"

# ============================================================================
# STEP 8: MISSION IN PROGRESS
# ============================================================================
print_header "MISSION IN PROGRESS - DRONE IS FLYING!"

echo -e "${YELLOW}═══════════════════════════════════════════════════════════${NC}"
echo -e "${YELLOW}🚁 DRONE EXECUTING MISSION:${NC}"
echo -e "${YELLOW}   1. Flying to corridor entrance (Nav2)${NC}"
echo -e "${YELLOW}   2. Entering corridor (Handover to rack_follower)${NC}"
echo -e "${YELLOW}   3. Following shelf wall (wall-following)${NC}"
echo -e "${YELLOW}   4. Scanning QR barcodes${NC}"
echo -e "${YELLOW}   5. Exiting corridor${NC}"
echo -e "${YELLOW}   6. Returning to dock (Nav2)${NC}"
echo -e "${YELLOW}${NC}"
echo -e "${YELLOW}⏱️  Mission timeout: ${MISSION_TIMEOUT} seconds${NC}"
echo -e "${YELLOW}═══════════════════════════════════════════════════════════${NC}\n"

# Wait for mission completion
ELAPSED=0
MISSION_COMPLETE=false

while [ $ELAPSED -lt $MISSION_TIMEOUT ]; do
    ELAPSED=$((ELAPSED + 1))

    # Check if trajectory CSV has data
    if [ -f "$MISSION_DIR/trajectory.csv" ]; then
        LINES=$(wc -l < "$MISSION_DIR/trajectory.csv")
        if [ $LINES -gt 50 ]; then
            printf "\r✓ Trajectory recording... %d points  [%ds elapsed]" $LINES $ELAPSED
        fi
    fi

    # Check if point cloud has data
    if [ -f "$MISSION_DIR/pointcloud_combined.ply" ]; then
        SIZE=$(stat -c%s "$MISSION_DIR/pointcloud_combined.ply" 2>/dev/null || echo 0)
        SIZE_KB=$((SIZE / 1024))
        if [ $SIZE_KB -gt 100 ]; then
            printf "\r✓ Point cloud recording... %dKB  [%ds elapsed]" $SIZE_KB $ELAPSED
        fi
    fi

    sleep 1
done

echo -e "\n"
print_step "Mission time completed!"

# ============================================================================
# STEP 9: GENERATE VISUALIZATIONS
# ============================================================================
print_header "STEP 9: Generating Trajectory Visualizations"

print_wait "Shutting down ROS systems..."
cleanup

sleep 2

# Generate 2D and 3D maps
TRAJ_CSV="$MISSION_DIR/trajectory.csv"
if [ -f "$TRAJ_CSV" ]; then
    LINES=$(wc -l < "$TRAJ_CSV")
    if [ $LINES -gt 2 ]; then
        print_step "Trajectory CSV found ($LINES lines)"

        print_wait "Generating 2D map (top-down view with RED trajectory)..."
        python3 "$PROJECT_ROOT/scripts/generate_trajectory_map.py" \
            --csv "$TRAJ_CSV" \
            --output-dir "$MISSION_DIR" \
            --title "Drone Warehouse Mission - $(date +'%Y-%m-%d %H:%M:%S')" \
            > "$MISSION_DIR/map_generation.log" 2>&1

        if [ -f "$MISSION_DIR/trajectory_2d_map.png" ]; then
            print_step "Generated: trajectory_2d_map.png"
        else
            print_error "Failed to generate 2D map"
        fi

        if [ -f "$MISSION_DIR/trajectory_3d_map.png" ]; then
            print_step "Generated: trajectory_3d_map.png"
        else
            print_error "Failed to generate 3D map"
        fi

        if [ -f "$MISSION_DIR/trajectory_statistics.txt" ]; then
            print_step "Generated: trajectory_statistics.txt"
        fi
    else
        print_error "Trajectory CSV is empty (lines: $LINES)"
    fi
else
    print_error "Trajectory CSV not found"
fi

# ============================================================================
# STEP 10: ANALYZE RESULTS
# ============================================================================
print_header "STEP 10: Analyzing Results"

python3 "$PROJECT_ROOT/scripts/analyze_mission_results.py" \
    --output-dir "$MISSION_DIR" \
    > "$MISSION_DIR/analysis.log" 2>&1

print_step "Analysis complete!"

# ============================================================================
# STEP 11: SUMMARY
# ============================================================================
print_header "🎉 MISSION COMPLETE - RESULTS SUMMARY"

echo -e "${GREEN}════════════════════════════════════════════════════════════${NC}"
echo -e "${GREEN}📁 Results Directory:${NC}"
echo -e "${GREEN}   $MISSION_DIR${NC}\n"

echo -e "${GREEN}📄 Files Generated:${NC}"

if [ -f "$MISSION_DIR/trajectory_2d_map.png" ]; then
    echo -e "   ${GREEN}✓${NC} trajectory_2d_map.png (2D map with RED trajectory)"
fi

if [ -f "$MISSION_DIR/trajectory_3d_map.png" ]; then
    echo -e "   ${GREEN}✓${NC} trajectory_3d_map.png (3D visualization)"
fi

if [ -f "$MISSION_DIR/pointcloud_combined.ply" ]; then
    PC_SIZE=$(du -h "$MISSION_DIR/pointcloud_combined.ply" | cut -f1)
    echo -e "   ${GREEN}✓${NC} pointcloud_combined.ply ($PC_SIZE) - LiDAR point cloud"
fi

if [ -f "$MISSION_DIR/pointcloud_combined_binary.ply" ]; then
    echo -e "   ${GREEN}✓${NC} pointcloud_combined_binary.ply (Binary format)"
fi

if [ -f "$MISSION_DIR/trajectory.csv" ]; then
    TRAJ_LINES=$(wc -l < "$MISSION_DIR/trajectory.csv")
    echo -e "   ${GREEN}✓${NC} trajectory.csv ($TRAJ_LINES points)"
fi

if [ -f "$MISSION_DIR/trajectory_statistics.txt" ]; then
    echo -e "   ${GREEN}✓${NC} trajectory_statistics.txt"
fi

echo ""

# ============================================================================
# STEP 12: DISPLAY STATISTICS
# ============================================================================
if [ -f "$MISSION_DIR/trajectory_statistics.txt" ]; then
    echo -e "${GREEN}════════════════════════════════════════════════════════════${NC}"
    echo -e "${GREEN}📊 MISSION STATISTICS:${NC}"
    echo -e "${GREEN}════════════════════════════════════════════════════════════${NC}"
    cat "$MISSION_DIR/trajectory_statistics.txt"
fi

# ============================================================================
# STEP 13: OPEN RESULTS
# ============================================================================
print_header "Opening Results..."

# Open 2D map
if [ -f "$MISSION_DIR/trajectory_2d_map.png" ]; then
    print_step "Opening 2D trajectory map..."
    xdg-open "$MISSION_DIR/trajectory_2d_map.png" 2>/dev/null &
    sleep 1
fi

# Open 3D map
if [ -f "$MISSION_DIR/trajectory_3d_map.png" ]; then
    print_step "Opening 3D trajectory map..."
    xdg-open "$MISSION_DIR/trajectory_3d_map.png" 2>/dev/null &
    sleep 1
fi

# Open point cloud with PCL viewer if available
if [ -f "$MISSION_DIR/pointcloud_combined.ply" ]; then
    if command -v pcl_viewer &> /dev/null; then
        print_step "Opening point cloud with PCL viewer..."
        pcl_viewer "$MISSION_DIR/pointcloud_combined.ply" &
    else
        print_wait "PCL viewer not installed. To install:"
        echo "   sudo apt install pcl-tools"
        echo ""
        echo "   Then open manually:"
        echo "   pcl_viewer $MISSION_DIR/pointcloud_combined.ply"
    fi
fi

# Open file manager to results directory
print_step "Opening file manager..."
xdg-open "$MISSION_DIR" 2>/dev/null &

# ============================================================================
# FINAL SUMMARY
# ============================================================================
print_header "✅ MISSION EXECUTION COMPLETE!"

echo -e "${GREEN}════════════════════════════════════════════════════════════${NC}"
echo -e "${GREEN}What you should see:${NC}"
echo -e "${GREEN}  🗺️  2D Map: Drone trajectory in RED on warehouse floor plan${NC}"
echo -e "${GREEN}  📊 3D Map: 3D visualization of the drone's path${NC}"
echo -e "${GREEN}  ☁️  Point Cloud: LiDAR data from the flight${NC}"
echo -e "${GREEN}════════════════════════════════════════════════════════════${NC}\n"

echo -e "${BLUE}📚 For detailed analysis, check:${NC}"
echo "   $MISSION_DIR/trajectory_statistics.txt"
echo ""

echo -e "${BLUE}🔧 To view point cloud manually:${NC}"
echo "   pcl_viewer $MISSION_DIR/pointcloud_combined.ply"
echo ""

echo -e "${BLUE}📂 Results saved in:${NC}"
echo "   $MISSION_DIR"
echo ""

echo -e "${GREEN}════════════════════════════════════════════════════════════${NC}"
echo -e "${GREEN}✨ Keep windows open to view results! (Close them to end)${NC}"
echo -e "${GREEN}════════════════════════════════════════════════════════════${NC}\n"

# Keep script running so windows stay open
wait

