#!/bin/bash
#
# Full Trajectory Recording and Visualization Script
# Records drone trajectory, point clouds, and generates maps
#

set -e

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
OUTPUT_DIR="${OUTPUT_DIR:-/tmp/drone_mission_$(date +%Y%m%d_%H%M%S)}"

# Colors
GREEN='\033[0;32m'
BLUE='\033[0;34m'
YELLOW='\033[1;33m'
NC='\033[0m'

echo -e "${BLUE}════════════════════════════════════════════════════════════${NC}"
echo -e "${BLUE}🚁 DRONE TRAJECTORY RECORDING AND VISUALIZATION${NC}"
echo -e "${BLUE}════════════════════════════════════════════════════════════${NC}\n"

# Setup ROS environment
cd "$PROJECT_ROOT"
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

mkdir -p "$OUTPUT_DIR"
echo -e "${GREEN}✓ Output directory: $OUTPUT_DIR${NC}\n"

# Launch simulation
echo -e "${BLUE}[1/5] Starting Gazebo + PX4 simulation...${NC}"
bash scripts/launch_sim.sh > "$OUTPUT_DIR/sim.log" 2>&1 &
SIM_PID=$!
sleep 25
echo -e "${GREEN}✓ Simulation running (PID: $SIM_PID)${NC}\n"

# Start SLAM
echo -e "${BLUE}[2/5] Starting SLAM (FAST-LIO2)...${NC}"
ros2 launch fast_lio2_wrapper fast_lio2.launch.py use_sim_time:=true > "$OUTPUT_DIR/slam.log" 2>&1 &
SLAM_PID=$!
sleep 5
echo -e "${GREEN}✓ SLAM running (PID: $SLAM_PID)${NC}\n"

# Start trajectory recorder
echo -e "${BLUE}[3/5] Starting Trajectory Recorder...${NC}"
python3 "$PROJECT_ROOT/src/telemetry/trajectory_recorder/trajectory_recorder_node.py" \
  --ros-args -p output_dir:="$OUTPUT_DIR" > "$OUTPUT_DIR/trajectory_recorder.log" 2>&1 &
TRAJ_PID=$!
sleep 2
echo -e "${GREEN}✓ Trajectory Recorder running (PID: $TRAJ_PID)${NC}\n"

# Start point cloud exporter
echo -e "${BLUE}[4/5] Starting Point Cloud Exporter...${NC}"
python3 "$PROJECT_ROOT/scripts/export_pointcloud_to_ply.py" \
  --output-dir "$OUTPUT_DIR" > "$OUTPUT_DIR/pointcloud_exporter.log" 2>&1 &
PC_PID=$!
sleep 2
echo -e "${GREEN}✓ Point Cloud Exporter running (PID: $PC_PID)${NC}\n"

# Start control system
echo -e "${BLUE}[5/5] Starting Control System (Loop2 + Nav2)...${NC}"
ros2 launch drone_bringup loop2_barcode.launch.py enable_aisle_entry_controller:=true \
  > "$OUTPUT_DIR/loop2.log" 2>&1 &
LOOP2_PID=$!
sleep 5
echo -e "${GREEN}✓ Control system running (PID: $LOOP2_PID)${NC}\n"

echo -e "${BLUE}════════════════════════════════════════════════════════════${NC}"
echo -e "${YELLOW}MISSION IN PROGRESS${NC}"
echo -e "${BLUE}════════════════════════════════════════════════════════════${NC}\n"

echo "Waiting for mission to complete (you can send Nav2 goals now)..."
echo ""
echo "To send navigation goal:"
echo "  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \\"
echo "    \"{pose: {header: {frame_id: map}, pose: {position: {x: -5.0, y: 0.0, z: 0.5}}}}\""
echo ""
echo "Press Ctrl+C when mission is complete..."
echo ""

# Wait for user to complete mission
trap 'INTERRUPTED=true' SIGINT
INTERRUPTED=false

while [ "$INTERRUPTED" = false ]; do
    sleep 1
done

echo -e "\n${YELLOW}⏹️  Stopping systems...${NC}\n"

# Gracefully shutdown
kill $SIM_PID $SLAM_PID $TRAJ_PID $PC_PID $LOOP2_PID 2>/dev/null || true
sleep 3

# Generate maps
echo -e "${BLUE}Generating trajectory visualizations...${NC}"

TRAJ_CSV="$OUTPUT_DIR/trajectory.csv"
if [ -f "$TRAJ_CSV" ]; then
    python3 "$PROJECT_ROOT/scripts/generate_trajectory_map.py" \
        --csv "$TRAJ_CSV" \
        --output-dir "$OUTPUT_DIR" \
        --title "Drone Trajectory - $(date +%Y-%m-%d\ %H:%M:%S)"
else
    echo -e "${YELLOW}⚠ trajectory.csv not found${NC}"
fi

# Summary
echo -e "\n${BLUE}════════════════════════════════════════════════════════════${NC}"
echo -e "${GREEN}✅ MISSION COMPLETE${NC}"
echo -e "${BLUE}════════════════════════════════════════════════════════════${NC}\n"

echo "📁 Results saved to: $OUTPUT_DIR"
echo ""
echo "Generated files:"
echo "  📊 trajectory_2d_map.png         - Top-down view with red path"
echo "  📊 trajectory_3d_map.png         - 3D trajectory visualization"
echo "  📊 trajectory_statistics.txt     - Detailed metrics"
echo "  📋 trajectory.csv                - Raw trajectory data"
echo "  ☁️  pointcloud_combined.ply      - All LiDAR points"
echo "  ☁️  pointcloud_combined_binary.ply - Binary format (smaller)"
echo ""
echo "Open images with:"
echo "  xdg-open $OUTPUT_DIR/trajectory_2d_map.png"
echo "  xdg-open $OUTPUT_DIR/trajectory_3d_map.png"
echo ""
echo "View point cloud with PCL viewer:"
echo "  pcl_viewer $OUTPUT_DIR/pointcloud_combined.ply"
echo ""

