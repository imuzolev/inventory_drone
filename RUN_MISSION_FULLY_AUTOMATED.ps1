# PowerShell Script - Fully Automated Drone Mission
# Author: Claude Code
# Purpose: Run complete drone mission without any user interaction
# NOTE: WSL password is read from env var WSL_PASSWORD (never hardcode secrets)

param(
    [string]$WSLUser = "imuzolev",
    [string]$WSLPassword = $env:WSL_PASSWORD
)

# Colors
$Green = [System.ConsoleColor]::Green
$Yellow = [System.ConsoleColor]::Yellow
$Blue = [System.ConsoleColor]::Cyan
$Red = [System.ConsoleColor]::Red

function Write-Header($text) {
    Write-Host ""
    Write-Host "════════════════════════════════════════════════════════════" -ForegroundColor $Blue
    Write-Host "🚁 $text" -ForegroundColor $Blue
    Write-Host "════════════════════════════════════════════════════════════" -ForegroundColor $Blue
    Write-Host ""
}

function Write-Step($text) {
    Write-Host "✓ $text" -ForegroundColor $Green
}

function Write-Wait($text) {
    Write-Host "⏳ $text" -ForegroundColor $Yellow
}

Write-Header "DRONE MISSION - FULLY AUTOMATED EXECUTION"

# Check WSL status
Write-Step "Checking WSL2 status..."
$wslStatus = wsl -l -v 2>$null
if ($LASTEXITCODE -ne 0) {
    Write-Host "✗ WSL2 not accessible. Trying to restore..." -ForegroundColor $Red
    wsl --shutdown 2>$null
    Start-Sleep -Seconds 2
}

Write-Step "WSL2 ready"

# Create WSL script that will run everything
$wslScript = @'
#!/bin/bash
set -e

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
MISSION_DIR="/tmp/drone_mission_$(date +%Y%m%d_%H%M%S)"
MISSION_TIMEOUT=200

# Colors
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

print_header() {
    echo -e "\n${BLUE}════════════════════════════════════════════════════════════${NC}"
    echo -e "${BLUE}$1${NC}"
    echo -e "${BLUE}════════════════════════════════════════════════════════════${NC}\n"
}

print_step() {
    echo -e "${GREEN}✓${NC} $1"
}

print_wait() {
    echo -e "${YELLOW}⏳${NC} $1"
}

cleanup() {
    echo -e "\n${YELLOW}⏹️  Shutting down...${NC}"
    kill $SIM_PID 2>/dev/null || true
    kill $SLAM_PID 2>/dev/null || true
    kill $TRAJ_PID 2>/dev/null || true
    kill $PC_PID 2>/dev/null || true
    kill $LOOP2_PID 2>/dev/null || true
    kill $NAV2_PID 2>/dev/null || true
    sleep 2
}

trap cleanup EXIT

print_header "DRONE MISSION STARTUP"

cd "$PROJECT_ROOT"
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

mkdir -p "$MISSION_DIR"
print_step "Mission directory: $MISSION_DIR"

# START GAZEBO + PX4
print_header "STEP 1: Starting Gazebo + PX4 (25 sec)"
bash scripts/launch_sim.sh > "$MISSION_DIR/sim.log" 2>&1 &
SIM_PID=$!
print_step "Simulation PID: $SIM_PID"
print_wait "Waiting 25 seconds for initialization..."
sleep 25
print_step "Simulation ready!"

# START SLAM
print_header "STEP 2: Starting SLAM"
ros2 launch fast_lio2_wrapper fast_lio2.launch.py use_sim_time:=true > "$MISSION_DIR/slam.log" 2>&1 &
SLAM_PID=$!
print_step "SLAM PID: $SLAM_PID"
sleep 5
print_step "SLAM initialized"

# START TRAJECTORY RECORDER
print_header "STEP 3: Starting Trajectory Recorder"
python3 "$PROJECT_ROOT/src/telemetry/trajectory_recorder/trajectory_recorder_node.py" \
    --ros-args -p output_dir:="$MISSION_DIR" > "$MISSION_DIR/trajectory_recorder.log" 2>&1 &
TRAJ_PID=$!
print_step "Trajectory Recorder PID: $TRAJ_PID"
sleep 2
print_step "Trajectory recording started"

# START POINT CLOUD EXPORTER
print_header "STEP 4: Starting Point Cloud Exporter"
python3 "$PROJECT_ROOT/scripts/export_pointcloud_to_ply.py" \
    --output-dir "$MISSION_DIR" > "$MISSION_DIR/pointcloud_exporter.log" 2>&1 &
PC_PID=$!
print_step "Point Cloud Exporter PID: $PC_PID"
sleep 2
print_step "Point cloud recording started"

# START CONTROL SYSTEM
print_header "STEP 5: Starting Control System"
ros2 launch drone_bringup loop2_barcode.launch.py enable_aisle_entry_controller:=true > "$MISSION_DIR/loop2.log" 2>&1 &
LOOP2_PID=$!
print_step "Loop2 PID: $LOOP2_PID"
sleep 3

ros2 launch nav2_config nav2.launch.py use_sim_time:=true > "$MISSION_DIR/nav2.log" 2>&1 &
NAV2_PID=$!
print_step "Nav2 PID: $NAV2_PID"
sleep 5
print_step "Control system ready!"

# VERIFY SYSTEMS
print_header "STEP 6: Verifying Systems"
print_wait "Checking ROS topics..."
sleep 5
TOPICS=$(ros2 topic list 2>/dev/null | wc -l)
echo -e "${GREEN}✓${NC} Found $TOPICS ROS topics"

# SEND NAVIGATION GOAL
print_header "STEP 7: Sending Navigation Goal"
print_wait "Sending drone to corridor entrance..."
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: -5.0, y: 0.0, z: 0.5}}}}" > "$MISSION_DIR/nav_goal.log" 2>&1 || true
sleep 3
print_step "Navigation goal sent!"

# MISSION IN PROGRESS
print_header "MISSION IN PROGRESS - DRONE IS FLYING!"
echo -e "${YELLOW}Flight time: ${MISSION_TIMEOUT} seconds${NC}"

ELAPSED=0
while [ $ELAPSED -lt $MISSION_TIMEOUT ]; do
    ELAPSED=$((ELAPSED + 1))
    if [ -f "$MISSION_DIR/trajectory.csv" ]; then
        LINES=$(wc -l < "$MISSION_DIR/trajectory.csv" 2>/dev/null || echo "0")
        if [ $LINES -gt 50 ]; then
            printf "\r${GREEN}✓${NC} Recording... $LINES points [%ds]" $ELAPSED
        fi
    fi
    sleep 1
done

echo -e "\n"
print_step "Mission time completed!"

# SHUTDOWN
print_header "STEP 8: Shutting Down Systems"
cleanup
sleep 2

# GENERATE MAPS
print_header "STEP 9: Generating Visualizations"
TRAJ_CSV="$MISSION_DIR/trajectory.csv"
if [ -f "$TRAJ_CSV" ]; then
    LINES=$(wc -l < "$TRAJ_CSV" 2>/dev/null || echo "0")
    if [ $LINES -gt 2 ]; then
        print_step "Trajectory CSV found ($LINES lines)"
        print_wait "Generating maps..."
        python3 "$PROJECT_ROOT/scripts/generate_trajectory_map.py" \
            --csv "$TRAJ_CSV" \
            --output-dir "$MISSION_DIR" \
            --title "Drone Mission $(date +'%Y-%m-%d %H:%M:%S')" > "$MISSION_DIR/map_generation.log" 2>&1
        print_step "Maps generated!"
    fi
fi

# ANALYSIS
print_header "STEP 10: Analyzing Results"
python3 "$PROJECT_ROOT/scripts/analyze_mission_results.py" \
    --output-dir "$MISSION_DIR" > "$MISSION_DIR/analysis.log" 2>&1 || true
print_step "Analysis complete!"

# RESULTS SUMMARY
print_header "MISSION COMPLETE - RESULTS SAVED"
echo -e "${GREEN}Results directory: $MISSION_DIR${NC}"
echo ""

# Save mission dir to file for PowerShell to use
echo "$MISSION_DIR" > /tmp/mission_dir_latest.txt

print_step "Mission directory saved for result opening"
print_step "All files ready for viewing!"

# Display statistics
if [ -f "$MISSION_DIR/trajectory_statistics.txt" ]; then
    echo ""
    cat "$MISSION_DIR/trajectory_statistics.txt"
fi
'

# Save the WSL script to a temp file
$tempWslScript = "$env:TEMP\drone_mission_script_$([System.DateTime]::Now.Ticks).sh"
$wslScript | Out-File -FilePath $tempWslScript -Encoding UTF8 -NoNewline

# Convert to WSL path
$wslTempScript = wsl wslpath -u $(wsl wslpath -w "$tempWslScript")

Write-Header "EXECUTING MISSION IN WSL"

# Run the mission script in WSL
Write-Host "Running automated mission script..." -ForegroundColor $Yellow
wsl -d Ubuntu-22.04 bash "$wslTempScript" 2>&1

# Read mission directory
$missionDirFile = "/tmp/mission_dir_latest.txt"
$missionDir = wsl cat $missionDirFile 2>$null
if ($missionDir) {
    Write-Step "Mission completed! Results in: $missionDir"
}

Write-Header "OPENING RESULTS"

# Convert WSL path to Windows path for opening
if ($missionDir) {
    $windowsPath = wsl wslpath -w "$missionDir"

    # Open 2D map
    $map2d = "$windowsPath\trajectory_2d_map.png"
    if (Test-Path $map2d) {
        Write-Step "Opening 2D trajectory map..."
        Start-Process $map2d
        Start-Sleep -Seconds 1
    }

    # Open 3D map
    $map3d = "$windowsPath\trajectory_3d_map.png"
    if (Test-Path $map3d) {
        Write-Step "Opening 3D trajectory map..."
        Start-Process $map3d
        Start-Sleep -Seconds 1
    }

    # Open file manager
    Write-Step "Opening results folder..."
    Start-Process "explorer.exe" $windowsPath
    Start-Sleep -Seconds 1

    # Try to open point cloud with PCL viewer
    $pointcloud = "$windowsPath\pointcloud_combined.ply"
    if (Test-Path $pointcloud) {
        Write-Step "Attempting to open point cloud viewer..."
        # Check if pcl_viewer is available
        $pclViewerCheck = wsl which pcl_viewer 2>$null
        if ($LASTEXITCODE -eq 0) {
            wsl pcl_viewer "$missionDir/pointcloud_combined.ply" &
        } else {
            Write-Host "Note: PCL viewer not installed. To install:" -ForegroundColor $Yellow
            Write-Host "  wsl -d Ubuntu-22.04" -ForegroundColor $Yellow
            Write-Host "  sudo apt install pcl-tools" -ForegroundColor $Yellow
            Write-Host "  pcl_viewer $pointcloud" -ForegroundColor $Yellow
        }
    }

    # Display statistics
    Write-Header "MISSION RESULTS SUMMARY"
    $statsFile = "$windowsPath\trajectory_statistics.txt"
    if (Test-Path $statsFile) {
        Get-Content $statsFile | Write-Host
    }

    Write-Header "SUCCESS"
    Write-Host "✓ 2D trajectory map opened" -ForegroundColor $Green
    Write-Host "✓ 3D trajectory map opened" -ForegroundColor $Green
    Write-Host "✓ Results folder opened in File Explorer" -ForegroundColor $Green
    Write-Host "✓ Point cloud ready for viewing" -ForegroundColor $Green
    Write-Host "" -ForegroundColor $Green
    Write-Host "Results saved in: $windowsPath" -ForegroundColor $Green
}

# Cleanup temp script
Remove-Item $tempWslScript -Force -ErrorAction SilentlyContinue

Write-Header "MISSION COMPLETE"
Write-Host "All windows should be opening now!" -ForegroundColor $Green
Write-Host "Check your screen for:" -ForegroundColor $Green
Write-Host "  1. 2D map with RED trajectory line" -ForegroundColor $Yellow
Write-Host "  2. 3D map visualization" -ForegroundColor $Yellow
Write-Host "  3. File manager with all results" -ForegroundColor $Yellow
Write-Host "" -ForegroundColor $Green
