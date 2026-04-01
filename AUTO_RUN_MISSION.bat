@echo off
REM ═══════════════════════════════════════════════════════════════════════════
REM FULLY AUTOMATED DRONE MISSION LAUNCHER
REM Simply double-click this file to run the complete mission
REM No manual steps required - everything is automatic!
REM ═══════════════════════════════════════════════════════════════════════════

setlocal enabledelayedexpansion

REM Colors don't work in cmd, but we can use clear messages
cls

echo.
echo ════════════════════════════════════════════════════════════════════════════
echo                  🚁 DRONE MISSION - FULLY AUTOMATED 🚁
echo ════════════════════════════════════════════════════════════════════════════
echo.
echo Starting automated mission...
echo.
echo This will:
echo  ✓ Launch Gazebo + PX4 simulator
echo  ✓ Initialize SLAM
echo  ✓ Record drone trajectory
echo  ✓ Record point cloud from LiDAR
echo  ✓ Execute navigation mission
echo  ✓ Generate 2D and 3D maps
echo  ✓ Open all results automatically
echo.
echo Expected duration: ~4 minutes
echo.
echo ════════════════════════════════════════════════════════════════════════════
echo.

REM Get the script directory
set "SCRIPT_DIR=%~dp0"

REM Run PowerShell script with proper execution policy
powershell -NoProfile -ExecutionPolicy Bypass -File "%SCRIPT_DIR%RUN_MISSION_FULLY_AUTOMATED.ps1"

REM Pause to show final message
echo.
echo ════════════════════════════════════════════════════════════════════════════
echo Mission execution completed! Results should be opening now...
echo ════════════════════════════════════════════════════════════════════════════
echo.

pause
