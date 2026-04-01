@echo off
REM Windows Batch Script to Run Full Drone Mission with Trajectory Recording
REM Opens WSL2 Ubuntu terminal and executes the mission script

echo.
echo ╔════════════════════════════════════════════════════════════╗
echo ║        🚁 DRONE FULL MISSION WITH TRAJECTORY RECORDING      ║
echo ║                   Opening WSL2 Ubuntu...                   ║
echo ╚════════════════════════════════════════════════════════════╝
echo.

REM Open WSL2 terminal and run the mission script
wsl -d Ubuntu-22.04 bash -c "cd /mnt/c/CORTEXIS/Drone_new_method && bash run_full_mission_automated.sh"

echo.
echo ╔════════════════════════════════════════════════════════════╗
echo ║                    🎉 Mission Complete!                    ║
echo ║         Results should open automatically below...         ║
echo ╚════════════════════════════════════════════════════════════╝
echo.

pause
