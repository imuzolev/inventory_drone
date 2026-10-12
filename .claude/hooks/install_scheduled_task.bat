@echo off
REM Register a Windows Task Scheduler job for the daily Obsidian rollup at 23:30.
REM Run this file from Windows (double-click or cmd) — not from Git Bash.
schtasks /Create /TN "DroneObsidianDailyRollup" /TR "C:\CORTEXIS\Drone_new_method\.claude\hooks\run_daily_rollup.bat" /SC DAILY /ST 23:30 /F
echo.
echo Exit code: %ERRORLEVEL%
pause
