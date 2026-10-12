@echo off
py -3 "%~dp0obsidian_weekly_rollup.py" >> "%~dp0weekly_rollup.log" 2>&1
