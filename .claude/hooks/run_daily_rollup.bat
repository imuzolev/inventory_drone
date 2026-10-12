@echo off
py -3 "%~dp0obsidian_daily_rollup.py" >> "%~dp0daily_rollup.log" 2>&1
