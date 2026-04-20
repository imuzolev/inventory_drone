#!/usr/bin/env bash
# Stop any running UE Editor / Blocks -game / AirSim trace server.
set -euo pipefail

powershell -NoProfile -Command "Get-Process | Where-Object { \$_.Name -match 'UnrealEditor|BlocksEditor|UnrealTraceServer|CrashReportClient' } | ForEach-Object { Write-Host \"killing \$(\$_.Name) pid=\$(\$_.Id)\"; Stop-Process -Id \$_.Id -Force -ErrorAction SilentlyContinue }" 2>&1 || true

sleep 1

REMAINING=$(powershell -NoProfile -Command "@(Get-Process | Where-Object { \$_.Name -match 'UnrealEditor|BlocksEditor' }).Count" 2>/dev/null || echo "0")
echo "[stop] remaining UE processes: ${REMAINING}"
