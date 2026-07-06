#!/usr/bin/env bash
# Stop any running UE Editor / Blocks -game / AirSim trace server.
# Works from git-bash and WSL (powershell.exe interop).
set -euo pipefail

if [ -n "${WSL_DISTRO_NAME:-}" ] || grep -qi microsoft /proc/version 2>/dev/null; then
    PS="powershell.exe"
else
    PS="powershell"
fi

"$PS" -NoProfile -Command "Get-Process | Where-Object { \$_.Name -match 'UnrealEditor|BlocksEditor|UnrealTraceServer|CrashReportClient' } | ForEach-Object { Write-Host \"killing \$(\$_.Name) pid=\$(\$_.Id)\"; Stop-Process -Id \$_.Id -Force -ErrorAction SilentlyContinue }" 2>&1 || true

sleep 1

REMAINING=$("$PS" -NoProfile -Command "@(Get-Process | Where-Object { \$_.Name -match 'UnrealEditor|BlocksEditor' }).Count" 2>/dev/null | tr -d '\r' || echo "0")
echo "[stop] remaining UE processes: ${REMAINING}"
