#!/usr/bin/env bash
# Launch Blocks.uproject in standalone -game mode (no Editor UI, no Play click).
# AirSim plugin initializes identically to PIE; Python API lives on TCP 41451.
#
# Usage:  bash ue5/scripts/ue5_launch_game.sh [map]
#         map defaults to BlocksMap. Runs detached; logs to ue5/logs/ue5_game.log.
# Stop:   bash ue5/scripts/ue5_stop.sh

set -euo pipefail

MAP="${1:-factory}"
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
UE="C:/Program Files/Epic Games/UE_5.2/Engine/Binaries/Win64/UnrealEditor.exe"
UPROJECT="${ROOT}/ue5/Blocks/Blocks.uproject"
SETTINGS="${ROOT}/ue5/Blocks/settings.json"
LOGDIR="${ROOT}/ue5/logs"
LOG="${LOGDIR}/ue5_game.log"

# Convert to Windows-style paths for UE cmdline args. Works from git-bash
# (cygpath) and from WSL (wslpath); falls back to the raw path otherwise.
# UE.exe runs on the Windows side, so /mnt/c/... (WSL) is not understood.
to_win() {
    if command -v cygpath >/dev/null 2>&1; then
        cygpath -w "$1"
    elif command -v wslpath >/dev/null 2>&1; then
        wslpath -w "$1"
    else
        printf '%s' "$1"
    fi
}
SETTINGS_WIN="$(to_win "${SETTINGS}")"
UPROJECT_WIN="$(to_win "${UPROJECT}")"

mkdir -p "${LOGDIR}"

if [ ! -f "${UE}" ]; then echo "ERR: UE not found at ${UE}" >&2; exit 2; fi
if [ ! -f "${UPROJECT}" ]; then echo "ERR: uproject not found at ${UPROJECT}" >&2; exit 2; fi
if [ ! -f "${SETTINGS}" ]; then echo "ERR: settings.json not found at ${SETTINGS}" >&2; exit 2; fi

# Kill any prior editor/game to avoid port 41451 conflict
powershell -NoProfile -Command "Get-Process | Where-Object { \$_.Name -match 'UnrealEditor|BlocksEditor|UnrealTraceServer' } | Stop-Process -Force -ErrorAction SilentlyContinue" >/dev/null 2>&1 || true
sleep 2

echo "[launcher] starting UE -game  map=${MAP}  settings=${SETTINGS_WIN}  log=${LOG}"
# -game                 : standalone game mode (no Editor UI)
# -settings=<path>      : force AirSim settings path (Cosys-AirSim: SimHUD::getSettingsTextFromCommandLine)
#                         this is the only loader that doesn't break on non-ASCII Documents path.
# -windowed -ResX/Y     : small visible window (nullrhi breaks sensors)
# -nosplash -nosound    : quiet startup
nohup "${UE}" "${UPROJECT_WIN}" "${MAP}" \
    "-settings=${SETTINGS_WIN}" \
    -game -windowed -ResX=960 -ResY=540 \
    -nosplash -nosound \
    >"${LOG}" 2>&1 &
PID=$!
echo "[launcher] UE pid=${PID}"
echo "${PID}" > "${LOGDIR}/ue5_game.pid"

# Poll AirSim API port until ready (max 120s)
echo "[launcher] waiting for AirSim API on 127.0.0.1:41451 ..."
for i in $(seq 1 120); do
    if powershell -NoProfile -Command "try { \$c = New-Object System.Net.Sockets.TcpClient; \$c.Connect('127.0.0.1', 41451); \$c.Close(); exit 0 } catch { exit 1 }" >/dev/null 2>&1; then
        echo "[launcher] READY after ${i}s"
        exit 0
    fi
    sleep 1
done

echo "[launcher] TIMEOUT — AirSim API not ready in 120s. Last 30 log lines:" >&2
tail -n 30 "${LOG}" >&2 || true
exit 1
