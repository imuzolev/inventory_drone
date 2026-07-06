#!/usr/bin/env bash
# Launch Blocks.uproject in standalone -game mode (no Editor UI, no Play click).
# AirSim plugin initializes identically to PIE; Python API lives on TCP 41451.
#
# Works from BOTH git-bash (Windows) and WSL: UE runs on the Windows side via
# PowerShell Start-Process, filesystem checks use the environment-native view
# of the same paths. (The old nohup-exec variant silently required git-bash;
# the WSL autostart path in ue5_present.sh hit "UE not found".)
#
# Usage:  bash ue5/scripts/ue5_launch_game.sh [map]
#         map defaults to factory. Runs detached; logs to ue5/logs/ue5_game.log.
# Stop:   bash ue5/scripts/ue5_stop.sh

set -euo pipefail

MAP="${1:-factory}"
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
UPROJECT="${ROOT}/ue5/Blocks/Blocks.uproject"
SETTINGS="${ROOT}/ue5/Blocks/settings.json"
LOGDIR="${ROOT}/ue5/logs"
LOG="${LOGDIR}/ue5_game.log"

# Environment detection: WSL needs powershell.exe (interop) and /mnt/c/...
# filesystem paths; git-bash has powershell in PATH and understands C:/...
if [ -n "${WSL_DISTRO_NAME:-}" ] || grep -qi microsoft /proc/version 2>/dev/null; then
    PS="powershell.exe"
    UE_FS="/mnt/c/Program Files/Epic Games/UE_5.2/Engine/Binaries/Win64/UnrealEditor.exe"
else
    PS="powershell"
    UE_FS="C:/Program Files/Epic Games/UE_5.2/Engine/Binaries/Win64/UnrealEditor.exe"
fi
UE_WIN="C:\\Program Files\\Epic Games\\UE_5.2\\Engine\\Binaries\\Win64\\UnrealEditor.exe"

# Convert repo paths to Windows-style for UE cmdline args (UE.exe runs on
# the Windows side, so /mnt/c/... and /c/... are not understood there).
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
LOG_WIN="$(to_win "${LOG}")"

mkdir -p "${LOGDIR}"

if [ ! -f "${UE_FS}" ]; then echo "ERR: UE not found at ${UE_FS}" >&2; exit 2; fi
if [ ! -f "${UPROJECT}" ]; then echo "ERR: uproject not found at ${UPROJECT}" >&2; exit 2; fi
if [ ! -f "${SETTINGS}" ]; then echo "ERR: settings.json not found at ${SETTINGS}" >&2; exit 2; fi

# Kill any prior editor/game to avoid port 41451 conflict
"$PS" -NoProfile -Command "Get-Process | Where-Object { \$_.Name -match 'UnrealEditor|BlocksEditor|UnrealTraceServer' } | Stop-Process -Force -ErrorAction SilentlyContinue" >/dev/null 2>&1 || true
sleep 2

echo "[launcher] starting UE -game  map=${MAP}  settings=${SETTINGS_WIN}  log=${LOG}"
# -game                 : standalone game mode (no Editor UI)
# -settings=<path>      : force AirSim settings path (Cosys-AirSim: SimHUD::getSettingsTextFromCommandLine)
#                         this is the only loader that doesn't break on non-ASCII Documents path.
# -windowed -ResX/Y     : small visible window (nullrhi breaks sensors)
# -nosplash -nosound    : quiet startup
# stdout → ue5_game.log : AirSim plugin prints its MAVLink state there
PID="$("$PS" -NoProfile -Command "
  \$p = Start-Process -FilePath '${UE_WIN}' -PassThru \`
    -RedirectStandardOutput '${LOG_WIN}' \`
    -RedirectStandardError '${LOG_WIN}.err' \`
    -ArgumentList @(
      '\"${UPROJECT_WIN}\"', '${MAP}',
      '-settings=\"${SETTINGS_WIN}\"',
      '-game', '-windowed', '-ResX=960', '-ResY=540',
      '-nosplash', '-nosound'
    );
  Write-Output \$p.Id
" | tr -d '\r')"
echo "[launcher] UE pid=${PID}"
echo "${PID}" > "${LOGDIR}/ue5_game.pid"

# Poll AirSim API port until ready (max 180s)
echo "[launcher] waiting for AirSim API on 127.0.0.1:41451 ..."
for i in $(seq 1 180); do
    if "$PS" -NoProfile -Command "try { \$c = New-Object System.Net.Sockets.TcpClient; \$c.Connect('127.0.0.1', 41451); \$c.Close(); exit 0 } catch { exit 1 }" >/dev/null 2>&1; then
        echo "[launcher] READY after ${i}s"
        exit 0
    fi
    sleep 1
done

echo "[launcher] TIMEOUT — AirSim API not ready in 180s. Last 30 log lines:" >&2
tail -n 30 "${LOG}" >&2 || true
exit 1
