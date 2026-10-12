#!/usr/bin/env bash
# ue5_kill_all.sh — полная симметричная зачистка UE5-стенда (обе стороны).
#
# Убивает ТОЛЬКО наши процессы (Drone_new_method UE5-контур), не трогая
# соседний Drone_Interceptor:
#   Windows: UnrealEditor / Blocks -game / CrashReporter / TraceServer /
#            ue5_viewer.py (по командной строке, не «все python»)
#   WSL:     tmux ue5_* (+legacy px4/ros), наш arducopter (PID-файл либо
#            instance-маркер -I 1), наш mavproxy (порт 5770/14560), legacy
#            PX4+MicroXRCEAgent, все ROS-ноды стека, ffmpeg записи.
#
# Паттерны сознательно узкие:
#   - НЕ 'arducopter' (тот же бинарь у interceptor) — только с '-I 1';
#   - НЕ 'mavproxy' — только с нашими портами;
#   - НЕ 'ros'/'slam' (05.07 pkill -f slam убил собственный bash).
#
# Usage: bash ue5/scripts/ue5_kill_all.sh [--wsl-side|--win-side]
#   без флагов — обе стороны (скрипт сам определяет, где запущен).
# Exit: 0 — чисто; 1 — остались выжившие (список в stdout).
set -uo pipefail

WSL_PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
SITL_PIDFILE="${WSL_PROJECT_ROOT}/ue5/logs/sitl_session/arducopter.pid"

IN_WSL=0
if [ -n "${WSL_DISTRO_NAME:-}" ] || grep -qi microsoft /proc/version 2>/dev/null; then
    IN_WSL=1
fi

MODE="${1:-both}"

# --- Windows side -----------------------------------------------------------
kill_windows() {
    local PS
    if [ "${IN_WSL}" -eq 1 ]; then PS="powershell.exe"; else PS="powershell"; fi

    "$PS" -NoProfile -Command "
        Get-Process | Where-Object { \$_.Name -match 'UnrealEditor|BlocksEditor|Blocks-Win64|UnrealTraceServer|CrashReportClient' } |
            ForEach-Object { Write-Host \"[win] killing \$(\$_.Name) pid=\$(\$_.Id)\"; Stop-Process -Id \$_.Id -Force -ErrorAction SilentlyContinue }
        Get-CimInstance Win32_Process -Filter \"Name like '%python%'\" -ErrorAction SilentlyContinue |
            Where-Object { \$_.CommandLine -match 'ue5_viewer\.py|servo_tcp2udp\.py' } |
            ForEach-Object { Write-Host \"[win] killing \$(\$_.ProcessId) (viewer/relay)\"; Stop-Process -Id \$_.ProcessId -Force -ErrorAction SilentlyContinue }
    " 2>&1 | tr -d '\r' || true
}

win_survivors() {
    local PS
    if [ "${IN_WSL}" -eq 1 ]; then PS="powershell.exe"; else PS="powershell"; fi
    "$PS" -NoProfile -Command "
        @(Get-Process | Where-Object { \$_.Name -match 'UnrealEditor|BlocksEditor|Blocks-Win64|UnrealTraceServer' }).Count
    " 2>/dev/null | tr -d '\r ' || echo 0
}

# --- WSL side ---------------------------------------------------------------
WSL_PATTERNS=(
    # legacy PX4-контур
    'px4_sitl_default/bin/px4'
    'MicroXRCEAgent'
    # наш ArduPilot instance (interceptor бегает без -I / instance 0)
    'arducopter.*-I *1'
    'arducopter.*--instance *1'
    'mavproxy.*5770'
    'mavproxy.*14560'
    'servo_udp2tcp'
    # ROS-ноды UE5-стека
    'airsim_node'
    'ue5_frame_adapter.py'
    'scan_altitude_gate.py'
    'ue5_known_map_view.py'
    'wall_clock_publisher.py'
    'viz_pusher.py'
    'pointcloud_to_laserscan'
    'pc2_to_scan'
    'scan_level_filter'
    'slam_toolbox'
    'presentation_viewer.py'
    'explore_mission.py'
    'goto_mission.py'
    'ue5_slam.launch.py'
    'ue5_bringup.launch.py'
    'static_transform_publisher'
    'map_saver_cli'
    'rviz2'
    # запись
    'ffmpeg.*recordings/'
)

kill_wsl() {
    # tmux: наши сессии + legacy имена времён Task 4/5
    for s in $(tmux ls -F '#S' 2>/dev/null | grep -E '^(ue5|px4$|ros$)' || true); do
        echo "[wsl] tmux kill-session ${s}"
        tmux kill-session -t "${s}" 2>/dev/null || true
    done

    # arducopter по PID-файлу (надёжнее паттерна)
    if [ -f "${SITL_PIDFILE}" ]; then
        local pid
        pid="$(cat "${SITL_PIDFILE}" 2>/dev/null || true)"
        if [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null; then
            echo "[wsl] killing arducopter pid=${pid} (pidfile)"
            kill -9 "${pid}" 2>/dev/null || true
        fi
        rm -f "${SITL_PIDFILE}"
    fi

    local pat
    for pat in "${WSL_PATTERNS[@]}"; do
        if pgrep -f "${pat}" >/dev/null 2>&1; then
            echo "[wsl] pkill -9 -f '${pat}'"
            pkill -9 -f "${pat}" 2>/dev/null || true
        fi
    done
}

wsl_survivors() {
    local pat out=""
    for pat in "${WSL_PATTERNS[@]}"; do
        if pgrep -af "${pat}" 2>/dev/null | grep -v 'ue5_kill_all'; then
            out="yes"
        fi
    done
    tmux ls 2>/dev/null | grep -E '^(ue5|px4:|ros:)' && out="yes"
    [ -z "${out}" ]
}

# --- dispatch ----------------------------------------------------------------
RC=0

if [ "${MODE}" != "--wsl-side" ]; then
    kill_windows
fi

if [ "${MODE}" != "--win-side" ]; then
    if [ "${IN_WSL}" -eq 1 ]; then
        kill_wsl
        sleep 1
        if ! wsl_survivors; then echo "[wsl] SURVIVORS ^^^"; RC=1; fi
    else
        # запущены из git-bash на Windows — WSL-часть через wsl.exe.
        # bash -c одной строкой: MSYS иначе конвертирует /mnt/... в C:/Program Files/Git/mnt/...
        wsl.exe -d Ubuntu-22.04 -u imuzolev -- bash -c "bash '${WSL_PROJECT_ROOT}/ue5/scripts/ue5_kill_all.sh' --wsl-side"
        RC=$?
    fi
fi

if [ "${MODE}" != "--wsl-side" ]; then
    sleep 1
    REMAINING="$(win_survivors)"
    echo "[win] remaining UE processes: ${REMAINING:-0}"
    if [ "${REMAINING:-0}" != "0" ]; then RC=1; fi
fi

if [ "${RC}" -eq 0 ]; then echo "[kill_all] ALL CLEAN"; else echo "[kill_all] survivors remain (rc=1)"; fi
exit "${RC}"
