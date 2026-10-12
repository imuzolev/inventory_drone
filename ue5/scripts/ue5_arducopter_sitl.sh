#!/usr/bin/env bash
# ue5_arducopter_sitl.sh — ArduCopter SITL для UE5/Cosys-AirSim.
# Замена ue5_px4_sitl.sh после пивота на ArduPilot (PLAN_UE5_SIMPLE_LAUNCH.md, S3).
#
# Паттерн — Drone_Interceptor/scripts/run_sim.sh: headless raw binary (без
# xterm/sim_vehicle — WSLg), pidfile для kill_all, узкие preflight-guard'ы.
# Отличия от interceptor: instance 1 (tcp 5770/5772 вместо 5760 — не
# пересекаемся), модель airsim вместо gazebo, без MAVProxy (мост pymavlink
# ходит напрямую в tcp:5770; для отладки параллельно свободен tcp:5772).
#
# ВАЖНО: -I1 сдвигает ВСЕ порты на +10, включая порты SIM_AirSim
# (9002/9003 → 9012/9013). AirSim settings.json должен указывать
# ControlPort=9012, UdpPort=9013 (см. ue5/Blocks/settings.json).
#
# Foreground-процесс: вызывающий скрипт кладёт его в tmux (ue5_sitl).
# Usage: bash ue5/scripts/ue5_arducopter_sitl.sh
#   env: UE5_SITL_INSTANCE (default 1), UE5_SITL_SPEEDUP (default 1)
set -eo pipefail

PROJECT_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
WORKDIR="${PROJECT_ROOT}/ue5/logs/sitl_session"
BIN="${HOME}/ardupilot/build/sitl/bin/arducopter"
AUTOTEST="${HOME}/ardupilot/Tools/autotest"
DEFAULTS="${AUTOTEST}/default_params/copter.parm,${AUTOTEST}/default_params/airsim-quadX.parm,${PROJECT_ROOT}/ue5/config/ardu_ue5.parm"
INSTANCE="${UE5_SITL_INSTANCE:-1}"
SPEEDUP="${UE5_SITL_SPEEDUP:-1}"
# --home должен совпадать с OriginGeopoint в settings.json (lat,lon,alt,yaw)
HOME_POS="47.641468,-122.140165,122,0"

TCP_PORT=$((5760 + 10 * INSTANCE))
SIM_PORT_CONTROL=$((9002 + 10 * INSTANCE))
SIM_PORT_SENSOR=$((9003 + 10 * INSTANCE))

if [ ! -x "${BIN}" ]; then
    echo "[sitl] ERR: arducopter binary not found: ${BIN}" >&2
    exit 2
fi

# --- preflight ---------------------------------------------------------------
if [ -f "${WORKDIR}/arducopter.pid" ]; then
    OLD_PID="$(cat "${WORKDIR}/arducopter.pid" 2>/dev/null || true)"
    if [ -n "${OLD_PID}" ] && kill -0 "${OLD_PID}" 2>/dev/null; then
        echo "[sitl] ERR: наш arducopter уже бежит (pid ${OLD_PID})." >&2
        echo "[sitl]      bash ue5/scripts/ue5_kill_all.sh" >&2
        exit 1
    fi
fi
if ss -tln 2>/dev/null | grep -q ":${TCP_PORT} "; then
    echo "[sitl] ERR: tcp ${TCP_PORT} занят — чужой SITL instance ${INSTANCE}?" >&2
    exit 1
fi
for p in "${SIM_PORT_CONTROL}" "${SIM_PORT_SENSOR}"; do
    if ss -uln 2>/dev/null | grep -q ":${p} "; then
        echo "[sitl] ERR: udp ${p} занят — другой симулятор активен (interceptor?)." >&2
        exit 1
    fi
done
if pgrep -f "open_field.sdf" >/dev/null 2>&1; then
    echo "[sitl] ERR: Gazebo open_field.sdf бежит (Drone_Interceptor). Стоп ему первым." >&2
    exit 1
fi

# --- launch -------------------------------------------------------------------
mkdir -p "${WORKDIR}"
cd "${WORKDIR}"

WIPE=""
[ -f "eeprom.bin" ] || WIPE="-w"

echo "[sitl] arducopter --model airsim -I${INSTANCE} ${WIPE:+(wipe eeprom)}"
echo "[sitl] mavlink: tcp:127.0.0.1:${TCP_PORT} (мост), tcp:127.0.0.1:$((TCP_PORT + 2)) (отладка)"
echo "[sitl] AirSim link: control udp:${SIM_PORT_CONTROL} → AirSim, sensors udp:${SIM_PORT_SENSOR} ← AirSim"

# Без --synthetic-clock: с ним планировщик ArduPilot стоит (сенсоры идут,
# FPS тикает, но MAVLink молчит — 0 байт на serial0). Interceptor гоняет
# JSON-модель так же без -S (run_sim.sh).
# process substitution вместо пайпа: $! должен быть pid arducopter, не tee
# (pidfile читают guard'ы ue5_slam/bringup и ue5_kill_all).
"${BIN}" --model airsim \
    --instance "${INSTANCE}" \
    --slave 0 \
    --sim-address=127.0.0.1 \
    --speedup "${SPEEDUP}" \
    --home "${HOME_POS}" \
    --defaults "${DEFAULTS}" \
    ${WIPE} > >(tee "${WORKDIR}/arducopter.log") 2>&1 &
SITL_PID=$!

echo "${SITL_PID}" > "${WORKDIR}/arducopter.pid"

# Servo-релей (07.07.26, NAT + VPN): WSL→Win UDP дропается WFP-фильтрами
# VPN TUN — servo-пакеты к AirSim гоним UDP→TCP→UDP. WSL-половина ловит
# локальные 127.0.0.1:${SIM_PORT_CONTROL} и дозванивается Windows-половине
# (servo_tcp2udp.py, стартует ue5_launch_game.sh). Сенсоры Win→WSL идут
# прямым UDP (это направление живо).
python3 "${PROJECT_ROOT}/ue5/nodes/servo_udp2tcp.py" \
    --udp-port "${SIM_PORT_CONTROL}" \
    > "${WORKDIR}/servo_relay_wsl.log" 2>&1 &
RELAY_PID=$!

trap 'kill "${SITL_PID}" "${RELAY_PID}" 2>/dev/null || true; rm -f "${WORKDIR}/arducopter.pid"' EXIT INT TERM

# Разблокировка serial0-accept: сим-цикл SITL стартует только после первого
# TCP-клиента. Касание сокета (~2 с) запускает цикл; после дисконнекта цикл
# живёт, порт свободен для миссии. Без этого RPC-обработчик UE виснет
# (airsim_node умирал на simGetCameraInfo 60s timeout): AirSim-вехикл ждёт
# servo-пакетов, которых нет, пока цикл SITL стоит.
(
    sleep 2
    python3 - "${TCP_PORT}" <<'PY'
import socket, sys, time
port = int(sys.argv[1])
for _ in range(30):
    try:
        s = socket.create_connection(("127.0.0.1", port), 2)
        time.sleep(2)
        s.close()
        print(f"[sitl] serial0 touched (tcp:{port}) — sim loop running", flush=True)
        break
    except OSError:
        time.sleep(1)
PY
) &

wait "${SITL_PID}"
