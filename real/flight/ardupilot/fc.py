"""Общий хелпер для работы с ArduPilot по MAVLink (inventory_drone).

Перенесён из эталона Коптера `interceptor_sling` (`v1.0-copter-gold`).
Поддерживает:
  * Прямой UART на Orange Pi 5B: `DRONE_FC=/dev/ttyS0` (или `SLING_FC=/dev/ttyS0`)
  * USB с ноутбука: автопоиск по VID:PID `1209:5741` (SoloGood F405 / ArduPilot)
  * Сетевой линк: `DRONE_FC=tcp:<ip>:5760` (только на разоружённом борту)

ВАЖНО: Mission Planner, будучи подключённым, держит COM-порт — pymavlink тогда
падает с PermissionError. В MP кнопка справа сверху "DISCONNECT" означает, что он
ПОДКЛЮЧЁН; нажать её, чтобы освободить порт.
"""
import os
import re
import sys
import time

USB_VID = "1209"
USB_PID = "5741"
DEFAULT_BAUD = int(
    os.environ.get("DRONE_FC_BAUD", os.environ.get("SLING_FC_BAUD", "115200"))
)

# Константы MAVLink (дублируют pymavlink.mavutil.mavlink, чтобы модули с
# фейковым линком тестировались и без установленного pymavlink на ноутбуке).
MAV_PARAM_TYPE_REAL32 = 9
MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN = 246
MAV_CMD_SET_MESSAGE_INTERVAL = 511
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MAV_MODE_FLAG_SAFETY_ARMED = 128

# --- Имена логов --------------------------------------------------------------
# Часы борта без RTC сбрасываются при снятии питания, поэтому вместо метки
# времени используется сквозной номер `<prefix>_NNNN<ext>`, общий на каталог.
LOG_DIR = os.environ.get(
    "DRONE_LOG_DIR",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs"),
)

_SEQ_RE = re.compile(r"_(\d{4})\.")


def _import_mavutil():
    from pymavlink import mavutil
    return mavutil


def next_log(prefix, ext=".csv", log_dir=LOG_DIR):
    """Путь следующего лога: <prefix>_NNNN<ext>. Старые файлы с датой в имени
    под шаблон не подходят и на нумерацию не влияют."""
    last = 0
    if os.path.isdir(log_dir):
        for name in os.listdir(log_dir):
            mt = _SEQ_RE.search(name)
            if mt:
                last = max(last, int(mt.group(1)))
    return os.path.join(log_dir, "%s_%04d%s" % (prefix, last + 1, ext))


def find_port():
    """COM-порт полётника по VID:PID (номер порта плавает после ребутов)."""
    import serial.tools.list_ports

    for p in serial.tools.list_ports.comports():
        hw = (p.hwid or "").upper()
        if USB_VID in hw and USB_PID in hw:
            return p.device
    return None


def fc_address():
    """Явный адрес линка из переменных окружения DRONE_FC или SLING_FC."""
    return os.environ.get("DRONE_FC") or os.environ.get("SLING_FC")


def connect(timeout=25, quiet=False):
    """Линк с FC. По умолчанию — USB по VID:PID.

    Переменная DRONE_FC (или SLING_FC) задаёт адрес явно:
        DRONE_FC=/dev/ttyS0               (Orange Pi 5B UART0 -> FC SERIAL4)
        DRONE_FC=tcp:192.168.0.59:5760    (только на разоружённом аппарате)
    Формат — любой, понятный pymavlink mavutil (tcp:/udp:/COM4//dev/ttyS0).
    """
    mavutil = _import_mavutil()
    t0 = time.time()
    port = fc_address()
    while not port and time.time() - t0 < timeout:
        port = find_port()
        if port:
            break
        time.sleep(0.5)
    if not port:
        print("НЕТ ПОРТА: плата не видна на USB (VID:PID %s:%s)" % (USB_VID, USB_PID))
        print("(на борту: DRONE_FC=/dev/ttyS0; без кабеля: DRONE_FC=tcp:<ip>:5760)")
        sys.exit(2)

    last = None
    while time.time() - t0 < timeout:
        try:
            m = mavutil.mavlink_connection(port, baud=DEFAULT_BAUD)
            m.wait_heartbeat(timeout=10)
            if not quiet:
                print("[ok] %s sys=%d comp=%d" % (port, m.target_system, m.target_component))
            return m
        except Exception as e:  # порт может быть занят или ещё поднимается
            last = e
            time.sleep(1.0)
    print("НЕ ПОДКЛЮЧИЛСЯ к %s: %s" % (port, last))
    print("(PermissionError — нажми DISCONNECT в Mission Planner)")
    sys.exit(3)


def body_axes_ned(q1, q2, q3, q4):
    """Оси корпуса (X нос, Y право, Z брюхо) в системе NED — столбцы поворота body->NED."""
    w, x, y, z = q1, q2, q3, q4
    return [
        (1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)),
        (2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)),
        (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)),
    ]


def get_param(m, name, timeout=4):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if msg and msg.param_id.strip("\x00") == name:
            return msg.param_value
    return None


def set_param(m, name, value, timeout=5):
    m.mav.param_set_send(
        m.target_system,
        m.target_component,
        name.encode(),
        float(value),
        MAV_PARAM_TYPE_REAL32,
    )
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if msg and msg.param_id.strip("\x00") == name:
            return msg.param_value
    return None


def reboot(m, wait=10):
    """Перезагрузка FC. Порт может переехать — connect() ищет заново по VID:PID."""
    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
        0,
        1,
        0,
        0,
        0,
        0,
        0,
        0,
    )
    time.sleep(wait)


def request_stream(m, msg_id, interval_us):
    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        MAV_CMD_SET_MESSAGE_INTERVAL,
        0,
        msg_id,
        interval_us,
        0,
        0,
        0,
        0,
        0,
    )


def set_mode(m, mode_num, settle=1.0):
    m.mav.set_mode_send(
        m.target_system,
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_num,
    )
    if settle > 0:
        time.sleep(settle)


def is_armed(m, timeout=3):
    """Состояние взвода по СВЕЖЕМУ heartbeat (с предварительной очисткой буфера)."""
    while m.recv_match(blocking=False) is not None:
        pass
    t0 = time.time()
    while time.time() - t0 < timeout:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if hb:
            return bool(hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
    return None


def arm(m, value):
    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        value,
        0,
        0,
        0,
        0,
        0,
        0,
    )


def disarm_hard(m, tries=4):
    """Форсированное разоружение (param2=21196) с повторами — для finally стендовых сценариев."""
    for _ in range(tries):
        m.mav.command_long_send(
            m.target_system,
            m.target_component,
            MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0,
            21196,
            0,
            0,
            0,
            0,
            0,
        )
        time.sleep(0.3)


# Стандартная раскладка каналов (RCMAP_* = 1, 2, 3, 4): 1 roll, 2 pitch, 3 throttle, 4 yaw.
RC_MIN = 1100
RC_TRIM = 1500
RC_MAX = 1900


def throttle_pwm(pct):
    """Проценты стика газа -> мкс."""
    pct = max(0.0, min(100.0, float(pct)))
    return int(RC_MIN + (RC_MAX - RC_MIN) * pct / 100.0)


def rc_override(m, thr_pwm, roll=RC_TRIM, pitch=RC_TRIM, yaw=RC_TRIM):
    """Подменить стики (0 в любом канале = не подменять, оставить пульту).
    Слать НЕПРЕРЫВНО (быстрее RC_OVERRIDE_TIME), иначе FC вернёт каналы пульту."""
    m.mav.rc_channels_override_send(
        m.target_system,
        m.target_component,
        roll,
        pitch,
        thr_pwm,
        yaw,
        0,
        0,
        0,
        0,
    )


def rc_release(m, tries=3):
    """Снять подмену стиков (нули = отпустить все каналы пилоту)."""
    for _ in range(tries):
        m.mav.rc_channels_override_send(
            m.target_system,
            m.target_component,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        time.sleep(0.2)


# Режимы ArduCopter (НЕ путать с ArduPlane!).
MODE_STABILIZE = 0
MODE_ACRO = 1
MODE_ALT_HOLD = 2
MODE_GUIDED = 4
MODE_LOITER = 5
MODE_RTL = 6
MODE_LAND = 9
MODE_POSHOLD = 16
MODE_BRAKE = 17
MODE_THROW = 18
MODE_GUIDED_NOGPS = 20

# Соответствие "порядковый номер в motor_test" -> физический выход FC
# (SoloGood F405, FRAME_TYPE=12 BF_X, SERVO1..4_FUNCTION = 33,34,35,36):
#   тест 1 -> выход 2 (передний-правый, CCW)
#   тест 2 -> выход 1 (задний-правый,   CW)
#   тест 3 -> выход 3 (задний-левый,    CCW)
#   тест 4 -> выход 4 (передний-левый,  CW)
TESTSEQ_TO_OUTPUT = {1: 2, 2: 1, 3: 3, 4: 4}
