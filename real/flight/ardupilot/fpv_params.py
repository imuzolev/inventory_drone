#!/usr/bin/env python3
"""Параметры под «квадрокоптер + пульт + передача на Orange Pi»: сверка и применение.

    python fpv_params.py check
    python fpv_params.py apply ../config/copter-forward.param
    python fpv_params.py apply ../config/copter-forward.param --write [--reboot]

Перенесено из `interceptor_sling/perehvat/tools/ardupilot/fpv_params.py`.

⛔ Замок на параметры-действия (урок ERR-H-005). Запись того, от чего железо
шевелится (`MOT_PWM_TYPE`, `FRAME_CLASS`, `SERVOn_FUNCTION` и прочее из
`MOTOR_PARAMS`), ОТКЛОНЯЕТСЯ, пока плата сообщает напряжение батареи (или молчит).
Обойти осознанно — `--motors-may-move`.
"""
import argparse
import os
import sys
import time

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(errors="replace")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fc import connect, get_param, reboot, set_param  # noqa: E402

# (имя, ожидаемое значение или None, зачем) — SoloGood F405, ArduCopter 4.8.0-dev
CHECKS = [
    ("FRAME_CLASS", 1.0, "1 = квадро (QUAD)"),
    ("FRAME_TYPE", 12.0, "12 = BF_X (проверено motor_test на живом борту)"),
    ("AHRS_ORIENTATION", None, "ориентация платы (живой борт: 14 = ROLL_180_YAW_270)"),
    ("ATC_ANGLE_MAX", 30.0, "предел крена/тангажа в градусах"),
    ("FLTMODE_CH", 7.0, "канал режимов с пульта (SB = ch7; не совпадает с ch6)"),
    ("FLTMODE1", 0.0, "позиция 1 = STABILIZE"),
    ("FLTMODE2", 0.0, "позиция 2 = STABILIZE"),
    ("FLTMODE3", 2.0, "позиция 3 = ALT_HOLD"),
    ("FLTMODE4", 2.0, "позиция 4 = ALT_HOLD"),
    ("FLTMODE5", 9.0, "позиция 5 = LAND"),
    ("FLTMODE6", 9.0, "позиция 6 = LAND"),
    ("RC_OVERRIDE_TIME", None, "СТРАХОВКА: таймаут возврата стиков (живой борт: 0.2 с)"),
    ("RC_OPTIONS", None, "бит 1 (значение 2) ОТКЛЮЧАЕТ подмену стиков молча"),
    ("RC_PROTOCOLS", None, "протоколы приёмника (1 = все)"),
    ("RC2_REVERSED", 1.0, "тангаж перевёрнут на борту (живой борт: 1)"),
    ("RC3_MIN", None, "нижняя граница газа; из RC3_MIN..MAX берётся газ висения"),
    ("RC3_MAX", None, "верхняя граница газа"),
    ("RCMAP_ROLL", 1.0, "подмена шлёт крен в канал 1"),
    ("RCMAP_PITCH", 2.0, "тангаж в канал 2"),
    ("RCMAP_THROTTLE", 3.0, "газ в канал 3"),
    ("RCMAP_YAW", 4.0, "рыскание в канал 4"),
    (
        "RC5_OPTION",
        None,
        "канал CH5 = арм/дизарм (153 = ArmDisarm; в дампе 04.12.2026 было 31 = E-Stop — сверить на живом FC)",
    ),
    ("RC6_OPTION", 0.0, "канал передачи управления SF — функции FC быть не должно"),
    ("RC7_OPTION", 0.0, "канал режимов SB — функции FC быть не должно"),
    ("RC8_OPTION", 0.0, "канал CH8 не используется — функции FC быть не должно"),
    ("FS_THR_ENABLE", 3.0, "потеря пульта -> 3 = LAND на месте (GPS нет, RTL не работает)"),
    ("FS_GCS_ENABLE", None, "фейлсейф по наземной станции"),
    ("FS_EKF_ACTION", None, "действие при отказе EKF3"),
    ("BATT_MONITOR", None, "тип датчика батареи"),
    ("BATT_VOLT_MULT", None, "делитель напряжения (живой борт: 11.076768)"),
    ("BATT_LOW_VOLT", None, "порог низкого напряжения 6S (21.0 В)"),
    ("BATT_CRT_VOLT", None, "критический порог 6S (19.8 В)"),
    (
        "ARMING_SKIPCHK",
        None,
        "маска пропуска PreArm (0 = ничего; живой copter-gold: 64 = бит 6 RC Channels — проверить на борту)",
    ),
    ("ARMING_OPTIONS", None, "дополнительные опции взвода"),
    ("ARMING_NEED_LOC", None, "требовать ли GPS-позицию (у нас GPS-denied)"),
    ("MOT_PWM_TYPE", 5.0, "5 = DShot300"),
    ("MOT_SPIN_ARM", None, "обороты сразу после взвода"),
    ("MOT_SPIN_MIN", None, "минимальные рабочие обороты"),
    ("LOG_BACKEND_TYPE", None, "4 = встроенный флеш W25Q128 16 МБ"),
    ("SERIAL0_PROTOCOL", None, "USB, MAVLink2"),
    ("SERIAL1_PROTOCOL", 23.0, "23 = RCIN (ELRS приёмник)"),
    ("SERIAL3_PROTOCOL", None, "44 = IRC Tramp (VTX, SERIAL3_OPTIONS=4)"),
    ("SERIAL4_PROTOCOL", 2.0, "2 = MAVLink2 к Orange Pi 5B (/dev/ttyS0, 115200)"),
    ("SERIAL4_BAUD", 115.0, "115 = 115200 бод на линии FC <-> Orange Pi 5B"),
]

# --- Замок на параметры-действия (урок ERR-H-005) -----------------------------
MOTOR_PARAMS = (
    "MOT_PWM_TYPE",
    "FRAME_CLASS",
    "FRAME_TYPE",
    "MOT_PWM_MIN",
    "MOT_PWM_MAX",
    "MOT_SPIN_ARM",
    "MOT_SPIN_MIN",
    "ESC_CALIBRATION",
    "SERVO_BLH_AUTO",
    "SERVO_DSHOT_ESC",
    "SERVO_BLH_RVMASK",
)

BATTERY_VOLTS = 5.0
BATTERY_WAIT = 5.0


def is_motor_param(name):
    """Параметр-действие? SERVOn_FUNCTION ловится по форме имени."""
    name = name.upper()
    if name in MOTOR_PARAMS:
        return True
    return name.startswith("SERVO") and name.endswith("_FUNCTION")


def battery_volts(m):
    """Напряжение батареи по SYS_STATUS (с явным запросом потока). None — плата молчит."""
    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        511,
        0,
        1,
        200000,
        0,
        0,
        0,
        0,
        0,
    )
    t0 = time.time()
    while time.time() - t0 < BATTERY_WAIT:
        msg = m.recv_match(type="SYS_STATUS", blocking=True, timeout=1)
        if msg is not None:
            return msg.voltage_battery / 1000.0
    return None


def motor_guard(m, plan, override):
    """Пускать ли запись. Возвращает (можно, текст пояснения)."""
    risky = [n for n, _ in plan if is_motor_param(n)]
    if not risky:
        return True, ""

    volts = battery_volts(m)
    shown = "не отвечает" if volts is None else "%.2f В" % volts

    if override:
        return True, (
            "⚠️ Пишу параметры-действия по --motors-may-move: %s\n"
            "   Батарея: %s. Смотрите на моторы сразу после записи — заклинивший\n"
            "   мотор греется за секунды, а не за минуты." % (", ".join(risky), shown)
        )

    if volts is None or volts > BATTERY_VOLTS:
        why = (
            "батарея подключена (%s)" % shown
            if volts is not None
            else "плата не сообщает напряжение, проверить нечем"
        )
        return False, (
            "⛔ ОТКАЗ: в плане есть параметры-действия, а %s.\n"
            "   %s\n\n"
            "   После записи регуляторы получат другой сигнал и могут закрутить\n"
            "   моторы (урок ERR-H-005).\n\n"
            "   Снимите батарею: плата, датчики, калибровки, ориентация и\n"
            "   приёмник работают от USB — батарея для них не нужна.\n"
            "   Если это осознанно и вы смотрите на стойку: --motors-may-move"
            % (why, ", ".join(risky))
        )

    return True, "батарея снята (%s) — параметры-действия писать можно" % shown


def cmd_check(m):
    bad = 0
    missing = []
    for name, want, why in CHECKS:
        got = get_param(m, name)
        if got is None:
            missing.append(name)
            print("%-20s ---        НЕТ ОТВЕТА  %s" % (name, why))
            continue
        if want is None:
            print("%-20s %-10s .          %s" % (name, round(got, 3), why))
            continue
        ok = abs(got - want) < 1e-3
        bad += 0 if ok else 1
        print(
            "%-20s %-10s %s  %s"
            % (name, round(got, 3), "OK        " if ok else "НАДО %-5s" % want, why)
        )
    print("")
    if missing:
        print("Без ответа: %s" % ", ".join(missing))
        print("  Это либо нет такого параметра в этой прошивке, либо связь тормозит.")
        print("  Повторить запрос поштучно: python params.py get %s" % missing[0])
    print("Расхождений с ожидаемым: %d" % bad)
    return 0 if bad == 0 and not missing else 1


def read_file(path):
    """Файл вида `ИМЯ,ЗНАЧЕНИЕ` или `ИМЯ=ЗНАЧЕНИЕ`, # — комментарий."""
    pairs = []
    with open(path, encoding="utf-8") as f:
        for num, line in enumerate(f, 1):
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            sep = "," if "," in line else "="
            if sep not in line:
                print("строка %d пропущена (не разобрана): %s" % (num, line))
                continue
            name, val = line.split(sep, 1)
            pairs.append((name.strip(), float(val.strip())))
    return pairs


def cmd_apply(m, path, write, do_reboot, motors_may_move=False):
    pairs = read_file(path)
    plan = []
    for name, val in pairs:
        got = get_param(m, name)
        if got is None:
            print("%-20s НЕТ ОТВЕТА, пропускаю" % name)
            continue
        if abs(got - val) < 1e-3:
            print("%-20s %s — уже так" % (name, round(got, 3)))
            continue
        print("%-20s %s -> %s" % (name, round(got, 3), val))
        plan.append((name, val))

    if not plan:
        print("\nменять нечего")
        return 0
    if not write:
        print("\n%d параметр(ов) к записи. Это только план — добавьте --write." % len(plan))
        return 0

    allowed, note = motor_guard(m, plan, motors_may_move)
    if note:
        print("\n" + note)
    if not allowed:
        return 2

    ok = True
    for name, val in plan:
        got = set_param(m, name, val)
        if got is None or abs(got - val) > 1e-3:
            print("%-20s ОШИБКА записи (эхо: %s)" % (name, got))
            ok = False
        else:
            print("%-20s записан: %s" % (name, round(got, 3)))

    if not ok:
        print("\nребут ПРОПУЩЕН: записалось не всё")
        return 1
    if do_reboot:
        print("перезагружаю FC...")
        reboot(m)
        m2 = connect(timeout=40)
        for name, val in plan:
            print("  после ребута %-20s = %s" % (name, get_param(m2, name)))
    else:
        print("\nЧасть параметров (SERIAL*, FRAME_*, MOT_*) применяется только после --reboot")
    return 0


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("check")
    ap = sub.add_parser("apply")
    ap.add_argument("file")
    ap.add_argument("--write", action="store_true", help="реально записать")
    ap.add_argument("--reboot", action="store_true")
    ap.add_argument(
        "--motors-may-move",
        action="store_true",
        help="разрешить запись параметров-действий при подключённой батарее (ERR-H-005)",
    )
    a = p.parse_args()

    link = connect()
    if a.cmd == "check":
        sys.exit(cmd_check(link))
    sys.exit(cmd_apply(link, a.file, a.write, a.reboot, a.motors_may_move))
