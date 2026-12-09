#!/usr/bin/env python3
"""Параметры ArduCopter: чтение, запись, полный дамп.

    python params.py get  MOT_PWM_TYPE SERVO1_FUNCTION ...
    python params.py set  RC_OVERRIDE_TIME=0.2 SERIAL4_BAUD=115 [--reboot]
    python params.py dump [файл.txt]      # полный дамп (~1097 строк)

Параметры с пометкой RebootRequired (SERVO*, SERIAL*, COMPASS_ENABLE, GPS*_TYPE,
MOT_PWM_TYPE, FRAME_CLASS, FRAME_TYPE) применяются только после --reboot.
⚠️ Для записи параметров моторов/ESC предпочитайте `fpv_params.py apply`,
где встроен аппаратный замок `motor_guard` (урок ERR-H-005).
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fc import connect, get_param, reboot, set_param  # noqa: E402


def cmd_get(m, names):
    for n in names:
        v = get_param(m, n)
        print("%-20s = %s" % (n, "---" if v is None else round(v, 4)))


def cmd_set(m, pairs, do_reboot):
    ok = True
    for p in pairs:
        name, val = p.split("=", 1)
        before = get_param(m, name)
        got = set_param(m, name, float(val))
        if got is None:
            print("%-20s ОШИБКА: нет эха" % name)
            ok = False
            continue
        print("%-20s %s -> %s" % (name, before, got))
        if abs(got - float(val)) > 1e-3:
            print("   ВНИМАНИЕ: значение не совпало с запрошенным %s" % val)
            ok = False

    if do_reboot and ok:
        print("перезагружаю FC...")
        reboot(m)
        m2 = connect(timeout=40)
        for p in pairs:
            name = p.split("=", 1)[0]
            print("  после ребута %-20s = %s" % (name, get_param(m2, name)))
    elif do_reboot:
        print("ребут ПРОПУЩЕН: не все параметры записались")


def cmd_dump(m, out):
    m.mav.param_request_list_send(m.target_system, m.target_component)
    params = {}
    total = None
    t_last = time.time()
    while time.time() - t_last < 12:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)
        if msg is None:
            continue
        t_last = time.time()
        total = msg.param_count
        params[msg.param_id.strip("\x00")] = msg.param_value
        if total and len(params) >= total:
            break
    with open(out, "w", encoding="utf-8") as f:
        for k in sorted(params):
            f.write("%s=%.6f\n" % (k, params[k]))
    print("получено %d из %s -> %s" % (len(params), total, out))


if __name__ == "__main__":
    args = sys.argv[1:]
    if not args:
        print(__doc__)
        sys.exit(1)
    action, rest = args[0], args[1:]
    conn = connect()
    if action == "get":
        cmd_get(conn, rest)
    elif action == "set":
        cmd_set(conn, [a for a in rest if "=" in a], "--reboot" in rest)
    elif action == "dump":
        target = rest[0] if rest and not rest[0].startswith("-") else "params.txt"
        cmd_dump(conn, target)
    else:
        print(__doc__)
        sys.exit(1)
