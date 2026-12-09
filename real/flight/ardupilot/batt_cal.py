#!/usr/bin/env python3
"""Калибровка BATT_VOLT_MULT по вольтметру.

    python batt_cal.py                 # что плата думает о напряжении
    python batt_cal.py 24.15           # посчитать множитель по замеру
    python batt_cal.py 24.15 --write   # посчитать и записать

Множитель линейный:
    новый = старый * (замер вольтметром / показание платы)

⚠️ Мерить на СИЛОВОМ разъёме батареи (6S LiPo), а не на балансирном.
⚠️ Заход с подключённой батареей: моторы не трогаем, со стенда не уходим.
"""
import argparse
import os
import sys
import time

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(errors="replace")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fc import connect, get_param, request_stream, set_param  # noqa: E402

SYS_STATUS = 1
MIN_VOLTS = 5.0


def board_volts(m, samples=8):
    """Среднее показание платы."""
    request_stream(m, SYS_STATUS, 200000)
    vals = []
    t0 = time.time()
    while len(vals) < samples and time.time() - t0 < 10:
        msg = m.recv_match(type="SYS_STATUS", blocking=True, timeout=1)
        if msg is not None:
            vals.append(msg.voltage_battery / 1000.0)
    return sum(vals) / len(vals) if vals else None


def main(a):
    m = connect()
    mult = get_param(m, "BATT_VOLT_MULT")
    shown = board_volts(m)
    if shown is None:
        print("плата не отдаёт SYS_STATUS — напряжение не прочитать")
        return 2
    print("BATT_VOLT_MULT  = %.4f" % mult)
    print("плата показывает  %.2f В" % shown)

    if a.measured is None:
        print("\nЗамерь вольтметр на силовом разъёме и запусти с этим числом.")
        return 0

    if shown < MIN_VOLTS:
        print(
            "\nплата видит %.2f В — батарея не подключена, калибровать нечего" % shown
        )
        return 2

    new = mult * (a.measured / shown)
    err = (shown - a.measured) / a.measured * 100.0
    print("вольтметр        %.2f В   (ошибка платы %+.1f%%)" % (a.measured, err))
    print("новый множитель  %.4f" % new)

    if abs(err) > 25:
        print("\n⚠️ Расхождение больше 25%. Проверь разъём и батарею, вслепую не записывай.")
        return 2

    if not a.write:
        print("\nЗапись не выполнена. Добавь --write.")
        return 0

    set_param(m, "BATT_VOLT_MULT", new)
    time.sleep(0.5)
    after = board_volts(m)
    print("\nзаписано %.4f; плата теперь показывает %.2f В" % (new, after))
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("measured", nargs="?", type=float, help="напряжение по вольтметру, В")
    ap.add_argument("--write", action="store_true")
    sys.exit(main(ap.parse_args()))
