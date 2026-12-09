#!/usr/bin/env python3
"""Калибровка гироскопа + замер остаточного дрейфа курса. Моторы НЕ трогаются.

    python gyro_cal.py [секунды_замера]        # по умолчанию 10 с до и 10 с после

Аппарат должен стоять НЕПОДВИЖНО всё время работы скрипта.
Магнитометра на борту нет (`COMPASS_ENABLE=0`, `EK3_SRC1_YAW=0`), поэтому курс
держится интегрированием гироскопа. Курс считается по кватерниону.
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fc import body_axes_ned, connect, get_param, request_stream  # noqa: E402

ATTITUDE = 30
ATTITUDE_QUATERNION = 31
MAV_CMD_PREFLIGHT_CALIBRATION = 241
MAV_RESULT_ACCEPTED = 0
OFFS = ("INS_GYROFFS_X", "INS_GYROFFS_Y", "INS_GYROFFS_Z")


def measure(m, secs, label):
    """Средние скорости гироскопа и уход курса за окно замера."""
    t0 = time.time()
    rates = [[], [], []]
    az0 = None
    az_last = 0.0
    axis = None
    turns = 0.0
    prev = None

    while time.time() - t0 < secs:
        msg = m.recv_match(
            type=["ATTITUDE", "ATTITUDE_QUATERNION"], blocking=True, timeout=1
        )
        if not msg:
            continue
        if msg.get_type() == "ATTITUDE":
            rates[0].append(msg.rollspeed)
            rates[1].append(msg.pitchspeed)
            rates[2].append(msg.yawspeed)
            continue

        ax = body_axes_ned(msg.q1, msg.q2, msg.q3, msg.q4)
        if axis is None:
            axis = min(range(3), key=lambda i: abs(ax[i][2]))
        v = ax[axis]
        a = math.degrees(math.atan2(v[1], v[0]))
        if prev is not None:
            d = a - prev
            if d > 180:
                turns -= 360
            elif d < -180:
                turns += 360
        prev = a
        if az0 is None:
            az0 = a
        az_last = a + turns

    if not rates[0] or az0 is None:
        print("[%s] нет данных от FC" % label)
        return None

    n = len(rates[0])
    mean = [sum(r) / len(r) * 57.2958 for r in rates]
    drift = (az_last - az0) / secs * 60.0
    print("[%s] %d выборок за %.0f с" % (label, n, secs))
    print(
        "       ср. скорости  крен %+.3f  тангаж %+.3f  рыскание %+.3f °/с"
        % (mean[0], mean[1], mean[2])
    )
    print(
        "       УХОД КУРСА    %+.2f° за %.0f с  =  %+.1f °/мин"
        % (az_last - az0, secs, drift)
    )
    return drift


def main(secs):
    m = connect()
    request_stream(m, ATTITUDE, 100000)
    request_stream(m, ATTITUDE_QUATERNION, 100000)

    before_offs = [get_param(m, p) for p in OFFS]
    print(
        "смещения нуля до:  "
        + "  ".join("%s=%+.5f" % (p, v or 0.0) for p, v in zip(OFFS, before_offs))
    )
    print(">>> НЕ ТРОГАЙ АППАРАТ. Замер до калибровки, %.0f с" % secs)
    d_before = measure(m, secs, "до")

    print("\n>>> КАЛИБРОВКА ГИРОСКОПА")
    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        MAV_CMD_PREFLIGHT_CALIBRATION,
        0,
        1,
        0,
        0,
        0,
        0,
        0,
        0,
    )
    t0 = time.time()
    ok = None
    while time.time() - t0 < 20:
        msg = m.recv_match(
            type=["STATUSTEXT", "COMMAND_ACK"], blocking=True, timeout=1
        )
        if not msg:
            continue
        if msg.get_type() == "STATUSTEXT":
            print("    FC: " + msg.text)
        elif msg.command == MAV_CMD_PREFLIGHT_CALIBRATION:
            ok = msg.result == MAV_RESULT_ACCEPTED
            print("    ACK: %s" % ("принято" if ok else "ОТКАЗ result=%d" % msg.result))
            break
    if ok is None:
        print("    ответа нет — калибровка не подтверждена")

    time.sleep(2.0)
    after_offs = [get_param(m, p) for p in OFFS]
    print(
        "смещения нуля после: "
        + "  ".join("%s=%+.5f" % (p, v or 0.0) for p, v in zip(OFFS, after_offs))
    )
    changed = any(
        abs((a or 0) - (b or 0)) > 1e-6 for a, b in zip(after_offs, before_offs)
    )
    print("параметры %s" % ("ОБНОВИЛИСЬ" if changed else "не изменились"))

    print("\n>>> НЕ ТРОГАЙ АППАРАТ. Замер после калибровки, %.0f с" % secs)
    d_after = measure(m, secs, "после")

    if d_before is not None and d_after is not None:
        print("\nИТОГ: дрейф курса %+.1f -> %+.1f °/мин" % (d_before, d_after))


if __name__ == "__main__":
    main(float(sys.argv[1]) if len(sys.argv) > 1 else 10.0)
