#!/usr/bin/env python3
"""Motor test по MAVLink. ⚠️ ТОЛЬКО СО СНЯТЫМИ ВИНТАМИ (AGENTS.md §5).

    python motor_test.py seq <1-4> <проценты> <секунды>   # один мотор
    python motor_test.py pwm <1-4> <мкс> <секунды>        # абсолютный PWM
    python motor_test.py round <проценты>                 # обход всех 4 по кругу

Первый аргумент seq — ПОРЯДКОВЫЙ НОМЕР В ТЕСТЕ, а не номер выхода FC.
SoloGood F405 (FRAME_TYPE=12 BF_X, SERVO1..4_FUNCTION = 33,34,35,36):
  тест 1 -> выход 2 (передний-правый, CCW)
  тест 2 -> выход 1 (задний-правый,   CW)
  тест 3 -> выход 3 (задний-левый,    CCW)
  тест 4 -> выход 4 (передний-левый,  CW)
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fc import TESTSEQ_TO_OUTPUT, connect, request_stream  # noqa: E402

SERVO_OUTPUT_RAW = 36
MAV_CMD_DO_MOTOR_TEST = 209
MAV_TYPE_GCS = 6
MAV_AUTOPILOT_INVALID = 8


def run_one(m, seq, value, secs, throttle_type):
    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        MAV_CMD_DO_MOTOR_TEST,
        0,
        seq,
        throttle_type,
        value,
        secs,
        0,
        0,
        0,
    )
    unit = "%" if throttle_type == 0 else "мкс"
    print(
        "-> тест %d (выход %d): %g%s, %gс"
        % (seq, TESTSEQ_TO_OUTPUT.get(seq, 0), value, unit, secs)
    )

    t0 = time.time()
    seen = set()
    while time.time() - t0 < secs + 1.5:
        m.mav.heartbeat_send(MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, 0)
        msg = m.recv_match(
            type=["SERVO_OUTPUT_RAW", "COMMAND_ACK", "STATUSTEXT"],
            blocking=True,
            timeout=1,
        )
        if not msg:
            continue
        kind = msg.get_type()
        if kind == "STATUSTEXT":
            print("   FC:", msg.text)
        elif kind == "COMMAND_ACK":
            if msg.command == MAV_CMD_DO_MOTOR_TEST and msg.result != 0:
                print("   ACK =", msg.result, "(0 = принято)")
        else:
            st = (msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw)
            if st not in seen:
                seen.add(st)
                print("   выходы ch1..4 =", st)


if __name__ == "__main__":
    args = sys.argv[1:]
    if not args:
        print(__doc__)
        sys.exit(1)

    conn = connect()
    request_stream(conn, SERVO_OUTPUT_RAW, 100000)
    time.sleep(0.4)

    mode = args[0]
    if mode == "seq":
        run_one(conn, int(args[1]), float(args[2]), float(args[3]), 0)
    elif mode == "pwm":
        run_one(conn, int(args[1]), float(args[2]), float(args[3]), 1)
    elif mode == "round":
        pct = float(args[1]) if len(args) > 1 else 15
        for s in (1, 2, 3, 4):
            run_one(conn, s, pct, 2, 0)
            time.sleep(3.0)
    else:
        print(__doc__)
        sys.exit(1)
