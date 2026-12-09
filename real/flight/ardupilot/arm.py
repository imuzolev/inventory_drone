#!/usr/bin/env python3
"""Предполётные проверки и взвод/разоружение SoloGood F405 (ArduCopter).

    python arm.py check          # перевести в STABILIZE и показать замечания PreArm
    python arm.py test <секунды> # взвод на N секунд и гарантированное разоружение
    python arm.py disarm         # аварийное форсированное разоружение

⚠️ При взводе моторы выходят на холостые MOT_SPIN_ARM и крутятся до
разоружения. Со снятыми винтами это безопасно; с винтами — только на привязи
и только с явной отмашки оператора (AGENTS.md §5).
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fc import (  # noqa: E402
    MAV_CMD_COMPONENT_ARM_DISARM,
    MODE_STABILIZE,
    arm,
    connect,
    disarm_hard,
    is_armed,
    request_stream,
    set_mode,
)

SERVO_OUTPUT_RAW = 36
MAV_CMD_RUN_PREARM_CHECKS = 401


def check(m):
    set_mode(m, MODE_STABILIZE)
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
    if hb:
        print(
            "режим custom_mode=%d (0 = STABILIZE), armed=%s"
            % (hb.custom_mode, bool(hb.base_mode & 128))
        )

    m.mav.command_long_send(
        m.target_system,
        m.target_component,
        MAV_CMD_RUN_PREARM_CHECKS,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
    )
    print("--- сообщения FC (12 с); пусто = замечаний нет ---")
    t0 = time.time()
    seen = set()
    while time.time() - t0 < 12:
        msg = m.recv_match(type="STATUSTEXT", blocking=True, timeout=1)
        if msg and msg.text not in seen:
            seen.add(msg.text)
            print("  ", msg.text)


def test(m, hold):
    set_mode(m, MODE_STABILIZE)
    request_stream(m, SERVO_OUTPUT_RAW, 200000)
    try:
        print(">>> ВЗВОД")
        arm(m, 1)
        t0 = time.time()
        while time.time() - t0 < 5:
            msg = m.recv_match(
                type=["COMMAND_ACK", "STATUSTEXT"], blocking=True, timeout=1
            )
            if not msg:
                continue
            if msg.get_type() == "STATUSTEXT":
                print("   FC:", msg.text)
            elif msg.command == MAV_CMD_COMPONENT_ARM_DISARM:
                print("   ACK взвода =", msg.result, "(0 = принято)")
                break
        print("   armed =", is_armed(m))

        t0 = time.time()
        seen = set()
        while time.time() - t0 < hold:
            msg = m.recv_match(type="SERVO_OUTPUT_RAW", blocking=True, timeout=1)
            if msg:
                st = (msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw)
                if st not in seen:
                    seen.add(st)
                    print("   выходы ch1..4 =", st)
    finally:
        print(">>> РАЗОРУЖЕНИЕ")
        disarm_hard(m)
        print("   armed =", is_armed(m))


if __name__ == "__main__":
    args = sys.argv[1:]
    conn = connect()
    action = args[0] if args else "check"
    if action == "check":
        check(conn)
    elif action == "test":
        test(conn, float(args[1]) if len(args) > 1 else 5.0)
    elif action == "disarm":
        disarm_hard(conn)
        print("armed =", is_armed(conn))
    else:
        print(__doc__)
        sys.exit(1)
