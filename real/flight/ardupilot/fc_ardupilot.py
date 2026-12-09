#!/usr/bin/env python3
"""ARM/DISARM и режимы SoloGood F405 (ArduCopter) по MAVLink с подтверждением HEARTBEAT.

Перенесено из `interceptor_sling/perehvat/tools/fc_ardupilot.py`.
⚠️ ARM запускает моторы на холостых — только с явной отмашки пользователя (AGENTS.md §5).
"""
import argparse
import os
import sys
import time

os.environ.setdefault("MAVLINK20", "1")

MODES = {"STABILIZE": 0, "ALT_HOLD": 2, "LAND": 9}
FORCE_DISARM = 21196

# Константы MAVLink (не требуют pymavlink при импорте в unit-тестах).
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
MAV_MODE_FLAG_SAFETY_ARMED = 128
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_SET_MESSAGE_INTERVAL = 511
MAVLINK_MSG_ID_RC_CHANNELS = 65


def wait_for_state(master, armed=None, mode=None, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=0.25)
        if msg is None:
            continue
        if armed is not None:
            actual = bool(msg.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)
            if actual == armed:
                return True
        elif mode is not None and master.flightmode == mode:
            return True
    return False


def request_control(master, action, timeout=2.0):
    if action == "ARM":
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,
            0,
            0,
            0,
            0,
            0,
            0,
        )
        return wait_for_state(master, armed=True, timeout=timeout)
    if action == "DISARM":
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0,
            FORCE_DISARM,
            0,
            0,
            0,
            0,
            0,
        )
        return wait_for_state(master, armed=False, timeout=timeout)
    if action not in MODES:
        raise ValueError("unknown mode: %s" % action)
    master.mav.set_mode_send(
        master.target_system,
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        MODES[action],
    )
    return wait_for_state(master, mode=action, timeout=timeout)


def listen(master, seconds):
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        MAV_CMD_SET_MESSAGE_INTERVAL,
        0,
        MAVLINK_MSG_ID_RC_CHANNELS,
        100000,
        0,
        0,
        0,
        0,
        0,
    )
    deadline = time.monotonic() + seconds
    last = 0.0
    while time.monotonic() < deadline:
        msg = master.recv_match(
            type=["HEARTBEAT", "RC_CHANNELS"], blocking=True, timeout=1
        )
        if msg is None:
            continue
        if msg.get_type() == "HEARTBEAT":
            print(
                "FC mode=%s armed=%d"
                % (
                    master.flightmode,
                    bool(msg.base_mode & MAV_MODE_FLAG_SAFETY_ARMED),
                ),
                flush=True,
            )
        elif time.monotonic() - last >= 1.0:
            print(
                "RC count=%d rssi=%d throttle=%d ch5=%d ch7=%d"
                % (
                    msg.chancount,
                    msg.rssi,
                    msg.chan3_raw,
                    msg.chan5_raw,
                    msg.chan7_raw,
                ),
                flush=True,
            )
            last = time.monotonic()


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=2.0)
    parser.add_argument("--run-sec", type=float, default=10.0)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--arm", action="store_true")
    group.add_argument("--disarm", action="store_true")
    group.add_argument("--mode", choices=tuple(MODES))
    group.add_argument("--listen", action="store_true")
    args = parser.parse_args(argv)
    from pymavlink import mavutil

    action = "LISTEN" if args.listen else args.mode or ("ARM" if args.arm else "DISARM")
    try:
        master = mavutil.mavlink_connection(
            args.port, baud=args.baud, dialect="ardupilotmega"
        )
        if master.wait_heartbeat(timeout=5) is None:
            print("%s_ERROR: нет HEARTBEAT" % action)
            return 2
        if args.listen:
            listen(master, args.run_sec)
            return 0
        confirmed = request_control(master, action, timeout=args.timeout)
    except Exception as e:
        print("%s_ERROR %s: %s" % (action, type(e).__name__, e))
        return 2
    if confirmed:
        if action in MODES:
            print("MODE_CONFIRMED mode=%s" % action)
        else:
            print("%s_CONFIRMED armed=%d" % (action, action == "ARM"))
        return 0
    print("%s_UNCONFIRMED" % action)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
