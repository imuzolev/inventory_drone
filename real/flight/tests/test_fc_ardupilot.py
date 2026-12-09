#!/usr/bin/env python3
"""Тесты fc_ardupilot.py без зависимости от pymavlink."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "ardupilot"))

import fc_ardupilot as F  # noqa: E402


class Heartbeat:
    def __init__(self, armed=False, mode=0):
        self.base_mode = F.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
        self.custom_mode = mode


class FakeMav:
    def __init__(self, states):
        self.mav = self
        self.target_system = 1
        self.target_component = 1
        self.states = list(states)
        self.calls = []
        self.flightmode = "STABILIZE"

    def command_long_send(self, *args):
        self.calls.append(("command_long", args))

    def set_mode_send(self, *args):
        self.calls.append(("set_mode", args))

    def recv_match(self, **kwargs):
        if not self.states:
            return None
        state = self.states.pop(0)
        names = {0: "STABILIZE", 2: "ALT_HOLD", 9: "LAND"}
        self.flightmode = names[state.custom_mode]
        return state


def test_arm():
    mav = FakeMav([Heartbeat(armed=True)])
    assert F.request_control(mav, "ARM")
    call = mav.calls[0][1]
    assert call[2] == F.MAV_CMD_COMPONENT_ARM_DISARM
    assert call[4] == 1 and call[5] == 0


def test_disarm():
    mav = FakeMav([Heartbeat(armed=False)])
    assert F.request_control(mav, "DISARM")
    call = mav.calls[0][1]
    assert call[2] == F.MAV_CMD_COMPONENT_ARM_DISARM
    assert call[4] == 0 and call[5] == F.FORCE_DISARM


def test_modes():
    for name, number in F.MODES.items():
        mav = FakeMav([Heartbeat(mode=number)])
        assert F.request_control(mav, name)
        assert mav.calls[0][1][-1] == number


def test_unconfirmed():
    mav = FakeMav([])
    assert not F.wait_for_state(mav, armed=True, timeout=0.01)


def test_unknown_mode():
    mav = FakeMav([])
    try:
        F.request_control(mav, "ACRO")
    except ValueError:
        pass
    else:
        raise AssertionError("unknown mode accepted")


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("PASS", name)
