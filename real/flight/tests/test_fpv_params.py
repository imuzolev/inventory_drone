#!/usr/bin/env python3
"""Замок на параметры-действия в fpv_params.py — без железа и без батареи.

Проверяется урок ERR-H-005 (06.09.2026):
  1. Параметр-ДЕЙСТВИЕ отличается от НАСТРОЙКИ. MOT_PWM_TYPE и FRAME_CLASS
     оживляют железо, ATC_ANGLE_MAX и FLTMODE1 — нет.
  2. При подключённой батарее запись действия ОТКЛОНЯЕТСЯ, а не «предупреждает».
  3. Молчание платы — тоже отказ.
  4. Настройки при батарее пишутся свободно.
  5. Обход существует, но только явный (--motors-may-move) и с предупреждением.
  6. cmd_apply возвращает НЕнулевой код и НЕ пишет ни одного параметра при отказе.

Запуск: py -3 -m pytest real/flight/tests/test_fpv_params.py -q
"""

import io
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "ardupilot"))

import fpv_params  # noqa: E402
from fpv_params import (  # noqa: E402
    BATTERY_VOLTS,
    battery_volts,
    is_motor_param,
    motor_guard,
)

_passed = 0
_failed = 0


def check(name, condition, detail=""):
    global _passed, _failed
    if condition:
        _passed += 1
        print("  ok   %s" % name)
    else:
        _failed += 1
        print("  FAIL %s %s" % (name, detail))


class FakeStatus:
    def __init__(self, volts):
        self.voltage_battery = int(volts * 1000)


class FakeMav:
    def __init__(self):
        self.sent = []

    def command_long_send(self, *a):
        self.sent.append(a)


class FakeLink:
    """Полётник, который сообщает напряжение. volts=None — молчит."""

    def __init__(self, volts):
        self.volts = volts
        self.mav = FakeMav()
        self.target_system = 1
        self.target_component = 1

    def recv_match(self, type=None, blocking=False, timeout=0):
        if self.volts is None:
            return None
        return FakeStatus(self.volts)


def run():
    global _passed, _failed
    _passed = 0
    _failed = 0
    orig_wait = fpv_params.BATTERY_WAIT
    fpv_params.BATTERY_WAIT = 0.2
    try:
        # --- 0. напряжение СПРАШИВАЕТСЯ, а не ожидается молча -----------------
        link = FakeLink(23.8)
        battery_volts(link)
        check(
            "перед ожиданием отправлен запрос",
            len(link.mav.sent) == 1,
            str(link.mav.sent),
        )
        check(
            "запрошен именно SYS_STATUS (команда 511, msgid 1)",
            bool(link.mav.sent)
            and link.mav.sent[0][2] == 511
            and link.mav.sent[0][4] == 1,
            str(link.mav.sent),
        )

        # --- 1. классификация -------------------------------------------------
        for name in (
            "MOT_PWM_TYPE",
            "FRAME_CLASS",
            "FRAME_TYPE",
            "ESC_CALIBRATION",
            "MOT_SPIN_ARM",
            "SERVO1_FUNCTION",
            "SERVO4_FUNCTION",
            "SERVO_BLH_RVMASK",
        ):
            check("%s — действие" % name, is_motor_param(name))
        for name in (
            "ATC_ANGLE_MAX",
            "FLTMODE1",
            "FS_THR_ENABLE",
            "COMPASS_ENABLE",
            "RC_OPTIONS",
            "AHRS_ORIENTATION",
            "SERVO1_MIN",
            "BATT_MONITOR",
        ):
            check("%s — настройка" % name, not is_motor_param(name))
        check("регистр не важен", is_motor_param("mot_pwm_type"))
        check(
            "SERVO1_MIN не спутан с SERVO1_FUNCTION",
            not is_motor_param("SERVO1_MIN"),
        )

        # --- 2. батарея подключена -> отказ -----------------------------------
        plan = [("MOT_PWM_TYPE", 6.0)]
        ok, note = motor_guard(FakeLink(23.8), plan, override=False)
        check("при батарее 23.8 В запись действия отклонена", not ok)
        check("в отказе названо напряжение", "23.8" in note, note)
        check("в отказе названо, что именно опасно", "MOT_PWM_TYPE" in note, note)
        check("в отказе есть ссылка на разбор", "ERR-H-005" in note, note)
        check("в отказе сказано, что делать", "Снимите батарею" in note, note)

        # --- 3. плата молчит -> тоже отказ ------------------------------------
        ok, note = motor_guard(FakeLink(None), plan, override=False)
        check("молчание платы — отказ, а не разрешение", not ok)
        check("сказано, что проверить нечем", "проверить нечем" in note, note)

        # --- 4. батарея снята -> можно ----------------------------------------
        ok, note = motor_guard(FakeLink(0.03), plan, override=False)
        check("без батареи (0.03 В) действие писать можно", ok)
        ok, _ = motor_guard(FakeLink(BATTERY_VOLTS - 0.1), plan, override=False)
        check("чуть ниже порога — можно", ok)
        ok, _ = motor_guard(FakeLink(BATTERY_VOLTS + 0.1), plan, override=False)
        check("чуть выше порога — нельзя", not ok)

        # --- 5. настройки замок не трогает ------------------------------------
        safe = [
            ("ATC_ANGLE_MAX", 30.0),
            ("FLTMODE3", 0.0),
            ("FS_THR_ENABLE", 3.0),
        ]
        ok, note = motor_guard(FakeLink(23.8), safe, override=False)
        check("настройки при батарее пишутся свободно", ok)
        check("и без лишнего шума", note == "", note)

        mixed = safe + [("FRAME_CLASS", 1.0)]
        ok, note = motor_guard(FakeLink(23.8), mixed, override=False)
        check("одно действие в плане отклоняет весь план", not ok)
        check(
            "названо именно оно",
            "FRAME_CLASS" in note and "FLTMODE3" not in note,
            note,
        )

        # --- 6. обход явный и громкий -----------------------------------------
        ok, note = motor_guard(FakeLink(23.8), plan, override=True)
        check("--motors-may-move разрешает", ok)
        check("но предупреждает", "motors-may-move" in note, note)
        check("и велит смотреть на моторы", "моторы" in note, note)

        # --- 7. cmd_apply: отказ означает НИ ОДНОЙ записи ---------------------
        calls = {"get": [], "set": []}

        def fake_get(m, name):
            calls["get"].append(name)
            return 0.0

        def fake_set(m, name, val):
            calls["set"].append((name, val))
            return val

        path = os.path.join(os.path.dirname(__file__), "_guard_tmp.param")
        with open(path, "w", encoding="utf-8") as f:
            f.write("# временный файл теста\nATC_ANGLE_MAX,30\nMOT_PWM_TYPE,6\n")

        real_get, real_set = fpv_params.get_param, fpv_params.set_param
        fpv_params.get_param, fpv_params.set_param = fake_get, fake_set
        out, stdout = io.StringIO(), sys.stdout
        sys.stdout = out
        try:
            code = fpv_params.cmd_apply(
                FakeLink(23.8),
                path,
                write=True,
                do_reboot=False,
                motors_may_move=False,
            )
        finally:
            sys.stdout = stdout
            fpv_params.get_param, fpv_params.set_param = real_get, real_set
            os.remove(path)

        check("cmd_apply вернул ненулевой код", code != 0, "код %s" % code)
        check("НИ ОДИН параметр не записан", calls["set"] == [], str(calls["set"]))
        check("в выводе виден отказ", "ОТКАЗ" in out.getvalue(), out.getvalue()[:200])
    finally:
        fpv_params.BATTERY_WAIT = orig_wait

    print(
        "test_fpv_params: %s (%d проверок)"
        % ("PASS" if not _failed else "FAIL", _passed + _failed)
    )
    assert not _failed, "%d проверок провалено" % _failed


def test_run():
    """Точка входа для pytest: проверки живут в run() на голых assert."""
    run()


if __name__ == "__main__":
    run()
