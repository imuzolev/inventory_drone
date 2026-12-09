#!/usr/bin/env python3
"""Проверка ориентации платы SoloGood F405 по ЗНАКАМ углов. Ничего не пишет в FC.

    python ahrs_check.py                             # с ноутбука по USB
    DRONE_FC=/dev/ttyS0 python3 ahrs_check.py        # с Orange Pi 5B

Как принято в ArduPilot:
    нос ВНИЗ                       -> тангаж ОТРИЦАТЕЛЬНЫЙ
    крен ВПРАВО (правый борт вниз) -> крен ПОЛОЖИТЕЛЬНЫЙ

На живом борту SoloGood F405 (`FlyFishRCF405`): `AHRS_ORIENTATION=14` (`ROLL_180_YAW_270`).
"""
import argparse
import math
import os
import sys
import time

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(errors="replace")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fc import connect, get_param  # noqa: E402

ORIENT_NAMES = {
    0: "None (плата стоит как нарисовано)",
    2: "Yaw90",
    4: "Yaw180 (развёрнута назад по курсу)",
    6: "Yaw270",
    8: "Roll180 (вверх ногами)",
    12: "Pitch180 (вверх ногами)",
    14: "Roll180Yaw270 (SoloGood F405 живой борт)",
}


def watch(m, axis, want_sign, prompt, thresh, timeout):
    """Ждать наклона по оси и вернуть знак отклика (или None)."""
    print("\n%s" % prompt)
    print(
        "   (порог %.0f°, %.0f с на попытку; Ctrl-C — прервать)" % (thresh, timeout)
    )
    t0 = time.time()
    best = 0.0
    while time.time() - t0 < timeout:
        msg = m.recv_match(type="ATTITUDE", blocking=True, timeout=1)
        if msg is None:
            continue
        val = math.degrees(msg.roll if axis == "roll" else msg.pitch)
        if abs(val) > abs(best):
            best = val
            print("   %s %+6.1f°   " % (axis, val), end="\r")
        if abs(val) >= thresh:
            print("   %s %+6.1f°   — засчитано" % (axis, val))
            ok = (val > 0) == (want_sign > 0)
            print(
                "   знак %s (ожидался %s) — %s"
                % (
                    "+" if val > 0 else "-",
                    "+" if want_sign > 0 else "-",
                    "ВЕРНО" if ok else "ОБРАТНЫЙ",
                )
            )
            return 1 if val > 0 else -1
    print("   наклон так и не превысил %.0f° (максимум %+.1f°)" % (thresh, best))
    return None


def verdict(pitch_sign, roll_sign, current):
    """Что означают полученные знаки."""
    print("\n" + "=" * 62)
    if pitch_sign is None or roll_sign is None:
        print("Вывод сделать не по чему: наклона не было. Повторить.")
        return 1
    pitch_ok = pitch_sign < 0
    roll_ok = roll_sign > 0
    if pitch_ok and roll_ok:
        print("✅ ЗНАКИ ВЕРНЫ. AHRS_ORIENTATION=%s подходит." % current)
        print("   Аппарат понимает свои оси так же, как их понимает пилот.")
        return 0
    if not pitch_ok and not roll_ok:
        print("🔴 ОБА ЗНАКА ОБРАТНЫЕ — плата развёрнута на 180° по курсу.")
        print("   Сейчас AHRS_ORIENTATION=%s." % current)
        return 2
    print(
        "🔴 ПЕРЕПУТАНЫ ОСИ: тангаж %s, крен %s."
        % ("верно" if pitch_ok else "обратный", "верно" if roll_ok else "обратный")
    )
    print("   Вероятен разворот на 90° или 270° (проверить AHRS_ORIENTATION).")
    return 2


def main(a):
    m = connect()
    cur = get_param(m, "AHRS_ORIENTATION")
    cur_i = None if cur is None else int(round(cur))
    print("AHRS_ORIENTATION = %s  %s" % (cur_i, ORIENT_NAMES.get(cur_i, "")))
    m.mav.command_long_send(
        m.target_system, m.target_component, 511, 0, 30, 50000, 0, 0, 0, 0, 0
    )
    time.sleep(1.0)
    while m.recv_match(blocking=False) is not None:
        pass

    print("\nПоставьте аппарат ровно в нормальную полётную позу.")
    msg = m.recv_match(type="ATTITUDE", blocking=True, timeout=5)
    if msg is None:
        print("🔴 ATTITUDE не приходит — нет связи с полётником.")
        sys.exit(2)
    print(
        "в покое: крен %+.1f°, тангаж %+.1f°"
        % (math.degrees(msg.roll), math.degrees(msg.pitch))
    )

    try:
        p = watch(
            m,
            "pitch",
            -1,
            "1) Наклоните аппарат НОСОМ ВНИЗ и подержите.",
            a.thresh,
            a.timeout,
        )
        print("\nВерните аппарат в ровное положение.")
        time.sleep(a.pause)
        while m.recv_match(blocking=False) is not None:
            pass
        r = watch(
            m,
            "roll",
            +1,
            "2) Накрените аппарат ВПРАВО (правый борт вниз).",
            a.thresh,
            a.timeout,
        )
    except KeyboardInterrupt:
        print("\nпрервано")
        sys.exit(1)
    code = verdict(p, r, cur_i)
    print("\n⚠️ После смены AHRS_ORIENTATION: перезагрузить плату")
    print("   и заново откалибровать гироскоп.")
    sys.exit(code)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--thresh", type=float, default=25.0, help="какой наклон считать засчитанным, °"
    )
    ap.add_argument(
        "--timeout", type=float, default=30.0, help="сколько ждать наклона, с"
    )
    ap.add_argument(
        "--pause", type=float, default=3.0, help="пауза между проверками, с"
    )
    main(ap.parse_args())
