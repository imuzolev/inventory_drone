#!/usr/bin/env python3
"""Знак стабилизации: как каждый выход отвечает на наклон. ⚠️ ВИНТЫ СНЯТЫ.

    python tilt_signs.py [секунды] [roll|pitch|yaw|all]   # запись + разбор
    python tilt_signs.py --csv <файл> [файл2 ...]         # разбор без железа

Замер ПАССИВНЫЙ: аппарат взводится с пульта в STABILIZE на газу чуть выше
холостого, оператор качает его руками, скрипт только читает.

Ожидания (SoloGood F405, FRAME_TYPE=12 BF_X):
    крен > 0    — правый бок вниз -> правые {1,2} вверх
    тангаж > 0  — нос вверх       -> задние {1,3} вверх
    нос вправо  — возврат влево   -> CW {1,4} вверх
"""
import csv
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fc  # noqa: E402
import numpy as np  # noqa: E402

ЛУЧ = {
    1: "задний правый",
    2: "передний правый",
    3: "задний левый",
    4: "передний левый",
}
ЖДЁМ = {1: (+1, +1, +1), 2: (+1, -1, -1), 3: (-1, +1, -1), 4: (-1, -1, +1)}
MIN_OUT, MAX_OUT = 1120, 1980
STICK_TOL = 120
COVER_MIN = 40
NEED = {
    "roll": ["крен-", "крен+"],
    "pitch": ["танг-", "танг+"],
    "yaw": ["рыск"],
    "all": ["крен-", "крен+", "танг-", "танг+", "рыск"],
}
COLS = ["roll", "pitch", "yawd", "gr", "gp", "gy", "thr", "o1", "o2", "o3", "o4"]

MAVLINK_MSG_ID_HEARTBEAT = 0
MAVLINK_MSG_ID_ATTITUDE = 30
MAVLINK_MSG_ID_SERVO_OUTPUT_RAW = 36
MAVLINK_MSG_ID_RC_CHANNELS = 65
MAV_TYPE_GCS = 6
MAV_AUTOPILOT_INVALID = 8


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def record(secs, path, need):
    m = fc.connect(timeout=25)
    for mid in (
        MAVLINK_MSG_ID_ATTITUDE,
        MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,
        MAVLINK_MSG_ID_RC_CHANNELS,
        MAVLINK_MSG_ID_HEARTBEAT,
    ):
        fc.request_stream(m, mid, 40000)

    att = rc = None
    armed = False
    yaw0 = None
    rows = []
    skip = {"не взведён": 0, "стик не в центре": 0, "выход на упоре": 0}
    cover = dict.fromkeys(["крен-", "крен+", "танг-", "танг+", "рыск"], 0)

    print("ЗАПИСЬ %.0f с ВЗВЕДЁННОГО времени — часы идут только под взводом." % secs)
    print("Набрать надо: %s, по %d отсчётов." % (", ".join(need), COVER_MIN))
    print("Качать туда-обратно по 3-4 раза, до ±20° В ОБЕ СТОРОНЫ, по одной оси.\n", flush=True)

    t0 = last = tprev = time.time()
    armed_s = 0.0
    while armed_s < secs and time.time() - t0 < secs + 180:
        msg = m.recv_match(
            type=["ATTITUDE", "SERVO_OUTPUT_RAW", "RC_CHANNELS", "HEARTBEAT"],
            blocking=True,
            timeout=1,
        )
        now = time.time()
        if armed:
            armed_s += now - tprev
        tprev = now
        if now - last >= 1.0:
            last = now
            m.mav.heartbeat_send(MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, 0)
            print(
                "  %s осталось %2.0f с  %4d | %s"
                % (
                    "ВЗВЕДЁН" if armed else "   —   ",
                    secs - armed_s,
                    len(rows),
                    "  ".join("%s %d" % (k, v) for k, v in cover.items()),
                ),
                flush=True,
            )
        if all(cover[k] >= COVER_MIN for k in need):
            print("\n>> набрано по всем нужным сторонам, останавливаюсь", flush=True)
            break
        if not msg:
            continue

        kind = msg.get_type()
        if kind == "HEARTBEAT":
            armed = bool(msg.base_mode & fc.MAV_MODE_FLAG_SAFETY_ARMED)
        elif kind == "ATTITUDE":
            att = msg
        elif kind == "RC_CHANNELS":
            rc = msg
        elif kind == "SERVO_OUTPUT_RAW":
            if att is None or rc is None:
                continue
            if not armed:
                skip["не взведён"] += 1
                continue
            r, p = math.degrees(att.roll), math.degrees(att.pitch)
            if abs(r) > 100 or abs(p) > 100:
                print(
                    "!! аппарат не в полётном положении (крен %+.0f тангаж %+.0f)"
                    % (r, p)
                )
                sys.exit(1)
            if (
                abs(rc.chan1_raw - 1500) > STICK_TOL
                or abs(rc.chan2_raw - 1500) > STICK_TOL
                or abs(rc.chan4_raw - 1500) > STICK_TOL
            ):
                skip["стик не в центре"] += 1
                continue
            out = [msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw]
            if min(out) < MIN_OUT or max(out) > MAX_OUT:
                skip["выход на упоре"] += 1
                continue
            y = math.degrees(att.yaw)
            if yaw0 is None:
                yaw0 = y
            rows.append(
                [
                    r,
                    p,
                    wrap(y - yaw0),
                    math.degrees(att.rollspeed),
                    math.degrees(att.pitchspeed),
                    math.degrees(att.yawspeed),
                    float(rc.chan3_raw),
                ]
                + out
            )
            if r < -12:
                cover["крен-"] += 1
            if r > +12:
                cover["крен+"] += 1
            if p < -12:
                cover["танг-"] += 1
            if p > +12:
                cover["танг+"] += 1
            if abs(rows[-1][2]) > 10:
                cover["рыск"] += 1

    print("\nотброшено: " + ", ".join("%s %d" % (k, v) for k, v in skip.items()))
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(COLS)
        w.writerows(rows)
    print("сырьё: %s (%d строк)" % (path, len(rows)))
    return rows


def analyse(rows):
    print("\nгодных отсчётов: %d" % len(rows))
    if len(rows) < 80:
        print("МАЛО ДАННЫХ — вывод делать нельзя.")
        return
    D = np.array(rows, dtype=float)
    R, P, Y = D[:, 0], D[:, 1], D[:, 2]
    GR, GP, GY, T = D[:, 3], D[:, 4], D[:, 5], D[:, 6]
    print(
        "размах: крен %+.0f..%+.0f  тангаж %+.0f..%+.0f  рыскание %+.0f..%+.0f"
        % (R.min(), R.max(), P.min(), P.max(), Y.min(), Y.max())
    )
    cover = {
        "крен-": int((R < -12).sum()),
        "крен+": int((R > 12).sum()),
        "танг-": int((P < -12).sum()),
        "танг+": int((P > 12).sum()),
        "рыск": int((abs(Y) > 10).sum()),
    }
    print("покрытие: " + "  ".join("%s %d" % (k, v) for k, v in cover.items()))
    thin = [k for k, v in cover.items() if v < COVER_MIN]
    if thin:
        print("!! МАЛО НАКЛОНА: %s — по этим осям вывод ненадёжен" % ", ".join(thin))

    A = np.column_stack([R, P, Y, GR, GP, GY, T - T.mean(), np.ones(len(R))])
    norm = A[:, :7] / (A[:, :7].std(axis=0) + 1e-9)
    cond = np.linalg.cond(norm)
    print(
        "обусловленность: %.1f  (%s)"
        % (cond, "хорошо" if cond < 15 else "оси перемешаны, коэффициенты смазаны")
    )

    судим = {
        "крен": cover["крен-"] >= COVER_MIN and cover["крен+"] >= COVER_MIN,
        "тангаж": cover["танг-"] >= COVER_MIN and cover["танг+"] >= COVER_MIN,
    }
    print("\n         мкс на градус угла          мкс на °/с скорости")
    print("  выход  луч                крен  тангаж   рыск |   крен  тангаж   R2   вердикт")
    bad = []
    for i in range(4):
        out = D[:, 7 + i]
        coef = np.linalg.lstsq(A, out, rcond=None)[0]
        resid = out - A @ coef
        r2 = 1.0 - resid.var() / out.var() if out.var() > 1e-9 else 0.0
        cr, cp, cy, kr, kp = coef[0], coef[1], coef[2], coef[3], coef[4]
        er, ep, _ = ЖДЁМ[i + 1]
        плохо = (судим["крен"] and cr * er <= 0.5) or (
            судим["тангаж"] and cp * ep <= 0.5
        )
        if плохо:
            bad.append(i + 1)
            вердикт = "!! ПРОВЕРИТЬ"
        elif судим["крен"] and судим["тангаж"]:
            вердикт = "OK"
        elif судим["крен"] or судим["тангаж"]:
            вердикт = "OK (только %s)" % ("крен" if судим["крен"] else "тангаж")
        else:
            вердикт = "нет данных"
        print(
            "    %d    %-16s %+6.2f  %+6.2f  %+6.2f | %+6.2f  %+6.2f  %5.2f   %s"
            % (i + 1, ЛУЧ[i + 1], cr, cp, cy, kr, kp, r2, вердикт)
        )
    print(
        "\n  ждали:  "
        + "   ".join(
            "%d: кр%+d тан%+d рыск%+d" % (k, v[0], v[1], v[2])
            for k, v in sorted(ЖДЁМ.items())
        )
    )
    if bad:
        print("\nНЕ СОШЛИСЬ ВЫХОДЫ: %s" % bad)
    elif судим["крен"] and судим["тангаж"]:
        print("\nВСЕ ЧЕТЫРЕ СОШЛИСЬ — микшер и раскладка согласованы")
    else:
        print("\nПОКА НЕЧЕГО СУДИТЬ: не набрано покрытие, докачай недостающие оси")


def load(paths):
    rows = []
    for path in paths:
        with open(path, encoding="utf-8") as f:
            reader = csv.reader(f)
            next(reader)
            rows += [[float(x) for x in r] for r in reader if r]
    return rows


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] == "--csv":
        analyse(load(sys.argv[2:]))
    else:
        secs = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
        axis = sys.argv[2] if len(sys.argv) > 2 else "all"
        analyse(record(secs, fc.next_log("tiltsigns"), NEED[axis]))
