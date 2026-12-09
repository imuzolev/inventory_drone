#!/usr/bin/env python3
"""Логика передачи управления «пульт <-> Pi» без железа, моторов и пульта.

Проверяется то, что в поле стоит дорого:
  1. Тумблер меняет управляющего СКОЛЬКО УГОДНО раз подряд.
  2. Возврат управления — ЯВНАЯ команда rc_release, а не «перестали слать».
     Полётник держит последнюю подмену до истечения RC_OVERRIDE_TIME, и всё
     это время аппарат слушался бы Pi, хотя пилот уже щёлкнул тумблер.
  3. Управление берётся только в мультироторных режимах: подмена стиков в
     LOITER/RTL опирается на позиционную оценку, которой у нас нет.
  4. Смена режима пилотом под Pi немедленно возвращает управление: газ
     подхвачен один раз, а в новом режиме то же число значит другое.
  5. Передача без рывка по всем четырём стикам, а не только по газу.
  6. Гистерезис тумблера: дребезг у порога не мигает управляющим.
  7. Сработавший порог не отдаётся обратно сам, и пропажа пульта его не снимает.
  8. Скрипт нигде не разоружает: в воздухе disarm — это падение.

Запуск: py -3 -m pytest real/flight/tests/test_fpv_handoff.py -q
"""

import argparse
import io
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "ardupilot"))

import fc  # noqa: E402
import fpv_handoff  # noqa: E402
from fpv_handoff import (  # noqa: E402
    RELEASE,
    Supervisor,
    phase_at,
    plan_for,
    tilt_deg,
)

# Режимы ArduCopter (SoloGood F405 / ArduCopter V4.8.0-dev).
# ⚠️ Ловушка: MANUAL в ArduPlane имел номер 0, а в ArduCopter 0 — это
# STABILIZE, то есть РАБОЧИЙ режим.
MODE_STABILIZE = 0
MODE_ALT_HOLD = 2
MODE_LOITER = 5
MODE_RTL = 6
MODE_LAND = 9
MODE_BRAKE = 17
MODE_THROW = 18
TRIM = 1500
HOVER = 1480  # намеренно НЕ 1500: середина реального диапазона газа

_passed = 0
_failed = 0


class FakeMav:
    def __init__(self):
        self.sent = []
        self.last_param = None

    def rc_channels_override_send(self, sysid, compid, *chans):
        self.sent.append(chans)

    def param_request_read_send(self, sysid, compid, name, index):
        self.last_param = name.decode() if isinstance(name, bytes) else name


class FakeLink:
    target_system = 1
    target_component = 1

    def __init__(self):
        self.mav = FakeMav()


def check(name, condition, detail=""):
    global _passed, _failed
    if condition:
        _passed += 1
    else:
        _failed += 1
        print("  FAIL: %s%s" % (name, " — %s" % detail if detail else ""))


def cfg(**kw):
    d = dict(
        do="level",
        settle=3.0,
        hold=2.0,
        deflect=60,
        sw_ch=7,
        sw_hi=1700,
        sw_lo=1600,
        max_sec=0.0,
        max_angle=35.0,
        max_rate=400.0,
        min_volt=21.0,
        rc_timeout=0.5,
        tel_timeout=1.0,
        rc_probe=0.05,
        start_timeout=1.0,
        max_override_time=3.0,
        allow_no_timeout=False,
        deflect_thr=0,
        go_ch=0,
        go_hi=1700,
        go_lo=1600,
        go_wait=0.0,
        take_mode="any",
    )
    d.update(kw)
    return argparse.Namespace(**d)


class Msg:
    def __init__(self, kind, **kw):
        self._kind = kind
        self.__dict__.update(kw)

    def get_type(self):
        return self._kind


def rc_frame(sw, chancount=8, go=None, go_ch=8):
    """Кадр RC_CHANNELS с тумблером передачи на канале 7."""
    kw = dict(("chan%d_raw" % i, 1500) for i in range(1, 19))
    kw["chan7_raw"] = sw
    if go is not None:
        kw["chan%d_raw" % go_ch] = go
    kw["chancount"] = chancount
    return Msg("RC_CHANNELS", **kw)


class FakeFC:
    """Полётник, отвечающий заранее заданным. Нужен, чтобы проверить стартовые
    отказы preflight: в поле они не видны, аппарат просто ведёт себя не так."""

    target_system = 1
    target_component = 1

    def __init__(self, params=None, frames=None):
        self.params = params or {}
        self.frames = frames or []
        self.mav = FakeMav()
        self._i = 0

    def recv_match(self, type=None, blocking=False, timeout=None):
        kinds = [type] if isinstance(type, str) else list(type or [])
        if "PARAM_VALUE" in kinds:
            name = self.mav.last_param
            if name in self.params:
                return Msg("PARAM_VALUE", param_id=name, param_value=self.params[name])
            return None
        if "RC_CHANNELS" in kinds and self.frames:
            f = self.frames[min(self._i, len(self.frames) - 1)]
            self._i += 1
            return f
        return None


def quiet(fn, *args, **kw):
    """Выполнить, проглотив печать; вернуть (результат|SystemExit, текст)."""
    out = io.StringIO()
    stdout, sys.stdout = sys.stdout, out
    try:
        res = fn(*args, **kw)
    except SystemExit as e:
        res = e
    finally:
        sys.stdout = stdout
    return res, out.getvalue()


def state(
    sw=1000,
    mode=MODE_ALT_HOLD,
    roll_in=TRIM,
    pitch_in=TRIM,
    yaw_in=TRIM,
    thr_in=TRIM,
    tilt=0.0,
    rate=0.0,
    volts=24.0,
    rc_age=0.0,
    att_age=0.0,
    go=1000,
    rc_health=None,
    armed=False,
):
    return dict(
        sw=sw,
        go=go,
        mode=mode,
        roll_in=roll_in,
        pitch_in=pitch_in,
        yaw_in=yaw_in,
        thr_in=thr_in,
        tilt=tilt,
        rate=rate,
        volts=volts,
        rc_age=rc_age,
        att_age=att_age,
        rc_health=rc_health,
        armed=armed,
    )


def sup(**kw):
    return Supervisor(cfg(**kw), HOVER)


def run():
    global _passed, _failed
    _passed = 0
    _failed = 0

    # --- 1. Базовая смена управляющего ---------------------------------------
    s = sup()
    cmd, _ = s.step(0.0, state(sw=1000))
    check("на старте управление у пилота", cmd is None and not s.pi_rules)

    cmd, ev = s.step(1.0, state(sw=1900))
    check("тумблер вверх -> ПРИНЯТО", ev is not None and "ПРИНЯТО" in ev, str(ev))
    check(
        "команда на стики уходит ТЕМ ЖЕ шагом, а не следующим",
        isinstance(cmd, tuple),
        str(cmd),
    )
    cmd, _ = s.step(1.1, state(sw=1900))
    check("после приёма команды продолжают идти", isinstance(cmd, tuple), str(cmd))

    # 2. Возврат — ЯВНЫЙ rc_release, и ровно один раз.
    cmd, ev = s.step(2.0, state(sw=1000))
    check("тумблер вниз -> RELEASE, а не молчание", cmd is RELEASE, str(cmd))
    check(
        "тумблер вниз -> ВОЗВРАЩЕНО",
        ev is not None and "ВОЗВРАЩЕНО" in ev,
        str(ev),
    )
    cmd, ev = s.step(2.1, state(sw=1000))
    check("RELEASE не повторяется каждый шаг", cmd is None and ev is None, str(cmd))
    check("после возврата база стиков забыта", s.base is None)

    # 3. Сколько угодно раз подряд.
    s = sup()
    takes = releases = 0
    t = 0.0
    for _ in range(5):
        t += 1.0
        _, ev = s.step(t, state(sw=1900))
        takes += 1 if ev and "ПРИНЯТО" in ev else 0
        t += 1.0
        cmd, _ = s.step(t, state(sw=1000))
        releases += 1 if cmd is RELEASE else 0
    check("5 переключений туда — 5 приёмов", takes == 5, "принято %d" % takes)
    check(
        "5 переключений обратно — 5 RELEASE", releases == 5, "отдано %d" % releases
    )

    # --- 2. Только мультироторные режимы -------------------------------------
    for mode, label in (
        (MODE_LOITER, "LOITER"),
        (MODE_RTL, "RTL"),
        (MODE_BRAKE, "BRAKE"),
        (MODE_THROW, "THROW"),
        (None, "режим неизвестен"),
    ):
        s = sup()
        cmd, ev = s.step(0.0, state(sw=1900, mode=mode))
        check(
            "в %s управление не берётся" % label,
            cmd is None and not s.pi_rules,
            str(cmd),
        )
        check(
            "в %s сказано почему" % label,
            ev is not None and "НЕ БЕРУ" in ev,
            str(ev),
        )
        cmd, ev = s.step(0.1, state(sw=1900, mode=mode))
        check("отказ в %s не спамит каждый шаг" % label, ev is None, str(ev))

    # В полёте передача разрешена только в ALT_HOLD.
    s = sup(take_mode="alt_hold")
    cmd, ev = s.step(0.0, state(sw=1900, mode=MODE_STABILIZE))
    check(
        "лётная конфигурация не берёт управление в STABILIZE",
        cmd is None and not s.pi_rules,
        str(cmd),
    )
    check(
        "и говорит, что дело в режиме",
        ev is not None and "ALT_HOLD" in ev,
        str(ev),
    )
    s = sup(take_mode="alt_hold")
    cmd, _ = s.step(0.0, state(sw=1900, mode=MODE_ALT_HOLD))
    check("в ALT_HOLD лётная конфигурация берёт", s.pi_rules)
    s = sup(take_mode="any")
    cmd, _ = s.step(0.0, state(sw=1900, mode=MODE_STABILIZE))
    check("стендовая (--take-mode any) берёт и в STABILIZE", s.pi_rules)

    for mode, label in ((MODE_ALT_HOLD, "ALT_HOLD"), (MODE_STABILIZE, "STABILIZE")):
        s = sup()
        s.step(0.0, state(sw=1900, mode=mode))
        check("в %s управление берётся" % label, s.pi_rules)

    # --- 3. Смена режима под Pi ----------------------------------------------
    s = sup()
    s.step(0.0, state(sw=1900, mode=MODE_ALT_HOLD))
    cmd, ev = s.step(1.0, state(sw=1900, mode=MODE_STABILIZE))
    check("смена режима под Pi -> RELEASE", cmd is RELEASE, str(cmd))
    check(
        "смена режима под Pi -> сказано что случилось",
        ev is not None and "режим сменён" in ev,
        str(ev),
    )
    check("смена режима блокирует повторный вход", s.blocked and not s.pi_rules)

    # --- 4. Передача без рывка по всем четырём стикам ------------------------
    s = sup()
    s.step(
        0.0,
        state(
            sw=1900,
            mode=MODE_ALT_HOLD,
            roll_in=1560,
            pitch_in=1440,
            yaw_in=1520,
            thr_in=1234,
        ),
    )
    cmd, _ = s.step(
        0.1,
        state(
            sw=1900,
            mode=MODE_ALT_HOLD,
            roll_in=1560,
            pitch_in=1440,
            yaw_in=1520,
            thr_in=1234,
        ),
    )
    check("крен подхвачен у пилота, а не сброшен в 1500", cmd[0] == 1560, str(cmd))
    check("тангаж подхвачен у пилота", cmd[1] == 1440, str(cmd))
    check("рыскание подхвачено у пилота", cmd[3] == 1520, str(cmd))
    check(
        "в ALT_HOLD газ = середина диапазона, а не константа 1500",
        cmd[2] == HOVER,
        str(cmd),
    )

    s = sup()
    s.step(0.0, state(sw=1900, mode=MODE_STABILIZE, thr_in=1234))
    cmd, _ = s.step(0.1, state(sw=1900, mode=MODE_STABILIZE, thr_in=1234))
    check("в STABILIZE газ = последний стик пилота", cmd[2] == 1234, str(cmd))

    s = sup()
    cmd, ev = s.step(0.0, state(sw=1900, mode=MODE_STABILIZE, thr_in=None))
    check(
        "без известных стиков управление не берём",
        cmd is None and not s.pi_rules and "НЕ БЕРУ" in str(ev),
        str(ev),
    )

    # Упражнение отсчитывается от подхваченной базы, а не от центра.
    s = sup(do="pitch", settle=1.0, hold=2.0, deflect=60)
    s.step(0.0, state(sw=1900, pitch_in=1440, roll_in=1560))
    cmd, _ = s.step(1.5, state(sw=1900, pitch_in=1440, roll_in=1560))
    check("ступенька прибавляется к базе тангажа", cmd[1] == 1440 + 60, str(cmd))
    check("крен в упражнении по тангажу держится на базе", cmd[0] == 1560, str(cmd))
    cmd, _ = s.step(4.5, state(sw=1900, pitch_in=1440, roll_in=1560))
    check("обратная ступенька тоже от базы", cmd[1] == 1440 - 60, str(cmd))

    # --- 5. Гистерезис тумблера ----------------------------------------------
    s = sup()
    cmd, _ = s.step(0.0, state(sw=1650))
    check("между порогами и без владения — не берём", cmd is None and not s.pi_rules)
    s.step(1.0, state(sw=1900))
    cmd, _ = s.step(2.0, state(sw=1650))
    check(
        "между порогами и во владении — держим",
        isinstance(cmd, tuple) and s.pi_rules,
        str(cmd),
    )
    cmd, _ = s.step(3.0, state(sw=1550))
    check("ниже sw_lo — отдаём", cmd is RELEASE, str(cmd))

    # --- 6. Пороги ------------------------------------------------------------
    for label, bad in (
        ("наклону", state(sw=1900, tilt=40.0)),
        ("скорости", state(sw=1900, rate=500.0)),
        ("напряжению", state(sw=1900, volts=20.0)),
        ("молчанию телеметрии", state(sw=1900, att_age=3.0)),
    ):
        s = sup()
        s.step(0.0, state(sw=1900))
        cmd, ev = s.step(1.0, bad)
        check("порог по %s -> RELEASE" % label, cmd is RELEASE, str(cmd))
        check(
            "порог по %s -> СБРОС в логе" % label,
            ev is not None and "СБРОС" in ev,
            str(ev),
        )
        check("порог по %s -> блокировка" % label, s.blocked)

    s = sup()
    s.step(0.0, state(sw=1900))
    cmd, ev = s.step(1.0, state(sw=1900, volts=0.0))
    check("нулевое напряжение не считается разрядом", isinstance(cmd, tuple), str(ev))

    # Блокировка снимается только осознанным щелчком вниз по живому пульту.
    s = sup()
    s.step(0.0, state(sw=1900))
    s.step(1.0, state(sw=1900, tilt=40.0))
    cmd, _ = s.step(1.5, state(sw=1900))
    check(
        "после сброса тумблер вверху НЕ возвращает управление Pi",
        cmd is None and not s.pi_rules,
    )
    s.step(2.0, state(sw=1900, rc_age=2.0))  # пульт мигнул
    cmd, _ = s.step(3.0, state(sw=1900))
    check(
        "пропажа пульта НЕ снимает блокировку",
        cmd is None and not s.pi_rules and s.blocked,
    )
    s.step(4.0, state(sw=1000))  # осознанный щелчок вниз
    s.step(5.0, state(sw=1900))
    check("после цикла тумблера управление берётся снова", s.pi_rules)

    # --- 7. Молчание линии FC<->Pi --------------------------------------------
    s = sup()
    s.step(0.0, state(sw=1900))
    cmd, ev = s.step(1.0, state(sw=1900, rc_age=2.0))
    check("молчание линии FC<->Pi -> RELEASE", cmd is RELEASE, str(cmd))
    check(
        "молчание линии названо в событии",
        ev is not None and "линия FC<->Pi" in ev,
        str(ev),
    )

    s = sup()
    cmd, _ = s.step(0.0, state(sw=1900, rc_age=2.0))
    check(
        "без свежих RC_CHANNELS управление не берём",
        cmd is None and not s.pi_rules,
    )

    # --- 8. Предел одного владения -------------------------------------------
    s = sup(max_sec=10.0)
    s.step(0.0, state(sw=1900))
    cmd, ev = s.step(11.0, state(sw=1900))
    check(
        "выдержка max_sec возвращает управление",
        cmd is RELEASE and "выдержка" in str(ev),
        str(ev),
    )

    s = sup(max_sec=0.0)
    s.step(0.0, state(sw=1900))
    cmd, _ = s.step(10000.0, state(sw=1900))
    check("max_sec=0 — предела нет", isinstance(cmd, tuple), str(cmd))

    # --- 8a. Страница без пульта, живой пульт главнее -------------------------
    no_rc = state(sw=None, rc_age=None, rc_health=False, armed=True)
    s = sup(allow_no_rc=True, take_mode="alt_hold")
    cmd, _ = s.step(0.0, no_rc)
    check(
        "без явного ARM со страницы headless не берёт управление",
        cmd is None and not s.pi_rules,
        str(cmd),
    )

    s.operator_pi = True
    cmd, ev = s.step(0.1, state(sw=None, rc_age=None, rc_health=False, armed=False))
    check(
        "headless ждёт подтверждённый ARM",
        cmd is None and not s.pi_rules and "ждёт ARM" in str(ev),
        str(ev),
    )
    cmd, ev = s.step(
        0.2,
        state(
            sw=None, rc_age=None, rc_health=False, armed=True, mode=MODE_STABILIZE
        ),
    )
    check(
        "headless не работает в STABILIZE",
        cmd is None and not s.pi_rules and "ALT_HOLD" in str(ev),
        str(ev),
    )
    cmd, ev = s.step(0.3, no_rc)
    check(
        "после ARM в ALT_HOLD страница берёт управление без пульта",
        isinstance(cmd, tuple) and s.pi_rules,
        str(ev),
    )
    check(
        "headless начинает с нейтральных стиков и hover gas",
        cmd == (TRIM, TRIM, HOVER, TRIM),
        str(cmd),
    )
    cmd, ev = s.step(1.0, state(sw=0, rc_age=0.0, rc_health=True, armed=True))
    check(
        "health от собственной подмены не выдаётся за живой пульт",
        isinstance(cmd, tuple) and s.pi_rules,
        str(ev),
    )
    cmd, ev = s.step(1.1, state(sw=1000, rc_age=0.0, rc_health=True, armed=True))
    check(
        "живой пульт с тумблером внизу немедленно забирает управление",
        cmd is RELEASE and not s.pi_rules,
        str(ev),
    )
    check(
        "возврат живому пульту записан в журнал",
        ev is not None and "ВОЗВРАЩЕНО ПИЛОТУ" in ev,
        str(ev),
    )

    s = sup(allow_no_rc=True, take_mode="alt_hold", max_sec=1.0)
    s.operator_pi = True
    s.step(0.0, no_rc)
    cmd, ev = s.step(10.0, no_rc)
    check(
        "предел владения не обрывает управление со страницы без пульта",
        isinstance(cmd, tuple) and s.pi_rules,
        str(ev),
    )

    # --- 9. Планы упражнений --------------------------------------------------
    for do in ("pitch", "roll"):
        plan = plan_for(do, 3.0, 2.0)
        finite = [p for p in plan if p[0] != float("inf")]
        check("%s: сумма крена нулевая" % do, sum(p[1] for p in finite) == 0)
        check("%s: сумма тангажа нулевая" % do, sum(p[2] for p in finite) == 0)
        plus = sum(p[0] for p in finite if p[1] > 0 or p[2] > 0)
        minus = sum(p[0] for p in finite if p[1] < 0 or p[2] < 0)
        check(
            "%s: плюс и минус равны по времени" % do,
            plus == minus,
            "%s vs %s" % (plus, minus),
        )
        check(
            "%s: план заканчивается ровным полётом" % do,
            phase_at(plan, 1e6) == (0, 0, 0, "конец"),
        )

    check(
        "level — одна бесконечная ровная фаза",
        phase_at(plan_for("level", 3.0, 2.0), 1e6) == (0, 0, 0, "ровно"),
    )

    # motors: стендовый обход (ВИНТЫ СНЯТЫ).
    plan = plan_for("motors", 3.0, 3.0)
    corners = [(p[1], p[2], p[0]) for p in plan if p[1] or p[2]]
    check("motors: четыре угла", len(corners) == 4, str(corners))
    check("motors: все углы разные", len({(c[0], c[1]) for c in corners}) == 4)
    check(
        "motors: на каждом моторе ровно --hold секунд",
        all(c[2] == 3.0 for c in corners),
        str(corners),
    )
    ring = [(c[0], c[1]) for c in corners]
    check(
        "motors: обход круговой (сосед отличается одной осью)",
        all(
            sum(1 for x, y in zip(ring[i], ring[(i + 1) % 4]) if x != y) == 1
            for i in range(4)
        ),
        str(ring),
    )
    check(
        "motors: суммарный наклон нулевой",
        sum(c[0] for c in corners) == 0 and sum(c[1] for c in corners) == 0,
    )
    check(
        "motors: газ не трогается ни в одной фазе",
        all(p[3] == 0 for p in plan),
    )

    for mode, label in (
        (MODE_STABILIZE, "STABILIZE"),
        (MODE_ALT_HOLD, "ALT_HOLD"),
        (MODE_LAND, "LAND"),
    ):
        s = sup(do="motors")
        _, ev = s.step(0.0, state(sw=1900, mode=mode))
        check(
            "motors в %s — принято" % label,
            ev is not None and "ПРИНЯТО" in ev,
            str(ev),
        )
        check("motors в %s — управление у Pi" % label, s.pi_rules)

    # --- 9б. Второй тумблер: «выполняй» ---------------------------------------
    GO = dict(do="pitch", go_ch=8, settle=3.0, hold=2.0, deflect=60)

    s = sup(**GO)
    cmd, _ = s.step(0.0, state(sw=1900, go=1000))
    check(
        "после передачи упражнение НЕ начинается само",
        cmd == (TRIM, TRIM, HOVER, TRIM),
        str(cmd),
    )
    check("фаза говорит, чего ждём", "жду ch8" in s.phase, s.phase)
    cmd, _ = s.step(9.0, state(sw=1900, go=1000))
    check(
        "и через девять секунд всё ещё держит ровно",
        cmd == (TRIM, TRIM, HOVER, TRIM),
        str(cmd),
    )

    cmd, ev = s.step(10.0, state(sw=1900, go=1900))
    check("щелчок ch8 -> ПОШЛО", ev is not None and "ПОШЛО" in ev, str(ev))
    cmd, _ = s.step(13.5, state(sw=1900, go=1900))
    check(
        "упражнение отсчитывается от щелчка, а не от передачи",
        cmd[1] == TRIM + 60,
        str(cmd) + " " + s.phase,
    )

    cmd, ev = s.step(14.0, state(sw=1900, go=1000))
    check(
        "ch8 вниз -> упражнение отменено",
        ev is not None and "отменено" in ev,
        str(ev),
    )
    check("но управление ОСТАЁТСЯ у Pi", s.pi_rules and isinstance(cmd, tuple))
    check("и стики вернулись к базе", cmd == (TRIM, TRIM, HOVER, TRIM), str(cmd))

    cmd, ev = s.step(15.0, state(sw=1900, go=1900))
    check(
        "повторный щелчок ch8 запускает упражнение заново",
        ev is not None and "ПОШЛО" in ev,
        str(ev),
    )
    cmd, _ = s.step(15.1, state(sw=1900, go=1900))
    check(
        "заново — это с начала плана, а не с середины",
        cmd == (TRIM, TRIM, HOVER, TRIM),
        str(cmd) + " " + s.phase,
    )

    # Тумблер, поднятый ДО передачи, упражнение не запускает.
    s = sup(**GO)
    s.step(0.0, state(sw=1900, go=1900))
    cmd, _ = s.step(5.0, state(sw=1900, go=1900))
    check(
        "ch8, поднятый заранее, упражнение не запускает",
        cmd == (TRIM, TRIM, HOVER, TRIM),
        str(cmd) + " " + s.phase,
    )
    s.step(6.0, state(sw=1900, go=1000))
    _, ev = s.step(7.0, state(sw=1900, go=1900))
    check(
        "после осознанного вниз-вверх — запускает",
        ev is not None and "ПОШЛО" in ev,
        str(ev),
    )

    # Окно ожидания щелчка.
    s = sup(go_wait=20.0, **GO)
    s.step(0.0, state(sw=1900, go=1000))
    cmd, _ = s.step(19.0, state(sw=1900, go=1000))
    check("до --go-wait ждём", isinstance(cmd, tuple), str(cmd))
    cmd, ev = s.step(21.0, state(sw=1900, go=1000))
    check(
        "не дождались щелчка -> управление пилоту",
        cmd is RELEASE and "не разрешили" in str(ev),
        str(ev),
    )
    check("и повторный вход только через тумблер передачи", s.blocked)

    # Отмена упражнения окно ожидания перезапускает.
    s = sup(go_wait=20.0, **GO)
    s.step(0.0, state(sw=1900, go=1000))
    s.step(5.0, state(sw=1900, go=1900))
    s.step(10.0, state(sw=1900, go=1000))
    cmd, _ = s.step(25.0, state(sw=1900, go=1000))
    check("после отмены окно ожидания считается заново", isinstance(cmd, tuple), str(cmd))

    # Без второго тумблера план идёт сразу, без промежуточных фаз.
    s = sup(do="pitch", go_ch=0)
    cmd, _ = s.step(0.0, state(sw=1900))
    check("--go-ch 0: упражнение начинается сразу", s.go_ok)
    check(
        "передача не добавляет фазу или задержку перед планом",
        s.phase == "ровно" and s.t_go == 0.0 and cmd == (TRIM, TRIM, HOVER, TRIM),
        s.phase + " " + str(cmd),
    )

    # При втором тумблере до его щелчка только нейтральная команда.
    s = sup(go_ch=8, do="pitch")
    cmd, _ = s.step(0.0, state(sw=1900, mode=MODE_ALT_HOLD))
    check(
        "ожидание ch8 начинается сразу после передачи",
        s.phase == "ровно, жду ch8"
        and s.t_wait == 0.0
        and cmd == (TRIM, TRIM, HOVER, TRIM),
        s.phase + " " + str(cmd),
    )
    s.step(1.0, state(sw=1900, go=1900, mode=MODE_ALT_HOLD))
    cmd, _ = s.step(3.9, state(sw=1900, go=1900, mode=MODE_ALT_HOLD))
    check(
        "упражнение отсчитывается непосредственно от щелчка ch8",
        s.t_go == 1.0 and s.phase == "ровно",
        s.phase,
    )

    # --- 10. Геометрия наклона ------------------------------------------------
    check("ровно = 0°", abs(tilt_deg(0.0, 0.0)) < 1e-6)
    check("крен 30° = 30°", abs(tilt_deg(0.5236, 0.0) - 30.0) < 0.1)
    check("тангаж 30° = 30°", abs(tilt_deg(0.0, 0.5236) - 30.0) < 0.1)

    # --- 11. Что уходит в линк ------------------------------------------------
    link = FakeLink()
    fc.rc_override(link, 1500, roll=1600, pitch=1400, yaw=1500)
    sent = link.mav.sent[-1]
    check("подмена шлёт ровно 8 каналов", len(sent) == 8, str(sent))
    check(
        "каналы 5-8 отпущены (тумблер и режимы остаются у пилота)",
        tuple(sent[4:]) == (0, 0, 0, 0),
        str(sent),
    )
    check(
        "стики 1-4 подменяются",
        tuple(sent[:4]) == (1600, 1400, 1500, 1500),
        str(sent),
    )

    link = FakeLink()
    fc.rc_release(link, tries=1)
    check(
        "rc_release шлёт нули по всем каналам",
        link.mav.sent and all(v == 0 for v in link.mav.sent[-1]),
        str(link.mav.sent),
    )

    # --- 12. Снятие подмены не блокирует цикл ---------------------------------
    link = FakeLink()
    t_before = time.time()
    fpv_handoff.release_now(link, tries=3)
    check(
        "release_now не спит",
        time.time() - t_before < 0.05,
        "%.3f с" % (time.time() - t_before),
    )
    check(
        "release_now шлёт нули",
        len(link.mav.sent) == 3
        and all(all(v == 0 for v in fr) for fr in link.mav.sent),
        str(link.mav.sent),
    )

    # --- 13. Стартовые отказы preflight ---------------------------------------
    good = {
        "RC_OVERRIDE_TIME": 1.0,
        "RC_OPTIONS": 32.0,
        "FLTMODE_CH": 8.0,
        "RC7_OPTION": 0.0,
        "RCMAP_ROLL": 1.0,
        "RCMAP_PITCH": 2.0,
        "RCMAP_THROTTLE": 3.0,
        "RCMAP_YAW": 4.0,
    }
    no_timeout = dict(good)
    del no_timeout["RC_OVERRIDE_TIME"]

    # Чтобы отсутствие параметра не тянуло 4 с в get_param, сжимаем таймаут.
    real_get_param = fpv_handoff.get_param
    fpv_handoff.get_param = lambda m, name, timeout=0.05: fc.get_param(
        m, name, timeout=timeout
    )
    try:
        fc_ok = FakeFC(good, [rc_frame(1000)])
        res, out = quiet(fpv_handoff.preflight, fc_ok, cfg())
        check(
            "preflight проходит на исправном пульте",
            isinstance(res, float) and res > 0,
            str(res) + out,
        )
        check("preflight печатает измеренный темп RC", "Гц" in out, out)

        fc_up = FakeFC(good, [rc_frame(1900)])
        res, out = quiet(fpv_handoff.preflight, fc_up, cfg())
        check(
            "preflight не стартует с поднятым тумблером",
            isinstance(res, SystemExit) and res.code == 4,
            str(res),
        )
        check(
            "preflight объясняет, что тумблер надо вернуть",
            "верните пилоту" in out,
            out,
        )

        fc_silent = FakeFC(good, [rc_frame(0)])
        res, out = quiet(fpv_handoff.preflight, fc_silent, cfg())
        check(
            "preflight ловит молчащий канал тумблера",
            isinstance(res, SystemExit) and res.code == 4,
            str(res),
        )

        fc_short = FakeFC(good, [rc_frame(1000, chancount=4)])
        res, out = quiet(fpv_handoff.preflight, fc_short, cfg(sw_ch=7))
        check(
            "preflight ловит канал вне диапазона пульта",
            isinstance(res, SystemExit) and res.code == 4,
            str(res),
        )

        fc_norc = FakeFC(good, [])
        res, out = quiet(fpv_handoff.preflight, fc_norc, cfg())
        check(
            "preflight ловит отсутствие RC_CHANNELS",
            isinstance(res, SystemExit) and res.code == 4,
            str(res),
        )

        fc_norc = FakeFC(good, [])
        res, out = quiet(fpv_handoff.preflight, fc_norc, cfg(allow_no_rc=True))
        check(
            "--allow-no-rc разрешает старт без RC_CHANNELS",
            isinstance(res, float),
            str(res) + out,
        )
        check(
            "preflight предупреждает, что управление разрешено странице",
            "СТРАНИЦЕЙ" in out and "приоритет" in out,
            out,
        )

        fc_zero_rc = FakeFC(good, [rc_frame(0, chancount=0)])
        res, out = quiet(fpv_handoff.preflight, fc_zero_rc, cfg(allow_no_rc=True))
        check(
            "--allow-no-rc разрешает нулевой канал пульта",
            isinstance(res, float),
            str(res) + out,
        )

        fc_noto = FakeFC(no_timeout, [rc_frame(1000)])
        res, out = quiet(fpv_handoff.preflight, fc_noto, cfg())
        check(
            "без RC_OVERRIDE_TIME preflight отказывается работать",
            isinstance(res, SystemExit) and res.code == 5,
            str(res),
        )

        fc_noto = FakeFC(no_timeout, [rc_frame(1000)])
        res, out = quiet(fpv_handoff.preflight, fc_noto, cfg(allow_no_timeout=True))
        check(
            "--allow-no-timeout пропускает осознанно",
            isinstance(res, float),
            str(res),
        )
        check(
            "--allow-no-timeout честно говорит, что линия одна",
            "линия обороны одна" in out,
            out,
        )

        fc_zero = FakeFC({"RC_OVERRIDE_TIME": 0.0}, [rc_frame(1000)])
        res, out = quiet(fpv_handoff.preflight, fc_zero, cfg())
        check(
            "RC_OVERRIDE_TIME=0 считается отсутствием страховки",
            isinstance(res, SystemExit) and res.code == 5,
            str(res),
        )

        fc_big = FakeFC({"RC_OVERRIDE_TIME": 30.0}, [rc_frame(1000)])
        res, out = quiet(fpv_handoff.preflight, fc_big, cfg())
        check(
            "слишком большой RC_OVERRIDE_TIME тоже не проходит",
            isinstance(res, SystemExit) and res.code == 5,
            str(res),
        )

        # --- 14. Как НЕ надо выбирать канал тумблера --------------------------
        res, out = quiet(
            fpv_handoff.preflight, FakeFC(good, [rc_frame(1000)]), cfg(sw_ch=3)
        )
        check(
            "канал тумблера не может быть стиком 1-4",
            isinstance(res, SystemExit) and res.code == 4,
            str(res),
        )

        fc_same = FakeFC(dict(good, FLTMODE_CH=7.0), [rc_frame(1000)])
        res, out = quiet(fpv_handoff.preflight, fc_same, cfg(sw_ch=7))
        check(
            "канал тумблера не может совпадать с каналом режимов",
            isinstance(res, SystemExit) and res.code == 4,
            str(res),
        )
        check("и объяснено почему", "FLTMODE_CH" in out, out)

        fc_opt = FakeFC(dict(good, RC7_OPTION=41.0), [rc_frame(1000)])
        res, out = quiet(fpv_handoff.preflight, fc_opt, cfg(sw_ch=7))
        check(
            "на канале тумблера не должно быть функции полётника",
            isinstance(res, SystemExit) and res.code == 4,
            str(res),
        )

        fc_map = FakeFC(dict(good, RCMAP_PITCH=4.0, RCMAP_YAW=2.0), [rc_frame(1000)])
        res, out = quiet(fpv_handoff.preflight, fc_map, cfg())
        check(
            "переставленный RCMAP не пропускается",
            isinstance(res, SystemExit) and res.code == 4,
            str(res),
        )

        fc_map_ok = FakeFC(good, [rc_frame(1000)])
        res, out = quiet(fpv_handoff.preflight, fc_map_ok, cfg())
        check("штатная раскладка проходит", isinstance(res, float), str(res) + out)
    finally:
        fpv_handoff.get_param = real_get_param

    # --- 15. ARM/DISARM только по явному запросу оператора --------------------
    src_path = os.path.join(
        os.path.dirname(__file__), "..", "ardupilot", "fpv_handoff.py"
    )
    with open(src_path, encoding="utf-8") as f:
        src = f.read()
    check("disarm_hard не вызывается", "disarm_hard(" not in src)
    check(
        "ARM/DISARM только по явному запросу оператора",
        "if request == 'ARM':" in src
        and "arm(m, 1)" in src
        and "elif request == 'DISARM':" in src,
    )
    check("rc_release есть в finally", "rc_release(m)" in src)
    check(
        "механизм квитирования движением полностью удалён",
        not any(
            token in src
            for token in (
                "nod_phases",
                "NOD_TAGS",
                "is_nod",
                "nod_deflect",
                "nod_thr",
                "nod_axis",
                "bow_meters",
                "--nod",
            )
        ),
    )

    # --- 16. Предупреждение про мост (DRONE_FC и SLING_FC) --------------------
    saved_drone = os.environ.pop("DRONE_FC", None)
    saved_sling = os.environ.pop("SLING_FC", None)
    try:
        for env_key in ("DRONE_FC", "SLING_FC"):
            for addr, want in (
                ("tcp:127.0.0.1:5760", True),
                ("udp:0.0.0.0:14550", True),
                ("/dev/ttyS0", False),
                ("", False),
            ):
                os.environ.pop("DRONE_FC", None)
                os.environ.pop("SLING_FC", None)
                if addr:
                    os.environ[env_key] = addr
                out = io.StringIO()
                stdout, sys.stdout = sys.stdout, out
                try:
                    fpv_handoff.warn_if_bridge()
                finally:
                    sys.stdout = stdout
                check(
                    "предупреждение о мосте %s=%r" % (env_key, addr or "пусто"),
                    ("watchdog" in out.getvalue()) == want,
                    out.getvalue().strip(),
                )
    finally:
        os.environ.pop("DRONE_FC", None)
        os.environ.pop("SLING_FC", None)
        if saved_drone is not None:
            os.environ["DRONE_FC"] = saved_drone
        if saved_sling is not None:
            os.environ["SLING_FC"] = saved_sling

    print(
        "test_fpv_handoff: %s (%d проверок)"
        % ("PASS" if not _failed else "FAIL", _passed + _failed)
    )
    assert not _failed, "%d проверок провалено" % _failed


def test_run():
    """Точка входа для pytest: проверки живут в run() на голых assert."""
    run()


if __name__ == "__main__":
    run()
