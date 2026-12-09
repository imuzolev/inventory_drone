#!/usr/bin/env python3
"""Детерминированные тесты инвентаризационного режима `--do shelf` (Э3–Э4).

Проверяются как отдельные компоненты (`ShelfController`, `Supervisor`,
`EchoWatch`, `read_pause_marker`), так и полный главный цикл `fpv_handoff.main()`
с фейковым полётником `ScriptedFC`, моделирующим полный 4-канальный перехват
ArduPilot (стики пилота по всем 4 осям игнорируются под управлением Pi).

Запуск: py -3 -m pytest real/flight/tests/test_shelf_mode.py -q
"""

import argparse
import io
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "ardupilot"))

import fpv_handoff  # noqa: E402
from fpv_handoff import (  # noqa: E402
    MODE_ALT_HOLD,
    MODE_LAND,
    MODE_LOITER,
    MODE_STABILIZE,
    RC_RECEIVER_BIT,
    RELEASE,
    EchoWatch,
    ShelfController,
    Supervisor,
    read_pause_marker,
    through_dz,
)

HOVER = 1499
TRIM = 1500
PILOT = (1620, 1410, 1450, 1555)  # намеренно не 1500: проверяем, что стики пилота игнорируются


def shelf_cfg(**kw):
    d = dict(
        do="shelf",
        settle=3.0,
        hold=2.0,
        deflect=60,
        deflect_thr=0,
        sw_ch=6,
        sw_hi=1700,
        sw_lo=1600,
        go_ch=8,
        go_hi=1700,
        go_lo=1600,
        go_wait=0.0,
        max_sec=0.0,
        max_angle=30.0,
        max_rate=400.0,
        min_volt=21.0,
        rc_timeout=0.5,
        tel_timeout=1.0,
        take_mode="alt_hold",
        shelf_top=2.5,
        shelf_ceiling_margin=0.5,
        shelf_climb_us=80,
        shelf_descend_us=0,
        shelf_tol=0.15,
        shelf_top_hold=1.0,
        shelf_pause_file="",
        shelf_pause_ttl=1.5,
        shelf_pause_max=5.0,
    )
    d.update(kw)
    return argparse.Namespace(**d)


def st_frame(
    sw=1900,
    go=1000,
    mode=MODE_ALT_HOLD,
    alt=1.0,
    shelf_pause=None,
    roll_in=PILOT[0],
    pitch_in=PILOT[1],
    yaw_in=PILOT[3],
    thr_in=PILOT[2],
    tilt=0.0,
    rate=0.0,
    volts=24.2,
    rc_age=0.02,
    att_age=0.02,
    rc_health=True,
    armed=True,
    echo=None,
):
    d = dict(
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
        alt=alt,
        echo=echo,
    )
    if shelf_pause is not None:
        d["shelf_pause"] = shelf_pause
    return d


def assert_full_override_level(cmd):
    assert isinstance(cmd, tuple) and len(cmd) == 4, f"ожидалась четвёрка, получено {cmd!r}"
    assert cmd[0] == TRIM and cmd[1] == TRIM and cmd[3] == TRIM, (
        f"roll/pitch/yaw обязаны быть {TRIM} (стики пилота отключены): {cmd!r}"
    )
    assert isinstance(cmd[2], int) and cmd[2] > 0, f"ожидался положительный газ ch3: {cmd!r}"


# ---------------------------------------------------------------------------
# 1. Ограничение режимов полёта: только ALT_HOLD
# ---------------------------------------------------------------------------
def test_shelf_only_in_alt_hold():
    for mode in (MODE_STABILIZE, MODE_LAND, MODE_LOITER, None):
        sup = Supervisor(shelf_cfg(take_mode="any"), hover_thr=HOVER)
        cmd, ev = sup.step(0.0, st_frame(sw=1900, mode=mode))
        assert cmd is None and not sup.pi_rules
        assert ev is not None and "НЕ БЕРУ" in ev
        if mode in (MODE_STABILIZE, MODE_LAND):
            assert "shelf только в ALT_HOLD" in ev

    sup_ok = Supervisor(shelf_cfg(take_mode="alt_hold"), hover_thr=HOVER)
    cmd, ev = sup_ok.step(0.0, st_frame(sw=1900, go=1000, mode=MODE_ALT_HOLD))
    assert sup_ok.pi_rules
    assert ev is not None and "ПРИНЯТО" in ev
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER, TRIM)


# ---------------------------------------------------------------------------
# 2. Полный 4-канальный перехват во всех фазах + профиль подъём -> верх -> спуск -> вис
# ---------------------------------------------------------------------------
def test_shelf_full_profile_and_full_4ch_override_in_all_phases():
    sup = Supervisor(
        shelf_cfg(
            go_ch=8,
            shelf_top=2.0,
            shelf_tol=0.15,
            shelf_top_hold=1.0,
            shelf_climb_us=80,
            shelf_descend_us=0,
        ),
        hover_thr=HOVER,
    )
    descend_expected = int(round(80 * fpv_handoff.SINK_SCALE))
    assert descend_expected < 80

    # Ожидание CH8: полный перехват 4 каналов (1500, 1500, hover, 1500)
    cmd, _ = sup.step(0.0, st_frame(sw=1900, go=1000, alt=1.0))
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER, TRIM)
    assert "жду ch8" in sup.phase

    # Старт CH8 вверх -> подъём от alt0 = 1.0 до target_top = 3.0
    cmd, ev = sup.step(1.0, st_frame(sw=1900, go=1900, alt=1.0))
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER + 80, TRIM)
    assert "ПОШЛО" in ev
    assert sup.phase == "стеллаж: подъём"

    # Потеря барометра посередине подъёма -> безопасный вис
    cmd, _ = sup.step(2.0, st_frame(sw=1900, go=1900, alt=None))
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER, TRIM)
    assert sup.phase == "стеллаж: нет барометра (вис)"

    # Барометр вернулся -> снова подъём
    cmd, _ = sup.step(2.5, st_frame(sw=1900, go=1900, alt=2.0))
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER + 80, TRIM)
    assert sup.phase == "стеллаж: подъём"

    # Пауза по штрихкоду -> вис
    cmd, ev = sup.step(3.0, st_frame(sw=1900, go=1900, alt=2.2, shelf_pause=True))
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER, TRIM)
    assert sup.phase == "стеллаж: пауза (штрихкод)"
    assert "пауза" in ev

    # Снятие паузы -> возврат к подъёму
    cmd, ev = sup.step(4.0, st_frame(sw=1900, go=1900, alt=2.2, shelf_pause=False))
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER + 80, TRIM)
    assert sup.phase == "стеллаж: подъём"
    assert "пауза снята" in ev

    # Выход на верх (target_top - tol = 2.85) -> выдержка наверху
    cmd, ev = sup.step(5.0, st_frame(sw=1900, go=1900, alt=2.90, shelf_pause=False))
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER, TRIM)
    assert sup.phase == "стеллаж: верх"
    assert "достигнут верх" in ev

    # Внутри top_hold (< 1.0 с) всё ещё висим наверху
    cmd, _ = sup.step(5.5, st_frame(sw=1900, go=1900, alt=2.95, shelf_pause=False))
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER, TRIM)
    assert sup.phase == "стеллаж: верх"

    # После top_hold (>= 1.0 с) -> плавный спуск
    cmd, ev = sup.step(6.0, st_frame(sw=1900, go=1900, alt=2.95, shelf_pause=False))
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER - descend_expected, TRIM)
    assert sup.phase == "стеллаж: спуск"
    assert "спуск" in ev

    # Возврат к alt0 + tol (1.15) -> завершён (безопасный вис)
    cmd, ev = sup.step(9.0, st_frame(sw=1900, go=1900, alt=1.10, shelf_pause=False))
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER, TRIM)
    assert sup.phase == "стеллаж: завершён (вис)"
    assert "возврат к исходной высоте" in ev

    # Остаётся в висе после завершения
    cmd, _ = sup.step(12.0, st_frame(sw=1900, go=1900, alt=1.05, shelf_pause=False))
    assert cmd == (TRIM, TRIM, HOVER, TRIM)
    assert sup.phase == "стеллаж: завершён (вис)"


def test_shelf_dz_thr_applied_via_through_dz():
    dz = 100.0
    ctrl = ShelfController(
        shelf_cfg(shelf_climb_us=80, shelf_descend_us=60, shelf_top=2.0, shelf_top_hold=0.0),
        hover_thr=HOVER,
        dz_thr=dz,
    )
    cmd_up = ctrl.sticks(0.0, {"alt": 1.0, "shelf_pause": False})
    assert_full_override_level(cmd_up)
    assert cmd_up[2] == int(round(HOVER + through_dz(0.0, 80.0, dz)))
    assert cmd_up[2] == HOVER + 180

    # top_hold == 0 -> сразу спуск при достижении верха
    cmd_dn = ctrl.sticks(1.0, {"alt": 3.0, "shelf_pause": False})
    assert_full_override_level(cmd_dn)
    assert cmd_dn[2] == int(round(HOVER + through_dz(0.0, -60.0, dz)))
    assert cmd_dn[2] == HOVER - 160


# ---------------------------------------------------------------------------
# 3. Маркер паузы на диске (TTL, содержимое, pause_max, повторная пауза)
# ---------------------------------------------------------------------------
def test_read_pause_marker_ttl_and_values(tmp_path):
    marker = tmp_path / "inventory-barcode-pause"
    now = 5000.0

    # Нет файла -> False
    assert not read_pause_marker(str(marker), now, ttl=1.5)

    # Свежий файл с '1' или пустой -> True
    marker.write_text("1\n", encoding="utf-8")
    os.utime(marker, (now - 0.5, now - 0.5))
    assert read_pause_marker(str(marker), now, ttl=1.5)

    marker.write_text("", encoding="utf-8")
    os.utime(marker, (now - 0.2, now - 0.2))
    assert read_pause_marker(str(marker), now, ttl=1.5)

    # Явное отключение в тексте -> False
    for val in ("0", "off", "FALSE", "no"):
        marker.write_text(val, encoding="utf-8")
        os.utime(marker, (now, now))
        assert not read_pause_marker(str(marker), now, ttl=1.5)

    # Протухший файл (> ttl) -> False
    marker.write_text("1", encoding="utf-8")
    os.utime(marker, (now - 2.0, now - 2.0))
    assert not read_pause_marker(str(marker), now, ttl=1.5)


def test_shelf_pause_file_limit_and_repause(tmp_path):
    marker = tmp_path / "inventory-barcode-pause"
    ctrl = ShelfController(
        shelf_cfg(
            shelf_top=3.0,
            shelf_climb_us=80,
            shelf_pause_file=str(marker),
            shelf_pause_ttl=1.5,
            shelf_pause_max=3.0,
        ),
        hover_thr=HOVER,
    )
    t = 1000.0
    # Начинаем подъём без маркера
    assert ctrl.sticks(t, {"alt": 0.5}) == (TRIM, TRIM, HOVER + 80, TRIM)

    # Читалка ставит свежий маркер -> пауза
    t = 1001.0
    marker.write_text("pause:QR", encoding="utf-8")
    os.utime(marker, (t, t))
    assert ctrl.sticks(t, {"alt": 1.0}) == (TRIM, TRIM, HOVER, TRIM)
    assert ctrl.state == "pause"

    # Внутри pause_max (2.0 с < 3.0 с) маркер обновляется -> всё ещё пауза
    t = 1003.0
    os.utime(marker, (t, t))
    assert ctrl.sticks(t, {"alt": 1.0}) == (TRIM, TRIM, HOVER, TRIM)
    assert ctrl.state == "pause"

    # Исчерпан pause_max (3.0 с) при залипшем маркере -> автопродолжение подъёма
    t = 1004.0
    os.utime(marker, (t, t))
    cmd = ctrl.sticks(t, {"alt": 1.0})
    assert cmd == (TRIM, TRIM, HOVER + 80, TRIM)
    assert ctrl.state == "climb"
    assert "лимит паузы" in (ctrl.pop_event() or "")

    # Пока маркер не снят — повторно в паузу не уходит
    t = 1004.5
    os.utime(marker, (t, t))
    assert ctrl.sticks(t, {"alt": 1.2}) == (TRIM, TRIM, HOVER + 80, TRIM)
    assert ctrl.state == "climb"

    # Маркер протух (> ttl 1.5 с) -> блокировка повторной паузы снимается
    t = 1006.5
    assert ctrl.sticks(t, {"alt": 1.4}) == (TRIM, TRIM, HOVER + 80, TRIM)
    assert ctrl.state == "climb"

    # Новый свежий маркер -> повторная пауза срабатывает
    t = 1007.0
    os.utime(marker, (t, t))
    assert ctrl.sticks(t, {"alt": 1.5}) == (TRIM, TRIM, HOVER, TRIM)
    assert ctrl.state == "pause"


def test_shelf_pause_during_descent_resumes_descent():
    ctrl = ShelfController(
        shelf_cfg(shelf_top=2.0, shelf_top_hold=0.0, shelf_climb_us=80, shelf_descend_us=60),
        hover_thr=HOVER,
    )
    ctrl.sticks(0.0, {"alt": 1.0, "shelf_pause": False})
    # Достигли верха -> спуск
    cmd = ctrl.sticks(1.0, {"alt": 3.0, "shelf_pause": False})
    assert cmd == (TRIM, TRIM, HOVER - 60, TRIM)
    assert ctrl.state == "descend"

    # Пауза на спуске
    cmd = ctrl.sticks(2.0, {"alt": 2.2, "shelf_pause": True})
    assert cmd == (TRIM, TRIM, HOVER, TRIM)
    assert ctrl.state == "pause"
    assert "пауза на спуске" in (ctrl.pop_event() or "")

    # Снятие паузы -> продолжаем именно спуск
    cmd = ctrl.sticks(3.0, {"alt": 2.2, "shelf_pause": False})
    assert cmd == (TRIM, TRIM, HOVER - 60, TRIM)
    assert ctrl.state == "descend"


# ---------------------------------------------------------------------------
# 4. Жёсткий потолок старше любой фазы и активной паузы
# ---------------------------------------------------------------------------
def test_shelf_hard_ceiling_overrides_active_pause():
    ctrl = ShelfController(
        shelf_cfg(
            shelf_top=2.0,
            shelf_ceiling_margin=0.5,
            shelf_climb_us=80,
            shelf_descend_us=70,
            shelf_pause_max=10.0,
        ),
        hover_thr=HOVER,
    )
    # alt0 = 1.0, target_top = 3.0, hard_ceiling = 3.5
    ctrl.sticks(0.0, {"alt": 1.0, "shelf_pause": False})
    # Входим в паузу на 2.5 м
    assert ctrl.sticks(1.0, {"alt": 2.5, "shelf_pause": True}) == (TRIM, TRIM, HOVER, TRIM)
    assert ctrl.state == "pause"

    # Восходящий поток поднял аппарат до жёсткого потолка 3.55 м при АКТИВНОЙ паузе!
    cmd = ctrl.sticks(2.0, {"alt": 3.55, "shelf_pause": True})
    assert_full_override_level(cmd)
    assert cmd == (TRIM, TRIM, HOVER - 70, TRIM)
    assert ctrl.state == "descend"
    ev = ctrl.pop_event() or ""
    assert "жёсткий потолок" in ev

    # На спуске при alt >= hard_ceiling повторно в паузу не падает
    cmd = ctrl.sticks(2.5, {"alt": 3.52, "shelf_pause": True})
    assert cmd == (TRIM, TRIM, HOVER - 70, TRIM)
    assert ctrl.state == "descend"


# ---------------------------------------------------------------------------
# 5. Возврат по CH6 вниз и мягкая отмена по CH8 вниз
# ---------------------------------------------------------------------------
def test_shelf_ch6_release_and_ch8_cancel():
    sup = Supervisor(shelf_cfg(go_ch=8, shelf_top=2.0, shelf_climb_us=80), hover_thr=HOVER)

    # CH6 вверх, CH8 вниз -> ожидание
    cmd, _ = sup.step(0.0, st_frame(sw=1900, go=1000, alt=1.0))
    assert cmd == (TRIM, TRIM, HOVER, TRIM)

    # CH8 вверх -> подъём
    cmd, _ = sup.step(1.0, st_frame(sw=1900, go=1900, alt=1.0))
    assert cmd == (TRIM, TRIM, HOVER + 80, TRIM)
    assert sup.shelf.alt0 == 1.0

    # CH8 вниз -> мягкая отмена: управление ОСТАЁТСЯ у Pi (все 4 канала, газ=hover), контроллер сброшен
    cmd, ev = sup.step(2.0, st_frame(sw=1900, go=1000, alt=2.0))
    assert sup.pi_rules
    assert "отменено" in ev
    assert cmd == (TRIM, TRIM, HOVER, TRIM)
    assert sup.shelf.alt0 is None

    # Повторный CH8 вверх -> новый проход от новой высоты alt0 = 2.0
    cmd, ev = sup.step(3.0, st_frame(sw=1900, go=1900, alt=2.0))
    assert "ПОШЛО" in ev
    assert cmd == (TRIM, TRIM, HOVER + 80, TRIM)
    assert sup.shelf.alt0 == 2.0

    # CH6 вниз -> немедленный RELEASE, сброс контроллера
    cmd, ev = sup.step(4.0, st_frame(sw=1000, go=1900, alt=2.3))
    assert cmd is RELEASE
    assert not sup.pi_rules
    assert "ВОЗВРАЩЕНО ПИЛОТУ" in ev
    assert sup.shelf.alt0 is None


# ---------------------------------------------------------------------------
# 6. EchoWatch при частичной подмене (только ch3)
# ---------------------------------------------------------------------------
def test_echowatch_partial_ch3_only():
    ew = EchoWatch(window=1.0)
    base = (1500, 1500, 1500, 1500)

    # Отправляем команду только по газу (roll=pitch=yaw=0)
    ew.sent_cmd(10.0, (0, 0, 1580, 0), base)
    assert ew.testable == 10.0

    # Пилот активно двигает roll/pitch/yaw, но ch3 совпадает с 1580 -> эхо OK!
    ew.saw(10.1, (1680, 1340, 1580, 1590))
    assert ew.status() is True

    # Новая команда, но FC игнорирует override (ch3 остаётся 1450) -> через window статус False
    ew.sent_cmd(11.0, (0, 0, 1580, 0), base)
    ew.saw(11.5, (1620, 1410, 1450, 1555))
    assert ew.status() is True  # окно ещё не истекло
    ew.saw(12.2, (1620, 1410, 1450, 1555))
    assert ew.status() is False


# ---------------------------------------------------------------------------
# 7. Полный цикл fpv_handoff.main() для `--do shelf` с фейковым ScriptedFC
# ---------------------------------------------------------------------------
class _Clock:
    def __init__(self, start=1000.0):
        self.t = start

    def time(self):
        return self.t

    def sleep(self, sec):
        self.t += sec


class _Msg:
    def __init__(self, kind, **kw):
        self._kind = kind
        self.__dict__.update(kw)

    def get_type(self):
        return self._kind


def _press_for_alt(alt_m, p0=1013.25):
    # Обратная барометрическая формула из fpv_handoff.py:
    # alt = 44330.0 * (1.0 - (p / p0) ** 0.1903)
    return p0 * ((1.0 - alt_m / 44330.0) ** (1.0 / 0.1903))


class _ShelfMav:
    def __init__(self, fc):
        self.fc = fc
        self.wire = []
        self.commands = []

    def rc_channels_override_send(self, sysid, compid, *chans):
        self.wire.append((self.fc.clock.t, tuple(chans)))
        if any(chans[:4]):
            self.fc.ovr = (self.fc.clock.t, chans[:4])
        else:
            self.fc.ovr = None
        self.fc.clock.t += 0.0005

    def param_request_read_send(self, sysid, compid, name, index):
        self.fc.param_asked = name.decode() if isinstance(name, bytes) else name

    def command_long_send(self, *a, **kw):
        self.commands.append(a)


class _ShelfScriptedFC:
    """Полётник с частичной подменой RC_CHANNELS_OVERRIDE (нули = каналы пилота)."""

    target_system = 1
    target_component = 1

    RATES = {
        "RC_CHANNELS": 0.02,
        "ATTITUDE": 0.05,
        "SYS_STATUS": 0.2,
        "HEARTBEAT": 0.25,
        "SCALED_PRESSURE": 0.1,
        "SERVO_OUTPUT_RAW": 0.1,
    }

    def __init__(self, clock, params, script=(), override_time=0.5):
        self.clock = clock
        self.params = dict(params)
        self.script = sorted(script, key=lambda x: x[0])
        self.t0 = clock.t
        self.override_time = override_time
        self.mav = _ShelfMav(self)
        self.sw = 1000
        self.go = 1000
        self.pilot = list(PILOT)
        self.mode = MODE_ALT_HOLD
        self.rc_health = True
        self.ignore_overrides = False
        self.press = 1013.25
        self.ovr = None
        self.next = dict((k, clock.t) for k in self.RATES)
        self.param_asked = None
        self.observed_rc_frames = []

    def _apply_script(self):
        while self.script and self.clock.t - self.t0 >= self.script[0][0]:
            _, action, val = self.script.pop(0)
            if callable(action):
                action(self, val)
            elif action == "alt":
                self.press = _press_for_alt(val)
            else:
                setattr(self, action, val)

    def _channels(self):
        # CH1..4 пилота, CH5 E-Stop вверх, CH6 sw, CH7 режим, CH8 go
        ch = list(self.pilot) + [1900, self.sw, 1500, self.go]
        if self.ovr and not self.ignore_overrides:
            t_ovr, vals = self.ovr
            if self.clock.t - t_ovr <= self.override_time:
                for i, v in enumerate(vals):
                    if v != 0:
                        ch[i] = v
        return ch

    def _make(self, kind):
        if kind == "RC_CHANNELS":
            ch = self._channels()
            self.observed_rc_frames.append((self.clock.t, tuple(ch)))
            kw = dict(("chan%d_raw" % (i + 1), v) for i, v in enumerate(ch))
            for i in range(len(ch), 18):
                kw["chan%d_raw" % (i + 1)] = 0
            kw["chancount"] = 8
            return _Msg("RC_CHANNELS", **kw)
        if kind == "ATTITUDE":
            return _Msg(
                "ATTITUDE",
                roll=0.0,
                pitch=0.0,
                yaw=0.0,
                rollspeed=0.0,
                pitchspeed=0.0,
                yawspeed=0.0,
            )
        if kind == "SYS_STATUS":
            health = RC_RECEIVER_BIT if self.rc_health else 0
            return _Msg(
                "SYS_STATUS",
                voltage_battery=24200,
                onboard_control_sensors_present=RC_RECEIVER_BIT,
                onboard_control_sensors_health=health,
            )
        if kind == "HEARTBEAT":
            return _Msg("HEARTBEAT", custom_mode=self.mode, base_mode=128)
        if kind == "SCALED_PRESSURE":
            return _Msg("SCALED_PRESSURE", press_abs=self.press)
        return _Msg(
            "SERVO_OUTPUT_RAW",
            servo1_raw=1400,
            servo2_raw=1400,
            servo3_raw=1400,
            servo4_raw=1400,
        )

    def recv_match(self, type=None, blocking=False, timeout=None):
        kinds = [type] if isinstance(type, str) else list(type or [])
        if "PARAM_VALUE" in kinds:
            name = self.param_asked
            if name in self.params:
                return _Msg("PARAM_VALUE", param_id=name, param_value=self.params[name])
            return None
        wanted = [k for k in kinds if k in self.RATES] or list(self.RATES)
        kind = min(wanted, key=lambda k: self.next[k])
        self.clock.t = max(self.clock.t, self.next[kind])
        self.next[kind] += self.RATES[kind]
        self._apply_script()
        return self._make(kind)


SHELF_PARAMS = {
    "RC_OVERRIDE_TIME": 0.5,
    "FLTMODE_CH": 7.0,
    "RC6_OPTION": 0.0,
    "RC8_OPTION": 0.0,
    "RC_OPTIONS": 32.0,
    "ATC_ANGLE_MAX": 30.0,
    "RCMAP_ROLL": 1.0,
    "RCMAP_PITCH": 2.0,
    "RCMAP_THROTTLE": 3.0,
    "RCMAP_YAW": 4.0,
    "RC3_MIN": 988.0,
    "RC3_MAX": 2011.0,
    "THR_DZ": 100.0,
}


def _run_shelf_main(tmp_path, script, params=None, **kw):
    clock = _Clock()
    fc_fake = _ShelfScriptedFC(clock, params or SHELF_PARAMS, script)
    log_path = str(tmp_path / "shelf.csv")
    d = dict(
        scan=False,
        scan_channels=8,
        sw_ch=6,
        sw_hi=1700,
        sw_lo=1600,
        go_ch=8,
        go_hi=1700,
        go_lo=1600,
        go_wait=0.0,
        do="shelf",
        axis="pitch",
        sine_hz=0.5,
        cycles=3,
        deflect=60,
        deflect_thr=0,
        settle=3.0,
        hold=2.0,
        hover_thr=0,
        max_sec=0.0,
        max_angle=0.0,
        max_rate=400.0,
        min_volt=21.0,
        rc_timeout=0.5,
        tel_timeout=1.0,
        hz=20.0,
        release_hz=5.0,
        max_override_time=3.0,
        allow_no_timeout=False,
        allow_no_rc=False,
        rc_probe=0.3,
        start_timeout=5.0,
        run_sec=16.0,
        echo_window=1.0,
        tune=False,
        grace=5.0,
        release_burst=0.5,
        take_mode="alt_hold",
        shelf_top=2.0,
        shelf_ceiling_margin=0.5,
        shelf_climb_us=80,
        shelf_descend_us=60,
        shelf_tol=0.15,
        shelf_top_hold=1.0,
        shelf_pause_file=str(tmp_path / "pause_marker"),
        shelf_pause_ttl=1.5,
        shelf_pause_max=2.0,
        log=log_path,
    )
    d.update(kw)
    a = argparse.Namespace(**d)

    real_time, real_connect = fpv_handoff.time, fpv_handoff.connect
    fpv_handoff.time = clock
    fpv_handoff.connect = lambda: fc_fake
    out = io.StringIO()
    stdout, sys.stdout = sys.stdout, out
    try:
        fpv_handoff.main(a)
    finally:
        sys.stdout = stdout
        fpv_handoff.time, fpv_handoff.connect = real_time, real_connect

    with open(log_path, encoding="utf-8") as f:
        rows = [line.split(",") for line in f.read().strip().split("\n")]
    return fc_fake, fc_fake.mav.wire, rows, out.getvalue()


def _is_release(frame):
    return all(v == 0 for v in frame)


def test_shelf_main_loop_full_mission_and_full_override(tmp_path):
    marker = tmp_path / "pause_marker"

    def set_pause(fc_obj, active):
        if active:
            marker.write_text("1", encoding="utf-8")
            os.utime(marker, (fc_obj.clock.t, fc_obj.clock.t))
        elif marker.exists():
            marker.unlink()

    # RC3_MIN=988, RC3_MAX=2011 -> hover=1499, THR_DZ=100 -> dz_us ≈ 102.3
    script = [
        (1.0, "sw", 1900),
        (2.0, "go", 1900),            # старт подъёма от alt0=0.0
        (3.0, "alt", 0.9),
        (3.5, set_pause, True),       # пауза от читалки штрихкодов
        (4.5, set_pause, False),      # снятие паузы -> продолжение подъёма
        (5.5, "alt", 2.0),            # выход на верх -> top_hold (1.0 с)
        (7.5, "alt", 1.2),            # спуск
        (9.5, "alt", 0.05),           # возврат к alt0 -> завершён (вис)
        (11.0, "sw", 1000),           # CH6 вниз -> возврат пилоту
    ]
    fc_fake, wire, rows, out = _run_shelf_main(
        tmp_path, script, shelf_pause_file=str(marker), run_sec=13.0
    )

    active = [(t, f) for t, f in wire if not _is_release(f)]
    assert active, f"подмена так и не ушла на провод:\n{out}"

    # Во ВСЕХ активных кадрах на проводе roll=1500, pitch=1500, yaw=1500 и ch5..8=0!
    for _, frame in active:
        assert frame[0] == TRIM and frame[1] == TRIM and frame[3] == TRIM, (
            f"ожидался полный перехват RPY={TRIM}: {frame}"
        )
        assert frame[4:] == (0, 0, 0, 0), f"подменены каналы 5-8: {frame}"
        assert frame[2] > 0

    # Газ поднимался выше hover (с учётом THR_DZ > 100) и опускался ниже hover на спуске
    thrs = {f[2] for _, f in active}
    assert 1499 in thrs
    assert max(thrs) > 1499 + 150, f"подъём должен преодолевать THR_DZ: {sorted(thrs)}"
    assert min(thrs) < 1499 - 140, f"спуск должен преодолевать THR_DZ: {sorted(thrs)}"

    # Стики пилота roll/pitch/yaw ПОЛНОСТЬЮ перебиты (игнорируются) в RC_CHANNELS под подменой
    pi_full_override_seen = [
        ch for _, ch in fc_fake.observed_rc_frames
        if ch[2] == max(thrs) and ch[0] == TRIM and ch[1] == TRIM and ch[3] == TRIM
    ]
    assert pi_full_override_seen, "полный 4-канальный перехват (1500, 1500, thr, 1500) не прошёл в RC_CHANNELS"

    # Проверка CSV-лога
    head = rows[0]
    idx = {n: i for i, n in enumerate(head)}
    pi_rows = [r for r in rows[1:] if r[idx["kto"]] == "pi"]
    assert pi_rows
    assert all(
        r[idx["ovr_roll"]] == str(TRIM)
        and r[idx["ovr_pitch"]] == str(TRIM)
        and r[idx["ovr_yaw"]] == str(TRIM)
        for r in pi_rows
    )
    # EchoWatch подтвердил эхо по всем 4 каналам
    assert any(r[idx["echo"]] == "1" for r in pi_rows), "EchoWatch не подтвердил эхо по 4 каналам"
    # В журнале отражены все ключевые фазы стеллажа
    phases = {r[idx["faza"]] for r in pi_rows}
    for expected in (
        "стеллаж: подъём",
        "стеллаж: пауза (штрихкод)",
        "стеллаж: верх",
        "стеллаж: спуск",
        "стеллаж: завершён (вис)",
    ):
        assert expected in phases, f"фаза {expected!r} не попала в лог: {phases}"

    # После CH6 вниз (11.0 с) на проводе только нули
    t_back = 1000.0 + 11.0
    assert all(_is_release(f) for t, f in wire if t >= t_back + 0.05)


def test_shelf_main_loop_echo_fail_drops_control(tmp_path):
    script = [
        (1.0, "sw", 1900),
        (2.0, "go", 1900),
        (2.5, "ignore_overrides", True),
    ]
    _, wire, _, out = _run_shelf_main(tmp_path, script, run_sec=7.0)
    assert "не подтверждается эхом" in out, out[-500:]
    t_ign = 1000.0 + 2.5
    late = [t for t, f in wire if t > t_ign + 2.0 and not _is_release(f)]
    assert not late, f"подмена продолжилась после потери эха: {late[:3]}"


def test_shelf_main_loop_refuses_stabilize(tmp_path):
    script = [
        (0.0, "mode", MODE_STABILIZE),
        (1.0, "sw", 1900),
        (2.0, "go", 1900),
    ]
    _, wire, _, out = _run_shelf_main(
        tmp_path, script, take_mode="any", run_sec=5.0
    )
    assert "shelf только в ALT_HOLD" in out, out[-400:]
    assert all(_is_release(f) for _, f in wire)


def test_shelf_starts_immediately_without_ch8():
    """По умолчанию (--go-ch 0, CH8 не используется) CH6 вверх сразу запускает --do shelf."""
    cfg = shelf_cfg(go_ch=0, shelf_top=2.0, shelf_climb_us=80)
    sup = Supervisor(cfg, hover_thr=HOVER)

    # CH6 вниз — управление у пилота
    cmd, _ = sup.step(0.0, st_frame(sw=1000, go=0, alt=1.0))
    assert cmd is None

    # CH6 вверх (CH8 = 0) -> сразу автономный подъём с полным перехватом 4 каналов
    cmd, ev = sup.step(1.0, st_frame(sw=1900, go=0, alt=1.0))
    assert ev is not None and "ПРИНЯТО Pi" in ev
    assert cmd == (TRIM, TRIM, HOVER + 80, TRIM)
    assert sup.phase == "стеллаж: подъём"

    # CH6 вниз -> мгновенный возврат пилоту
    cmd, _ = sup.step(2.0, st_frame(sw=1000, go=0, alt=1.5))
    assert cmd is RELEASE

