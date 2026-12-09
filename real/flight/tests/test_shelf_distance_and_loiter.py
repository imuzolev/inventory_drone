#!/usr/bin/env python3
"""Тесты расширений S2 в `real/flight/` и `real/report/`:
  - опциональный допуск `LOITER` (`--take-mode loiter` / `alt_or_loiter`);
  - подписка на MAVLink `DISTANCE_SENSOR` (`orient=0`, свежесть, `signal_quality`);
  - контроллер удержания дистанции TF-Luna (`--dist-target`, `--dist-min`, защита `< 1.0 м`,
    знак `RC2_REVERSED`, slew-ограничение, безопасный `pitch=1500` при потере датчика);
  - опциональный боковой переход к соседней колонке (`--shelf-shift-sec`);
  - замкнутый 2D-контур (`alt` + `dist_front_m`) + сводки `fpv_report.py` и `make_report.py`.

Работает без `pymavlink`/`pyserial` и под `cp1251`.
Запуск: py -3 -m pytest real/flight/tests/test_shelf_distance_and_loiter.py -q
"""

from __future__ import annotations

import argparse
import csv
import io
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "real" / "flight" / "ardupilot"))
sys.path.insert(0, str(REPO_ROOT / "real" / "report"))

import fpv_handoff  # noqa: E402
import fpv_report  # noqa: E402
import make_report  # noqa: E402
from fpv_handoff import (  # noqa: E402
    DIST_ORIENT_FORWARD,
    MODE_ALT_HOLD,
    MODE_LAND,
    MODE_LOITER,
    MODE_STABILIZE,
    RC_RECEIVER_BIT,
    ShelfController,
    Supervisor,
)

HOVER = 1500
TRIM = 1500


def _cfg(**kw):
    d = dict(
        do="shelf",
        settle=3.0,
        hold=2.0,
        deflect=60,
        deflect_thr=0,
        sw_ch=6,
        sw_hi=1700,
        sw_lo=1600,
        go_ch=0,
        go_hi=1700,
        go_lo=1600,
        go_wait=0.0,
        max_sec=0.0,
        max_angle=30.0,
        max_rate=400.0,
        min_volt=21.0,
        rc_timeout=0.5,
        tel_timeout=1.0,
        take_mode="alt_or_loiter",
        shelf_top=2.0,
        shelf_ceiling_margin=0.5,
        shelf_climb_us=80,
        shelf_descend_us=70,
        shelf_tol=0.15,
        shelf_top_hold=0.5,
        shelf_pause_file="",
        shelf_pause_ttl=1.5,
        shelf_pause_max=3.0,
        dist_target=1.5,
        dist_min=1.0,
        dist_deadband=0.10,
        dist_kp=120.0,
        dist_max_us=100,
        dist_retreat_us=120,
        dist_slew_us=30,
        dist_pitch_sign=0,
        shelf_shift_sec=0.0,
        shelf_shift_us=0,
    )
    d.update(kw)
    return argparse.Namespace(**d)


def _st(mode=MODE_LOITER, alt=0.5, dist_front=1.5, sw=1900, armed=True, shelf_pause=False):
    return dict(
        sw=sw,
        go=None,
        mode=mode,
        roll_in=1520,
        pitch_in=1480,
        yaw_in=1510,
        thr_in=1450,
        tilt=0.0,
        rate=0.0,
        volts=24.6,
        rc_age=0.02,
        att_age=0.02,
        rc_health=True,
        armed=armed,
        alt=alt,
        dist_front=dist_front,
        shelf_pause=shelf_pause,
        echo=None,
    )


# ---------------------------------------------------------------------------
# 1. Режимы --take-mode loiter / alt_or_loiter и обратная совместимость
# ---------------------------------------------------------------------------
def test_take_mode_loiter_and_alt_or_loiter():
    # loiter: только LOITER
    sup_l = Supervisor(_cfg(take_mode="loiter"), hover_thr=HOVER)
    cmd, ev = sup_l.step(0.0, _st(mode=MODE_ALT_HOLD))
    assert cmd is None and not sup_l.pi_rules and "только в LOITER" in ev
    cmd, ev = sup_l.step(0.1, _st(mode=MODE_STABILIZE))
    assert cmd is None and not sup_l.pi_rules
    cmd, ev = sup_l.step(0.2, _st(mode=MODE_LOITER))
    assert sup_l.pi_rules and "ПРИНЯТО Pi (LOITER" in ev
    assert sup_l.base[2] == HOVER
    assert cmd[0] == TRIM and cmd[3] == TRIM

    # alt_or_loiter: принимает оба, отвергает STABILIZE и LAND
    for bad in (MODE_STABILIZE, MODE_LAND):
        s = Supervisor(_cfg(take_mode="alt_or_loiter"), hover_thr=HOVER)
        cmd, _ = s.step(0.0, _st(mode=bad))
        assert cmd is None and not s.pi_rules
    for ok_mode in (MODE_ALT_HOLD, MODE_LOITER):
        s = Supervisor(_cfg(take_mode="alt_or_loiter"), hover_thr=HOVER)
        cmd, _ = s.step(0.0, _st(mode=ok_mode))
        assert s.pi_rules and s.base[2] == HOVER and isinstance(cmd, tuple)


# ---------------------------------------------------------------------------
# 2. Контроллер дистанции TF-Luna: знак, мёртвая зона, защита < 1.0 м, потеря датчика
# ---------------------------------------------------------------------------
def test_distance_controller_signs_deadband_slew_and_loss():
    # Отключён по умолчанию (dist_target=0)
    ctrl_off = ShelfController(_cfg(dist_target=0.0), hover_thr=HOVER)
    cmd = ctrl_off.sticks(0.0, {"alt": 0.5, "dist_front": 0.6, "shelf_pause": False})
    assert cmd == (TRIM, TRIM, HOVER + 80, TRIM)

    # RC2_REVERSED=0 -> pitch_back_sign=+1 (ch2 > 1500 = назад)
    ctrl = ShelfController(
        _cfg(dist_target=1.5, dist_min=1.0, dist_deadband=0.10, dist_kp=150.0, dist_max_us=90, dist_slew_us=30),
        hover_thr=HOVER,
        pitch_back_sign=+1,
    )
    # Внутри мёртвой зоны (1.45 м) -> pitch=1500
    assert ctrl.sticks(0.0, {"alt": 0.5, "dist_front": 1.45, "shelf_pause": False})[1] == TRIM

    # Единичный скачок до 1.15 м отфильтровывается медианой-3 (защита от просветов между коробами)
    p1 = ctrl.sticks(0.1, {"alt": 0.5, "dist_front": 1.15, "shelf_pause": False})[1]
    assert p1 == TRIM
    # Устойчивые 1.15 м: медиана = 1.15 -> шаг ограничен slew=30 мкс, затем догоняет (38 мкс)
    p2 = ctrl.sticks(0.2, {"alt": 0.5, "dist_front": 1.15, "shelf_pause": False})[1]
    p3 = ctrl.sticks(0.3, {"alt": 0.5, "dist_front": 1.15, "shelf_pause": False})[1]
    assert p2 == TRIM + 30 and p3 > p2

    # Слишком далеко (2.2 м): после 3 шагов медиана 2.2 м -> подход вперёд (< 1500), ограничен dist_max_us=90
    for i in range(10):
        p_far = ctrl.sticks(0.3 + i * 0.1, {"alt": 0.5, "dist_front": 2.2, "shelf_pause": False})[1]
    assert p_far == TRIM - 90

    # Пропадание DISTANCE_SENSOR -> немедленно безопасный pitch=1500
    p_lost = ctrl.sticks(2.0, {"alt": 0.5, "dist_front": None, "shelf_pause": False})[1]
    assert p_lost == TRIM

    # RC2_REVERSED=1 -> pitch_back_sign=-1 (ch2 < 1500 = назад)
    ctrl_rev = ShelfController(
        _cfg(dist_target=1.5, dist_min=1.0, dist_slew_us=0),
        hover_thr=HOVER,
        pitch_back_sign=-1,
    )
    p_rev = ctrl_rev.sticks(0.0, {"alt": 0.5, "dist_front": 1.15, "shelf_pause": False})[1]
    assert p_rev < TRIM

    # Компенсация RC2_DZ через through_dz + фильтрация просветов между полками (--dist-gap-m)
    ctrl_gap = ShelfController(
        _cfg(
            dist_target=1.5,
            dist_min=1.0,
            dist_deadband=0.08,
            dist_kp=120.0,
            dist_max_us=100,
            dist_slew_us=0,
            dist_gap_m=0.45,
        ),
        hover_thr=HOVER,
        pitch_back_sign=+1,
        dz_pitch=30.0,
    )
    # 1.25 м (err=0.25, eff=0.17 -> raw=20.4 + dz_pitch=30 -> +50 мкс, пробивает мёртвую зону RC2_DZ)
    p_dz = ctrl_gap.sticks(0.0, {"alt": 0.5, "dist_front": 1.25, "shelf_pause": False})[1]
    assert p_dz == TRIM + 50
    # Просвет между полками 2.35 м (> 1.5 + 0.45) -> держит точку (pitch=1500), не ныряет к стеллажу
    p_gap = ctrl_gap.sticks(0.1, {"alt": 0.7, "dist_front": 2.35, "shelf_pause": False})[1]
    assert p_gap == TRIM
    # При возврате на фасад 1.25 м буфер не засорён просветом -> сразу мягко отходит назад
    p_after = ctrl_gap.sticks(0.2, {"alt": 0.9, "dist_front": 1.25, "shelf_pause": False})[1]
    assert p_after == TRIM + 50


def test_distance_guard_under_1m_hysteresis_and_ceiling_priority():
    ctrl = ShelfController(
        _cfg(
            shelf_top=2.0,
            shelf_ceiling_margin=0.5,
            dist_target=1.5,
            dist_min=1.0,
            dist_retreat_us=120,
            dist_slew_us=60,
        ),
        hover_thr=HOVER,
        pitch_back_sign=+1,
    )
    # Старт на alt0 = 0.5, нормальный подъём
    cmd = ctrl.sticks(0.0, {"alt": 0.5, "dist_front": 1.5, "shelf_pause": False})
    assert cmd[2] == HOVER + 80

    # Опасное сближение 0.85 м < 1.0 м -> стоп набора (thr == hover) и отход назад (pitch > 1500)
    cmd = ctrl.sticks(1.0, {"alt": 1.0, "dist_front": 0.85, "shelf_pause": False})
    assert cmd[2] == HOVER
    assert cmd[1] == TRIM + 60
    assert "защита дистанции" in ctrl.phase
    assert "ЗАЩИТА дистанции" in (ctrl.pop_event() or "")

    # На следующем шаге отход достигает dist_retreat_us=120
    cmd = ctrl.sticks(1.1, {"alt": 1.0, "dist_front": 0.90, "shelf_pause": False})
    assert cmd[2] == HOVER and cmd[1] == TRIM + 120

    # Гистерезис: на 1.05 м ещё держим защиту (< 1.0 + 0.12)
    cmd = ctrl.sticks(1.2, {"alt": 1.0, "dist_front": 1.05, "shelf_pause": False})
    assert cmd[2] == HOVER and "защита дистанции" in ctrl.phase

    # На 1.15 м защита снимается и подъём продолжается
    cmd = ctrl.sticks(1.3, {"alt": 1.0, "dist_front": 1.15, "shelf_pause": False})
    assert cmd[2] == HOVER + 80
    assert ctrl.phase == "стеллаж: подъём"
    assert "дистанция восстановлена" in (ctrl.pop_event() or "")

    # Жёсткий потолок старше защиты дистанции: при alt >= 3.0 и dist=0.80 -> спуск + отход назад!
    cmd = ctrl.sticks(2.0, {"alt": 3.05, "dist_front": 0.80, "shelf_pause": False})
    assert cmd[2] == HOVER - 70
    assert cmd[1] > TRIM
    assert ctrl.phase == "стеллаж: потолок -> спуск"


def test_optional_lateral_shift_to_next_column():
    ctrl = ShelfController(
        _cfg(
            shelf_top=1.5,
            shelf_top_hold=0.0,
            dist_target=0.0,
            shelf_shift_sec=2.0,
            shelf_shift_us=75,
        ),
        hover_thr=HOVER,
    )
    ctrl.sticks(0.0, {"alt": 0.5, "shelf_pause": False})
    ctrl.sticks(1.0, {"alt": 2.0, "shelf_pause": False})  # -> descend
    cmd = ctrl.sticks(2.0, {"alt": 0.55, "shelf_pause": False})  # -> shift
    assert cmd == (TRIM + 75, TRIM, HOVER, TRIM)
    assert ctrl.phase == "стеллаж: переход к колонке"
    cmd_mid = ctrl.sticks(3.0, {"alt": 0.55, "shelf_pause": False})
    assert cmd_mid == (TRIM + 75, TRIM, HOVER, TRIM)
    cmd_done = ctrl.sticks(4.1, {"alt": 0.55, "shelf_pause": False})
    assert cmd_done == (TRIM, TRIM, HOVER, TRIM)
    assert ctrl.phase == "стеллаж: завершён (вис)"


# ---------------------------------------------------------------------------
# 3. Замкнутый 2D-контур fpv_handoff.main() + DISTANCE_SENSOR + fpv_report + make_report
# ---------------------------------------------------------------------------
class _Clock:
    def __init__(self, start=1700000000.0):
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
    return p0 * ((1.0 - alt_m / 44330.0) ** (1.0 / 0.1903))


class _ClosedLoop2DFC:
    """2D-модель LOITER (высота Z + дистанция до стеллажа X) с DISTANCE_SENSOR."""

    target_system = 1
    target_component = 1

    RATES = {
        "RC_CHANNELS": 0.02,
        "ATTITUDE": 0.05,
        "SYS_STATUS": 0.2,
        "HEARTBEAT": 0.25,
        "SCALED_PRESSURE": 0.1,
        "SERVO_OUTPUT_RAW": 0.1,
        "DISTANCE_SENSOR": 0.05,
    }

    def __init__(self, clock, rc2_reversed=0, start_dist_m=0.82):
        self.clock = clock
        self.t0 = clock.t
        self.last_phys_t = clock.t
        self.alt_m = 0.50
        self.dist_m = start_dist_m
        self.mode = MODE_LOITER
        self.sw = 1000
        self.ovr = None
        self.dist_drop_window = (9.0, 10.5)  # имитация кратковременной потери TF-Luna
        self.params = {
            "RC_OVERRIDE_TIME": 0.5,
            "FLTMODE_CH": 7.0,
            "RC6_OPTION": 0.0,
            "RC_OPTIONS": 32.0,
            "ATC_ANGLE_MAX": 30.0,
            "RCMAP_ROLL": 1.0,
            "RCMAP_PITCH": 2.0,
            "RCMAP_THROTTLE": 3.0,
            "RCMAP_YAW": 4.0,
            "RC3_MIN": 1000.0,
            "RC3_MAX": 2000.0,
            "THR_DZ": 100.0,
            "RC2_REVERSED": float(rc2_reversed),
        }
        self.rc2_reversed = rc2_reversed
        self.param_asked = None
        self.next = dict((k, clock.t) for k in self.RATES)
        self.dist_seq = 0

        class _Mav:
            def __init__(self_m):
                self_m.wire = []

            def rc_channels_override_send(self_m, _s, _c, *chans):
                self_m.wire.append((self.clock.t, tuple(chans)))
                self.ovr = (self.clock.t, chans[:4]) if any(chans[:4]) else None

            def param_request_read_send(self_m, _s, _c, name, _idx):
                self.param_asked = name.decode() if isinstance(name, bytes) else name

            def command_long_send(self_m, *a, **kw):
                pass

        self.mav = _Mav()

    def _step_phys(self):
        dt = self.clock.t - self.last_phys_t
        if dt <= 0:
            return
        self.last_phys_t = self.clock.t
        rel = self.clock.t - self.t0
        self.sw = 1900 if 1.0 <= rel <= 22.0 else 1000

        ch = [1500, 1500, 1500, 1500]
        if self.ovr and (self.clock.t - self.ovr[0] <= 0.5):
            for i, v in enumerate(self.ovr[1]):
                if v != 0:
                    ch[i] = v

        # Вертикаль с мёртвой зоной THR_DZ=100 мкс
        thr_off = ch[2] - 1500
        if abs(thr_off) > 100:
            vz = (abs(thr_off) - 100) * 0.005 * (1.0 if thr_off > 0 else -1.0)
        else:
            vz = 0.0
        self.alt_m = max(0.0, self.alt_m + vz * dt)

        # Горизонтальная дистанция до стеллажа: при RC2_REVERSED=0 ch2>1500 увеличивает dist_m (назад)
        pitch_off = ch[1] - 1500
        sign = -1.0 if self.rc2_reversed else 1.0
        v_back = sign * pitch_off * 0.005  # 100 мкс -> 0.5 м/с
        self.dist_m = max(0.25, self.dist_m + v_back * dt)

    def recv_match(self, type=None, blocking=False, timeout=None):
        kinds = [type] if isinstance(type, str) else list(type or [])
        if "PARAM_VALUE" in kinds:
            if self.param_asked in self.params:
                return _Msg("PARAM_VALUE", param_id=self.param_asked, param_value=self.params[self.param_asked])
            return None
        wanted = [k for k in kinds if k in self.RATES] or list(self.RATES)
        kind = min(wanted, key=lambda k: self.next[k])
        self.clock.t = max(self.clock.t, self.next[kind])
        self.next[kind] += self.RATES[kind]
        self._step_phys()

        if kind == "RC_CHANNELS":
            ch = [1500, 1500, 1500, 1500, 1900, self.sw, 1700, 1000]
            if self.ovr and (self.clock.t - self.ovr[0] <= 0.5):
                for i, v in enumerate(self.ovr[1]):
                    if v != 0:
                        ch[i] = v
            kw = dict(("chan%d_raw" % (i + 1), v) for i, v in enumerate(ch))
            for i in range(8, 18):
                kw["chan%d_raw" % (i + 1)] = 0
            kw["chancount"] = 8
            return _Msg("RC_CHANNELS", **kw)
        if kind == "ATTITUDE":
            return _Msg("ATTITUDE", roll=0.0, pitch=0.0, yaw=0.0, rollspeed=0.0, pitchspeed=0.0, yawspeed=0.0)
        if kind == "SYS_STATUS":
            return _Msg(
                "SYS_STATUS",
                voltage_battery=24800,
                onboard_control_sensors_present=RC_RECEIVER_BIT,
                onboard_control_sensors_health=RC_RECEIVER_BIT,
            )
        if kind == "HEARTBEAT":
            return _Msg("HEARTBEAT", custom_mode=self.mode, base_mode=128)
        if kind == "SCALED_PRESSURE":
            return _Msg("SCALED_PRESSURE", press_abs=_press_for_alt(self.alt_m))
        if kind == "DISTANCE_SENSOR":
            self.dist_seq += 1
            rel = self.clock.t - self.t0
            # Чередуем нижний датчик (orient=25 — должен игнорироваться для dist_front) и TF-Luna (orient=0)
            if self.dist_seq % 3 == 0:
                return _Msg(
                    "DISTANCE_SENSOR",
                    orientation=25,
                    current_distance=int(round(self.alt_m * 100)),
                    min_distance=2,
                    max_distance=800,
                    signal_quality=100,
                )
            if self.dist_drop_window[0] <= rel <= self.dist_drop_window[1]:
                # Имитация пропадания/невалидности сигнала (quality=1)
                return _Msg(
                    "DISTANCE_SENSOR",
                    orientation=DIST_ORIENT_FORWARD,
                    current_distance=800,
                    min_distance=20,
                    max_distance=800,
                    signal_quality=1,
                )
            return _Msg(
                "DISTANCE_SENSOR",
                orientation=DIST_ORIENT_FORWARD,
                current_distance=int(round(self.dist_m * 100)),
                min_distance=20,
                max_distance=800,
                signal_quality=100,
            )
        return _Msg("SERVO_OUTPUT_RAW", servo1_raw=1450, servo2_raw=1450, servo3_raw=1450, servo4_raw=1450)


def test_closed_loop_2d_loiter_tfluna_guard_and_reports(tmp_path):
    for rc2_rev in (0, 1):
        clock = _Clock()
        fc_fake = _ClosedLoop2DFC(clock, rc2_reversed=rc2_rev, start_dist_m=0.82)
        log_path = tmp_path / f"fpv_s2_rev{rc2_rev}.csv"
        parser = fpv_handoff.build_parser()
        args = parser.parse_args(
            [
                "--do", "shelf",
                "--go-ch", "0",
                "--take-mode", "loiter",
                "--shelf-top", "1.6",
                "--shelf-climb-us", "90",
                "--shelf-descend-us", "80",
                "--shelf-top-hold", "0.5",
                "--shelf-pause-file", "",
                "--dist-target", "1.5",
                "--dist-min", "1.0",
                "--dist-deadband", "0.08",
                "--dist-kp", "140",
                "--dist-max-us", "90",
                "--dist-retreat-us", "110",
                "--dist-slew-us", "30",
                "--rc-probe", "0.2",
                "--run-sec", "23.0",
                "--log", str(log_path),
            ]
        )

        real_time, real_connect = fpv_handoff.time, fpv_handoff.connect
        fpv_handoff.time = clock
        fpv_handoff.connect = lambda: fc_fake
        buf = io.StringIO()
        stdout, sys.stdout = sys.stdout, buf
        try:
            fpv_handoff.main(args)
        finally:
            sys.stdout = stdout
            fpv_handoff.time, fpv_handoff.connect = real_time, real_connect

        with log_path.open(encoding="utf-8", newline="") as f:
            rows = list(csv.DictReader(f))
        pi_rows = [r for r in rows if r["kto"] == "pi"]
        assert pi_rows
        assert "dist_front_m" in rows[0]

        # 1. Защита < 1.0 м сработала при старте на 0.82 м и отвела дрон к ~1.5 м
        guard_rows = [r for r in pi_rows if r["faza"].startswith("стеллаж: защита дистанции")]
        assert guard_rows, "ожидалось срабатывание защиты дистанции < 1.0 м"
        assert all(int(r["ovr_thr"]) == 1500 for r in guard_rows), "в защите набор должен быть остановлен"

        # 2. Во время потери TF-Luna (t=9.0..10.5 с, после tel_timeout=1.0 -> ~10.0..10.5 с) pitch=1500
        lost_rows = [r for r in pi_rows if r["dist_front_m"] == "" and float(r["t_s"]) >= 10.0]
        assert lost_rows, "ожидались строки с протухшим DISTANCE_SENSOR"
        assert all(int(r["ovr_pitch"]) == 1500 for r in lost_rows), "при потере TF-Luna pitch обязан быть 1500"

        # 3. Проход завершился полностью, а дистанция сошлась к ~1.5 м
        assert any(r["faza"] == "стеллаж: завершён (вис)" for r in pi_rows)
        assert abs(fc_fake.dist_m - 1.50) <= 0.15, f"дистанция не сошлась (rc2_rev={rc2_rev}): {fc_fake.dist_m}"

        # 4. fpv_report.py показывает статистику TF-Luna и защиты < 1.0 м
        rep_rows = fpv_report.read(str(log_path))
        eps = fpv_report.episodes(rep_rows)
        assert len(eps) == 1
        sh = fpv_report.shelf_summary(eps[0])
        assert sh["dist_count"] > 50
        assert sh["dist_min"] < 1.0
        assert 1.30 <= sh["dist_median"] <= 1.70
        assert sh["dist_guard_hits"] >= 1
        assert sh["rpy_violations"] == 0

        rep_buf = io.StringIO()
        stdout, sys.stdout = sys.stdout, rep_buf
        try:
            fpv_report.report(
                rep_rows,
                argparse.Namespace(sw_hi=1700, sw_lo=1600, t90=None, overshoot=None, ripple=None, asym=None, alt=None, latency=None),
            )
        finally:
            sys.stdout = stdout
        rep_text = rep_buf.getvalue()
        assert "дистанция до стеллажа (TF-Luna):" in rep_text
        assert "защита дистанции (< 1.0 м):" in rep_text

        # 5. make_report.py --flight-log подхватывает dist_front_m и защиту
        if rc2_rev == 0:
            exp_csv = tmp_path / "expected.csv"
            exp_csv.write_text(
                "value,symbology,purpose,column,shelf,shelf_height_m,position,size\n"
                "C01-S1-P1,QR,shelf,1,1,0.5,1,120mm\n",
                encoding="utf-8",
            )
            scan_csv = tmp_path / "scan_20261209_120000.csv"
            scan_csv.write_text(
                "time_utc,t_unix,value,symbology,reads,frame,bbox_px,orientation_deg,valid\n"
                f"2026-12-09T12:00:05Z,{1700000005.0:.3f},C01-S1-P1,QR,3,f1.jpg,0;0;10;10,0,1\n",
                encoding="utf-8",
            )
            mr = make_report.build_report([scan_csv], exp_csv, {"shelf"}, flight_log_path=log_path)
            assert "Дистанция до стеллажа (TF-Luna):" in mr.markdown
            assert "защита < 1.0 м:" in mr.markdown
