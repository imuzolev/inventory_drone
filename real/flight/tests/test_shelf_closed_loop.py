#!/usr/bin/env python3
"""Замкнутая 1D-симуляция вертикальной динамики `--do shelf` и E2E конвейер инвентаризации.

Проверяет без железа:
  1. Плавный проход в `ALT_HOLD` с реальными параметрами из `copter-gold.param`
     (`RC3_MIN=988`, `RC3_MAX=2011`, `THR_DZ=100`, `RC_OVERRIDE_TIME=0.2`),
     инерцией, шумом барометра — без осцилляций и без протухания override.
  2. Сильный восходящий порыв — жёсткий потолок гарантированно переводит в спуск
     даже при активном маркере паузы.
  3. Временное пропадание `SCALED_PRESSURE` (на старте и в середине подъёма) —
     дрон переходит в безопасный вис и не улетает в потолок, `alt0` не портится.
  4. Сквозной E2E-конвейер: замкнутый полёт `fpv_handoff.main(--do shelf)` ↔
     читалка (`Decoder` + `ScanLog` + `PauseMarker`) на синтетических кадрах
     из `real/print/out/expected_codes.csv` → `real/report/make_report.py` →
     проверка Markdown-отчёта и критерия ≥ 80%.

Запуск: py -3 -m pytest real/flight/tests/test_shelf_closed_loop.py -q
"""

from __future__ import annotations

import argparse
import csv
import io
import os
import random
import sys
from pathlib import Path
from typing import ClassVar

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
FLIGHT_DIR = ROOT / "real" / "flight"
ARDUPILOT_DIR = FLIGHT_DIR / "ardupilot"
ONBOARD_DIR = ROOT / "real" / "onboard"
ONBOARD_TESTS_DIR = ONBOARD_DIR / "tests"
REPORT_DIR = ROOT / "real" / "report"
PRINT_OUT_DIR = ROOT / "real" / "print" / "out"
GOLD_PARAM_PATH = FLIGHT_DIR / "config" / "copter-gold.param"

for _p in (ARDUPILOT_DIR, ONBOARD_DIR, ONBOARD_TESTS_DIR, REPORT_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import fpv_handoff
import fpv_report
from fpv_handoff import MODE_ALT_HOLD, MODE_LAND, MODE_STABILIZE, RC_RECEIVER_BIT

PILOT = (1580, 1430, 1499, 1520)  # стики пилота не в центре (проверяем, что под Pi игнорируются)


def load_gold_params() -> dict[str, float]:
    """Загрузить реальные параметры из `real/flight/config/copter-gold.param`."""
    out: dict[str, float] = {}
    for line in GOLD_PARAM_PATH.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "," not in line:
            continue
        k, v = line.split(",", 1)
        try:
            out[k.strip()] = float(v.strip())
        except ValueError:
            pass
    return out


def _press_for_alt(alt_m: float, p0: float = 1013.25) -> float:
    return p0 * ((1.0 - alt_m / 44330.0) ** (1.0 / 0.1903))


class _SimClock:
    def __init__(self, start: float = 1700000000.0) -> None:
        self.t = start

    def time(self) -> float:
        return self.t

    def sleep(self, sec: float) -> None:
        self.t += sec


class _Msg:
    def __init__(self, kind: str, **kw: object) -> None:
        self._kind = kind
        self.__dict__.update(kw)

    def get_type(self) -> str:
        return self._kind


class _PhysicsMav:
    def __init__(self, fc: AltHoldPhysicsFC) -> None:
        self.fc = fc
        self.wire: list[tuple[float, tuple[int, ...]]] = []
        self.commands: list[tuple[object, ...]] = []

    def rc_channels_override_send(self, sysid: int, compid: int, *chans: int) -> None:
        self.wire.append((self.fc.clock.t, tuple(chans)))
        if any(chans[:4]):
            self.fc.ovr = (self.fc.clock.t, chans[:4])
            self.fc.had_override_during_sw = True
        else:
            self.fc.ovr = None
        self.fc.clock.t += 0.0005

    def param_request_read_send(self, sysid: int, compid: int, name: bytes | str, index: int) -> None:
        self.fc.param_asked = name.decode() if isinstance(name, bytes) else name

    def command_long_send(self, *a: object, **kw: object) -> None:
        self.commands.append(a)


class AltHoldPhysicsFC:
    """1D-модель вертикальной динамики ArduCopter ALT_HOLD с реальными параметрами."""

    target_system = 1
    target_component = 1

    RATES: ClassVar[dict[str, float]] = {
        "RC_CHANNELS": 0.02,
        "ATTITUDE": 0.05,
        "SYS_STATUS": 0.2,
        "HEARTBEAT": 0.25,
        "SCALED_PRESSURE": 0.1,
        "SERVO_OUTPUT_RAW": 0.1,
    }

    def __init__(
        self,
        clock: _SimClock,
        params: dict[str, float],
        script: list[tuple[float, object, object]] = (),
        *,
        z0: float = 0.5,
        baro_offset_m: float = 0.0,
        baro_noise_m: float = 0.025,
        seed: int = 42,
        gust_fn=None,
        baro_dropouts: tuple[tuple[float, float], ...] = (),
        on_step=None,
    ) -> None:
        self.clock = clock
        self.params = dict(params)
        self.script = sorted(script, key=lambda x: x[0])
        self.t0 = clock.t
        self.mav = _PhysicsMav(self)

        # Реальные параметры из copter-gold.param
        self.rc3_min = float(params["RC3_MIN"])
        self.rc3_max = float(params["RC3_MAX"])
        self.hover_thr = (self.rc3_min + self.rc3_max) / 2.0
        self.half_thr = (self.rc3_max - self.rc3_min) / 2.0
        self.thr_dz_us = float(params["THR_DZ"]) * 2.0 * self.half_thr / 1000.0
        self.override_time = float(params["RC_OVERRIDE_TIME"])
        self.max_speed_up = float(params.get("PILOT_SPD_UP", 2.5))
        self.max_speed_dn = float(params.get("PILOT_SPD_DN", 0.0)) or self.max_speed_up
        self.max_acc_z = float(params.get("PILOT_ACC_Z", 2.5))

        # Состояние ЛА
        self.z = float(z0)
        self.vz = 0.0
        self._last_phys_t = clock.t
        self.baro_offset_m = float(baro_offset_m)
        self.baro_noise_m = baro_noise_m
        self.rng = random.Random(seed)
        self.gust_fn = gust_fn
        self.baro_dropouts = tuple(baro_dropouts)
        self.on_step = on_step

        # RC и флаги
        self.ch5 = 1900
        self.sw = 1000
        self.go = 1000
        self.armed = True
        self.pilot = list(PILOT)
        self.mode = MODE_ALT_HOLD
        self.rc_health = True
        self.ovr: tuple[float, tuple[int, ...]] | None = None
        self.had_override_during_sw = False
        self.override_expirations = 0
        self.next = {k: clock.t for k in self.RATES}
        self.param_asked: str | None = None
        self.trajectory: list[tuple[float, float, float]] = []  # (t_rel, z, vz)

    def _apply_script(self) -> None:
        t_rel = self.clock.t - self.t0
        while self.script and t_rel >= self.script[0][0]:
            _, action, val = self.script.pop(0)
            if callable(action):
                action(self, val)
            else:
                setattr(self, str(action), val)

    def _effective_ch3(self) -> float:
        if self.ovr is not None:
            t_ovr, vals = self.ovr
            if self.clock.t - t_ovr <= self.override_time:
                if vals[2] != 0:
                    return float(vals[2])
            else:
                # Подмена протухла по RC_OVERRIDE_TIME!
                if self.sw >= 1700 and self.had_override_during_sw:
                    self.override_expirations += 1
                self.ovr = None
        return float(self.pilot[2])

    def _step_physics(self) -> None:
        now = self.clock.t
        dt = now - self._last_phys_t
        if dt <= 0:
            return
        self._last_phys_t = now
        t_rel = now - self.t0
        if not self.armed:
            self.vz = 0.0
            self.trajectory.append((t_rel, self.z, self.vz))
            if self.on_step is not None:
                self.on_step(self, now, t_rel)
            return
        ch3 = self._effective_ch3()
        delta = ch3 - self.hover_thr
        if abs(delta) <= self.thr_dz_us:
            v_cmd = 0.0
        else:
            eff = abs(delta) - self.thr_dz_us
            span = max(1.0, self.half_thr - self.thr_dz_us)
            frac = min(1.0, eff / span)
            v_cmd = frac * self.max_speed_up if delta > 0 else -frac * self.max_speed_dn

        gust = float(self.gust_fn(t_rel)) if self.gust_fn is not None else 0.0
        v_target = v_cmd + gust
        max_dv = self.max_acc_z * dt
        dv = max(-max_dv, min(max_dv, v_target - self.vz))
        self.vz += dv
        self.z = max(0.0, self.z + self.vz * dt)
        self.trajectory.append((t_rel, self.z, self.vz))
        if self.on_step is not None:
            self.on_step(self, now, t_rel)

    def _channels(self) -> list[int]:
        ch = list(self.pilot) + [self.ch5, self.sw, 1500, self.go]
        if self.ovr is not None:
            t_ovr, vals = self.ovr
            if self.clock.t - t_ovr <= self.override_time:
                for i, v in enumerate(vals):
                    if v != 0:
                        ch[i] = v
        return ch

    def _baro_dropped(self, t_rel: float) -> bool:
        return any(a <= t_rel <= b for a, b in self.baro_dropouts)

    def _make(self, kind: str) -> _Msg:
        if kind == "RC_CHANNELS":
            ch = self._channels()
            kw: dict[str, int] = {f"chan{i + 1}_raw": v for i, v in enumerate(ch)}
            for i in range(len(ch), 18):
                kw[f"chan{i + 1}_raw"] = 0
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
                voltage_battery=24400,
                onboard_control_sensors_present=RC_RECEIVER_BIT,
                onboard_control_sensors_health=health,
            )
        if kind == "HEARTBEAT":
            return _Msg("HEARTBEAT", custom_mode=self.mode, base_mode=(128 if self.armed else 0))
        if kind == "SCALED_PRESSURE":
            alt_meas = self.z + self.baro_offset_m + self.rng.gauss(0.0, self.baro_noise_m)
            return _Msg("SCALED_PRESSURE", press_abs=_press_for_alt(alt_meas))
        pwm = 1420 if self.armed else 1000
        return _Msg(
            "SERVO_OUTPUT_RAW",
            servo1_raw=pwm,
            servo2_raw=pwm,
            servo3_raw=pwm,
            servo4_raw=pwm,
        )

    def recv_match(self, type=None, blocking: bool = False, timeout: float | None = None):
        kinds = [type] if isinstance(type, str) else list(type or [])
        if "PARAM_VALUE" in kinds:
            name = self.param_asked
            if name in self.params:
                return _Msg("PARAM_VALUE", param_id=name, param_value=self.params[name])
            return None
        wanted = [k for k in kinds if k in self.RATES] or list(self.RATES)
        while True:
            kind = min(wanted, key=lambda k: self.next[k])
            self.clock.t = max(self.clock.t, self.next[kind])
            self.next[kind] += self.RATES[kind]
            self._apply_script()
            self._step_physics()
            if kind == "SCALED_PRESSURE" and self._baro_dropped(self.clock.t - self.t0):
                continue
            return self._make(kind)


def _run_closed_loop(
    tmp_path: Path,
    script: list[tuple[float, object, object]],
    *,
    z0: float = 0.5,
    baro_offset_m: float = 0.0,
    baro_noise_m: float = 0.025,
    gust_fn=None,
    baro_dropouts: tuple[tuple[float, float], ...] = (),
    on_step=None,
    **kw: object,
):
    params = load_gold_params()
    assert params["RC3_MIN"] == 988.0
    assert params["RC3_MAX"] == 2011.0
    assert params["THR_DZ"] == 100.0
    assert abs(params["RC_OVERRIDE_TIME"] - 0.2) < 1e-6

    clock = _SimClock()
    fc_sim = AltHoldPhysicsFC(
        clock,
        params,
        script,
        z0=z0,
        baro_offset_m=baro_offset_m,
        baro_noise_m=baro_noise_m,
        gust_fn=gust_fn,
        baro_dropouts=baro_dropouts,
        on_step=on_step,
    )
    if kw.get("go_ch") == 0:
        fc_sim.go = 0
    log_path = tmp_path / "fpv_shelf_sim.csv"
    d: dict[str, object] = {
        "scan": False,
        "scan_channels": 8,
        "sw_ch": 6,
        "sw_hi": 1700,
        "sw_lo": 1600,
        "go_ch": 8,
        "go_hi": 1700,
        "go_lo": 1600,
        "go_wait": 0.0,
        "do": "shelf",
        "axis": "pitch",
        "sine_hz": 0.5,
        "cycles": 3,
        "deflect": 60,
        "deflect_thr": 0,
        "settle": 3.0,
        "hold": 2.0,
        "hover_thr": 0,
        "max_sec": 0.0,
        "max_angle": 0.0,
        "max_rate": 400.0,
        "min_volt": 21.0,
        "rc_timeout": 0.5,
        "tel_timeout": 1.0,
        "hz": 20.0,
        "release_hz": 5.0,
        "max_override_time": 3.0,
        "allow_no_timeout": False,
        "allow_no_rc": False,
        "rc_probe": 0.3,
        "start_timeout": 5.0,
        "run_sec": 22.0,
        "echo_window": 1.0,
        "tune": False,
        "grace": 5.0,
        "release_burst": 0.5,
        "take_mode": "alt_hold",
        "shelf_top": 2.0,
        "shelf_ceiling_margin": 0.5,
        "shelf_climb_us": 60,
        "shelf_descend_us": 0,
        "shelf_tol": 0.15,
        "shelf_top_hold": 1.0,
        "shelf_pause_file": str(tmp_path / "pause_marker"),
        "shelf_pause_ttl": 1.5,
        "shelf_pause_max": 4.0,
        "log": str(log_path),
    }
    d.update(kw)
    a = argparse.Namespace(**d)

    real_time, real_connect = fpv_handoff.time, fpv_handoff.connect
    fpv_handoff.time = clock
    fpv_handoff.connect = lambda: fc_sim
    out = io.StringIO()
    stdout, sys.stdout = sys.stdout, out
    try:
        fpv_handoff.main(a)
    finally:
        sys.stdout = stdout
        fpv_handoff.time, fpv_handoff.connect = real_time, real_connect

    with log_path.open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    return fc_sim, log_path, rows, out.getvalue()


def _is_release(frame: tuple[int, ...]) -> bool:
    return all(v == 0 for v in frame)


# ---------------------------------------------------------------------------
# 1. Плавный замкнутый проход без осцилляций и без протухания RC_OVERRIDE_TIME=0.2
# ---------------------------------------------------------------------------
def test_closed_loop_smooth_profile_with_noise_no_oscillation(tmp_path: Path) -> None:
    script = [
        (1.0, "sw", 1900),
        (2.0, "go", 1900),
        (20.0, "sw", 1000),
    ]
    fc_sim, _log, rows, out = _run_closed_loop(
        tmp_path,
        script,
        z0=0.5,
        baro_noise_m=0.03,
        shelf_top=2.0,
        shelf_climb_us=60,
        shelf_top_hold=1.0,
        run_sec=22.0,
    )

    # 1) RC_OVERRIDE_TIME=0.2 ни разу не протух при --hz 20 во время владения Pi
    assert fc_sim.override_expirations == 0, f"override протухал {fc_sim.override_expirations} раз"

    pi_rows = [r for r in rows if r["kto"] == "pi"]
    assert pi_rows, f"Pi не взял управление:\n{out}"

    # 2) Инвариант --do shelf: полный перехват 4 осей (roll=pitch=yaw=1500, стики пилота отключены)
    assert all(
        r["ovr_roll"] == "1500" and r["ovr_pitch"] == "1500" and r["ovr_yaw"] == "1500"
        for r in pi_rows
    )
    active = [(t, f) for t, f in fc_sim.mav.wire if not _is_release(f)]
    assert active
    gaps = [active[i + 1][0] - active[i][0] for i in range(len(active) - 1)]
    assert max(gaps) < 0.15, f"макс. пауза между override {max(gaps):.3f} с >= RC_OVERRIDE_TIME=0.2"

    # 3) Монотонная последовательность фаз без «качелей»/осцилляций
    seq: list[str] = []
    for r in pi_rows:
        ph = r["faza"]
        if ph.startswith("стеллаж:") and (not seq or seq[-1] != ph):
            seq.append(ph)
    assert seq == [
        "стеллаж: подъём",
        "стеллаж: верх",
        "стеллаж: спуск",
        "стеллаж: завершён (вис)",
    ], f"лишние переходы / осцилляции: {seq}"

    # 4) Фактические высоты траектории: достигли верха ~2.5 м и вернулись к ~0.5 м
    zs = [z for _, z, _ in fc_sim.trajectory]
    assert 2.30 <= max(zs) <= 2.75, f"пик высоты {max(zs):.2f} м вне ожидаемого диапазона"
    assert abs(fc_sim.z - 0.5) <= 0.25, f"финальная высота {fc_sim.z:.2f} м ушла от z0=0.5"

    # 5) Мгновенный отпуск после CH6 вниз (t_rel = 20.0 с)
    t_back = fc_sim.t0 + 20.0
    after = [(t, f) for t, f in fc_sim.mav.wire if t >= t_back]
    assert after and _is_release(after[0][1]), f"первый кадр после CH6 вниз не нули: {after[:2]}"
    assert after[0][0] - t_back <= 0.03, f"задержка отпуска {(after[0][0] - t_back) * 1000:.1f} мс"
    assert all(_is_release(f) for _, f in after)


# ---------------------------------------------------------------------------
# 2. Восходящий порыв -> жёсткий потолок гарантированно переводит в спуск
# ---------------------------------------------------------------------------
def test_closed_loop_updraft_gust_triggers_hard_ceiling(tmp_path: Path) -> None:
    marker = tmp_path / "pause_marker"

    def set_pause(fc_obj: AltHoldPhysicsFC, active: bool) -> None:
        if active:
            marker.write_text("1\n", encoding="utf-8")
            os.utime(marker, (fc_obj.clock.t, fc_obj.clock.t))
        elif marker.exists():
            marker.unlink()

    # Сильный восходящий порыв +2.0 м/с между 4.5 и 5.8 с во время активной паузы
    def updraft(t_rel: float) -> float:
        return 2.0 if 4.5 <= t_rel <= 5.8 else 0.0

    script = [
        (1.0, "sw", 1900),
        (2.0, "go", 1900),
        (4.2, set_pause, True),
        (24.0, "sw", 1000),
    ]
    fc_sim, _log, rows, out = _run_closed_loop(
        tmp_path,
        script,
        z0=0.5,
        baro_noise_m=0.02,
        gust_fn=updraft,
        shelf_top=2.0,
        shelf_ceiling_margin=0.5,
        shelf_climb_us=60,
        shelf_pause_file=str(marker),
        shelf_pause_max=10.0,
        run_sec=26.0,
    )

    assert "жёсткий потолок" in out, f"жёсткий потолок не сработал:\n{out}"
    pi_rows = [r for r in rows if r["kto"] == "pi"]
    phases = {r["faza"] for r in pi_rows}
    assert "стеллаж: спуск" in phases
    assert "стеллаж: завершён (вис)" in phases
    assert fc_sim.override_expirations == 0
    # После окончания порыва аппарат уверенно вернулся к z0 ≈ 0.5 м
    assert abs(fc_sim.z - 0.5) <= 0.25, f"после потолка не вернулся к z0: {fc_sim.z:.2f} м"


# ---------------------------------------------------------------------------
# 3. Пропадание SCALED_PRESSURE (на старте и в середине) -> безопасный вис
# ---------------------------------------------------------------------------
def test_closed_loop_baro_dropout_hovers_and_resumes_safely(tmp_path: Path) -> None:
    # Два провала барометра:
    #   1) на старте (1.2..3.0 с): CH8 поднят на 2.5 с, барометр протух > tel_timeout=1.0 -> ждём в висе, alt0 не портится
    #   2) в середине подъёма (5.5..8.0 с): > tel_timeout=1.0 -> безопасный вис, не улетает в потолок
    dropouts = ((1.2, 3.0), (5.5, 8.0))
    script = [
        (1.0, "sw", 1900),
        (2.5, "go", 1900),
        (25.0, "sw", 1000),
    ]
    fc_sim, _log, rows, out = _run_closed_loop(
        tmp_path,
        script,
        z0=0.5,
        baro_noise_m=0.02,
        baro_dropouts=dropouts,
        shelf_top=2.0,
        shelf_climb_us=60,
        shelf_top_hold=1.0,
        tel_timeout=1.0,
        run_sec=27.0,
    )

    pi_rows = [r for r in rows if r["kto"] == "pi"]
    no_baro_rows = [r for r in pi_rows if r["faza"] == "стеллаж: нет барометра (вис)"]
    assert no_baro_rows, f"потеря барометра не перевела в безопасный вис:\n{out}"
    # Во время потери барометра подаётся ровно hover_thr=1499
    assert all(r["ovr_thr"] == "1499" for r in no_baro_rows)

    # После восстановления барометра проход корректно завершился без срабатывания потолка
    assert "жёсткий потолок" not in out
    assert any(r["faza"] == "стеллаж: завершён (вис)" for r in pi_rows)
    assert fc_sim.override_expirations == 0


# ---------------------------------------------------------------------------
# 4. Сквозной E2E-конвейер: замкнутый полёт + читалка (маркер паузы) → отчёт ≥ 80%
# ---------------------------------------------------------------------------
def _build_shelf_composite_frames(
    expected_csv: Path,
) -> dict[float, np.ndarray]:
    """Собрать 4 синтетических кадра 1920×1080 (по одному на каждый ярус стеллажа)."""
    import synth

    with expected_csv.open(encoding="utf-8", newline="") as f:
        shelf_rows = [r for r in csv.DictReader(f) if r["purpose"] == "shelf"]

    by_height: dict[float, list[synth.SheetCode]] = {}
    for r in shelf_rows:
        h = float(r["shelf_height_m"])
        by_height.setdefault(h, []).append(
            synth.SheetCode(
                r["value"],
                r["symbology"],
                r["size"],
                expected_csv.parent / r["pdf"],
                int(r["page"]),
            )
        )

    # Размещаем 4 кода полки (2 позиции × QR + Code128) сеткой 2×2 на кадре 1920×1080 (1.3 м, roll=0°).
    # Масштаб ~0.95 px/мм: QR 120 мм и Code128 1.5 мм гарантированно читаются и не перекрываются.
    slots = [(-440, -250), (440, -250), (-440, 250), (440, 250)]
    px_per_mm = synth.camera_px_per_mm(1.3)
    k = px_per_mm / synth.RENDER_PX_PER_MM

    frames: dict[float, np.ndarray] = {}
    for height_m, codes in sorted(by_height.items()):
        canvas = np.full((synth.FRAME_H, synth.FRAME_W), synth.CANVAS_GRAY, np.uint8)
        for code, (dx, dy) in zip(codes, slots):
            page = synth._render_page(code.pdf, code.page)
            # Кропаем белые поля A4 вокруг самого кода, чтобы 4 листа комфортно встали на кадр.
            ys, xs = np.where(page < 245)
            pad = round(12.0 * synth.RENDER_PX_PER_MM)
            y0 = max(0, int(ys.min()) - pad)
            y1 = min(page.shape[0], int(ys.max()) + pad)
            x0 = max(0, int(xs.min()) - pad)
            x1 = min(page.shape[1], int(xs.max()) + pad)
            crop = page[y0:y1, x0:x1]
            small = cv2.resize(
                crop,
                (max(1, round(crop.shape[1] * k)), max(1, round(crop.shape[0] * k))),
                interpolation=cv2.INTER_AREA,
            )
            sh, sw = small.shape
            cy = synth.FRAME_H // 2 + dy - sh // 2
            cx = synth.FRAME_W // 2 + dx - sw // 2
            canvas[cy : cy + sh, cx : cx + sw] = small
        blurred = cv2.GaussianBlur(canvas, (0, 0), 0.7)
        bgr = cv2.cvtColor(blurred, cv2.COLOR_GRAY2BGR)
        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
        assert ok
        frames[height_m] = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    return frames


def test_e2e_shelf_flight_barcode_reader_to_report(tmp_path: Path) -> None:
    import barcode_reader
    import make_report
    import reader_config
    import scan_log
    import synth
    from decode import Decoder

    expected_csv = PRINT_OUT_DIR / "expected_codes.csv"
    if (PRINT_OUT_DIR / "shelf.pdf").exists() and expected_csv.exists():
        render_csv = expected_csv
    else:
        sheets_dir = tmp_path / "sheets"
        synth.build_sheets(sheets_dir)
        render_csv = sheets_dir / "expected_codes.csv"
        if not expected_csv.exists():
            expected_csv = render_csv

    shelf_frames = _build_shelf_composite_frames(render_csv)
    blank_bgr = np.full((synth.FRAME_H, synth.FRAME_W, 3), synth.CANVAS_GRAY, np.uint8)
    shelf_heights = sorted(shelf_frames)

    # Конфиг читалки с включённым маркером паузы (confirm_reads=2)
    cfg = reader_config.with_overrides(
        reader_config.load_config(ONBOARD_DIR / "barcode_reader.yaml"),
        rotate_deg=0,
        log_dir=str(tmp_path / "scan_logs"),
        pause_marker=str(tmp_path / "inventory-barcode-pause"),
    )
    decoder = Decoder(cfg.decode)
    evidence = scan_log.EvidenceWriter(0, cfg.log.evidence_jpeg_quality, cfg.log.evidence_queue)
    slog = scan_log.ScanLog(
        tmp_path / "scan_logs", "20261209_120000", cfg.log.repeat_row_interval_s, evidence
    )
    pmarker = barcode_reader.PauseMarker(cfg.pause_marker)
    marker_path = Path(cfg.pause_marker.path)

    cam_period_s = 0.25  # 4 Гц симулированной камеры (быстро и достаточно для confirm_reads=2)
    last_cam_t = [-1e9]
    frame_idx = [0]

    def on_physics_step(fc_obj: AltHoldPhysicsFC, now: float, _t_rel: float) -> None:
        if now - last_cam_t[0] < cam_period_s:
            return
        last_cam_t[0] = now
        frame_idx[0] += 1
        # Выбираем полку в пределах ±0.15 м от текущей высоты дрона
        chosen = blank_bgr
        for h in shelf_heights:
            if abs(fc_obj.z - h) <= 0.15:
                chosen = shelf_frames[h]
                break
        gray = cv2.cvtColor(chosen, cv2.COLOR_BGR2GRAY)
        res = decoder.decode(gray)
        slog.record(now, now, frame_idx[0], chosen, res.detections)
        active = pmarker.update(res.detections, slog.reads_of)
        if active and marker_path.exists():
            # Синхронизируем mtime файла с симулированными часами fpv_handoff
            os.utime(marker_path, (now, now))

    script = [
        (0.8, "sw", 1900),
        (1.4, "go", 1900),
        (26.0, "sw", 1000),
    ]
    try:
        fc_sim, fpv_csv, fpv_rows, _out = _run_closed_loop(
            tmp_path,
            script,
            z0=0.35,  # чуть ниже первой полки 0.5 м
            baro_noise_m=0.015,
            on_step=on_physics_step,
            shelf_top=2.0,  # 0.35 + 2.0 = 2.35 м (покрывает все 4 полки 0.5..2.0 м)
            shelf_climb_us=55,
            shelf_top_hold=0.8,
            shelf_pause_file=str(marker_path),
            shelf_pause_ttl=1.5,
            shelf_pause_max=3.0,
            run_sec=28.0,
        )
    finally:
        pmarker.clear()
        evidence.close(5.0)
        slog.close()

    assert not marker_path.exists(), "маркер паузы не снят после завершения прохода"
    assert fc_sim.override_expirations == 0

    # 1) Проверяем полётный лог: были паузы по штрихкоду и полный проход
    pi_rows = [r for r in fpv_rows if r["kto"] == "pi"]
    phases = {r["faza"] for r in pi_rows}
    assert "стеллаж: пауза (штрихкод)" in phases, f"читалка ни разу не поставила дрон на паузу: {phases}"
    assert "стеллаж: подъём" in phases
    assert "стеллаж: верх" in phases
    assert "стеллаж: спуск" in phases
    assert "стеллаж: завершён (вис)" in phases
    assert all(
        r["ovr_roll"] == "1500" and r["ovr_pitch"] == "1500" and r["ovr_yaw"] == "1500"
        for r in pi_rows
    )

    # 2) Проверяем Markdown-отчёт через настоящий make_report.main() (включая --flight-log!)
    report_md = tmp_path / "inventory_e2e.md"
    rc = make_report.main(
        [
            str(slog.csv_path),
            "--expected",
            str(expected_csv),
            "--flight-log",
            str(fpv_csv),
            "--out",
            str(report_md),
        ]
    )
    assert rc == 0
    md_text = report_md.read_text(encoding="utf-8")
    rep = make_report.build_report(
        [slog.csv_path], expected_csv, {"shelf"}, flight_log_path=fpv_csv
    )
    assert rep.expected == 16
    assert rep.found / rep.expected >= make_report.SUCCESS_SHARE
    assert rep.found == 16, f"пропущены коды: {rep.missing}"
    assert rep.foreign == []
    assert "цель достигнута" in md_text
    assert "## Телеметрия прохода" in md_text
    assert "Факт. высота, м" in md_text
    assert "полный перехват 4 осей (RPY): OK" in md_text
    assert fpv_csv.exists()


# ---------------------------------------------------------------------------
# 5. Две колонки подряд за один вылет в боевом режиме --go-ch 0 (без CH8)
# ---------------------------------------------------------------------------
def test_closed_loop_two_columns_sequential_go_ch_zero(tmp_path: Path) -> None:
    import make_report

    marker = tmp_path / "pause_marker"

    def set_pause(fc_obj: AltHoldPhysicsFC, active: bool) -> None:
        if active:
            marker.write_text("1\n", encoding="utf-8")
            os.utime(marker, (fc_obj.clock.t, fc_obj.clock.t))
        elif marker.exists():
            marker.unlink()

    def move_pilot_to_alt(fc_obj: AltHoldPhysicsFC, z_new: float) -> None:
        fc_obj.z = float(z_new)
        fc_obj.vz = 0.0

    # Старт на земле (z0=0.0 -> p0 у пола, alt в логе совпадает с z).
    # Колонка 1: alt0 ≈ 0.8 м -> подъём на +1.8 м (~2.6 м) + пауза -> спуск -> CH6 вниз.
    # Перелёт пилотом к колонке 2: alt ≈ 1.2 м -> CH6 вверх -> alt0 ≈ 1.2 м -> подъём (~3.0 м) + пауза -> спуск.
    script = [
        (0.5, move_pilot_to_alt, 0.8),
        (1.0, "sw", 1900),
        (3.5, set_pause, True),
        (4.7, set_pause, False),
        (18.0, "sw", 1000),
        (19.0, move_pilot_to_alt, 1.2),
        (20.0, "sw", 1900),
        (23.0, set_pause, True),
        (24.2, set_pause, False),
        (37.5, "sw", 1000),
    ]
    fc_sim, fpv_csv, rows, out = _run_closed_loop(
        tmp_path,
        script,
        z0=0.0,
        baro_noise_m=0.02,
        go_ch=0,
        shelf_top=1.8,
        shelf_ceiling_margin=0.5,
        shelf_climb_us=60,
        shelf_top_hold=0.8,
        shelf_pause_file=str(marker),
        shelf_pause_ttl=1.5,
        shelf_pause_max=4.0,
        run_sec=39.0,
    )

    assert fc_sim.override_expirations == 0, f"override протухал {fc_sim.override_expirations} раз"
    assert "второго тумблера нет (--go-ch 0)" in out

    pi_rows = [r for r in rows if r["kto"] == "pi"]
    assert pi_rows
    assert all(
        r["ovr_roll"] == "1500" and r["ovr_pitch"] == "1500" and r["ovr_yaw"] == "1500"
        for r in pi_rows
    )

    # 1) Проверяем разбор обоих эпизодов через fpv_report.py
    rep_rows = fpv_report.read(str(fpv_csv))
    eps = fpv_report.episodes(rep_rows)
    assert len(eps) == 2, f"ожидалось 2 владения Pi (две колонки), получено {len(eps)}"
    assert all(fpv_report.is_shelf_episode(ep) for ep in eps)

    s1 = fpv_report.shelf_summary(eps[0])
    s2 = fpv_report.shelf_summary(eps[1])
    assert 0.65 <= s1["alt_start"] <= 0.95, f"колонка 1 alt_start={s1['alt_start']}"
    assert s1["alt_max"] >= 2.40, f"колонка 1 alt_max={s1['alt_max']}"
    assert s1["pause_count"] >= 1 and s1["completed"] and s1["rpy_violations"] == 0

    assert 1.05 <= s2["alt_start"] <= 1.35, f"колонка 2 не сбросила alt0: alt_start={s2['alt_start']}"
    assert s2["alt_max"] >= 2.80, f"колонка 2 alt_max={s2['alt_max']}"
    assert s2["alt_max"] > s1["alt_max"] + 0.25, (
        f"колонка 2 должна подниматься выше колонки 1: {s1['alt_max']:.2f} vs {s2['alt_max']:.2f}"
    )
    assert s2["pause_count"] >= 1 and s2["completed"] and s2["rpy_violations"] == 0

    buf = io.StringIO()
    old_stdout, sys.stdout = sys.stdout, buf
    try:
        fpv_report.report(
            rep_rows,
            argparse.Namespace(
                sw_hi=1700, sw_lo=1600, t90=None, overshoot=None, ripple=None,
                asym=None, alt=None, latency=None,
            ),
        )
    finally:
        sys.stdout = old_stdout
    fpv_text = buf.getvalue()
    assert "владений Pi: 2" in fpv_text
    assert fpv_text.count("режим прохода: стеллаж (--do shelf)") == 2

    # 2) Проверяем привязку обоих эпизодов в make_report.py --flight-log
    expected_csv = tmp_path / "expected_2col.csv"
    expected_csv.write_text(
        "value,symbology,purpose,column,shelf,shelf_height_m,position,size\n"
        "A01-01-01,QR,shelf,A01,1,1.5,1,qr_120mm\n"
        "A01-02-01,QR,shelf,A01,2,2.0,1,qr_120mm\n",
        encoding="utf-8",
    )
    t_ep1 = float(eps[0][len(eps[0]) // 4]["t_unix"])
    t_ep2 = float(eps[1][len(eps[1]) // 4]["t_unix"])
    scan_csv = tmp_path / "scan_20261209_140000.csv"
    scan_csv.write_text(
        "time_utc,t_unix,frame_idx,value,symbology,reads,frame,bbox_px,orientation_deg,valid\n"
        f"2026-12-09T14:00:04.000Z,{t_ep1:.3f},10,A01-01-01,QR,2,f1.jpg,0;0;10;10,0,1\n"
        f"2026-12-09T14:00:24.000Z,{t_ep2:.3f},90,A01-02-01,QR,2,f2.jpg,0;0;10;10,0,1\n",
        encoding="utf-8",
    )
    rep = make_report.build_report([scan_csv], expected_csv, {"shelf"}, flight_log_path=fpv_csv)
    assert rep.found == 2 and rep.expected == 2
    assert "## Телеметрия прохода" in rep.markdown
    assert "полный перехват 4 осей (RPY): OK" in rep.markdown
    assert "Факт. высота, м" in rep.markdown
    # Обе строки сверки получили реальную интерполированную высоту, а не «—»
    tel = make_report.load_flight_log(fpv_csv)
    alt1 = make_report.interpolate_alt(tel, t_ep1)
    alt2 = make_report.interpolate_alt(tel, t_ep2)
    assert alt1 is not None and alt2 is not None
    assert f"| {alt1:.2f} |" in rep.markdown
    assert f"| {alt2:.2f} |" in rep.markdown


# ---------------------------------------------------------------------------
# 6. Дребезг CH6, смена режима (CH7 -> STABILIZE/LAND) и дизарм по CH5 (--go-ch 0)
# ---------------------------------------------------------------------------
def test_closed_loop_ch6_bounce_mode_change_and_ch5_disarm(tmp_path: Path) -> None:
    # 6a. Быстрый дребезг CH6 (вверх -> вниз -> вверх внутри release_burst) + гистерезис 1650
    bounce_dir = tmp_path / "bounce"
    bounce_dir.mkdir()
    script_bounce = [
        (1.0, "sw", 1900),
        (1.25, "sw", 1000),  # мгновенный возврат
        (1.45, "sw", 1900),  # повторный подхват прямо внутри release_burst=0.5 с
        (3.0, "sw", 1650),   # внутри зоны гистерезиса [1600..1700] — владение сохраняется
        (3.5, "sw", 1900),
        (18.0, "sw", 1000),
    ]
    fc_b, log_b, _rows_b, out_b = _run_closed_loop(
        bounce_dir,
        script_bounce,
        z0=0.5,
        baro_noise_m=0.02,
        go_ch=0,
        shelf_top=1.8,
        shelf_climb_us=60,
        shelf_top_hold=0.8,
        run_sec=20.0,
    )
    assert fc_b.override_expirations == 0
    eps_b = fpv_report.episodes(fpv_report.read(str(log_b)))
    assert len(eps_b) == 2, f"дребезг должен дать ровно 2 чистых эпизода, получено {len(eps_b)}:\n{out_b}"
    assert fpv_report.shelf_summary(eps_b[1])["completed"]
    assert fpv_report.shelf_summary(eps_b[1])["rpy_violations"] == 0
    t_end_b = fc_b.t0 + 18.0
    assert all(_is_release(f) for t, f in fc_b.mav.wire if t >= t_end_b + 0.05)

    # 6b. Смена режима по CH7 (ALT_HOLD -> STABILIZE и ALT_HOLD -> LAND) посреди подъёма
    for target_mode, mode_label in ((MODE_STABILIZE, "STABILIZE"), (MODE_LAND, "LAND")):
        sub = tmp_path / f"mode_{mode_label.lower()}"
        sub.mkdir()
        script_mode = [
            (1.0, "sw", 1900),
            (3.0, "mode", target_mode),     # CH7 переключён посреди подъёма, CH6 остался вверх
            (5.5, "mode", MODE_ALT_HOLD),   # режим вернули, но блокировка ещё активна
            (6.0, "sw", 1000),              # осознанный щелчок CH6 вниз снимает блокировку
            (6.5, "sw", 1900),              # повторный подхват работает штатно
            (8.0, "sw", 1000),
        ]
        fc_m, _log_m, rows_m, out_m = _run_closed_loop(
            sub,
            script_mode,
            z0=0.5,
            baro_noise_m=0.02,
            go_ch=0,
            shelf_top=2.0,
            shelf_climb_us=60,
            run_sec=9.0,
        )
        assert "режим сменён" in out_m and mode_label in out_m, out_m
        t_sw_mode = fc_m.t0 + 3.0
        t_rearm_sw = fc_m.t0 + 6.5
        # В окне [3.35 .. 6.45] (после HEARTBEAT смены режима и до CH6 вниз->вверх) — только нули!
        stray = [
            (t, f)
            for t, f in fc_m.mav.wire
            if t_sw_mode + 0.35 <= t < t_rearm_sw and not _is_release(f)
        ]
        assert not stray, f"после смены режима в {mode_label} ушли команды: {stray[:3]}"
        # В логе зафиксирована блокировка (blok=1), а после CH6 вниз->вверх Pi снова взял управление
        assert any(r["blok"] == "1" for r in rows_m)
        after_re = [(t, f) for t, f in fc_m.mav.wire if t_rearm_sw <= t < fc_m.t0 + 8.0 and not _is_release(f)]
        assert after_re, f"после снятия блокировки ({mode_label}) повторный вход не сработал"

    # 6c. Дизарм по CH5 (armed=False) посреди прохода --do shelf при поднятом CH6
    disarm_dir = tmp_path / "ch5_disarm"
    disarm_dir.mkdir()

    def disarm_ch5(fc_obj: AltHoldPhysicsFC, _val: object) -> None:
        fc_obj.ch5 = 1000
        fc_obj.armed = False

    def rearm_ch5(fc_obj: AltHoldPhysicsFC, _val: object) -> None:
        fc_obj.ch5 = 1900
        fc_obj.armed = True

    script_disarm = [
        (1.0, "sw", 1900),
        (3.0, disarm_ch5, None),  # пилот разоружил аппарат по CH5 во время подъёма
        (4.5, rearm_ch5, None),   # повторный арм при всё ещё поднятом CH6 НЕ должен перехватывать!
        (6.0, "sw", 1000),        # осознанный CH6 вниз снимает блокировку
        (6.5, "sw", 1900),        # теперь CH6 вверх снова работает
        (8.0, "sw", 1000),
    ]
    fc_d, _log_d, rows_d, out_d = _run_closed_loop(
        disarm_dir,
        script_disarm,
        z0=0.5,
        baro_noise_m=0.02,
        go_ch=0,
        shelf_top=2.0,
        shelf_climb_us=60,
        run_sec=9.0,
    )
    assert "разоружён" in out_d or "DISARM" in out_d, f"дизарм не зафиксирован в выводе:\n{out_d}"
    t_dis = fc_d.t0 + 3.0
    t_re = fc_d.t0 + 6.5
    # Не позже 1 HEARTBEAT (0.30 с) после дизарма должны уйти нули (RELEASE)
    rel_after_dis = [(t, f) for t, f in fc_d.mav.wire if t >= t_dis and _is_release(f)]
    assert rel_after_dis and rel_after_dis[0][0] - t_dis <= 0.30, (
        f"задержка RELEASE после дизарма: {rel_after_dis[:2]}"
    )
    # До осознанного CH6 вниз->вверх (включая период после rearm_ch5 на 4.5 с!) ни одной команды override
    stray_dis = [
        (t, f)
        for t, f in fc_d.mav.wire
        if t_dis + 0.30 <= t < t_re and not _is_release(f)
    ]
    assert not stray_dis, f"после дизарма по CH5 продолжилась подмена: {stray_dis[:3]}"
    assert any(r["blok"] == "1" for r in rows_d)
    after_unblock = [(t, f) for t, f in fc_d.mav.wire if t_re <= t < fc_d.t0 + 8.0 and not _is_release(f)]
    assert after_unblock, "после CH6 вниз->вверх после дизарма повторный вход не сработал"


# ---------------------------------------------------------------------------
# 7. Отрицательный alt0 (дрейф барометра < 0) и потеря барометра на спуске (--go-ch 0)
# ---------------------------------------------------------------------------
def test_closed_loop_negative_alt0_and_baro_dropout_during_descent(tmp_path: Path) -> None:
    # 7a. Дрейф барометра в минус (-0.8 м) до старта CH6 + пропадание SCALED_PRESSURE прямо на спуске
    desc_dir = tmp_path / "neg_alt0_descent_drop"
    desc_dir.mkdir()

    # На t=0.0 z0=0.5, baro_offset_m=0.0 -> p0 зафиксирован на 0.5 м.
    # На t=0.5 барометр «уплывает» на -0.8 м -> alt в fpv_handoff становится -0.80 м.
    # На t=1.0 CH6 вверх (--go-ch 0): alt0 ≈ -0.80 м, target_top ≈ +1.20 м (z ≈ 2.50 м).
    # Подъём ~2.0 м при climb_us=60 (~0.37 м/с) занимает ~5.5 с + top_hold 0.8 с -> спуск ~7.5..14.0 с.
    # Провал барометра 9.5..12.0 с гарантированно попадает прямо в середину фазы спуска!
    script_neg = [
        (0.5, "baro_offset_m", -0.8),
        (1.0, "sw", 1900),
        (24.0, "sw", 1000),
    ]
    fc_n, _log_n, rows_n, out_n = _run_closed_loop(
        desc_dir,
        script_neg,
        z0=0.5,
        baro_noise_m=0.015,
        baro_dropouts=((9.5, 12.0),),
        go_ch=0,
        shelf_top=2.0,
        shelf_ceiling_margin=0.5,
        shelf_climb_us=60,
        shelf_top_hold=0.8,
        tel_timeout=1.0,
        run_sec=26.0,
    )

    assert fc_n.override_expirations == 0
    assert "жёсткий потолок" not in out_n

    pi_rows = [r for r in rows_n if r["kto"] == "pi"]
    assert pi_rows
    first_alt = float(pi_rows[0]["alt"])
    assert first_alt < -0.5, f"ожидался отрицательный alt0, получено {first_alt:.2f} м"

    seq: list[str] = []
    for r in pi_rows:
        ph = r["faza"]
        if ph.startswith("стеллаж:") and (not seq or seq[-1] != ph):
            seq.append(ph)
    assert seq == [
        "стеллаж: подъём",
        "стеллаж: верх",
        "стеллаж: спуск",
        "стеллаж: нет барометра (вис)",
        "стеллаж: спуск",
        "стеллаж: завершён (вис)",
    ], f"неверная последовательность фаз при потере барометра на спуске: {seq}"

    no_baro_rows = [r for r in pi_rows if r["faza"] == "стеллаж: нет барометра (вис)"]
    assert no_baro_rows and all(r["ovr_thr"] == "1499" for r in no_baro_rows)

    # Относительная вершина alt0 + 2.0 ≈ +1.20 м (физически z ≈ 2.50 м), возврат к alt0 ≈ -0.80 м (z ≈ 0.5 м)
    logged_alts = [float(r["alt"]) for r in pi_rows if r["alt"]]
    assert 1.00 <= max(logged_alts) <= 1.45, f"пик относительного alt={max(logged_alts):.2f} м"
    assert abs(float(pi_rows[-1]["alt"]) - first_alt) <= 0.25
    assert abs(fc_n.z - 0.5) <= 0.25

    # 7b. Жёсткий потолок при отрицательном alt0 ≈ -0.80 м срабатывает на alt0 + 2.0 + 0.5 ≈ +1.70 м
    ceil_dir = tmp_path / "neg_alt0_ceiling"
    ceil_dir.mkdir()

    def updraft(t_rel: float) -> float:
        return 2.0 if 4.0 <= t_rel <= 5.5 else 0.0

    script_ceil = [
        (0.5, "baro_offset_m", -0.8),
        (1.0, "sw", 1900),
        (20.0, "sw", 1000),
    ]
    fc_c, _log_c, rows_c, out_c = _run_closed_loop(
        ceil_dir,
        script_ceil,
        z0=0.5,
        baro_noise_m=0.015,
        gust_fn=updraft,
        go_ch=0,
        shelf_top=2.0,
        shelf_ceiling_margin=0.5,
        shelf_climb_us=60,
        run_sec=22.0,
    )
    assert "жёсткий потолок" in out_c, f"потолок не сработал при отрицательном alt0:\n{out_c}"
    # Потолок сработал около +1.70 м, а НЕ на абсолютных +2.50 м
    ceil_rows = [r for r in rows_c if r["faza"] == "стеллаж: потолок -> спуск"]
    assert ceil_rows and 1.55 <= float(ceil_rows[0]["alt"]) <= 2.05, (
        f"потолок сработал на неверной высоте: {ceil_rows[:2]}"
    )
    assert abs(fc_c.z - 0.5) <= 0.25
    assert fc_c.override_expirations == 0

