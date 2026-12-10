"""Контроллер многосекционного складского маршрута «змейкой» + возврат и посадка по ArUco (`SnakeShelfController`).

Работает внутри `real/flight/ardupilot/fpv_handoff.py` при `--do shelf --shelf-sections N` (N > 1),
сохраняя 100% обратную совместимость односекционного `ShelfController` (N = 1) и все правила безопасности
`AGENTS.md` §5:
  - полный 4-канальный перехват `(roll, pitch, thr, yaw)` (стики пилота игнорируются);
  - `CH6` вниз мгновенно возвращает управление пилоту, `CH5` вниз мгновенно снимает подмену;
  - запрет disarm в воздухе (в финале выдаётся мягкая посадка / статус готовности к `LAND`);
  - жёсткий потолок `alt0 + shelf_top + ceiling_margin` действует на всех фазах;
  - безопасный вис при потере барометра (`alt is None`) на всех фазах;
  - удержание дистанции TF-Luna и защита `< dist_min`.
"""

from __future__ import annotations

import math
from typing import Any

from aruco_landing import (
    RC_TRIM,
    ArucoLandingController,
    read_aruco_target,
)

DIST_GUARD_HYST_M = 0.12
SINK_SCALE = 0.95


def _clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


def _through_dz(off: float, add: float, dz: float) -> float:
    eff = math.copysign(max(0.0, abs(off) - dz), off) + add
    return 0.0 if eff == 0.0 else math.copysign(dz + abs(eff), eff)


class SnakeShelfController:
    """Автономный проход `N` секций стеллажа «змейкой» + возврат в стартовую точку и посадка на ArUco.

    Для `N = 3` маршрут:
      1. Секция 1 (левая):        подъём   (1-й → 4-й ярус) + паузы читалки + TF-Luna 1.5 м
      2. Переход 1 → 2 (наверху): сдвиг вправо на `+bay_step` (+1.60 м) на верхнем ярусе
      3. Секция 2 (центральная):  спуск    (4-й → 1-й ярус) + паузы читалки + TF-Luna 1.5 м
      4. Переход 2 → 3 (внизу):   сдвиг вправо на `+bay_step` (+3.20 м) на нижнем ярусе
      5. Секция 3 (правая):       подъём   (1-й → 4-й ярус) + паузы читалки + TF-Luna 1.5 м
      6. Возврат в стартовую точку (точку взлёта) и точная визуальная посадка на ArUco по нижней камере.
    """

    def __init__(
        self,
        a: Any,
        *,
        hover_thr: int = RC_TRIM,
        dz_thr: float = 0.0,
        pitch_back_sign: int = 1,
        dz_pitch: float = 0.0,
        dz_roll: float = 0.0,
        read_pause_fn: Any = None,
    ) -> None:
        self.a = a
        self.hover_thr = int(hover_thr)
        self.dz_thr = float(dz_thr)
        self.dz_pitch = float(dz_pitch)
        self.dz_roll = float(dz_roll)
        sign_arg = int(getattr(a, "dist_pitch_sign", 0) or 0)
        self.pitch_back_sign = (
            sign_arg if sign_arg in (-1, 1) else (1 if pitch_back_sign >= 0 else -1)
        )
        self._read_pause_fn = read_pause_fn

        # Параметры стеллажа
        self.sections = max(1, int(getattr(a, "shelf_sections", 3) or 3))
        self.bay_step_m = float(getattr(a, "shelf_bay_step", 1.60) or 1.60)
        shift_dir = int(getattr(a, "shelf_shift_dir", 1) or 1)
        self.shift_dir = 1 if shift_dir >= 0 else -1

        self.shelf_top = float(getattr(a, "shelf_top", 1.65))
        self.ceiling_margin = float(getattr(a, "shelf_ceiling_margin", 0.50))
        self.tol = float(getattr(a, "shelf_tol", 0.14))
        self.tier_hold = float(getattr(a, "shelf_top_hold", 1.0))

        climb_arg = int(getattr(a, "shelf_climb_us", 0) or 0)
        if climb_arg <= 0:
            climb_arg = int(getattr(a, "deflect_thr", 0) or getattr(a, "deflect", 80))
        self.climb_us = max(1, climb_arg)
        desc_arg = int(getattr(a, "shelf_descend_us", 0) or 0)
        self.descend_us = (
            max(1, desc_arg)
            if desc_arg > 0
            else max(1, round(self.climb_us * SINK_SCALE))
        )

        # Пауза читалки штрихкодов
        self.pause_file = getattr(a, "shelf_pause_file", "/dev/shm/inventory-barcode-pause")
        self.pause_ttl = float(getattr(a, "shelf_pause_ttl", 1.5))
        self.pause_max = float(getattr(a, "shelf_pause_max", 3.0))

        # Контур дистанции TF-Luna
        self.dist_target = float(getattr(a, "dist_target", 1.50) or 0.0)
        self.dist_min = float(getattr(a, "dist_min", 1.00) or 0.0)
        self.dist_deadband = float(getattr(a, "dist_deadband", 0.08))
        self.dist_kp = float(getattr(a, "dist_kp", 120.0))
        self.dist_max_us = max(0, int(getattr(a, "dist_max_us", 90)))
        self.dist_retreat_us = max(0, int(getattr(a, "dist_retreat_us", 120)))
        self.dist_slew_us = max(0, int(getattr(a, "dist_slew_us", 30)))
        self.dist_gap_m = max(0.0, float(getattr(a, "dist_gap_m", 0.45) or 0.0))

        # Параметры горизонтального сдвига между секциями и возврата к ArUco
        self.lat_kp = float(getattr(a, "shelf_lat_kp", 150.0))
        self.lat_deadband = float(getattr(a, "shelf_lat_deadband", 0.06))
        self.shift_max_us = max(40, int(getattr(a, "shelf_shift_max_us", 130)))
        self.scan_lat_max_us = max(20, int(getattr(a, "shelf_scan_lat_max_us", 70)))
        self.shift_tol_m = float(getattr(a, "shelf_shift_tol", 0.14))
        self.shift_settle_s = float(getattr(a, "shelf_shift_settle", 0.6))
        self.xy_slew_us = 35

        # Параметры возврата и посадки на ArUco (по умолчанию (0.0, 0.0) = точка взлёта)
        self.aruco_file = str(getattr(a, "aruco_file", "") or "")
        self.aruco_ttl = float(getattr(a, "aruco_ttl", 0.6))
        self.aruco_rel_fwd = float(getattr(a, "aruco_rel_fwd", 0.0))
        rel_right_arg = getattr(a, "aruco_rel_right", None)
        self.aruco_rel_right = 0.0 if rel_right_arg is None else float(rel_right_arg)
        self.transit_alt_rel = float(getattr(a, "aruco_transit_alt_rel", 1.25))
        self.transit_max_us = max(40, int(getattr(a, "aruco_transit_max_us", 140)))

        self.aruco_ctrl = ArucoLandingController(
            hover_thr=self.hover_thr,
            dz_thr=self.dz_thr,
            dz_roll=self.dz_roll,
            dz_pitch=self.dz_pitch,
            pitch_back_sign=self.pitch_back_sign,
            descend_us=max(60, min(110, self.descend_us)),
        )
        self.reset()

    def reset(self) -> None:
        self.alt0: float | None = None
        self.start_ned: tuple[float, float] | None = None
        self.yaw0_rad: float = 0.0
        self.section: int = 1
        self.state: str = "scan_up"
        self.phase: str = "стеллаж: секция 1 подъём"
        self.event: str | None = None
        self._resume_state: str = "scan_up"
        self._pause_t0: float | None = None
        self._pause_blocked: bool = False
        self._hold_t0: float | None = None
        self._shift_settle_t0: float | None = None
        self._pitch_off: float = 0.0
        self._roll_off: float = 0.0
        self._dist_guard: bool = False
        self._dist_hist: list[float] = []
        self.aruco_ctrl.reset()

    def pop_event(self) -> str | None:
        ev, self.event = self.event, None
        return ev

    def _thr_cmd(self, delta_us: float) -> int:
        if delta_us == 0:
            return self.hover_thr
        if self.dz_thr > 0:
            return round(self.hover_thr + _through_dz(0.0, float(delta_us), self.dz_thr))
        return round(self.hover_thr + delta_us)

    def _alt_hold_thr(self, alt: float, target_alt: float) -> int:
        err = target_alt - alt
        if abs(err) <= 0.10:
            return self.hover_thr
        if err > 0.0:
            mag = min(float(self.climb_us), 35.0 + 90.0 * err)
            return self._thr_cmd(+mag)
        mag = min(float(self.descend_us), 35.0 + 90.0 * abs(err))
        return self._thr_cmd(-mag)

    def _target_right_for_section(self, sec: int) -> float:
        return self.shift_dir * float(sec - 1) * self.bay_step_m

    def _body_pos(self, st: dict[str, Any]) -> tuple[float, float] | None:
        nx = st.get("ned_x")
        ny = st.get("ned_y")
        if nx is None or ny is None or self.start_ned is None:
            return None
        dn = float(nx) - self.start_ned[0]
        de = float(ny) - self.start_ned[1]
        c = math.cos(self.yaw0_rad)
        s = math.sin(self.yaw0_rad)
        body_fwd = dn * c + de * s
        body_right = -dn * s + de * c
        return body_fwd, body_right

    def _slew_roll(self, target_roll: float, lim: float) -> int:
        if self.xy_slew_us > 0:
            self._roll_off += _clamp(target_roll - self._roll_off, float(self.xy_slew_us))
        else:
            self._roll_off = target_roll
        self._roll_off = _clamp(self._roll_off, lim)
        return round(RC_TRIM + self._roll_off)

    def _slew_pitch(self, target_pitch: float, lim: float) -> int:
        if self.dist_slew_us > 0:
            self._pitch_off += _clamp(target_pitch - self._pitch_off, float(self.dist_slew_us))
        else:
            self._pitch_off = target_pitch
        self._pitch_off = _clamp(self._pitch_off, lim)
        return round(RC_TRIM + self._pitch_off)

    def _roll_for_target_right(
        self, body_pos: tuple[float, float] | None, target_right: float, max_us: int
    ) -> int:
        if body_pos is None:
            return self._slew_roll(0.0, float(max_us))
        err_r = target_right - body_pos[1]
        if abs(err_r) <= self.lat_deadband:
            target = 0.0
        else:
            eff = math.copysign(abs(err_r) - self.lat_deadband, err_r)
            raw = eff * self.lat_kp
            if self.dz_roll > 0.0:
                raw = _through_dz(0.0, raw, self.dz_roll)
            target = _clamp(raw, float(max_us))
        return self._slew_roll(target, float(max_us))

    def _pitch_for_distance(self, st: dict[str, Any]) -> tuple[int, bool, str | None]:
        if self.dist_target <= 0.0:
            self._pitch_off = 0.0
            self._dist_guard = False
            self._dist_hist = []
            return RC_TRIM, False, None

        dist = st.get("dist_front")
        if dist is None:
            self._pitch_off = 0.0
            self._dist_guard = False
            self._dist_hist = []
            return RC_TRIM, False, None

        dist = float(dist)
        guard_event = None
        if self.dist_min > 0.0:
            if not self._dist_guard and dist < self.dist_min:
                self._dist_guard = True
                guard_event = (
                    f"стеллаж: ЗАЩИТА дистанции {dist:.2f} м < {self.dist_min:.2f} м -> стоп и отход"
                )
            elif self._dist_guard and dist >= self.dist_min + DIST_GUARD_HYST_M:
                self._dist_guard = False
                guard_event = f"стеллаж: дистанция восстановлена ({dist:.2f} м) -> продолжаю"

        if self._dist_guard:
            target_off = float(self.pitch_back_sign * self.dist_retreat_us)
        elif self.dist_gap_m > 0.0 and dist > self.dist_target + self.dist_gap_m:
            target_off = 0.0
        else:
            self._dist_hist.append(dist)
            if len(self._dist_hist) > 3:
                self._dist_hist.pop(0)
            dist_f = sorted(self._dist_hist)[len(self._dist_hist) // 2]
            err = self.dist_target - dist_f
            if abs(err) <= self.dist_deadband:
                target_off = 0.0
            else:
                eff = math.copysign(abs(err) - self.dist_deadband, err)
                raw_off = self.pitch_back_sign * eff * self.dist_kp
                if self.dz_pitch > 0.0:
                    raw_off = _through_dz(0.0, raw_off, self.dz_pitch)
                target_off = _clamp(raw_off, float(self.dist_max_us))

        lim = float(max(self.dist_max_us, self.dist_retreat_us))
        return self._slew_pitch(target_off, lim), self._dist_guard, guard_event

    def _pause_requested(self, t: float, st: dict[str, Any]) -> bool:
        explicit = st.get("shelf_pause")
        if explicit is not None:
            return bool(explicit)
        if self._read_pause_fn is not None:
            return bool(self._read_pause_fn(self.pause_file, t, self.pause_ttl))
        return False

    def _read_aruco(self, t: float, st: dict[str, Any]):
        explicit = st.get("aruco_det")
        if explicit is not None:
            return explicit
        if not self.aruco_file:
            return None
        return read_aruco_target(self.aruco_file, t, self.aruco_ttl)

    def sticks(self, t: float, st: dict[str, Any]) -> tuple[int, int, int, int]:
        alt = st.get("alt")
        if alt is None:
            self.phase = "стеллаж: нет барометра (вис)"
            return (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)

        if self.alt0 is None:
            self.alt0 = float(alt)
        if self.start_ned is None and st.get("ned_x") is not None and st.get("ned_y") is not None:
            self.start_ned = (float(st["ned_x"]), float(st["ned_y"]))
            yaw_deg = st.get("yaw_deg")
            self.yaw0_rad = math.radians(float(yaw_deg)) if yaw_deg is not None else 0.0

        body_pos = self._body_pos(st)
        target_top = self.alt0 + self.shelf_top
        hard_ceiling = target_top + self.ceiling_margin

        if self.state == "done":
            self.phase = (
                "стеллаж: завершён (посадка ArUco)"
                if self.aruco_file
                else "стеллаж: завершён (вис)"
            )
            return (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)

        # Жёсткий потолок старше ВСЕХ активных фаз (сканирование, пауза, сдвиг, возврат и посадка ArUco)
        if alt >= hard_ceiling:
            self._pause_t0 = None
            if self.state in ("scan_up", "pause"):
                if self.section < self.sections:
                    self.state = "hold_top"
                    self._hold_t0 = t
                else:
                    self.state = "transit_to_pad" if self.aruco_file else "done"
            self.phase = "стеллаж: потолок -> снижение"
            self.event = (
                f"стеллаж: жёсткий потолок {alt:.2f} м (предел {hard_ceiling:.2f} м) -> снижение"
            )
            return (RC_TRIM, RC_TRIM, self._thr_cmd(-self.descend_us), RC_TRIM)

        # --- Финальный этап: визуальная посадка на ArUco (в точке взлёта) ---
        if self.state == "aruco_land":
            det = self._read_aruco(t, st)
            alt_down = st.get("dist_down")
            eff_alt = float(alt_down) if alt_down is not None else max(0.0, float(alt))
            cmd = self.aruco_ctrl.step(t, det, alt_m=eff_alt)
            self.phase = self.aruco_ctrl.phase
            ev = self.aruco_ctrl.pop_event()
            if ev:
                self.event = ev
            if self.aruco_ctrl.state == "landed":
                self.state = "done"
            return cmd

        # --- Возврат от последней секции к стартовой точке (ArUco-площадке) ---
        if self.state == "transit_to_pad":
            # Защита от опасного сближения со стеллажом активна и на возврате
            pitch_guard_pwm, dist_guard, guard_ev = self._pitch_for_distance(st)
            if guard_ev:
                self.event = guard_ev
            if dist_guard:
                self.phase = f"стеллаж: защита дистанции (<{self.dist_min:.1f} м)"
                return (RC_TRIM, pitch_guard_pwm, self.hover_thr, RC_TRIM)

            det = self._read_aruco(t, st)
            transit_alt = self.alt0 + min(self.shelf_top, self.transit_alt_rel)
            thr_pwm = self._alt_hold_thr(float(alt), transit_alt)

            if body_pos is None:
                self.state = "aruco_land"
                self.phase = "стеллаж: поиск ArUco"
                return (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)

            err_f = self.aruco_rel_fwd - body_pos[0]
            err_r = self.aruco_rel_right - body_pos[1]
            dist_to_zone = math.hypot(err_f, err_r)

            # Переход к визуальному донаведению, как только вернулись в окрестность точки взлёта и видим ArUco
            if (det is not None and det.found and dist_to_zone <= 1.35) or (dist_to_zone <= 0.22):
                self.state = "aruco_land"
                self.aruco_ctrl.reset()
                self.event = (
                    f"стеллаж: возврат в точку взлёта ArUco "
                    f"(fwd={body_pos[0]:+.2f}м, right={body_pos[1]:+.2f}м, det={bool(det and det.found)})"
                    " -> центрирование"
                )
                self.phase = "стеллаж: центрирование ArUco"
                return (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)

            # Пропорциональный перелёт в точку площадки ArUco
            if abs(err_f) <= 0.06:
                fwd_cmd = 0.0
            else:
                eff_f = math.copysign(abs(err_f) - 0.06, err_f)
                raw_f = eff_f * self.lat_kp
                if self.dz_pitch > 0.0:
                    raw_f = _through_dz(0.0, raw_f, self.dz_pitch)
                fwd_cmd = _clamp(raw_f, float(self.transit_max_us))
            target_pitch = -self.pitch_back_sign * fwd_cmd
            p_pwm = self._slew_pitch(target_pitch, float(self.transit_max_us))
            r_pwm = self._roll_for_target_right(body_pos, self.aruco_rel_right, self.transit_max_us)
            self.phase = "стеллаж: возврат к ArUco"
            return (r_pwm, p_pwm, thr_pwm, RC_TRIM)

        # --- Все этапы вдоль стеллажа: активна TF-Luna и защита дистанции ---
        pitch_pwm, dist_guard, guard_ev = self._pitch_for_distance(st)
        if guard_ev:
            self.event = guard_ev

        # Защита дистанции < dist_min останавливает вертикаль и сдвиг, уводя дрон назад
        if dist_guard:
            self.phase = f"стеллаж: защита дистанции (<{self.dist_min:.1f} м)"
            return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)

        pause_req = self._pause_requested(t, st)
        if not pause_req:
            self._pause_blocked = False

        sec_target_r = self._target_right_for_section(self.section)

        # Пауза по сигналу читалки штрихкодов
        if self.state == "pause":
            if not pause_req:
                self.state = self._resume_state
                self._pause_t0 = None
                self.event = f"стеллаж: пауза снята -> продолжаю секцию {self.section}"
            elif self.pause_max > 0 and self._pause_t0 is not None and (t - self._pause_t0) >= self.pause_max:
                self.state = self._resume_state
                self._pause_t0 = None
                self._pause_blocked = True
                self.event = f"стеллаж: лимит паузы {self.pause_max:.1f} с исчерпан -> продолжаю"
            else:
                r_pwm = self._roll_for_target_right(body_pos, sec_target_r, self.scan_lat_max_us)
                self.phase = "стеллаж: пауза (штрихкод)"
                return (r_pwm, pitch_pwm, self.hover_thr, RC_TRIM)

        # Подъём вдоль нечётной секции (1, 3, ...)
        if self.state == "scan_up":
            r_pwm = self._roll_for_target_right(body_pos, sec_target_r, self.scan_lat_max_us)
            if alt >= target_top - self.tol:
                self.state = "hold_top"
                self._hold_t0 = t
                self.phase = f"стеллаж: секция {self.section} верх"
                self.event = f"стеллаж: секция {self.section} достигнут верх {alt:.2f} м"
                return (r_pwm, pitch_pwm, self.hover_thr, RC_TRIM)
            if pause_req and not self._pause_blocked:
                self._resume_state = "scan_up"
                self.state = "pause"
                self._pause_t0 = t
                self.phase = "стеллаж: пауза (штрихкод)"
                self.event = f"стеллаж: пауза (секция {self.section}, {alt:.2f} м)"
                return (r_pwm, pitch_pwm, self.hover_thr, RC_TRIM)
            self.phase = f"стеллаж: секция {self.section} подъём"
            return (r_pwm, pitch_pwm, self._thr_cmd(+self.climb_us), RC_TRIM)

        # Выдержка наверху перед переходом к следующей секции или возвратом на ArUco
        if self.state == "hold_top":
            r_pwm = self._roll_for_target_right(body_pos, sec_target_r, self.scan_lat_max_us)
            if self._hold_t0 is None:
                self._hold_t0 = t
            if (t - self._hold_t0) >= self.tier_hold:
                if self.section < self.sections:
                    self.state = "shift_top"
                    self._shift_settle_t0 = None
                    self.event = f"стеллаж: переход наверху секция {self.section} -> {self.section + 1}"
                    self.phase = f"стеллаж: переход {self.section}->{self.section + 1}"
                elif self.aruco_file:
                    self.state = "transit_to_pad"
                    self.event = f"стеллаж: все {self.sections} секции пройдены -> возврат к ArUco"
                    self.phase = "стеллаж: возврат к ArUco"
                else:
                    self.state = "done"
                    self.event = f"стеллаж: все {self.sections} секции пройдены"
                    self.phase = "стеллаж: завершён (вис)"
                return (r_pwm, pitch_pwm, self.hover_thr, RC_TRIM)
            self.phase = f"стеллаж: секция {self.section} верх"
            return (r_pwm, pitch_pwm, self._alt_hold_thr(float(alt), target_top), RC_TRIM)

        # Горизонтальный сдвиг наверху (секция N -> N+1)
        if self.state == "shift_top":
            next_r = self._target_right_for_section(self.section + 1)
            r_pwm = self._roll_for_target_right(body_pos, next_r, self.shift_max_us)
            thr_pwm = self._alt_hold_thr(float(alt), target_top)
            if body_pos is not None and abs(body_pos[1] - next_r) <= self.shift_tol_m:
                if self._shift_settle_t0 is None:
                    self._shift_settle_t0 = t
                if (t - self._shift_settle_t0) >= self.shift_settle_s:
                    self.section += 1
                    self.state = "scan_down"
                    self._pause_blocked = False
                    self.event = f"стеллаж: секция {self.section} -> спуск с {alt:.2f} м"
                    self.phase = f"стеллаж: секция {self.section} спуск"
                    return (r_pwm, pitch_pwm, self._thr_cmd(-self.descend_us), RC_TRIM)
            else:
                self._shift_settle_t0 = None
            self.phase = f"стеллаж: переход {self.section}->{self.section + 1}"
            return (r_pwm, pitch_pwm, thr_pwm, RC_TRIM)

        # Спуск вдоль чётной секции (2, 4, ...)
        if self.state == "scan_down":
            r_pwm = self._roll_for_target_right(body_pos, sec_target_r, self.scan_lat_max_us)
            if alt <= self.alt0 + self.tol:
                self.state = "hold_bottom"
                self._hold_t0 = t
                self.phase = f"стеллаж: секция {self.section} низ"
                self.event = f"стеллаж: секция {self.section} достигнут низ {alt:.2f} м"
                return (r_pwm, pitch_pwm, self.hover_thr, RC_TRIM)
            if pause_req and not self._pause_blocked and alt < hard_ceiling:
                self._resume_state = "scan_down"
                self.state = "pause"
                self._pause_t0 = t
                self.phase = "стеллаж: пауза (штрихкод)"
                self.event = f"стеллаж: пауза на спуске (секция {self.section}, {alt:.2f} м)"
                return (r_pwm, pitch_pwm, self.hover_thr, RC_TRIM)
            self.phase = f"стеллаж: секция {self.section} спуск"
            return (r_pwm, pitch_pwm, self._thr_cmd(-self.descend_us), RC_TRIM)

        # Выдержка внизу перед переходом к следующей секции или возвратом на ArUco
        if self.state == "hold_bottom":
            r_pwm = self._roll_for_target_right(body_pos, sec_target_r, self.scan_lat_max_us)
            if self._hold_t0 is None:
                self._hold_t0 = t
            if (t - self._hold_t0) >= self.tier_hold:
                if self.section < self.sections:
                    self.state = "shift_bottom"
                    self._shift_settle_t0 = None
                    self.event = f"стеллаж: переход внизу секция {self.section} -> {self.section + 1}"
                    self.phase = f"стеллаж: переход {self.section}->{self.section + 1}"
                elif self.aruco_file:
                    self.state = "transit_to_pad"
                    self.event = f"стеллаж: все {self.sections} секции пройдены -> возврат к ArUco"
                    self.phase = "стеллаж: возврат к ArUco"
                else:
                    self.state = "done"
                    self.event = f"стеллаж: все {self.sections} секции пройдены"
                    self.phase = "стеллаж: завершён (вис)"
                return (r_pwm, pitch_pwm, self.hover_thr, RC_TRIM)
            self.phase = f"стеллаж: секция {self.section} низ"
            return (r_pwm, pitch_pwm, self._alt_hold_thr(float(alt), self.alt0), RC_TRIM)

        # Горизонтальный сдвиг внизу (секция N -> N+1)
        if self.state == "shift_bottom":
            next_r = self._target_right_for_section(self.section + 1)
            r_pwm = self._roll_for_target_right(body_pos, next_r, self.shift_max_us)
            thr_pwm = self._alt_hold_thr(float(alt), self.alt0)
            if body_pos is not None and abs(body_pos[1] - next_r) <= self.shift_tol_m:
                if self._shift_settle_t0 is None:
                    self._shift_settle_t0 = t
                if (t - self._shift_settle_t0) >= self.shift_settle_s:
                    self.section += 1
                    self.state = "scan_up"
                    self._pause_blocked = False
                    self.event = f"стеллаж: секция {self.section} -> подъём от {alt:.2f} м"
                    self.phase = f"стеллаж: секция {self.section} подъём"
                    return (r_pwm, pitch_pwm, self._thr_cmd(+self.climb_us), RC_TRIM)
            else:
                self._shift_settle_t0 = None
            self.phase = f"стеллаж: переход {self.section}->{self.section + 1}"
            return (r_pwm, pitch_pwm, thr_pwm, RC_TRIM)

        self.phase = "стеллаж: завершён (вис)"
        return (RC_TRIM, pitch_pwm, self.hover_thr, RC_TRIM)


def _wrap_pi(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _parse_tiers_rel(raw: Any) -> tuple[float, ...]:
    if isinstance(raw, (list, tuple)):
        vals = [float(x) for x in raw]
    elif isinstance(raw, str) and raw.strip():
        vals = [float(x.strip()) for x in raw.split(",") if x.strip()]
    else:
        vals = [0.0, 0.50, 1.00, 1.50]
    return tuple(vals) if vals else (0.0, 0.50, 1.00, 1.50)


class CorridorShelfController:
    """Автономный полёт вдоль двухстороннего коридора стеллажей по ярусам с разворотами на 180° и посадкой на ArUco.

    Маршрут (например, 4 яруса `0.5 / 1.0 / 1.5 / 2.0 м`, длина прохода `L`):
      1. Ярус 1 (туда):    полёт по центру коридора `0 -> L` на высоте яруса 1 (обе боковые камеры сканируют L и R)
      2. Разворот 1 -> 2:  разворот по курсу (yaw) на 180° на месте в конце прохода
      3. Подъём на ярус 2: набор высоты до яруса 2 с удержанием точки и курса
      4. Ярус 2 (обратно): полёт по центру коридора `L -> 0` на высоте яруса 2
      5. ... повтор до последнего яруса (на чётном ярусе возвращается прямо к точке старта / ArUco)
      6. Возврат в зону ArUco (если нужно) и точная визуальная посадка нижней камерой (`ArucoLandingController`).

    Соблюдает все правила безопасности `AGENTS.md` §5:
      - полный 4-канальный перехват `(roll, pitch, thr, yaw)` (стики пилота игнорируются);
      - жёсткий потолок `alt0 + max(tiers) + ceiling_margin` действует на всех фазах;
      - потеря барометра (`alt is None`) -> немедленный безопасный вис `(1500, 1500, hover_thr, 1500)`;
      - боковая защита от сближения с левым/правым стеллажом (`< dist_min`);
      - запрет disarm в воздухе.
    """

    def __init__(
        self,
        a: Any,
        *,
        hover_thr: int = RC_TRIM,
        dz_thr: float = 0.0,
        pitch_back_sign: int = 1,
        dz_pitch: float = 0.0,
        dz_roll: float = 0.0,
        dz_yaw: float = 20.0,
        read_pause_fn: Any = None,
    ) -> None:
        self.a = a
        self.hover_thr = int(hover_thr)
        self.dz_thr = float(dz_thr)
        self.dz_pitch = float(dz_pitch)
        self.dz_roll = float(dz_roll)
        self.dz_yaw = float(dz_yaw)
        sign_arg = int(getattr(a, "dist_pitch_sign", 0) or 0)
        self.pitch_back_sign = (
            sign_arg if sign_arg in (-1, 1) else (1 if pitch_back_sign >= 0 else -1)
        )
        self._read_pause_fn = read_pause_fn

        self.corridor_length = max(0.5, float(getattr(a, "corridor_length", 4.90) or 4.90))
        self.tiers_rel = _parse_tiers_rel(getattr(a, "corridor_tiers", "0.0,0.50,1.00,1.50"))
        self.ceiling_margin = float(getattr(a, "shelf_ceiling_margin", 0.50))
        self.alt_tol = float(getattr(a, "corridor_alt_tol", 0.11) or 0.11)
        self.pos_tol = float(getattr(a, "corridor_pos_tol", 0.16) or 0.16)
        self.yaw_tol_rad = math.radians(float(getattr(a, "corridor_yaw_tol_deg", 7.0) or 7.0))
        self.settle_s = float(getattr(a, "corridor_settle_s", 0.45) or 0.45)

        climb_arg = int(getattr(a, "shelf_climb_us", 0) or 0)
        if climb_arg <= 0:
            climb_arg = int(getattr(a, "deflect_thr", 0) or getattr(a, "deflect", 95))
        self.climb_us = max(1, climb_arg)
        desc_arg = int(getattr(a, "shelf_descend_us", 0) or 0)
        self.descend_us = (
            max(1, desc_arg)
            if desc_arg > 0
            else max(1, round(self.climb_us * SINK_SCALE))
        )

        self.cruise_us = max(40, int(getattr(a, "corridor_cruise_us", 145) or 145))
        self.pos_kp = float(getattr(a, "corridor_pos_kp", 150.0) or 150.0)
        self.lat_max_us = max(40, int(getattr(a, "corridor_lat_max_us", 110) or 110))
        self.hold_xy_max_us = max(40, int(getattr(a, "corridor_hold_xy_max_us", 95) or 95))
        self.yaw_kp = float(getattr(a, "corridor_yaw_kp", 180.0) or 180.0)
        self.yaw_max_us = max(50, int(getattr(a, "corridor_yaw_max_us", 180) or 180))
        self.xy_slew_us = 35
        self.yaw_slew_us = 45
        self.xy_deadband = 0.05
        self.yaw_deadband_rad = math.radians(2.0)

        # Пауза читалки штрихкодов
        self.pause_file = getattr(a, "shelf_pause_file", "")
        self.pause_ttl = float(getattr(a, "shelf_pause_ttl", 1.5))
        self.pause_max = float(getattr(a, "shelf_pause_max", 2.0))

        # Боковая защита от сближения со стеллажами
        self.dist_min = float(getattr(a, "dist_min", 1.00) or 0.0)
        self.dist_retreat_us = max(0, int(getattr(a, "dist_retreat_us", 120)))

        # Возврат и визуальная посадка на ArUco
        self.aruco_file = str(getattr(a, "aruco_file", "") or "")
        self.aruco_ttl = float(getattr(a, "aruco_ttl", 0.6))
        self.aruco_rel_fwd = float(getattr(a, "aruco_rel_fwd", 0.0))
        rel_right_arg = getattr(a, "aruco_rel_right", None)
        self.aruco_rel_right = 0.0 if rel_right_arg is None else float(rel_right_arg)
        self.transit_alt_rel = float(getattr(a, "aruco_transit_alt_rel", 1.15))
        self.transit_max_us = max(40, int(getattr(a, "aruco_transit_max_us", 140)))

        self.aruco_ctrl = ArucoLandingController(
            hover_thr=self.hover_thr,
            dz_thr=self.dz_thr,
            dz_roll=self.dz_roll,
            dz_pitch=self.dz_pitch,
            pitch_back_sign=self.pitch_back_sign,
            descend_us=max(60, min(110, self.descend_us)),
        )
        self.reset()

    def reset(self) -> None:
        self.alt0: float | None = None
        self.start_ned: tuple[float, float] | None = None
        self.yaw0_rad: float = 0.0
        self.tier: int = 1  # 1..len(tiers_rel)
        self.state: str = "fly_tier"
        self.phase: str = "стеллаж: ярус 1 (туда)"
        self.event: str | None = None
        self._settle_t0: float | None = None
        self._pause_t0: float | None = None
        self._pause_blocked: bool = False
        self._turn_sign: int = 1
        self._roll_off: float = 0.0
        self._pitch_off: float = 0.0
        self._yaw_off: float = 0.0
        self._side_guard: int = 0  # -1 = слишком близко к правому (толкать влево), +1 = к левому (вправо)
        self.aruco_ctrl.reset()

    def pop_event(self) -> str | None:
        ev, self.event = self.event, None
        return ev

    def _thr_cmd(self, delta_us: float) -> int:
        if delta_us == 0:
            return self.hover_thr
        if self.dz_thr > 0:
            return round(self.hover_thr + _through_dz(0.0, float(delta_us), self.dz_thr))
        return round(self.hover_thr + delta_us)

    def _alt_hold_thr(self, alt: float, target_alt: float) -> int:
        err = target_alt - alt
        if abs(err) <= 0.08:
            return self.hover_thr
        if err > 0.0:
            mag = min(float(self.climb_us), 35.0 + 130.0 * err)
            return self._thr_cmd(+mag)
        mag = min(float(self.descend_us), 35.0 + 130.0 * abs(err))
        return self._thr_cmd(-mag)

    def _tier_target_along(self, tier_num: int) -> float:
        return self.corridor_length if (tier_num % 2 == 1) else 0.0

    def _tier_target_yaw(self, tier_num: int) -> float:
        return self.yaw0_rad if (tier_num % 2 == 1) else _wrap_pi(self.yaw0_rad + math.pi)

    def _tier_target_alt(self, tier_num: int) -> float:
        assert self.alt0 is not None
        idx = max(0, min(len(self.tiers_rel) - 1, tier_num - 1))
        return self.alt0 + self.tiers_rel[idx]

    def _cur_yaw_rad(self, st: dict[str, Any]) -> float:
        yaw_deg = st.get("yaw_deg")
        if yaw_deg is None:
            return self.yaw0_rad
        return math.radians(float(yaw_deg))

    def _aisle_pos(self, st: dict[str, Any]) -> tuple[float, float] | None:
        nx = st.get("ned_x")
        ny = st.get("ned_y")
        if nx is None or ny is None or self.start_ned is None:
            return None
        dn = float(nx) - self.start_ned[0]
        de = float(ny) - self.start_ned[1]
        c0 = math.cos(self.yaw0_rad)
        s0 = math.sin(self.yaw0_rad)
        along = dn * c0 + de * s0
        cross = -dn * s0 + de * c0
        return along, cross

    def _body_errors_to_aisle_target(
        self,
        aisle_pos: tuple[float, float],
        target_along: float,
        target_cross: float,
        cur_yaw_rad: float,
    ) -> tuple[float, float]:
        e_along = target_along - aisle_pos[0]
        e_cross = target_cross - aisle_pos[1]
        c0 = math.cos(self.yaw0_rad)
        s0 = math.sin(self.yaw0_rad)
        e_n = e_along * c0 - e_cross * s0
        e_e = e_along * s0 + e_cross * c0
        cy = math.cos(cur_yaw_rad)
        sy = math.sin(cur_yaw_rad)
        err_fwd = e_n * cy + e_e * sy
        err_right = -e_n * sy + e_e * cy
        return err_fwd, err_right

    def _axis_cmd(self, err_m: float, dz: float, max_us: float) -> float:
        if abs(err_m) <= self.xy_deadband:
            return 0.0
        eff = math.copysign(abs(err_m) - self.xy_deadband, err_m)
        raw = eff * self.pos_kp
        if dz > 0.0:
            raw = _through_dz(0.0, raw, dz)
        return _clamp(raw, max_us)

    def _slew_xy(self, target_roll: float, target_pitch: float, r_lim: float, p_lim: float) -> tuple[int, int]:
        if self.xy_slew_us > 0:
            self._roll_off += _clamp(target_roll - self._roll_off, float(self.xy_slew_us))
            self._pitch_off += _clamp(target_pitch - self._pitch_off, float(self.xy_slew_us))
        else:
            self._roll_off = target_roll
            self._pitch_off = target_pitch
        self._roll_off = _clamp(self._roll_off, r_lim)
        self._pitch_off = _clamp(self._pitch_off, p_lim)
        return round(RC_TRIM + self._roll_off), round(RC_TRIM + self._pitch_off)

    def _slew_yaw(self, target_yaw_off: float) -> int:
        lim = float(self.yaw_max_us)
        if self.yaw_slew_us > 0:
            self._yaw_off += _clamp(target_yaw_off - self._yaw_off, float(self.yaw_slew_us))
        else:
            self._yaw_off = target_yaw_off
        self._yaw_off = _clamp(self._yaw_off, lim)
        return round(RC_TRIM + self._yaw_off)

    def _yaw_pwm_for_target(
        self, cur_yaw_rad: float, target_yaw_rad: float, *, latched_turn_sign: int = 0
    ) -> tuple[int, float]:
        err = _wrap_pi(target_yaw_rad - cur_yaw_rad)
        if latched_turn_sign != 0 and abs(err) > 0.70:
            raw = float(latched_turn_sign) * float(self.yaw_max_us)
            return self._slew_yaw(raw), err
        if abs(err) <= self.yaw_deadband_rad:
            return self._slew_yaw(0.0), err
        eff = math.copysign(abs(err) - self.yaw_deadband_rad, err)
        raw = eff * self.yaw_kp
        if self.dz_yaw > 0.0:
            raw = _through_dz(0.0, raw, self.dz_yaw)
        return self._slew_yaw(_clamp(raw, float(self.yaw_max_us))), err

    def _check_side_guard(self, st: dict[str, Any]) -> tuple[int, str | None]:
        """Проверить боковую дистанцию до левого и правого стеллажей."""
        if self.dist_min <= 0.0:
            self._side_guard = 0
            return 0, None
        dl = st.get("dist_left")
        dr = st.get("dist_right")
        ev = None
        if self._side_guard == 0:
            if dl is not None and float(dl) < self.dist_min:
                self._side_guard = +1
                ev = f"стеллаж: ЗАЩИТА левой дистанции {float(dl):.2f} м < {self.dist_min:.2f} м -> вправо"
            elif dr is not None and float(dr) < self.dist_min:
                self._side_guard = -1
                ev = f"стеллаж: ЗАЩИТА правой дистанции {float(dr):.2f} м < {self.dist_min:.2f} м -> влево"
        elif self._side_guard == +1 and (dl is None or float(dl) >= self.dist_min + DIST_GUARD_HYST_M):
            self._side_guard = 0
            ev = "стеллаж: левая дистанция восстановлена -> продолжаю"
        elif self._side_guard == -1 and (dr is None or float(dr) >= self.dist_min + DIST_GUARD_HYST_M):
            self._side_guard = 0
            ev = "стеллаж: правая дистанция восстановлена -> продолжаю"
        return self._side_guard, ev

    def _pause_requested(self, t: float, st: dict[str, Any]) -> bool:
        explicit = st.get("shelf_pause")
        if explicit is not None:
            return bool(explicit)
        if self._read_pause_fn is not None and self.pause_file:
            return bool(self._read_pause_fn(self.pause_file, t, self.pause_ttl))
        return False

    def _read_aruco(self, t: float, st: dict[str, Any]):
        explicit = st.get("aruco_det")
        if explicit is not None:
            return explicit
        if not self.aruco_file:
            return None
        return read_aruco_target(self.aruco_file, t, self.aruco_ttl)

    def sticks(self, t: float, st: dict[str, Any]) -> tuple[int, int, int, int]:
        alt = st.get("alt")
        if alt is None:
            self.phase = "стеллаж: нет барометра (вис)"
            return (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)

        if self.alt0 is None:
            self.alt0 = float(alt)
        if self.start_ned is None and st.get("ned_x") is not None and st.get("ned_y") is not None:
            self.start_ned = (float(st["ned_x"]), float(st["ned_y"]))
            yaw_deg = st.get("yaw_deg")
            self.yaw0_rad = math.radians(float(yaw_deg)) if yaw_deg is not None else 0.0

        aisle_pos = self._aisle_pos(st)
        cur_yaw = self._cur_yaw_rad(st)
        hard_ceiling = self.alt0 + max(self.tiers_rel) + self.ceiling_margin

        if self.state == "done":
            self.phase = (
                "стеллаж: завершён (посадка ArUco)"
                if self.aruco_file
                else "стеллаж: завершён (вис)"
            )
            return (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)

        # Жёсткий потолок старше ВСЕХ активных фаз
        if alt >= hard_ceiling:
            self._pause_t0 = None
            self.phase = "стеллаж: потолок -> снижение"
            self.event = (
                f"стеллаж: жёсткий потолок {alt:.2f} м (предел {hard_ceiling:.2f} м) -> снижение"
            )
            return (RC_TRIM, RC_TRIM, self._thr_cmd(-self.descend_us), RC_TRIM)

        # --- Визуальная посадка на ArUco (нижняя камера) ---
        if self.state == "aruco_land":
            det = self._read_aruco(t, st)
            alt_down = st.get("dist_down")
            eff_alt = float(alt_down) if alt_down is not None else max(0.0, float(alt))
            cmd = self.aruco_ctrl.step(t, det, alt_m=eff_alt)
            self.phase = self.aruco_ctrl.phase
            ev = self.aruco_ctrl.pop_event()
            if ev:
                self.event = ev
            if self.aruco_ctrl.state == "landed":
                self.state = "done"
            return cmd

        # --- Возврат к стартовой площадке ArUco ---
        if self.state == "transit_to_pad":
            det = self._read_aruco(t, st)
            transit_alt = self.alt0 + min(max(self.tiers_rel), self.transit_alt_rel)
            thr_pwm = self._alt_hold_thr(float(alt), transit_alt)

            if aisle_pos is None:
                self.state = "aruco_land"
                self.phase = "стеллаж: поиск ArUco"
                return (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)

            dist_to_zone = math.hypot(
                self.aruco_rel_fwd - aisle_pos[0], self.aruco_rel_right - aisle_pos[1]
            )
            alt_ok = float(alt) <= transit_alt + 0.40
            if alt_ok and (
                (det is not None and det.found and dist_to_zone <= 1.35) or (dist_to_zone <= 0.22)
            ):
                self.state = "aruco_land"
                self.aruco_ctrl.reset()
                self.event = (
                    f"стеллаж: возврат к ArUco (along={aisle_pos[0]:+.2f}м, "
                    f"cross={aisle_pos[1]:+.2f}м, det={bool(det and det.found)}) -> центрирование"
                )
                self.phase = "стеллаж: центрирование ArUco"
                return (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)

            err_f, err_r = self._body_errors_to_aisle_target(
                aisle_pos, self.aruco_rel_fwd, self.aruco_rel_right, cur_yaw
            )
            lim = float(self.transit_max_us)
            t_roll = self._axis_cmd(err_r, self.dz_roll, lim)
            t_pitch = -self.pitch_back_sign * self._axis_cmd(err_f, self.dz_pitch, lim)
            r_pwm, p_pwm = self._slew_xy(t_roll, t_pitch, lim, lim)
            self.phase = "стеллаж: возврат к ArUco"
            return (r_pwm, p_pwm, thr_pwm, RC_TRIM)

        # --- Разворот на 180° в конце прохода ---
        if self.state == "turn":
            hold_along = self._tier_target_along(self.tier)
            hold_alt = self._tier_target_alt(self.tier)
            next_yaw = self._tier_target_yaw(self.tier + 1)
            thr_pwm = self._alt_hold_thr(float(alt), hold_alt)
            y_pwm, yaw_err = self._yaw_pwm_for_target(
                cur_yaw, next_yaw, latched_turn_sign=self._turn_sign
            )
            if aisle_pos is not None:
                err_f, err_r = self._body_errors_to_aisle_target(
                    aisle_pos, hold_along, 0.0, cur_yaw
                )
                lim = float(self.hold_xy_max_us)
                r_pwm, p_pwm = self._slew_xy(
                    self._axis_cmd(err_r, self.dz_roll, lim),
                    -self.pitch_back_sign * self._axis_cmd(err_f, self.dz_pitch, lim),
                    lim,
                    lim,
                )
            else:
                r_pwm, p_pwm = self._slew_xy(0.0, 0.0, float(self.hold_xy_max_us), float(self.hold_xy_max_us))

            if abs(yaw_err) <= self.yaw_tol_rad:
                if self._settle_t0 is None:
                    self._settle_t0 = t
                if (t - self._settle_t0) >= self.settle_s:
                    self.state = "climb_tier"
                    self._settle_t0 = None
                    next_tier = self.tier + 1
                    self.event = (
                        f"стеллаж: разворот 180° завершён -> подъём на ярус {next_tier} "
                        f"({self._tier_target_alt(next_tier):.2f} м)"
                    )
                    self.phase = f"стеллаж: подъём на ярус {next_tier}"
                    return (r_pwm, p_pwm, thr_pwm, RC_TRIM)
            else:
                self._settle_t0 = None
            self.phase = f"стеллаж: разворот {self.tier}->{self.tier + 1}"
            return (r_pwm, p_pwm, thr_pwm, y_pwm)

        # --- Подъём на следующий ярус после разворота ---
        if self.state == "climb_tier":
            next_tier = self.tier + 1
            hold_along = self._tier_target_along(self.tier)
            next_alt = self._tier_target_alt(next_tier)
            next_yaw = self._tier_target_yaw(next_tier)
            thr_pwm = self._alt_hold_thr(float(alt), next_alt)
            y_pwm, _ = self._yaw_pwm_for_target(cur_yaw, next_yaw)
            if aisle_pos is not None:
                err_f, err_r = self._body_errors_to_aisle_target(
                    aisle_pos, hold_along, 0.0, cur_yaw
                )
                lim = float(self.hold_xy_max_us)
                r_pwm, p_pwm = self._slew_xy(
                    self._axis_cmd(err_r, self.dz_roll, lim),
                    -self.pitch_back_sign * self._axis_cmd(err_f, self.dz_pitch, lim),
                    lim,
                    lim,
                )
            else:
                r_pwm, p_pwm = self._slew_xy(0.0, 0.0, float(self.hold_xy_max_us), float(self.hold_xy_max_us))

            if abs(float(alt) - next_alt) <= self.alt_tol:
                if self._settle_t0 is None:
                    self._settle_t0 = t
                if (t - self._settle_t0) >= self.settle_s:
                    self.tier = next_tier
                    self.state = "fly_tier"
                    self._settle_t0 = None
                    self._pause_blocked = False
                    dir_lbl = "туда" if (self.tier % 2 == 1) else "обратно"
                    self.event = f"стеллаж: ярус {self.tier} ({dir_lbl}) с {alt:.2f} м"
                    self.phase = f"стеллаж: ярус {self.tier} ({dir_lbl})"
                    return (r_pwm, p_pwm, self.hover_thr, y_pwm)
            else:
                self._settle_t0 = None
            self.phase = f"стеллаж: подъём на ярус {next_tier}"
            return (r_pwm, p_pwm, thr_pwm, y_pwm)

        # --- Прямолинейный проход вдоль обоих стеллажей на высоте текущего яруса ---
        target_along = self._tier_target_along(self.tier)
        target_alt = self._tier_target_alt(self.tier)
        target_yaw = self._tier_target_yaw(self.tier)
        dir_lbl = "туда" if (self.tier % 2 == 1) else "обратно"
        thr_pwm = self._alt_hold_thr(float(alt), target_alt)
        y_pwm, _ = self._yaw_pwm_for_target(cur_yaw, target_yaw)

        # Боковая защита от опасного сближения с любым стеллажом
        side_guard, guard_ev = self._check_side_guard(st)
        if guard_ev:
            self.event = guard_ev
        if side_guard != 0:
            r_pwm, p_pwm = self._slew_xy(
                float(side_guard * self.dist_retreat_us),
                0.0,
                float(max(self.lat_max_us, self.dist_retreat_us)),
                float(self.cruise_us),
            )
            self.phase = f"стеллаж: защита дистанции (<{self.dist_min:.1f} м)"
            return (r_pwm, p_pwm, self.hover_thr, y_pwm)

        # Пауза по сигналу читалки штрихкодов (любая из двух камер)
        pause_req = self._pause_requested(t, st)
        if not pause_req:
            self._pause_blocked = False

        if self.state == "pause":
            if not pause_req:
                self.state = "fly_tier"
                self._pause_t0 = None
                self.event = f"стеллаж: пауза снята -> продолжаю ярус {self.tier}"
            elif self.pause_max > 0 and self._pause_t0 is not None and (t - self._pause_t0) >= self.pause_max:
                self.state = "fly_tier"
                self._pause_t0 = None
                self._pause_blocked = True
                self.event = f"стеллаж: лимит паузы {self.pause_max:.1f} с исчерпан -> продолжаю"
            else:
                if aisle_pos is not None:
                    _, err_r = self._body_errors_to_aisle_target(
                        aisle_pos, aisle_pos[0], 0.0, cur_yaw
                    )
                    r_pwm, p_pwm = self._slew_xy(
                        self._axis_cmd(err_r, self.dz_roll, float(self.lat_max_us)),
                        0.0,
                        float(self.lat_max_us),
                        float(self.cruise_us),
                    )
                else:
                    r_pwm, p_pwm = self._slew_xy(0.0, 0.0, float(self.lat_max_us), float(self.cruise_us))
                self.phase = "стеллаж: пауза (штрихкод)"
                return (r_pwm, p_pwm, thr_pwm, y_pwm)

        if pause_req and not self._pause_blocked:
            self.state = "pause"
            self._pause_t0 = t
            r_pwm, p_pwm = self._slew_xy(0.0, 0.0, float(self.lat_max_us), float(self.cruise_us))
            self.phase = "стеллаж: пауза (штрихкод)"
            self.event = f"стеллаж: пауза (ярус {self.tier}, {alt:.2f} м)"
            return (r_pwm, p_pwm, thr_pwm, y_pwm)

        if aisle_pos is None:
            self.phase = f"стеллаж: ярус {self.tier} ({dir_lbl})"
            return (RC_TRIM, RC_TRIM, thr_pwm, y_pwm)

        err_f, err_r = self._body_errors_to_aisle_target(aisle_pos, target_along, 0.0, cur_yaw)
        t_roll = self._axis_cmd(err_r, self.dz_roll, float(self.lat_max_us))
        t_pitch = -self.pitch_back_sign * self._axis_cmd(err_f, self.dz_pitch, float(self.cruise_us))
        r_pwm, p_pwm = self._slew_xy(t_roll, t_pitch, float(self.lat_max_us), float(self.cruise_us))

        if abs(aisle_pos[0] - target_along) <= self.pos_tol:
            if self._settle_t0 is None:
                self._settle_t0 = t
            if (t - self._settle_t0) >= self.settle_s:
                self._settle_t0 = None
                if self.tier < len(self.tiers_rel):
                    self.state = "turn"
                    self._turn_sign = +1 if (self.tier % 2 == 1) else -1
                    self.event = (
                        f"стеллаж: ярус {self.tier} пройден ({aisle_pos[0]:+.2f} м) -> "
                        f"разворот 180° ({self.tier}->{self.tier + 1})"
                    )
                    self.phase = f"стеллаж: разворот {self.tier}->{self.tier + 1}"
                elif self.aruco_file:
                    self.state = "transit_to_pad"
                    self.event = (
                        f"стеллаж: все {len(self.tiers_rel)} яруса пройдены -> посадка на ArUco"
                    )
                    self.phase = "стеллаж: возврат к ArUco"
                else:
                    self.state = "done"
                    self.event = f"стеллаж: все {len(self.tiers_rel)} яруса пройдены"
                    self.phase = "стеллаж: завершён (вис)"
                return (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)
        else:
            self._settle_t0 = None

        self.phase = f"стеллаж: ярус {self.tier} ({dir_lbl})"
        return (r_pwm, p_pwm, thr_pwm, y_pwm)
