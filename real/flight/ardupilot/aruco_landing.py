"""Детекция ArUco-маркера с нижней камеры и контроллер точной посадки (`ArucoLandingController`).

Модуль не зависит от Gazebo и `pymavlink`:
  - `ArucoDetector` и `draw_aruco_overlay` импортируют `cv2` лениво;
  - `ArucoLandingController`, `read_aruco_target` и `write_aruco_target_atomic` работают
    на чистом stdlib и полностью покрываются детерминированными unit-тестами.

Соглашение о системе координат нижней камеры (направлена строго вниз `-Z`, `pitch = +90°` в FLU):
  - `+u` (вправо по кадру)  -> вправо от дрона (`+right`, команда `roll > 1500`);
  - `+v` (вниз по кадру)    -> назад от дрона  (`-fwd`);
  - `-v` (вверх по кадру)   -> вперёд от дрона (`+fwd`, команда `ch2 = 1500 - pitch_back_sign * cmd`).
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass
from typing import Any

RC_TRIM = 1500
DEFAULT_ARUCO_FILE = "/dev/shm/inventory-aruco-target.json"
DEFAULT_ARUCO_DICT = "DICT_4X4_50"


def _clamp(v: float, lim: float) -> float:
    return max(-lim, min(lim, v))


def _through_dz(off: float, add: float, dz: float) -> float:
    eff = math.copysign(max(0.0, abs(off) - dz), off) + add
    return 0.0 if eff == 0.0 else math.copysign(dz + abs(eff), eff)


@dataclass(frozen=True)
class ArucoDetection:
    found: bool
    marker_id: int | None = None
    center_px: tuple[float, float] | None = None
    norm_err_x: float = 0.0  # [-1, +1]: >0 маркер правее центра кадра
    norm_err_y: float = 0.0  # [-1, +1]: >0 маркер ниже центра кадра (сзади дрона)
    err_right_m: float = 0.0  # >0 маркер справа от дрона (+right)
    err_fwd_m: float = 0.0    # >0 маркер впереди дрона (+fwd)
    size_px: float = 0.0
    est_alt_m: float | None = None
    corners_px: tuple[tuple[float, float], ...] = ()

    @property
    def dist_xy_m(self) -> float:
        return math.hypot(self.err_right_m, self.err_fwd_m)

    def to_dict(self, t_unix: float | None = None) -> dict[str, Any]:
        return {
            "t_unix": t_unix,
            "found": self.found,
            "marker_id": self.marker_id,
            "center_px": list(self.center_px) if self.center_px is not None else None,
            "norm_err_x": round(self.norm_err_x, 5),
            "norm_err_y": round(self.norm_err_y, 5),
            "err_right_m": round(self.err_right_m, 4),
            "err_fwd_m": round(self.err_fwd_m, 4),
            "size_px": round(self.size_px, 2),
            "est_alt_m": round(self.est_alt_m, 4) if self.est_alt_m is not None else None,
            "corners_px": [[round(x, 1), round(y, 1)] for x, y in self.corners_px],
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> ArucoDetection:
        c_raw = data.get("center_px")
        center = (float(c_raw[0]), float(c_raw[1])) if isinstance(c_raw, (list, tuple)) and len(c_raw) == 2 else None
        corners_raw = data.get("corners_px") or []
        corners = tuple((float(p[0]), float(p[1])) for p in corners_raw if len(p) == 2)
        est_alt = data.get("est_alt_m")
        return cls(
            found=bool(data.get("found")),
            marker_id=None if data.get("marker_id") is None else int(data["marker_id"]),
            center_px=center,
            norm_err_x=float(data.get("norm_err_x") or 0.0),
            norm_err_y=float(data.get("norm_err_y") or 0.0),
            err_right_m=float(data.get("err_right_m") or 0.0),
            err_fwd_m=float(data.get("err_fwd_m") or 0.0),
            size_px=float(data.get("size_px") or 0.0),
            est_alt_m=None if est_alt is None else float(est_alt),
            corners_px=corners,
        )


def write_aruco_target_atomic(path: str | os.PathLike[str], det: ArucoDetection, t_unix: float) -> bool:
    """Атомарно записать JSON-состояние ArUco-маркера (через `os.replace`, без частичных чтений)."""
    dst = str(path)
    tmp = f"{dst}.{os.getpid()}.tmp"
    try:
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(det.to_dict(t_unix=t_unix), f, ensure_ascii=False)
            f.flush()
        os.replace(tmp, dst)
        return True
    except OSError:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        return False


def read_aruco_target(path: str | os.PathLike[str] | None, now: float, ttl: float = 0.6) -> ArucoDetection | None:
    """Прочитать актуальную детекцию ArUco из файла, проверяя свежесть по `mtime` и `ttl`."""
    if not path:
        return None
    try:
        st = os.stat(path)
    except OSError:
        return None
    if ttl > 0.0 and (now - st.st_mtime) > ttl:
        return None
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    return ArucoDetection.from_dict(data)


class ArucoDetector:
    """Детектор ArUco-маркера (OpenCV `cv2.aruco`) с оценкой смещения в метрах в системе дрона."""

    def __init__(
        self,
        *,
        dict_name: str = DEFAULT_ARUCO_DICT,
        target_id: int = 0,
        marker_size_m: float = 0.40,
        hfov_rad: float = 1.50,
    ) -> None:
        import cv2

        self.dict_name = dict_name
        self.target_id = int(target_id)
        self.marker_size_m = float(marker_size_m)
        self.hfov_rad = float(hfov_rad)
        self._aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self._detector = cv2.aruco.ArucoDetector(self._aruco_dict, params)

    def detect(self, frame: Any, *, alt_m: float | None = None) -> ArucoDetection:
        import cv2

        if frame is None or getattr(frame, "size", 0) == 0:
            return ArucoDetection(found=False)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        h, w = gray.shape[:2]
        if w <= 0 or h <= 0:
            return ArucoDetection(found=False)

        corners_list, ids, _rej = self._detector.detectMarkers(gray)
        if ids is None or len(ids) == 0:
            return ArucoDetection(found=False)

        best_corners = None
        for idx, raw_id in enumerate(ids.flatten()):
            if int(raw_id) == self.target_id:
                best_corners = corners_list[idx].reshape((4, 2))
                break
        if best_corners is None:
            return ArucoDetection(found=False)

        pts = [(float(p[0]), float(p[1])) for p in best_corners]
        u = sum(p[0] for p in pts) / 4.0
        v = sum(p[1] for p in pts) / 4.0
        du = u - w * 0.5
        dv = v - h * 0.5

        edges = [
            math.hypot(pts[(i + 1) % 4][0] - pts[i][0], pts[(i + 1) % 4][1] - pts[i][1])
            for i in range(4)
        ]
        side_px = sum(edges) / 4.0
        f_px = (w * 0.5) / max(1e-4, math.tan(self.hfov_rad * 0.5))

        if side_px >= 6.0 and self.marker_size_m > 0.0:
            m_per_px = self.marker_size_m / side_px
            est_alt_m = f_px * m_per_px
        elif alt_m is not None and alt_m > 0.0:
            m_per_px = float(alt_m) / f_px
            est_alt_m = float(alt_m)
        else:
            m_per_px = 0.0
            est_alt_m = None

        err_right_m = du * m_per_px
        err_fwd_m = -dv * m_per_px

        return ArucoDetection(
            found=True,
            marker_id=self.target_id,
            center_px=(u, v),
            norm_err_x=du / (w * 0.5),
            norm_err_y=dv / (h * 0.5),
            err_right_m=err_right_m,
            err_fwd_m=err_fwd_m,
            size_px=side_px,
            est_alt_m=est_alt_m,
            corners_px=tuple(pts),
        )


def draw_aruco_overlay(bgr: Any, det: ArucoDetection | None) -> Any:
    """Нарисовать перекрестие нижней камеры и контур/смещение найденного ArUco."""
    import cv2
    import numpy as np

    out = bgr.copy()
    h, w = out.shape[:2]
    cx, cy = w // 2, h // 2
    # Прицел центра нижней камеры
    cv2.line(out, (cx - 18, cy), (cx + 18, cy), (180, 220, 255), 1, cv2.LINE_AA)
    cv2.line(out, (cx, cy - 18), (cx, cy + 18), (180, 220, 255), 1, cv2.LINE_AA)
    cv2.circle(out, (cx, cy), 4, (180, 220, 255), 1, cv2.LINE_AA)

    if det is not None and det.found and det.center_px is not None:
        if det.corners_px:
            pts = np.array(det.corners_px, dtype=np.int32).reshape((-1, 1, 2))
            cv2.polylines(out, [pts], isClosed=True, color=(0, 235, 80), thickness=3, lineType=cv2.LINE_AA)
        mx, my = round(det.center_px[0]), round(det.center_px[1])
        cv2.line(out, (cx, cy), (mx, my), (0, 220, 255), 2, cv2.LINE_AA)
        cv2.circle(out, (mx, my), 6, (0, 235, 80), -1, cv2.LINE_AA)
        txt = (
            f"ArUco ID:{det.marker_id} R={det.err_right_m:+.2f}m "
            f"F={det.err_fwd_m:+.2f}m ({det.dist_xy_m:.2f}m)"
        )
        font = cv2.FONT_HERSHEY_SIMPLEX
        (tw, th), _ = cv2.getTextSize(txt, font, 0.56, 1)
        cv2.rectangle(out, (10, h - th - 18), (10 + tw + 12, h - 6), (18, 28, 22), -1)
        cv2.putText(out, txt, (16, h - 12), font, 0.56, (100, 255, 140), 1, cv2.LINE_AA)
    return out


class ArucoLandingController:
    """Контроллер визуального центрирования и посадки на ArUco-маркер (`roll`/`pitch`/`thr`).

    Выдаёт полную 4-канальную команду `(roll, pitch, thr, yaw)` (никогда не разоружает в воздухе).
    Состояния:
      * `search`    — маркер не виден, плавный вис на месте;
      * `align`     — центрирование по `roll`/`pitch` над маркером на высоте висения;
      * `descend`   — плавное снижение с непрерывным визуальным удержанием центра маркера;
      * `touchdown` — финальное вертикальное касание с малой высоты (`<= touchdown_alt_m`);
      * `landed`    — завершено (`ready_to_land = True`, переход к `LAND` / финальному дизарму).
    """

    def __init__(
        self,
        *,
        hover_thr: int = RC_TRIM,
        dz_thr: float = 0.0,
        dz_roll: float = 0.0,
        dz_pitch: float = 0.0,
        pitch_back_sign: int = 1,
        kp_xy_us: float = 260.0,
        deadband_m: float = 0.025,
        max_xy_us: int = 150,
        slew_xy_us: int = 35,
        align_tol_m: float = 0.09,
        realign_tol_m: float = 0.22,
        hold_centered_s: float = 0.45,
        descend_us: int = 95,
        touchdown_alt_m: float = 0.42,
        final_descend_us: int = 110,
        final_hold_s: float = 1.0,
    ) -> None:
        self.hover_thr = int(hover_thr)
        self.dz_thr = float(dz_thr)
        self.dz_roll = float(dz_roll)
        self.dz_pitch = float(dz_pitch)
        self.pitch_back_sign = 1 if pitch_back_sign >= 0 else -1
        self.kp_xy_us = float(kp_xy_us)
        self.deadband_m = float(deadband_m)
        self.max_xy_us = max(20, int(max_xy_us))
        self.slew_xy_us = max(0, int(slew_xy_us))
        self.align_tol_m = float(align_tol_m)
        self.realign_tol_m = float(realign_tol_m)
        self.hold_centered_s = float(hold_centered_s)
        self.descend_us = max(1, int(descend_us))
        self.touchdown_alt_m = float(touchdown_alt_m)
        self.final_descend_us = max(1, int(final_descend_us))
        self.final_hold_s = float(final_hold_s)
        self.reset()

    def reset(self) -> None:
        self.state = "search"
        self.phase = "стеллаж: поиск ArUco"
        self.event: str | None = None
        self.ready_to_land = False
        self._roll_off = 0.0
        self._pitch_off = 0.0
        self._centered_t0: float | None = None
        self._touchdown_t0: float | None = None
        self._last_det: ArucoDetection | None = None
        self._last_seen_t: float | None = None

    def pop_event(self) -> str | None:
        ev, self.event = self.event, None
        return ev

    def _thr_cmd(self, delta_us: float) -> int:
        if delta_us == 0:
            return self.hover_thr
        if self.dz_thr > 0:
            return round(self.hover_thr + _through_dz(0.0, float(delta_us), self.dz_thr))
        return round(self.hover_thr + delta_us)

    def _axis_cmd(self, err_m: float, dz: float) -> float:
        if abs(err_m) <= self.deadband_m:
            return 0.0
        eff = math.copysign(abs(err_m) - self.deadband_m, err_m)
        raw = eff * self.kp_xy_us
        if dz > 0.0:
            raw = _through_dz(0.0, raw, dz)
        return _clamp(raw, float(self.max_xy_us))

    def _slew_xy(self, target_roll: float, target_pitch: float) -> tuple[int, int]:
        if self.slew_xy_us > 0:
            self._roll_off += _clamp(target_roll - self._roll_off, float(self.slew_xy_us))
            self._pitch_off += _clamp(target_pitch - self._pitch_off, float(self.slew_xy_us))
        else:
            self._roll_off = target_roll
            self._pitch_off = target_pitch
        self._roll_off = _clamp(self._roll_off, float(self.max_xy_us))
        self._pitch_off = _clamp(self._pitch_off, float(self.max_xy_us))
        return round(RC_TRIM + self._roll_off), round(RC_TRIM + self._pitch_off)

    def step(
        self,
        t: float,
        det: ArucoDetection | None,
        alt_m: float | None = None,
    ) -> tuple[int, int, int, int]:
        if self.state == "landed":
            self.ready_to_land = True
            self.phase = "стеллаж: завершён (посадка ArUco)"
            return (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)

        if self.state == "touchdown":
            self.ready_to_land = True
            if self._touchdown_t0 is None:
                self._touchdown_t0 = t
            # Мягкая финишная доводка по вертикали без резких движений XY
            r_pwm, p_pwm = self._slew_xy(0.0, 0.0)
            if (alt_m is not None and alt_m <= 0.24) or (t - self._touchdown_t0 >= self.final_hold_s):
                self.state = "landed"
                self.phase = "стеллаж: завершён (посадка ArUco)"
                self.event = "стеллаж: посадка на ArUco выполнена -> готов к LAND"
                return (RC_TRIM, RC_TRIM, self.hover_thr, RC_TRIM)
            self.phase = "стеллаж: посадка ArUco"
            return (r_pwm, p_pwm, self._thr_cmd(-self.final_descend_us), RC_TRIM)

        has_marker = det is not None and det.found
        if has_marker:
            assert det is not None
            self._last_det = det
            self._last_seen_t = t
            dist_xy = det.dist_xy_m
            eff_alt = alt_m if alt_m is not None else det.est_alt_m

            # Пропорциональное донаведение на центр маркера:
            # +err_right_m -> roll > 1500; +err_fwd_m -> pitch = 1500 - pitch_back_sign * cmd
            target_roll = self._axis_cmd(det.err_right_m, self.dz_roll)
            fwd_cmd = self._axis_cmd(det.err_fwd_m, self.dz_pitch)
            target_pitch = -self.pitch_back_sign * fwd_cmd
            r_pwm, p_pwm = self._slew_xy(target_roll, target_pitch)

            if self.state == "search":
                self.state = "align"
                self._centered_t0 = None
                self.event = (
                    f"стеллаж: ArUco ID={det.marker_id} захвачен "
                    f"(R={det.err_right_m:+.2f}м, F={det.err_fwd_m:+.2f}м)"
                )

            if self.state == "align":
                if dist_xy <= self.align_tol_m:
                    if self._centered_t0 is None:
                        self._centered_t0 = t
                    if (t - self._centered_t0) >= self.hold_centered_s:
                        self.state = "descend"
                        self.event = f"стеллаж: центр ArUco захвачен ({dist_xy:.2f} м) -> снижение"
                        self.phase = "стеллаж: снижение ArUco"
                        return (r_pwm, p_pwm, self._thr_cmd(-self.descend_us), RC_TRIM)
                else:
                    self._centered_t0 = None
                self.phase = "стеллаж: центрирование ArUco"
                return (r_pwm, p_pwm, self.hover_thr, RC_TRIM)

            if self.state == "descend":
                if eff_alt is not None and eff_alt <= self.touchdown_alt_m and dist_xy <= self.align_tol_m + 0.05:
                    self.state = "touchdown"
                    self.ready_to_land = True
                    self._touchdown_t0 = t
                    self.phase = "стеллаж: посадка ArUco"
                    self.event = (
                        f"стеллаж: высота {eff_alt:.2f} м над центром ArUco (err={dist_xy:.2f} м) -> касание"
                    )
                    return (RC_TRIM, RC_TRIM, self._thr_cmd(-self.final_descend_us), RC_TRIM)
                if dist_xy > self.realign_tol_m:
                    self.phase = "стеллаж: центрирование ArUco"
                    return (r_pwm, p_pwm, self.hover_thr, RC_TRIM)
                self.phase = "стеллаж: снижение ArUco"
                return (r_pwm, p_pwm, self._thr_cmd(-self.descend_us), RC_TRIM)

        # Маркер не виден в текущем кадре
        if self.state == "descend" and self._last_det is not None:
            alt_ref = alt_m if alt_m is not None else self._last_det.est_alt_m
            if alt_ref is not None and alt_ref <= 0.62 and self._last_det.dist_xy_m <= 0.16:
                self.state = "touchdown"
                self.ready_to_land = True
                self._touchdown_t0 = t
                self.phase = "стеллаж: посадка ArUco"
                self.event = f"стеллаж: маркер заполнил кадр у пола ({alt_ref:.2f} м) -> касание"
                return (RC_TRIM, RC_TRIM, self._thr_cmd(-self.final_descend_us), RC_TRIM)

        r_pwm, p_pwm = self._slew_xy(0.0, 0.0)
        self.phase = "стеллаж: поиск ArUco"
        return (r_pwm, p_pwm, self.hover_thr, RC_TRIM)
