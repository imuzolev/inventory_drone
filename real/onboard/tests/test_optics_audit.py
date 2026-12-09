#!/usr/bin/env python3
"""Синтетический аудит оптики: DECXIN (640×480 / 1280×720, HFOV 85°) против DV20 (1080p, HFOV 52°).

Проверяет читаемость реальных кодов из `real/print/sheets.yaml` (QR 80/120/150 мм и
Code128 1.0/1.5/2.5 мм) через `zxing-cpp` на дистанциях 1.0 / 1.5 / 2.0 м и скоростях
0.2 / 0.3 / 0.5 м/с. Можно запускать как pytest-тест и как самостоятельный скрипт для печати
сводной Markdown-таблицы:

    py -3 real/onboard/tests/test_optics_audit.py
    py -3 -m pytest real/onboard/tests/test_optics_audit.py -q
"""

from __future__ import annotations

import math
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ONBOARD = HERE.parent
for _p in (ONBOARD, HERE):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from decode import Decoder  # noqa: E402
from reader_config import DecodeConfig  # noqa: E402
from synth import (  # noqa: E402
    CANVAS_GRAY,
    RENDER_PX_PER_MM,
    SheetCode,
    _render_page,
    build_sheets,
    motion_blur,
)

DISTANCES_M = (1.0, 1.5, 2.0)
SPEEDS_MPS = (0.2, 0.3, 0.5)
EXPOSURES_S = (1 / 500, 1 / 100)  # светлый склад / тусклый склад
SHELF_SIZES = ("qr_120mm", "c128_1.5mm")
LADDER_SIZES = ("qr_80mm", "qr_120mm", "qr_150mm", "c128_1mm", "c128_1.5mm", "c128_2.5mm")


@dataclass(frozen=True)
class CameraProfile:
    name: str
    width: int
    height: int
    hfov_deg: float
    cam_lag_s: float
    rotate_deg: int

    def px_per_mm(self, distance_m: float) -> float:
        view_w_mm = 2.0 * distance_m * 1000.0 * math.tan(math.radians(self.hfov_deg / 2.0))
        return self.width / view_w_mm

    def motion_px(self, distance_m: float, speed_mps: float, exposure_s: float) -> int:
        b = round(speed_mps * exposure_s * 1000.0 * self.px_per_mm(distance_m))
        return b if b > 1 else 0


PROFILES = (
    CameraProfile("DECXIN 640×480", 640, 480, 85.0, 0.10, 0),
    CameraProfile("DECXIN 1280×720", 1280, 720, 85.0, 0.10, 0),
    CameraProfile("DV20 1920×1080", 1920, 1080, 52.0, 0.32, 180),
)


def render_profile_frame(
    code: SheetCode,
    profile: CameraProfile,
    *,
    distance_m: float,
    motion_px: int = 0,
    blur_px: float = 0.8,
    jpeg_quality: int = 80,
) -> np.ndarray:
    """Кадр заданного профиля камеры: рендер листа A4 в масштабе камеры + поворот + смаз + MJPG."""
    page = _render_page(code.pdf, code.page)
    k = profile.px_per_mm(distance_m) / RENDER_PX_PER_MM
    small = cv2.resize(
        page,
        (max(1, round(page.shape[1] * k)), max(1, round(page.shape[0] * k))),
        interpolation=cv2.INTER_AREA,
    )
    canvas = np.full((profile.height, profile.width), CANVAS_GRAY, np.uint8)
    h, w = small.shape
    # Если лист A4 крупнее кадра по высоте (например 1.0 м), берём центральный кроп с кодом.
    src_y0 = max(0, (h - profile.height) // 2)
    src_x0 = max(0, (w - profile.width) // 2)
    crop = small[src_y0 : src_y0 + min(h, profile.height), src_x0 : src_x0 + min(w, profile.width)]
    ch, cw = crop.shape
    y0 = (profile.height - ch) // 2
    x0 = (profile.width - cw) // 2
    canvas[y0 : y0 + ch, x0 : x0 + cw] = crop

    if profile.rotate_deg == 180:
        frame = cv2.rotate(canvas, cv2.ROTATE_180)
    elif profile.rotate_deg == 90:
        frame = cv2.rotate(canvas, cv2.ROTATE_90_COUNTERCLOCKWISE)
    elif profile.rotate_deg == 270:
        frame = cv2.rotate(canvas, cv2.ROTATE_90_CLOCKWISE)
    else:
        frame = canvas

    if blur_px > 0:
        frame = cv2.GaussianBlur(frame, (0, 0), blur_px)
    frame = motion_blur(frame, motion_px)
    bgr = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, jpeg_quality])
    if not ok:
        raise RuntimeError("cv2.imencode не сжал кадр")
    return cv2.imdecode(buf, cv2.IMREAD_COLOR)


def evaluate_matrix(
    sheets_by_size: dict[str, SheetCode],
) -> dict[tuple[str, float, float, float, str], bool]:
    """Вернуть словарь {(profile_name, distance_m, speed_mps, exposure_s, size): decoded_ok}."""
    decoder = Decoder(DecodeConfig(formats=("QR", "Code128"), value_pattern=r"^\d{6}$"))
    results: dict[tuple[str, float, float, float, str], bool] = {}
    for prof in PROFILES:
        for dist in DISTANCES_M:
            for exp_s in EXPOSURES_S:
                for spd in SPEEDS_MPS:
                    m_px = prof.motion_px(dist, spd, exp_s)
                    for size in LADDER_SIZES:
                        code = sheets_by_size[size]
                        bgr = render_profile_frame(code, prof, distance_m=dist, motion_px=m_px)
                        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                        dets = decoder.decode(gray).detections
                        ok = any(d.value == code.value and d.symbology == code.symbology for d in dets)
                        results[(prof.name, dist, spd, exp_s, size)] = ok
    return results


def format_audit_markdown(
    results: dict[tuple[str, float, float, float, str], bool],
) -> str:
    lines = [
        "# Синтетический аудит оптики: DECXIN vs DV20 (`sheets.yaml`)",
        "",
        "## 1. Статическая геометрия (px/мм и px/модуль на 1.5 м)",
        "",
        "| Профиль | Разрешение | HFOV | cam_lag_s | px/мм @ 1.0 м | px/мм @ 1.5 м | px/мм @ 2.0 м "
        "| QR 120 мм @ 1.5 м (px/мод) | Code128 1.5 мм @ 1.5 м (px/мод) |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for p in PROFILES:
        k10, k15, k20 = p.px_per_mm(1.0), p.px_per_mm(1.5), p.px_per_mm(2.0)
        lines.append(
            f"| {p.name} | {p.width}×{p.height} | {p.hfov_deg:.0f}° | {p.cam_lag_s:.2f} с | "
            f"{k10:.2f} | {k15:.2f} | {k20:.2f} | {5.714 * k15:.2f} | {1.5 * k15:.2f} |"
        )

    lines += [
        "",
        "## 2. Читаемость штатных кодов стеллажа (`qr_120mm` + `c128_1.5mm`) через `zxing-cpp`",
        "",
        "| Профиль | Дист., м | Выдержка | Скорость, м/с | Смаз, px | QR 120 мм | Code128 1.5 мм "
        "| QR 150 мм | Code128 2.5 мм |",
        "| --- | ---: | --- | ---: | ---: | --- | --- | --- | --- |",
    ]
    for p in PROFILES:
        for dist in DISTANCES_M:
            for exp_s in EXPOSURES_S:
                for spd in SPEEDS_MPS:
                    m_px = p.motion_px(dist, spd, exp_s)
                    marks = [
                        "✅" if results[(p.name, dist, spd, exp_s, sz)] else "❌"
                        for sz in ("qr_120mm", "c128_1.5mm", "qr_150mm", "c128_2.5mm")
                    ]
                    lines.append(
                        f"| {p.name} | {dist:.1f} | 1/{round(1 / exp_s)} с | {spd:.1f} | {m_px} | "
                        f"{marks[0]} | {marks[1]} | {marks[2]} | {marks[3]} |"
                    )
    return "\n".join(lines) + "\n"


def test_decxin_vs_dv20_optics_audit(sheets: dict[str, SheetCode]) -> None:
    """Закрепляем расчётные выводы по оптике DECXIN vs DV20 на реальных кодах `sheets.yaml`."""
    res = evaluate_matrix(sheets)

    # 1. DECXIN 640×480 (HFOV 85°): на 1.5 м даёт всего 0.23 px/мм -> штатный Code128 1.5 мм (0.35 px/мод)
    #    и штатный QR 120 мм (1.33 px/мод) не читаются ни на одной скорости.
    assert not res[("DECXIN 640×480", 1.5, 0.2, 1 / 500, "c128_1.5mm")]
    assert not res[("DECXIN 640×480", 1.5, 0.2, 1 / 500, "qr_120mm")]

    # 2. DECXIN 1280×720 (HFOV 85°): на 1.5 м даёт 0.47 px/мм -> Code128 1.5 мм (0.70 px/мод)
    #    по-прежнему ниже предела разрешения и не читается; QR 120 мм читается на 1.0–1.5 м.
    assert not res[("DECXIN 1280×720", 1.5, 0.2, 1 / 500, "c128_1.5mm")]
    assert res[("DECXIN 1280×720", 1.0, 0.2, 1 / 500, "qr_120mm")]

    # 3. DV20 1920×1080 (HFOV 52°): на 1.0 и 1.5 м уверенно читает ОБА штатных формата стеллажа
    #    (QR 120 мм и Code128 1.5 мм) при 0.2–0.5 м/с на 1/500 с.
    for dist in (1.0, 1.5):
        for spd in SPEEDS_MPS:
            assert res[("DV20 1920×1080", dist, spd, 1 / 500, "qr_120mm")], (dist, spd)
            assert res[("DV20 1920×1080", dist, spd, 1 / 500, "c128_1.5mm")], (dist, spd)


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    with tempfile.TemporaryDirectory(prefix="optics_audit_") as tmp:
        codes = build_sheets(Path(tmp))
        by_size = {c.size: c for c in codes if c.pdf.name == "ladder.pdf"}
        res = evaluate_matrix(by_size)
        print(format_audit_markdown(res))
