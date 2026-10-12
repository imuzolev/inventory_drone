"""Синтетические кадры DV20 из листов make_sheets.py — для тестов без камеры.

Лист рендерится с запасом по разрешению, уменьшается до px/мм камеры на заданной дистанции
(1080p, 52°, real/HARDWARE.md §2), кладётся на серый холст 1920×1080, поворачивается на угол
установки камеры, размывается (оптика), смазывается (движение) и жмётся в JPEG, как MJPG.
Это статическая модель: вибрация, блики и свет здесь не моделируются — их меряет Э0.4.
"""

from __future__ import annotations

import csv
import math
import os
import subprocess
import sys
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
import pypdfium2 as pdfium

REPO_PRINT = Path(__file__).resolve().parents[2] / "print"
FRAME_W, FRAME_H = 1920, 1080
HFOV_DEG = 52.0
RENDER_PX_PER_MM = 12.0
MM_PER_PT = 25.4 / 72
CANVAS_GRAY = 128


@dataclass(frozen=True)
class SheetCode:
    value: str
    symbology: str
    size: str
    pdf: Path
    page: int


def build_sheets(out_dir: Path) -> list[SheetCode]:
    """Сгенерировать PDF генератором Э0.1 в out_dir и вернуть список кодов из CSV."""
    # Без utf-8 печать «→» в перенаправленный stdout на Windows (cp1251) роняет генератор.
    env = {**os.environ, "PYTHONIOENCODING": "utf-8"}
    proc = subprocess.run(
        [sys.executable, str(REPO_PRINT / "make_sheets.py"), "--out", str(out_dir)],
        check=False,
        capture_output=True,
        text=True,
        encoding="utf-8",
        env=env,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"make_sheets.py упал ({proc.returncode}):\n{proc.stderr}")
    with (out_dir / "expected_codes.csv").open(encoding="utf-8") as f:
        return [
            SheetCode(r["value"], r["symbology"], r["size"], out_dir / r["pdf"], int(r["page"]))
            for r in csv.DictReader(f)
        ]


def camera_px_per_mm(distance_m: float) -> float:
    view_mm = 2 * distance_m * 1000 * math.tan(math.radians(HFOV_DEG / 2))
    return FRAME_W / view_mm


@lru_cache(maxsize=64)
def _render_page(pdf: Path, page: int) -> np.ndarray:
    doc = pdfium.PdfDocument(str(pdf))
    img = doc[page - 1].render(scale=RENDER_PX_PER_MM * MM_PER_PT, grayscale=True).to_pil()
    return np.asarray(img.convert("L"))


def motion_blur(gray: np.ndarray, length_px: int, angle_deg: float = 90.0) -> np.ndarray:
    """Смаз по прямой длиной length_px (90° — вертикально: аппарат идёт вверх вдоль колонки)."""
    if length_px <= 1:
        return gray
    k = np.zeros((length_px, length_px), np.float32)
    k[length_px // 2, :] = 1.0
    rot = cv2.getRotationMatrix2D((length_px / 2 - 0.5, length_px / 2 - 0.5), angle_deg, 1.0)
    k = cv2.warpAffine(k, rot, (length_px, length_px))
    k /= k.sum()
    return cv2.filter2D(gray, -1, k)


def camera_frame(
    code: SheetCode,
    *,
    distance_m: float,
    roll_deg: float,
    blur_px: float = 0.8,
    motion_px: int = 0,
    jpeg_quality: int | None = 80,
    offset_px: tuple[int, int] = (0, 0),
) -> np.ndarray:
    """BGR-кадр 1920×1080: лист кода на дистанции distance_m, камера повёрнута на roll_deg."""
    page = _render_page(code.pdf, code.page)
    k = camera_px_per_mm(distance_m) / RENDER_PX_PER_MM
    small = cv2.resize(
        page,
        (max(1, round(page.shape[1] * k)), max(1, round(page.shape[0] * k))),
        interpolation=cv2.INTER_AREA,
    )
    canvas = np.full((FRAME_H, FRAME_W), CANVAS_GRAY, np.uint8)
    h, w = small.shape
    if h > FRAME_H or w > FRAME_W:
        raise ValueError(f"лист {w}×{h} px не влезает в кадр на {distance_m} м")
    y0 = (FRAME_H - h) // 2 + offset_px[1]
    x0 = (FRAME_W - w) // 2 + offset_px[0]
    canvas[y0 : y0 + h, x0 : x0 + w] = small
    m = cv2.getRotationMatrix2D((FRAME_W / 2, FRAME_H / 2), roll_deg, 1.0)
    frame = cv2.warpAffine(
        canvas, m, (FRAME_W, FRAME_H), flags=cv2.INTER_LINEAR, borderValue=CANVAS_GRAY
    )
    if blur_px > 0:
        frame = cv2.GaussianBlur(frame, (0, 0), blur_px)
    frame = motion_blur(frame, motion_px)
    bgr = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    if jpeg_quality is not None:
        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, jpeg_quality])
        if not ok:
            raise RuntimeError("cv2.imencode не смог сжать кадр")
        bgr = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    return bgr
