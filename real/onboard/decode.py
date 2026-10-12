"""Декод кадра zxing-cpp + разворот кадра-доказательства верхом вверх.

Камера DV20 стоит ровно, но вверх ногами (rotate.deg = 180, со слов пользователя 12.10).
Кадр перед декодом не поворачивается: zxing с try_rotate сам читает коды, повёрнутые на
90/180/270°, — синтетика 12.10: при 180° ± 10° читается всё, что читается у прямой камеры.
Поворот нужен только кадру-доказательству — чтобы человек видел его верхом вверх.

Соглашение об углах: против часовой стрелки на экране, в градусах. `rotate.deg` — на сколько
сцена повёрнута в кадре камеры; `orientation_deg` у кода — угол ребра «верх-лево →
верх-право» в исходном кадре, в [0, 360). У ровно наклеенного QR он ≈ rotate.deg — так на
борту проверяется, что конфиг соответствует камере.
"""

from __future__ import annotations

import math
import re
import time
from dataclasses import dataclass

import cv2
import numpy as np
import zxingcpp

from reader_config import DecodeConfig

FORMAT_BY_NAME = {
    "QR": zxingcpp.BarcodeFormat.QRCode,
    "Code128": zxingcpp.BarcodeFormat.Code128,
}
NAME_BY_FORMAT = {v: k for k, v in FORMAT_BY_NAME.items()}
# Как развернуть кадр верхом вверх, если сцена в нём повёрнута на deg против часовой.
UPRIGHT_ROTATE = {
    90: cv2.ROTATE_90_CLOCKWISE,
    180: cv2.ROTATE_180,
    270: cv2.ROTATE_90_COUNTERCLOCKWISE,
}

Point = tuple[float, float]
Polygon = tuple[Point, Point, Point, Point]  # верх-лево, верх-право, низ-право, низ-лево


@dataclass(frozen=True)
class Detection:
    value: str
    symbology: str  # "QR" | "Code128" | имя формата zxing, если вдруг другое
    polygon_px: Polygon  # в координатах исходного кадра камеры
    orientation_deg: float
    valid: bool  # совпало с decode.value_pattern


@dataclass(frozen=True)
class DecodeResult:
    detections: tuple[Detection, ...]
    decode_ms: float


def polygon_orientation_deg(poly: Polygon) -> float:
    """Угол ребра верх-лево → верх-право против часовой (ось y кадра смотрит вниз)."""
    (x0, y0), (x1, y1) = poly[0], poly[1]
    return math.degrees(math.atan2(-(y1 - y0), x1 - x0)) % 360.0


def _polygon(barcode: zxingcpp.Barcode) -> Polygon:
    p = barcode.position
    corners = (p.top_left, p.top_right, p.bottom_right, p.bottom_left)
    return tuple((float(c.x), float(c.y)) for c in corners)  # type: ignore[return-value]


class Decoder:
    """Кадр в оттенках серого → обнаруженные коды (дубли одного кода в кадре — один раз)."""

    def __init__(self, cfg: DecodeConfig) -> None:
        # re.ASCII: иначе \d в шаблоне пропускает арабские и прочие юникод-цифры.
        self._pattern = re.compile(cfg.value_pattern, re.ASCII)
        self._formats = tuple(FORMAT_BY_NAME[n] for n in cfg.formats)

    def decode(self, gray: np.ndarray) -> DecodeResult:
        if gray.ndim != 2:
            raise ValueError(f"ждали кадр в оттенках серого, shape={gray.shape}")
        t0 = time.perf_counter()
        found: dict[tuple[str, str], Detection] = {}
        # try_rotate=True явно: на нём держится чтение с камеры вверх ногами (не полагаться
        # на дефолт библиотеки).
        for b in zxingcpp.read_barcodes(gray, formats=self._formats, try_rotate=True):
            poly = _polygon(b)
            det = Detection(
                value=b.text,
                symbology=NAME_BY_FORMAT.get(b.format, str(b.format)),
                polygon_px=poly,
                orientation_deg=polygon_orientation_deg(poly),
                valid=bool(self._pattern.fullmatch(b.text)),
            )
            found.setdefault((det.value, det.symbology), det)
        return DecodeResult(tuple(found.values()), (time.perf_counter() - t0) * 1000.0)


def upright(img: np.ndarray, deg: int) -> np.ndarray:
    """Кадр верхом вверх: сцена в нём повёрнута на deg ∈ {0, 90, 180, 270} против часовой."""
    if deg == 0:
        return img.copy()
    return cv2.rotate(img, UPRIGHT_ROTATE[deg])


def upright_points(pts: list[Point], deg: int, width: int, height: int) -> list[Point]:
    """Те же точки в кадре после upright(); width, height — размер исходного кадра."""
    w1, h1 = width - 1, height - 1
    if deg == 0:
        return list(pts)
    if deg == 90:  # кадр крутится по часовой: (x, y) → (h−1−y, x)
        return [(h1 - y, x) for x, y in pts]
    if deg == 180:
        return [(w1 - x, h1 - y) for x, y in pts]
    if deg == 270:  # против часовой: (x, y) → (y, w−1−x)
        return [(y, w1 - x) for x, y in pts]
    raise ValueError(f"угол {deg}: допустимы 0/90/180/270")
