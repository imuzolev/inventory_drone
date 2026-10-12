"""Геометрия: рамка кода в исходном кадре, знак угла, кадр-доказательство верхом вверх."""

from __future__ import annotations

import math

import cv2
import numpy as np
import pytest
import zxingcpp

from decode import Decoder, upright, upright_points
from synth import FRAME_H, FRAME_W, SheetCode, camera_frame


@pytest.mark.parametrize("deg", [0, 90, 180, 270])
def test_points_follow_the_image(deg: int) -> None:
    """Пиксель, отмеченный в исходном кадре, после upright() там, куда указывает upright_points."""
    img = np.zeros((FRAME_H, FRAME_W), np.uint8)
    pts = [(10.0, 20.0), (1900.0, 30.0), (700.0, 1000.0)]
    for x, y in pts:
        img[round(y), round(x)] = 255
    out = upright(img, deg)
    for x, y in upright_points(pts, deg, FRAME_W, FRAME_H):
        assert out[round(y), round(x)] == 255, (deg, x, y)


def test_upright_rejects_odd_angle() -> None:
    with pytest.raises(ValueError):
        upright_points([(0.0, 0.0)], 136, FRAME_W, FRAME_H)


@pytest.mark.parametrize("roll", [175, 180, 185])
def test_qr_orientation_equals_camera_roll(reader_cfg, sheets: dict[str, SheetCode], roll: int) -> None:  # type: ignore[no-untyped-def]
    """QR, наклеенный ровно, у камеры вверх ногами даёт orientation ≈ 180 (± наклон установки).

    По этому же признаку на борту проверяется rotate.deg (см. barcode_reader.yaml).
    """
    code = sheets["qr_120mm"]
    gray = cv2.cvtColor(camera_frame(code, distance_m=1.0, roll_deg=roll), cv2.COLOR_BGR2GRAY)
    (det,) = Decoder(reader_cfg.decode).decode(gray).detections
    diff = (det.orientation_deg - roll + 180) % 360 - 180
    assert abs(diff) < 3, det.orientation_deg


@pytest.mark.parametrize("size", ["qr_120mm", "c128_2.5mm"])
def test_polygon_is_where_the_sheet_is(reader_cfg, sheets: dict[str, SheetCode], size: str) -> None:  # type: ignore[no-untyped-def]
    code = sheets[size]
    offset = (300, 120)
    bgr = camera_frame(code, distance_m=1.0, roll_deg=180, offset_px=offset)
    (det,) = Decoder(reader_cfg.decode).decode(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)).detections
    cx = sum(p[0] for p in det.polygon_px) / 4
    cy = sum(p[1] for p in det.polygon_px) / 4
    # Камера вверх ногами: лист, сдвинутый вправо-вниз, в кадре — влево-вверх от центра.
    ex, ey = FRAME_W / 2 - offset[0], FRAME_H / 2 - offset[1]
    # Код стоит на листе не точно в центре (снизу подпись) — допуск 90 px (~4.5 см на 1 м).
    assert math.hypot(cx - ex, cy - ey) < 90, ((cx, cy), (ex, ey))


def test_evidence_frame_is_upright(sheets: dict[str, SheetCode]) -> None:
    code = sheets["qr_120mm"]
    img = upright(camera_frame(code, distance_m=1.0, roll_deg=180), 180)
    (qr,) = [b for b in zxingcpp.read_barcodes(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)) if b.text == code.value]
    p = qr.position
    angle = math.degrees(math.atan2(-(p.top_right.y - p.top_left.y), p.top_right.x - p.top_left.x))
    assert abs(angle) < 3, angle
