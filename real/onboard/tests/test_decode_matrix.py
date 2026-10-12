"""Decoder на синтетических кадрах DV20: камера вверх ногами (180°) ± 10° установки, 1.0 / 1.5 м.

Синтетика 12.10: при 180° без поворота кадра читается ровно то же, что у прямой камеры
(try_rotate в zxing). QR — везде; Code128 2.5 мм — до 1.5 м и со смазом; 1.5 мм — без смаза
до 1.5 м. Код 1 мм в матрицу не входит: его судьбу решит стенд Э0.4. Это нижняя планка
регрессии, а не прогноз для поля — вибрацию синтетика не знает.
"""

from __future__ import annotations

import cv2
import pytest

from decode import Decoder
from synth import SheetCode, camera_frame

ROLLS = (170, 180, 190)
STATIC = {"blur_px": 0.8, "motion_px": 0}
MOVING = {"blur_px": 1.2, "motion_px": 4}

# (размер, дистанция, условия) — должно читаться при любом из ROLLS.
MUST_READ = [
    ("qr_80mm", 1.0, MOVING),
    ("qr_80mm", 1.5, MOVING),
    ("qr_120mm", 1.5, MOVING),
    ("c128_2.5mm", 1.0, MOVING),
    ("c128_2.5mm", 1.5, MOVING),
    ("c128_1.5mm", 1.0, MOVING),
    ("c128_1.5mm", 1.5, STATIC),
]


def decode_codes(decoder: Decoder, bgr) -> set[tuple[str, str]]:  # type: ignore[no-untyped-def]
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    return {(d.value, d.symbology) for d in decoder.decode(gray).detections}


@pytest.mark.parametrize(("size", "distance_m", "cond"), MUST_READ)
@pytest.mark.parametrize("roll", ROLLS)
def test_reads_upside_down(reader_cfg, sheets: dict[str, SheetCode], size, distance_m, cond, roll) -> None:  # type: ignore[no-untyped-def]
    code = sheets[size]
    bgr = camera_frame(code, distance_m=distance_m, roll_deg=roll, **cond)
    assert (code.value, code.symbology) in decode_codes(Decoder(reader_cfg.decode), bgr)


@pytest.mark.parametrize("size", ["qr_120mm", "c128_1mm", "c128_1.5mm", "c128_2.5mm"])
@pytest.mark.parametrize("distance_m", [1.0, 1.5, 2.0])
def test_upside_down_same_as_upright(reader_cfg, sheets, size, distance_m) -> None:  # type: ignore[no-untyped-def]
    """Почему кадр перед декодом не поворачиваем: при 180° результат тот же, что при 0°."""
    code = sheets[size]
    dec = Decoder(reader_cfg.decode)
    at0 = decode_codes(dec, camera_frame(code, distance_m=distance_m, roll_deg=0))
    at180 = decode_codes(dec, camera_frame(code, distance_m=distance_m, roll_deg=180))
    assert at0 == at180


def test_formats_limit_what_is_read(reader_cfg, sheets) -> None:  # type: ignore[no-untyped-def]
    from dataclasses import replace

    only_qr = Decoder(replace(reader_cfg.decode, formats=("QR",)))
    c128 = sheets["c128_2.5mm"]
    assert decode_codes(only_qr, camera_frame(c128, distance_m=1.0, roll_deg=180)) == set()


def test_non_ascii_digits_are_not_valid(reader_cfg) -> None:  # type: ignore[no-untyped-def]
    r"""\d без re.ASCII принял бы арабские цифры за свой код CCPPNN."""
    import numpy as np
    import segno

    dec = Decoder(reader_cfg.decode)
    for text, valid in (("123456", True), ("١٢٣٤٥٦", False)):
        modules = np.asarray(segno.make_qr(text, error="h").matrix, dtype=bool)
        img = np.where(np.pad(modules, 4), 0, 255).astype(np.uint8)  # поле 4 модуля
        img = np.kron(img, np.ones((8, 8), np.uint8))  # модуль 8 px
        (det,) = dec.decode(np.ascontiguousarray(img)).detections
        assert (det.value, det.valid) == (text, valid)
