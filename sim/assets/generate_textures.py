#!/usr/bin/env python3
"""Генератор текстур QR-этикеток (двухсторонний коридор: Левый + Правый стеллажи), ArUco-площадки и пола.

Разметка двухстороннего прохода (только QR-коды, без Code128):
  - 2 стороны коридора: Левый стеллаж (`L`, `y = +1.58 м`, нормаль `-Y`) и
    Правый стеллаж (`R`, `y = -1.58 м`, нормаль `+Y`).
  - На каждой стороне: 3 секции (`x = -1.60 / 0.00 / +1.60 м`) × 4 яруса (`0.5 / 1.0 / 1.5 / 2.0 м`)
    × 2 паллетоместа = 24 паллетоместа на сторону.
  - Всего: 48 паллетомест = 96 QR-кодов (48 QR ячеек + 48 QR коробок):
      * Левый ряд (`L`): ячейки `LA1`..`LF4`, коробки `LA`..`LX` (`LA1↔LA`, ..., `LF4↔LX`);
      * Правый ряд (`R`): ячейки `RA1`..`RF4`, коробки `RA`..`RX` (`RA1↔RA`, ..., `RF4↔RX`).
  - Посадочная площадка ArUco: `DICT_4X4_50`, ID `0`, `0.40×0.40 м` на белом поле `0.64×0.64 м`,
    расположена на входе в коридор строго в точке взлёта `(-2.60, 0.00, 0.00)`.
  - Калибровочный стенд (`calibration_stand`) сохраняет `ladder.pdf` из `real/print/make_sheets.py`.

Запуск на Windows / WSL:
    py -3 sim/assets/generate_textures.py
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import segno
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
PRINT_DIR = REPO_ROOT / "real" / "print"
SIM_DIR = REPO_ROOT / "sim"

# Геометрия двухстороннего коридора в мире Gazebo:
# проход идёт вдоль оси X (`x in [-2.40, +2.40]`), центр прохода `y = 0.0 м`.
# Передняя плоскость Левого стеллажа: `y = +1.58 м`, Правого: `y = -1.58 м`.
# При бортовых боковых камерах на `y = ±0.08 м` дистанция до каждого стеллажа ровно `1.50 м`.
RACK_FRONT_Y_M = 1.58
BAY_WIDTH_M = 1.60
SLOT_OFFSET_X_M = 0.35
SHELVES_M: tuple[float, ...] = (0.5, 1.0, 1.5, 2.0)

# Секция -> (bay_center_x, (line_first, line_second)) вдоль прохода от старта (-X) к концу (+X)
SECTIONS: tuple[tuple[int, float, tuple[str, str]], ...] = (
    (1, -BAY_WIDTH_M, ("A", "B")),
    (2, 0.0, ("C", "D")),
    (3, +BAY_WIDTH_M, ("E", "F")),
)

# Стороны коридора: (side_code, side_label, front_y_world, depth_sign)
# depth_sign = +1 -> глубина уходит в +Y (Левый стеллаж, нормаль -Y)
# depth_sign = -1 -> глубина уходит в -Y (Правый стеллаж, нормаль +Y)
SIDES: tuple[tuple[str, str, float, int], ...] = (
    ("L", "Левый", +RACK_FRONT_Y_M, +1),
    ("R", "Правый", -RACK_FRONT_Y_M, -1),
)

# Смещение этикеток вдоль глубины стеллажа (от передней плоскости внутрь по depth_sign) и по Z от яруса
CELL_DEPTH_OFFSET_M = -0.002
BOX_DEPTH_OFFSET_M = 0.022
CELL_Z_OFFSET_M = -0.140
BOX_Z_OFFSET_M = 0.085

# Параметры QR-этикеток (версия 1, 21x21 модулей, коррекция H, quiet zone 4 модуля).
CELL_QR_SYMBOL_MM = 105.0
CELL_QR_CAPTION_MM = 14.0
BOX_QR_SYMBOL_MM = 120.0
BOX_QR_CAPTION_MM = 16.0
QR_QUIET_MODULES = 4

# Стартово-посадочный ArUco-маркер на полу склада на входе в коридор (строго в точке взлёта).
ARUCO_DICT_NAME = "DICT_4X4_50"
ARUCO_ID = 0
ARUCO_MARKER_SIZE_M = 0.40
ARUCO_PAD_SIZE_M = 0.64
ARUCO_PAD_WORLD_POSE: tuple[float, float, float] = (-2.60, 0.0, 0.0)


@dataclass(frozen=True)
class PalletSlot:
    side: str  # "L" | "R"
    side_label: str  # "Левый" | "Правый"
    cell: str  # e.g. "LA1" .. "LF4", "RA1" .. "RF4"
    expected_box: str  # e.g. "LA" .. "LX", "RA" .. "RX"
    section: int
    line: str  # "LA".."LF" | "RA".."RF"
    shelf: int
    shelf_height_m: float
    position: int  # 1 = ближе к старту (-X), 2 = ближе к концу (+X)
    x_local: float
    cell_xyz_local: tuple[float, float, float]
    box_xyz_local: tuple[float, float, float]
    cell_xyz_world: tuple[float, float, float]
    box_xyz_world: tuple[float, float, float]


def build_pallet_grid() -> list[PalletSlot]:
    """Построить однозначную сетку 48 паллетомест (2 стороны L/R × 6 линий A..F × 4 яруса 1..4).

    Левый ряд (`L`): `LA1`..`LF4`, коробки `LA`..`LX`.
    Правый ряд (`R`): `RA1`..`RF4`, коробки `RA`..`RX`.
    """
    slots: list[PalletSlot] = []
    for side_code, side_label, front_y, depth_sign in SIDES:
        line_idx = 0
        for section, bay_x, lines in SECTIONS:
            for pos, base_line in enumerate(lines, start=1):
                x_local = bay_x + (-SLOT_OFFSET_X_M if pos == 1 else +SLOT_OFFSET_X_M)
                full_line = f"{side_code}{base_line}"
                for shelf, sh in enumerate(SHELVES_M, start=1):
                    box_letter = chr(ord("A") + line_idx * len(SHELVES_M) + (shelf - 1))
                    box_code = f"{side_code}{box_letter}"
                    cell_code = f"{full_line}{shelf}"

                    cy_loc = round(depth_sign * CELL_DEPTH_OFFSET_M, 4)
                    by_loc = round(depth_sign * BOX_DEPTH_OFFSET_M, 4)
                    c_loc = (round(x_local, 4), cy_loc, round(sh + CELL_Z_OFFSET_M, 4))
                    b_loc = (round(x_local, 4), by_loc, round(sh + BOX_Z_OFFSET_M, 4))
                    c_wld = (c_loc[0], round(front_y + c_loc[1], 4), c_loc[2])
                    b_wld = (b_loc[0], round(front_y + b_loc[1], 4), b_loc[2])
                    slots.append(
                        PalletSlot(
                            side=side_code,
                            side_label=side_label,
                            cell=cell_code,
                            expected_box=box_code,
                            section=section,
                            line=full_line,
                            shelf=shelf,
                            shelf_height_m=sh,
                            position=pos,
                            x_local=round(x_local, 4),
                            cell_xyz_local=c_loc,
                            box_xyz_local=b_loc,
                            cell_xyz_world=c_wld,
                            box_xyz_world=b_wld,
                        )
                    )
                line_idx += 1
    return slots


def _imwrite_unicode(path: Path, img: np.ndarray) -> None:
    """Сохранить PNG по пути с возможной кириллицей (ERR-P-001)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    ok, buf = cv2.imencode(".png", img)
    if not ok:
        raise RuntimeError(f"cv2.imencode failed for {path}")
    buf.tofile(str(path))


def render_qr_sticker(
    value: str,
    caption: str,
    symbol_mm: float,
    *,
    quiet_modules: int = QR_QUIET_MODULES,
    caption_h_mm: float = 14.0,
    px_per_mm: float = 10.0,
) -> tuple[np.ndarray, float, float, float]:
    """Сгенерировать чёткую PNG-наклейку QR без размытия с полем >= 4 модуля и подписью.

    Возвращает `(bgr_img, width_m, height_m, module_mm)`.
    """
    qr = segno.make(value, error="H", boost_error=False)
    mat = np.array([[1 if cell else 0 for cell in row] for row in qr.matrix], dtype=np.uint8)
    n_mod = mat.shape[0]
    module_mm = symbol_mm / float(n_mod)
    mod_px = max(8, int(round(module_mm * px_per_mm)))

    total_mod = n_mod + 2 * quiet_modules
    qr_px = total_mod * mod_px
    cap_px = max(0, int(round((caption_h_mm / module_mm) * mod_px))) if caption else 0

    canvas = np.full((qr_px + cap_px, qr_px, 3), 255, dtype=np.uint8)
    for r in range(n_mod):
        y0 = (r + quiet_modules) * mod_px
        for c in range(n_mod):
            if mat[r, c]:
                x0 = (c + quiet_modules) * mod_px
                canvas[y0 : y0 + mod_px, x0 : x0 + mod_px] = 0

    if caption and cap_px > 20:
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = max(0.7, cap_px / 48.0)
        thick = max(2, int(round(scale * 2.2)))
        (tw, th), _ = cv2.getTextSize(caption, font, scale, thick)
        while tw > qr_px - 2 * mod_px and scale > 0.4:
            scale *= 0.85
            thick = max(2, int(round(scale * 2.2)))
            (tw, th), _ = cv2.getTextSize(caption, font, scale, thick)
        tx = (qr_px - tw) // 2
        ty = qr_px + (cap_px + th) // 2 - 4
        cv2.putText(canvas, caption, (tx, ty), font, scale, (35, 35, 35), thick, cv2.LINE_AA)

    width_m = (total_mod * module_mm) / 1000.0
    height_m = width_m + (caption_h_mm / 1000.0 if caption else 0.0)
    return canvas, width_m, height_m, module_mm


def generate_aruco_pad_texture(
    out_path: Path,
    *,
    marker_id: int = ARUCO_ID,
    dict_name: str = ARUCO_DICT_NAME,
    marker_size_m: float = ARUCO_MARKER_SIZE_M,
    pad_size_m: float = ARUCO_PAD_SIZE_M,
    img_px: int = 1024,
) -> np.ndarray:
    """Сгенерировать высококонтрастную текстуру ArUco-площадки и проверить её детекцию."""
    aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    marker_px = int(round(img_px * (marker_size_m / pad_size_m)))
    marker_px = max(64, min(img_px - 64, marker_px))
    marker_gray = cv2.aruco.generateImageMarker(aruco_dict, marker_id, marker_px)

    canvas = np.full((img_px, img_px, 3), 250, dtype=np.uint8)
    cv2.rectangle(canvas, (4, 4), (img_px - 5, img_px - 5), (50, 95, 160), 8)

    off = (img_px - marker_px) // 2
    canvas[off : off + marker_px, off : off + marker_px] = cv2.cvtColor(
        marker_gray, cv2.COLOR_GRAY2BGR
    )

    detector = cv2.aruco.ArucoDetector(aruco_dict, cv2.aruco.DetectorParameters())
    _corners, ids, _rej = detector.detectMarkers(cv2.cvtColor(canvas, cv2.COLOR_BGR2GRAY))
    if ids is None or marker_id not in [int(x) for x in ids.flatten()]:
        raise RuntimeError(f"ArUco marker {dict_name} ID={marker_id} failed self-check")

    _imwrite_unicode(out_path, canvas)
    return canvas


def generate_floor_texture(out_path: Path, size_px: int = 1024) -> None:
    """Сгенерировать контрастную плитку складского пола для визуализации и оптического потока."""
    rng = np.random.default_rng(42)
    base = np.full((size_px, size_px, 3), 182, dtype=np.int16)

    fine = rng.normal(0.0, 14.0, (size_px, size_px, 1))
    coarse = cv2.resize(
        rng.normal(0.0, 18.0, (size_px // 8, size_px // 8, 1)).astype(np.float32),
        (size_px, size_px),
        interpolation=cv2.INTER_CUBIC,
    )[..., None]
    img = np.clip(base + fine + coarse, 65, 240).astype(np.uint8)

    step = size_px // 4
    for i in range(0, size_px, step):
        cv2.line(img, (i, 0), (i, size_px - 1), (95, 95, 95), 4)
        cv2.line(img, (0, i), (size_px - 1, i), (95, 95, 95), 4)
        for j in range(0, size_px, step):
            cv2.circle(img, (i + step // 2, j + step // 2), 8, (115, 115, 115), -1)
            cv2.rectangle(
                img,
                (i + step // 4, j + step // 4),
                (i + step // 4 + 14, j + step // 4 + 14),
                (130, 130, 130),
                -1,
            )

    _imwrite_unicode(out_path, img)


def _generate_ladder_textures(
    cfg: dict[str, Any], print_out: Path, stand_tex_dir: Path, px_per_mm: float
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Сохранить калибровочный стенд (ladder.pdf) из `real/print/make_sheets.py`."""
    import pypdfium2 as pdfium

    sys.path.insert(0, str(PRINT_DIR))
    import make_sheets  # noqa: E402

    make_sheets.main(["--config", str(PRINT_DIR / "sheets.yaml"), "--out", str(print_out)])
    ladder_list = make_sheets.ladder_codes(cfg)

    ladder_manifest: list[dict[str, Any]] = []
    ladder_csv_rows: list[dict[str, Any]] = []
    lay = cfg["layout"]

    pdf = pdfium.PdfDocument(str(print_out / "ladder.pdf"))
    try:
        for idx, code in enumerate(ladder_list):
            page_idx = idx + 1
            pw_mm, ph_mm = make_sheets.page_for(code, cfg)
            tw_mm, th_mm = make_sheets.trim_size(code, cfg)
            area_bottom_mm = float(lay["footer_h_mm"])
            area_top_mm = ph_mm - float(lay["page_margin_mm"])
            x0_mm = (pw_mm - tw_mm) / 2.0
            y0_mm = area_bottom_mm + (area_top_mm - area_bottom_mm - th_mm) / 2.0

            scale = px_per_mm * 25.4 / 72.0
            page = pdf[page_idx]
            try:
                pil_img = page.render(scale=scale).to_pil()
            finally:
                page.close()
            bgr = cv2.cvtColor(np.asarray(pil_img), cv2.COLOR_RGB2BGR)
            h_px, w_px = bgr.shape[:2]
            sx, sy = w_px / pw_mm, h_px / ph_mm
            left = max(0, int(round(x0_mm * sx)))
            right = min(w_px, int(round((x0_mm + tw_mm) * sx)))
            top = max(0, int(round((ph_mm - (y0_mm + th_mm)) * sy)))
            bottom = min(h_px, int(round((ph_mm - y0_mm) * sy)))
            crop = bgr[top:bottom, left:right].copy()

            fname = f"ladder_{code.value}_{code.size}.png"
            out_png = stand_tex_dir / fname
            _imwrite_unicode(out_png, crop)

            ladder_manifest.append(
                {
                    "value": code.value,
                    "symbology": code.symbology,
                    "column": code.column,
                    "shelf": code.shelf,
                    "shelf_height_m": code.shelf_height_m,
                    "position": code.position,
                    "size": code.size,
                    "module_mm": code.module_mm,
                    "width_m": round(tw_mm / 1000.0, 5),
                    "height_m": round(th_mm / 1000.0, 5),
                    "texture": out_png.name,
                    "rel_path": out_png.relative_to(REPO_ROOT).as_posix(),
                }
            )
            ladder_csv_rows.append(
                {
                    "value": code.value,
                    "symbology": code.symbology,
                    "purpose": "ladder",
                    "side": "",
                    "column": code.column,
                    "shelf": "",
                    "shelf_height_m": "",
                    "position": "",
                    "size": code.size,
                    "kind": "ladder",
                    "cell": "",
                    "expected_box": "",
                    "section": "",
                    "line": "",
                    "x_m": "",
                    "y_m": "",
                    "z_m": "",
                    "module_mm": round(code.module_mm, 3),
                    "symbol_w_mm": round(code.symbol_w_mm, 2),
                    "symbol_h_mm": round(code.symbol_h_mm, 2),
                    "pdf": "ladder.pdf",
                    "page": page_idx + 1,
                }
            )
    finally:
        pdf.close()

    return ladder_manifest, ladder_csv_rows


def generate_all(
    *,
    sim_dir: Path = SIM_DIR,
    px_per_mm: float = 10.0,
    verify_decode: bool = True,
    with_ladder: bool = True,
) -> dict[str, Any]:
    """Сгенерировать все текстуры (96 QR двух стеллажей, ArUco, пол, опц. лесенку), manifest и CSV."""
    print_out = sim_dir / "assets" / "print_out"
    rack_left_tex = sim_dir / "models" / "warehouse_rack_left" / "textures"
    rack_right_tex = sim_dir / "models" / "warehouse_rack_right" / "textures"
    stand_tex_dir = sim_dir / "models" / "calibration_stand" / "textures"
    aruco_tex_dir = sim_dir / "models" / "aruco_pad" / "textures"
    world_tex_dir = sim_dir / "worlds" / "textures"
    for d in (print_out, rack_left_tex, rack_right_tex, stand_tex_dir, aruco_tex_dir, world_tex_dir):
        d.mkdir(parents=True, exist_ok=True)

    for tex_dir in (rack_left_tex, rack_right_tex):
        for stale in tex_dir.glob("*.png"):
            stale.unlink()

    zxingcpp = None
    if verify_decode:
        import zxingcpp as _zx

        zxingcpp = _zx

    slots = build_pallet_grid()
    shelf_items: list[dict[str, Any]] = []
    pair_items: list[dict[str, Any]] = []
    csv_rows: list[dict[str, Any]] = []

    def _rel(p: Path) -> str:
        try:
            return p.relative_to(REPO_ROOT).as_posix()
        except ValueError:
            return p.as_posix()

    for slot in slots:
        tex_dir = rack_left_tex if slot.side == "L" else rack_right_tex

        cell_img, cw_m, ch_m, c_mod_mm = render_qr_sticker(
            slot.cell,
            f"CELL {slot.cell}",
            CELL_QR_SYMBOL_MM,
            quiet_modules=QR_QUIET_MODULES,
            caption_h_mm=CELL_QR_CAPTION_MM,
            px_per_mm=px_per_mm,
        )
        cell_fname = f"cell_{slot.cell}_qr.png"
        cell_path = tex_dir / cell_fname
        _imwrite_unicode(cell_path, cell_img)

        box_img, bw_m, bh_m, b_mod_mm = render_qr_sticker(
            slot.expected_box,
            f"BOX {slot.expected_box}",
            BOX_QR_SYMBOL_MM,
            quiet_modules=QR_QUIET_MODULES,
            caption_h_mm=BOX_QR_CAPTION_MM,
            px_per_mm=px_per_mm,
        )
        box_fname = f"box_{slot.cell}_{slot.expected_box}_qr.png"
        box_path = tex_dir / box_fname
        _imwrite_unicode(box_path, box_img)

        if zxingcpp is not None:
            for expected_val, img_bgr, pth in (
                (slot.cell, cell_img, cell_path),
                (slot.expected_box, box_img, box_path),
            ):
                gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
                hits = [
                    (r.text, r.format)
                    for r in zxingcpp.read_barcodes(gray, formats=zxingcpp.BarcodeFormat.QRCode)
                    if r.valid
                ]
                if not any(txt == expected_val for txt, _ in hits):
                    raise RuntimeError(
                        f"QR-текстура {pth} не декодируется: ждали {expected_val!r}, получили {hits}"
                    )

        cell_entry = {
            "value": slot.cell,
            "symbology": "QR",
            "kind": "cell",
            "side": slot.side,
            "side_label": slot.side_label,
            "cell": slot.cell,
            "expected_box": slot.expected_box,
            "section": slot.section,
            "column": slot.section,
            "line": slot.line,
            "shelf": slot.shelf,
            "shelf_height_m": slot.shelf_height_m,
            "position": slot.position,
            "size": f"qr_{int(CELL_QR_SYMBOL_MM)}mm",
            "module_mm": round(c_mod_mm, 3),
            "width_m": round(cw_m, 5),
            "height_m": round(ch_m, 5),
            "x_local_m": slot.cell_xyz_local[0],
            "y_local_m": slot.cell_xyz_local[1],
            "z_local_m": slot.cell_xyz_local[2],
            "x_world_m": slot.cell_xyz_world[0],
            "y_world_m": slot.cell_xyz_world[1],
            "z_world_m": slot.cell_xyz_world[2],
            "texture": cell_fname,
            "rel_path": _rel(cell_path),
        }
        box_entry = {
            "value": slot.expected_box,
            "symbology": "QR",
            "kind": "box",
            "side": slot.side,
            "side_label": slot.side_label,
            "cell": slot.cell,
            "expected_box": slot.expected_box,
            "section": slot.section,
            "column": slot.section,
            "line": slot.line,
            "shelf": slot.shelf,
            "shelf_height_m": slot.shelf_height_m,
            "position": slot.position,
            "size": f"qr_{int(BOX_QR_SYMBOL_MM)}mm",
            "module_mm": round(b_mod_mm, 3),
            "width_m": round(bw_m, 5),
            "height_m": round(bh_m, 5),
            "x_local_m": slot.box_xyz_local[0],
            "y_local_m": slot.box_xyz_local[1],
            "z_local_m": slot.box_xyz_local[2],
            "x_world_m": slot.box_xyz_world[0],
            "y_world_m": slot.box_xyz_world[1],
            "z_world_m": slot.box_xyz_world[2],
            "texture": box_fname,
            "rel_path": _rel(box_path),
        }
        shelf_items.append(cell_entry)
        shelf_items.append(box_entry)

        pair_items.append(
            {
                "side": slot.side,
                "side_label": slot.side_label,
                "cell": slot.cell,
                "expected_box": slot.expected_box,
                "section": slot.section,
                "line": slot.line,
                "shelf": slot.shelf,
                "shelf_height_m": slot.shelf_height_m,
                "position": slot.position,
                "cell_pos_world": list(slot.cell_xyz_world),
                "box_pos_world": list(slot.box_xyz_world),
                "cell_texture": cell_fname,
                "box_texture": box_fname,
            }
        )

        for entry, sym_mm in ((cell_entry, CELL_QR_SYMBOL_MM), (box_entry, BOX_QR_SYMBOL_MM)):
            csv_rows.append(
                {
                    "value": entry["value"],
                    "symbology": "QR",
                    "purpose": "shelf",
                    "side": slot.side,
                    "column": slot.section,
                    "shelf": slot.shelf,
                    "shelf_height_m": slot.shelf_height_m,
                    "position": slot.position,
                    "size": entry["size"],
                    "kind": entry["kind"],
                    "cell": slot.cell,
                    "expected_box": slot.expected_box,
                    "section": slot.section,
                    "line": slot.line,
                    "x_m": entry["x_world_m"],
                    "y_m": entry["y_world_m"],
                    "z_m": entry["z_world_m"],
                    "module_mm": entry["module_mm"],
                    "symbol_w_mm": round(sym_mm, 1),
                    "symbol_h_mm": round(sym_mm, 1),
                    "pdf": "",
                    "page": "",
                }
            )

    ladder_manifest: list[dict[str, Any]] = []
    ladder_csv_rows: list[dict[str, Any]] = []
    if with_ladder and (PRINT_DIR / "sheets.yaml").exists():
        cfg = yaml.safe_load((PRINT_DIR / "sheets.yaml").read_text(encoding="utf-8"))
        ladder_manifest, ladder_csv_rows = _generate_ladder_textures(
            cfg, print_out, stand_tex_dir, px_per_mm=12.0
        )

    csv_fields = [
        "value",
        "symbology",
        "purpose",
        "side",
        "column",
        "shelf",
        "shelf_height_m",
        "position",
        "size",
        "kind",
        "cell",
        "expected_box",
        "section",
        "line",
        "x_m",
        "y_m",
        "z_m",
        "module_mm",
        "symbol_w_mm",
        "symbol_h_mm",
        "pdf",
        "page",
    ]
    exp_csv_path = print_out / "expected_codes.csv"
    with exp_csv_path.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=csv_fields)
        w.writeheader()
        for row in ladder_csv_rows:
            w.writerow(row)
        for row in csv_rows:
            w.writerow(row)

    aruco_path = aruco_tex_dir / f"aruco_id{ARUCO_ID}.png"
    generate_aruco_pad_texture(aruco_path)

    floor_path = world_tex_dir / "floor_tiles.png"
    generate_floor_texture(floor_path)

    manifest: dict[str, Any] = {
        "px_per_mm": px_per_mm,
        "expected_codes_csv": _rel(exp_csv_path),
        "grid_scheme": {
            "description": (
                "Двухсторонний коридор вдоль X (y=0): Левый стеллаж (L, y=+1.58 м) и Правый стеллаж "
                "(R, y=-1.58 м). На каждой стороне 3 секции × 2 линии × 4 яруса (0.5/1.0/1.5/2.0 м) = "
                "24 паллетоместа (всего 48 паллетомест, 96 QR-кодов: ячейки LA1..LF4 и RA1..RF4 + "
                "коробки LA..LX и RA..RX; 0 Code128)."
            ),
            "layout": "corridor_dual_sided",
            "sides": ["L", "R"],
            "sections_per_side": 3,
            "lines": ["LA", "LB", "LC", "LD", "LE", "LF", "RA", "RB", "RC", "RD", "RE", "RF"],
            "shelves_m": list(SHELVES_M),
            "cell_pattern": r"^[A-Z]{1,2}\d+$",
            "box_pattern": r"^[A-Z]{1,2}$",
            "rack_front_y_m": RACK_FRONT_Y_M,
            "bay_width_m": BAY_WIDTH_M,
            "aisle_x_span_m": [-2.40, +2.40],
        },
        "pairs": pair_items,
        "shelf": shelf_items,
        "ladder": ladder_manifest,
        "aruco_pad": {
            "dictionary": ARUCO_DICT_NAME,
            "marker_id": ARUCO_ID,
            "marker_size_m": ARUCO_MARKER_SIZE_M,
            "pad_size_m": ARUCO_PAD_SIZE_M,
            "world_pose": list(ARUCO_PAD_WORLD_POSE),
            "texture": aruco_path.name,
            "rel_path": _rel(aruco_path),
        },
        "floor_texture": _rel(floor_path),
    }

    manifest_path = sim_dir / "assets" / "labels_manifest.json"
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    return manifest


def main(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--px-per-mm", type=float, default=10.0)
    ap.add_argument("--no-verify", action="store_true")
    ap.add_argument("--no-ladder", action="store_true")
    args = ap.parse_args(argv)

    manifest = generate_all(
        px_per_mm=args.px_per_mm,
        verify_decode=not args.no_verify,
        with_ladder=not args.no_ladder,
    )
    print(
        f"OK: pairs={len(manifest['pairs'])} (L+R), shelf_qr={len(manifest['shelf'])} (0 Code128), "
        f"ladder={len(manifest['ladder'])}, aruco={manifest['aruco_pad']['texture']}, "
        f"manifest=labels_manifest.json"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
