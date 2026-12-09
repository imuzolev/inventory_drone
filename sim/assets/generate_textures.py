#!/usr/bin/env python3
"""Генератор текстур этикеток и пола для 3D-симуляции Gazebo (Этапы S1–S2).

Использует реальный `real/print/make_sheets.py` и `real/print/sheets.yaml`:
  1. Генерирует `shelf.pdf`, `ladder.pdf` и `expected_codes.csv` в `sim/assets/print_out/`.
  2. Рендерит каждую страницу этикеток через `pypdfium2` в высоком разрешении (по умолчанию 12 px/мм)
     и обрезает строго по линиям реза `trim_size(code, cfg)` — физический масштаб 1:1 в метрах.
  3. Сохраняет PNG в:
       - `sim/models/warehouse_rack/textures/` (этикетки стеллажа)
       - `sim/models/calibration_stand/textures/` (лесенка размеров Э0.4)
       - `sim/worlds/textures/floor_tiles.png` (контрастный пол для визуального ориентирования и MTF-01)
  4. Пишет `sim/assets/labels_manifest.json` с точными размерами каждой этикетки в метрах.

Запуск на Windows (где установлены reportlab, segno, pypdfium2):
    py -3 sim/assets/generate_textures.py
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pypdfium2 as pdfium
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
PRINT_DIR = REPO_ROOT / "real" / "print"
SIM_DIR = REPO_ROOT / "sim"

sys.path.insert(0, str(PRINT_DIR))
import make_sheets  # noqa: E402


def _imwrite_unicode(path: Path, img: np.ndarray) -> None:
    """Сохранить PNG по пути с возможной кириллицей (ERR-P-001)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    ok, buf = cv2.imencode(".png", img)
    if not ok:
        raise RuntimeError(f"cv2.imencode failed for {path}")
    buf.tofile(str(path))


def _render_trimmed_page(
    pdf: pdfium.PdfDocument,
    page_idx_0: int,
    code: make_sheets.Code,
    cfg: dict[str, Any],
    px_per_mm: float,
) -> tuple[np.ndarray, float, float]:
    """Отрендерить страницу PDF и обрезать строго по рамке реза `trim_size(code, cfg)`."""
    lay = cfg["layout"]
    pw_mm, ph_mm = make_sheets.page_for(code, cfg)
    tw_mm, th_mm = make_sheets.trim_size(code, cfg)
    area_bottom_mm = float(lay["footer_h_mm"])
    area_top_mm = ph_mm - float(lay["page_margin_mm"])
    x0_mm = (pw_mm - tw_mm) / 2.0
    y0_mm = area_bottom_mm + (area_top_mm - area_bottom_mm - th_mm) / 2.0

    # pypdfium2 scale: 1.0 = 72 pt/inch = 72 / 25.4 px/mm
    scale = px_per_mm * 25.4 / 72.0
    page = pdf[page_idx_0]
    try:
        pil_img = page.render(scale=scale).to_pil()
    finally:
        page.close()
    rgb = np.asarray(pil_img)
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    h_px, w_px = bgr.shape[:2]

    # Пересчёт PDF-координат (origin bottom-left) в пиксели изображения (origin top-left).
    sx = w_px / pw_mm
    sy = h_px / ph_mm
    left = max(0, int(round(x0_mm * sx)))
    right = min(w_px, int(round((x0_mm + tw_mm) * sx)))
    top = max(0, int(round((ph_mm - (y0_mm + th_mm)) * sy)))
    bottom = min(h_px, int(round((ph_mm - y0_mm) * sy)))
    crop = bgr[top:bottom, left:right].copy()
    return crop, tw_mm / 1000.0, th_mm / 1000.0


def generate_floor_texture(out_path: Path, size_px: int = 1024) -> None:
    """Сгенерировать контрастную плитку складского пола для визуализации и оптического потока."""
    rng = np.random.default_rng(42)
    base = np.full((size_px, size_px, 3), 182, dtype=np.int16)

    # Мелкозернистая бетонная текстура (высокочастотный контраст для MTF-01 optical flow).
    fine = rng.normal(0.0, 14.0, (size_px, size_px, 1))
    coarse = cv2.resize(
        rng.normal(0.0, 18.0, (size_px // 8, size_px // 8, 1)).astype(np.float32),
        (size_px, size_px),
        interpolation=cv2.INTER_CUBIC,
    )[..., None]
    img = np.clip(base + fine + coarse, 65, 240).astype(np.uint8)

    # Плиточная сетка 4×4 внутри тайла (2 м × 2 м -> плитка 0.5 м × 0.5 м).
    step = size_px // 4
    for i in range(0, size_px, step):
        cv2.line(img, (i, 0), (i, size_px - 1), (95, 95, 95), 4)
        cv2.line(img, (0, i), (size_px - 1, i), (95, 95, 95), 4)
        # Мелкие контрастные маркеры на стыках для оптического потока.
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


def main(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--config", type=Path, default=PRINT_DIR / "sheets.yaml")
    ap.add_argument("--px-per-mm", type=float, default=12.0)
    ap.add_argument("--verify-decode", action="store_true", default=True)
    args = ap.parse_args(argv)

    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    print_out = SIM_DIR / "assets" / "print_out"
    print_out.mkdir(parents=True, exist_ok=True)

    # 1. Вызываем реальный make_sheets.py (генерирует ladder.pdf, shelf.pdf, expected_codes.csv).
    make_sheets.main(["--config", str(args.config), "--out", str(print_out)])

    ladder_list = make_sheets.ladder_codes(cfg)
    shelf_list = make_sheets.shelf_codes(cfg)

    rack_tex_dir = SIM_DIR / "models" / "warehouse_rack" / "textures"
    stand_tex_dir = SIM_DIR / "models" / "calibration_stand" / "textures"
    world_tex_dir = SIM_DIR / "worlds" / "textures"
    rack_tex_dir.mkdir(parents=True, exist_ok=True)
    stand_tex_dir.mkdir(parents=True, exist_ok=True)
    world_tex_dir.mkdir(parents=True, exist_ok=True)

    manifest: dict[str, Any] = {
        "px_per_mm": args.px_per_mm,
        "expected_codes_csv": str((print_out / "expected_codes.csv").relative_to(REPO_ROOT).as_posix()),
        "shelf": [],
        "ladder": [],
    }

    zxingcpp = None
    if args.verify_decode:
        import zxingcpp as _zx

        zxingcpp = _zx

    def _process(pdf_path: Path, codes: list[make_sheets.Code], dst_dir: Path, key: str) -> None:
        pdf = pdfium.PdfDocument(str(pdf_path))
        try:
            for idx, code in enumerate(codes):
                # Стр. 1 (индекс 0) — оглавление, коды начинаются со стр. 2 (индекс 1).
                page_idx = idx + 1
                crop, w_m, h_m = _render_trimmed_page(pdf, page_idx, code, cfg, args.px_per_mm)
                sym_tag = "qr" if code.symbology == "QR" else "c128"
                if key == "shelf":
                    fname = f"shelf_c{code.column:02d}_s{code.shelf}_p{code.position}_{sym_tag}.png"
                else:
                    fname = f"ladder_{code.value}_{code.size}.png"
                out_png = dst_dir / fname
                _imwrite_unicode(out_png, crop)

                if zxingcpp is not None:
                    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
                    found = [r.text for r in zxingcpp.read_barcodes(gray) if r.valid]
                    if code.value not in found:
                        raise RuntimeError(
                            f"Сгенерированная текстура {out_png} не декодируется: ждали {code.value}, получили {found}"
                        )

                manifest[key].append(
                    {
                        "value": code.value,
                        "symbology": code.symbology,
                        "column": code.column,
                        "shelf": code.shelf,
                        "shelf_height_m": code.shelf_height_m,
                        "position": code.position,
                        "size": code.size,
                        "module_mm": code.module_mm,
                        "width_m": round(w_m, 5),
                        "height_m": round(h_m, 5),
                        "texture": out_png.name,
                        "rel_path": out_png.relative_to(REPO_ROOT).as_posix(),
                    }
                )
        finally:
            pdf.close()

    _process(print_out / "shelf.pdf", shelf_list, rack_tex_dir, "shelf")
    _process(print_out / "ladder.pdf", ladder_list, stand_tex_dir, "ladder")

    floor_path = world_tex_dir / "floor_tiles.png"
    generate_floor_texture(floor_path)
    manifest["floor_texture"] = floor_path.relative_to(REPO_ROOT).as_posix()

    # Проверка согласованности expected_codes.csv
    with (print_out / "expected_codes.csv").open(encoding="utf-8") as f:
        csv_count = sum(1 for _ in csv.DictReader(f))
    if csv_count != len(shelf_list) + len(ladder_list):
        raise RuntimeError(f"Ожидалось {len(shelf_list) + len(ladder_list)} строк в CSV, получено {csv_count}")

    manifest_path = SIM_DIR / "assets" / "labels_manifest.json"
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    print(
        f"OK: shelf={len(manifest['shelf'])} PNG, ladder={len(manifest['ladder'])} PNG, "
        f"floor={floor_path.name}, manifest={manifest_path.name}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
