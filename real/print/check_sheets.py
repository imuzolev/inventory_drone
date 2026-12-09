#!/usr/bin/env python3
"""Проверка листов из make_sheets.py декодированием (тот же zxing-cpp, что будет на борту).

1. «Печать»: каждая страница рендерится с render_px_per_mm — на ней должен читаться ровно
   тот код, что записан в expected_codes.csv, и никакой другой. Иначе выход с кодом 1.
2. «Камера»: страница уменьшается до px/мм камеры DV20 на каждой дистанции (1080p, 52°)
   и чуть размывается. Это прогноз для замера Э0.4 без вибрации, движения и бликов —
   он отсекает заведомо мелкие размеры, но не заменяет стенд.

Запуск:  py -3 real/print/check_sheets.py
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any

import pypdfium2 as pdfium
import yaml
import zxingcpp
from PIL import Image, ImageFilter

HERE = Path(__file__).resolve().parent
FORMATS = {
    "QR": zxingcpp.BarcodeFormat.QRCode,
    "Code128": zxingcpp.BarcodeFormat.Code128,
}
NAMES = {v: k for k, v in FORMATS.items()}
MM_PER_PT = 25.4 / 72


def decode(img: Image.Image) -> set[tuple[str, str]]:
    found = zxingcpp.read_barcodes(img, formats=tuple(FORMATS.values()))
    return {(r.text, NAMES.get(r.format, str(r.format))) for r in found}


def camera_px_per_mm(distance_m: float, chk: dict[str, Any]) -> float:
    view_mm = 2 * distance_m * 1000 * math.tan(math.radians(chk["hfov_deg"] / 2))
    return chk["image_width_px"] / view_mm


def main(argv: list[str] | None = None) -> None:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--config", type=Path, default=HERE / "sheets.yaml")
    ap.add_argument("--out", type=Path, default=HERE / "out")
    args = ap.parse_args(argv)
    chk = yaml.safe_load(args.config.read_text(encoding="utf-8"))["check"]

    by_page: dict[tuple[str, int], list[dict[str, str]]] = defaultdict(list)
    with (args.out / "expected_codes.csv").open(encoding="utf-8") as f:
        for row in csv.DictReader(f):
            by_page[(row["pdf"], int(row["page"]))].append(row)

    distances = chk["distances_m"]
    scales = {d: camera_px_per_mm(d, chk) for d in distances}
    print("px/мм камеры: " + ", ".join(f"{d:g} м → {s:.2f}" for d, s in scales.items()))
    print(
        f"{'значение':<9}{'тип':<9}{'размер':<12}{'печать':<8}"
        + "".join(f"{d:g} м".ljust(8) for d in distances)
    )

    failed = 0
    for pdf_name in sorted({p for p, _ in by_page}):
        pdf = pdfium.PdfDocument(str(args.out / pdf_name))
        try:
            for page_no in range(1, len(pdf) + 1):
                expected = {
                    (r["value"], r["symbology"])
                    for r in by_page.get((pdf_name, page_no), [])
                }
                page = pdf[page_no - 1]
                scale = chk["render_px_per_mm"] * MM_PER_PT
                full = page.render(scale=scale, grayscale=True).to_pil().convert("L")
                got = decode(full)
                ok = got == expected
                if not ok:
                    failed += 1
                    print(
                        f"!! {pdf_name} стр. {page_no}: ждали {sorted(expected)}, прочитали {sorted(got)}"
                    )
                if not expected:
                    continue  # оглавление: кодов быть не должно
                cells = []
                for d in distances:
                    k = scales[d] / chk["render_px_per_mm"]
                    small = full.resize(
                        (max(1, round(full.width * k)), max(1, round(full.height * k))),
                        Image.Resampling.BOX,
                    )
                    small = small.filter(ImageFilter.GaussianBlur(chk["blur_px"]))
                    cells.append("да" if decode(small) >= expected else "нет")
                for r in by_page[(pdf_name, page_no)]:
                    print(
                        f"{r['value']:<9}{r['symbology']:<9}{r['size']:<12}"
                        f"{'да' if ok else 'НЕТ':<8}" + "".join(c.ljust(8) for c in cells)
                    )
        finally:
            pdf.close()
    if failed:
        raise SystemExit(f"{failed} стр. не прошли проверку печати")
    print("Печать: все страницы читаются, лишних кодов нет.")


if __name__ == "__main__":
    main()
