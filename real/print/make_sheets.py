#!/usr/bin/env python3
"""Листы со штрихкодами для печати + expected_codes.csv (Э0.1, real/BARCODE_FIELD.md).

Два PDF:
  ladder.pdf — «лесенка» размеров QR и Code128 для замера дальности на стенде (Э0.4);
  shelf.pdf  — коды для стеллажа: на каждой позиции QR и Code128 с одной строкой CCPPNN.
expected_codes.csv — что напечатано, на какой странице и где висит (его читает make_report.py).

Один код — одна страница, по центру, с белым полем, подписью и метками реза. Внизу каждой
страницы линейка 10 см: если после печати она не 10 см — принтер масштабировал, перепечатать.

Запуск на ноутбуке:  py -3 real/print/make_sheets.py
Параметры — real/print/sheets.yaml.
"""

from __future__ import annotations

import argparse
import csv
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import segno
import yaml
from reportlab.graphics.barcode.code128 import Code128
from reportlab.lib.pagesizes import A3, A4, landscape, portrait
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas

HERE = Path(__file__).resolve().parent
PAPERS = {"A4": A4, "A3": A3}
CSV_FIELDS = [
    "value",
    "symbology",
    "purpose",
    "column",
    "shelf",
    "shelf_height_m",
    "position",
    "size",
    "module_mm",
    "symbol_w_mm",
    "symbol_h_mm",
    "pdf",
    "page",
]
# Шрифт с кириллицей: Windows, затем Linux.
FONT_CANDIDATES = [
    ("C:/Windows/Fonts/arial.ttf", "C:/Windows/Fonts/arialbd.ttf"),
    (
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    ),
]
FONT, FONT_BOLD = "Sheet", "Sheet-Bold"


@dataclass(frozen=True)
class Code:
    value: str
    symbology: str  # "QR" | "Code128"
    purpose: str  # "ladder" | "shelf"
    column: int
    shelf: int | None
    shelf_height_m: float | None
    position: int | None
    size: str  # "qr_120mm" | "c128_1.5mm"
    module_mm: float
    symbol_w_mm: float
    symbol_h_mm: float
    quiet_mm: float

    def info(self) -> str:
        if self.symbology == "QR":
            kind = f"QR {self.symbol_w_mm:g} мм (модуль {self.module_mm:.1f} мм)"
        else:
            kind = f"Code128 модуль {self.module_mm:g} мм ({self.symbol_w_mm:.0f} мм)"
        if self.purpose == "ladder":
            return f"стенд · {kind}"
        return (
            f"колонка {self.column:02d} · полка {self.shelf} ({self.shelf_height_m:g} м) · "
            f"позиция {self.position} · {kind}"
        )

    def where(self) -> str:
        if self.purpose == "ladder":
            return "стенд"
        return (
            f"кол. {self.column:02d}, полка {self.shelf} ({self.shelf_height_m:g} м), "
            f"поз. {self.position}"
        )


def register_fonts() -> None:
    for regular, bold in FONT_CANDIDATES:
        if Path(regular).exists() and Path(bold).exists():
            pdfmetrics.registerFont(TTFont(FONT, regular))
            pdfmetrics.registerFont(TTFont(FONT_BOLD, bold))
            return
    raise SystemExit("Не найден шрифт с кириллицей (Arial или DejaVu Sans).")


def make_value(column: int, shelf: int, position: int) -> str:
    for name, n in (("колонка", column), ("полка", shelf), ("позиция", position)):
        if not 0 <= n <= 99:
            raise SystemExit(f"{name} {n} не влезает в две цифры CCPPNN")
    return f"{column:02d}{shelf:02d}{position:02d}"


def qr_matrix(value: str, cfg: dict[str, Any]) -> tuple[tuple[int, ...], ...]:
    return segno.make(
        value, error=cfg["qr"]["error"], micro=False, boost_error=False
    ).matrix


def qr_code(value: str, side_mm: float, cfg: dict[str, Any], **where: Any) -> Code:
    module = side_mm / len(qr_matrix(value, cfg))
    return Code(
        value=value,
        symbology="QR",
        size=f"qr_{side_mm:g}mm",
        module_mm=round(module, 3),
        symbol_w_mm=side_mm,
        symbol_h_mm=side_mm,
        quiet_mm=cfg["qr"]["quiet_modules"] * module,
        **where,
    )


def c128_code(value: str, module_mm: float, cfg: dict[str, Any], **where: Any) -> Code:
    modules = Code128(value, barWidth=1, quiet=0, humanReadable=0).width
    return Code(
        value=value,
        symbology="Code128",
        size=f"c128_{module_mm:g}mm",
        module_mm=module_mm,
        symbol_w_mm=round(modules * module_mm, 2),
        symbol_h_mm=cfg["code128"]["bar_height_per_module"] * module_mm,
        quiet_mm=cfg["code128"]["quiet_modules"] * module_mm,
        **where,
    )


def ladder_codes(cfg: dict[str, Any]) -> list[Code]:
    lad = cfg["ladder"]
    where = {
        "purpose": "ladder",
        "column": lad["column"],
        "shelf": None,
        "shelf_height_m": None,
        "position": None,
    }
    codes: list[Code] = []
    size_no = 0
    for side in lad["qr_mm"]:
        size_no += 1
        codes.append(qr_code(make_value(lad["column"], size_no, 1), side, cfg, **where))
    for module in lad["code128_module_mm"]:
        size_no += 1
        codes.append(
            c128_code(make_value(lad["column"], size_no, 1), module, cfg, **where)
        )
    return codes


def shelf_codes(cfg: dict[str, Any]) -> list[Code]:
    sh = cfg["shelf"]
    if cfg["ladder"]["column"] in sh["columns"]:
        raise SystemExit(
            f"Колонка {cfg['ladder']['column']} занята под стенд (ladder.column)"
        )
    codes: list[Code] = []
    for column in sh["columns"]:
        for shelf, height in enumerate(sh["shelves_m"], start=1):
            for position in range(1, sh["positions_per_shelf"] + 1):
                value = make_value(column, shelf, position)
                where = {
                    "purpose": "shelf",
                    "column": column,
                    "shelf": shelf,
                    "shelf_height_m": height,
                    "position": position,
                }
                codes.append(qr_code(value, sh["qr_mm"], cfg, **where))
                codes.append(c128_code(value, sh["code128_module_mm"], cfg, **where))
    return codes


def trim_size(code: Code, cfg: dict[str, Any]) -> tuple[float, float]:
    """Размер вырезаемого листка: символ + белое поле + полоса подписи, мм."""
    w = code.symbol_w_mm + 2 * code.quiet_mm
    h = code.symbol_h_mm + 2 * code.quiet_mm + cfg["layout"]["caption_h_mm"]
    return w, h


def page_for(code: Code, cfg: dict[str, Any]) -> tuple[float, float]:
    """Портрет, если влезает, иначе альбом. Размер страницы в мм."""
    lay = cfg["layout"]
    w, h = trim_size(code, cfg)
    paper = PAPERS[cfg["paper"]]
    for orient in (portrait, landscape):
        pw, ph = (d / mm for d in orient(paper))
        if w <= pw and h <= ph - lay["footer_h_mm"] - lay["page_margin_mm"]:
            return pw, ph
    raise SystemExit(f"{code.size} ({w:.0f}×{h:.0f} мм) не влезает на {cfg['paper']}")


def draw_qr(c: Canvas, code: Code, x: float, y: float, cfg: dict[str, Any]) -> None:
    """Модули QR прямоугольниками; соседние тёмные модули строки — одним прямоугольником."""
    matrix = qr_matrix(code.value, cfg)
    n = len(matrix)
    m = code.symbol_w_mm / n * mm
    for row, bits in enumerate(matrix):
        bottom = y + (n - row - 1) * m
        col = 0
        while col < n:
            if bits[col]:
                start = col
                while col < n and bits[col]:
                    col += 1
                c.rect(x + start * m, bottom, (col - start) * m, m, stroke=0, fill=1)
            else:
                col += 1


def draw_code128(c: Canvas, code: Code, x: float, y: float) -> None:
    Code128(
        code.value,
        barWidth=code.module_mm * mm,
        barHeight=code.symbol_h_mm * mm,
        quiet=0,
        humanReadable=0,
    ).drawOn(c, x, y)


def draw_crop_marks(
    c: Canvas,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    pw: float,
    ph: float,
    cfg: dict[str, Any],
) -> None:
    """Уголки снаружи листка. Где до края страницы места нет — рез по краю страницы."""
    length, gap = cfg["layout"]["crop_mark_mm"] * mm, cfg["layout"]["crop_gap_mm"] * mm
    room = length + gap
    c.setStrokeGray(0.55)
    c.setLineWidth(0.3)
    for x, sx in ((x0, -1), (x1, 1)):
        for y, sy in ((y0, -1), (y1, 1)):
            if (
                x if sx < 0 else pw - x
            ) >= room:  # горизонтальная метка, продолжает линию y
                c.line(x + sx * gap, y, x + sx * room, y)
            if (
                y if sy < 0 else ph - y
            ) >= room:  # вертикальная метка, продолжает линию x
                c.line(x, y + sy * gap, x, y + sy * room)
    c.setStrokeGray(0)


def draw_footer(c: Canvas, pw: float, label: str, cfg: dict[str, Any]) -> None:
    lay = cfg["layout"]
    x0 = lay["page_margin_mm"] * mm
    y0 = lay["page_margin_mm"] * mm
    c.setLineWidth(0.4)
    c.line(x0, y0, x0 + lay["ruler_mm"] * mm, y0)
    c.setFont(FONT, 6)
    for i in range(lay["ruler_mm"] + 1):
        tick = 4 if i % 10 == 0 else 2.5 if i % 5 == 0 else 1.5
        c.line(x0 + i * mm, y0, x0 + i * mm, y0 + tick * mm)
        if i % 10 == 0:
            c.drawCentredString(x0 + i * mm, y0 + 5 * mm, str(i // 10))
    c.setFont(FONT, 7.5)
    c.drawString(
        x0,
        y0 + 9 * mm,
        f"Масштаб 100 %: линейка должна быть ровно {lay['ruler_mm'] // 10} см. "
        "Матовая бумага, без ламинации. Резать по уголкам, клеить по всем 4 краям.",
    )
    c.drawRightString(pw - x0, y0 + 1 * mm, label)


def draw_code_page(c: Canvas, code: Code, label: str, cfg: dict[str, Any]) -> None:
    lay = cfg["layout"]
    pw, ph = page_for(code, cfg)
    c.setPageSize((pw * mm, ph * mm))
    tw, th = trim_size(code, cfg)
    area_bottom, area_top = lay["footer_h_mm"], ph - lay["page_margin_mm"]
    x0 = (pw - tw) / 2
    y0 = area_bottom + (area_top - area_bottom - th) / 2
    draw_crop_marks(
        c, x0 * mm, y0 * mm, (x0 + tw) * mm, (y0 + th) * mm, pw * mm, ph * mm, cfg
    )

    sx = (x0 + code.quiet_mm) * mm
    sy = (y0 + lay["caption_h_mm"] + code.quiet_mm) * mm
    c.setFillGray(0)
    if code.symbology == "QR":
        draw_qr(c, code, sx, sy, cfg)
    else:
        draw_code128(c, code, sx, sy)

    cx = pw / 2 * mm
    c.setFont(FONT_BOLD, lay["caption_value_pt"])
    c.drawCentredString(cx, (y0 + lay["caption_h_mm"] * 0.42) * mm, code.value)
    c.setFont(FONT, lay["caption_info_pt"])
    c.drawCentredString(cx, (y0 + lay["caption_h_mm"] * 0.08) * mm, code.info())
    draw_footer(c, pw * mm, label, cfg)
    c.showPage()


def draw_index_page(
    c: Canvas,
    title: str,
    notes: list[str],
    codes: list[Code],
    pages: list[int],
    label: str,
    cfg: dict[str, Any],
) -> None:
    pw, ph = (d / mm for d in portrait(PAPERS[cfg["paper"]]))
    c.setPageSize((pw * mm, ph * mm))
    x = (cfg["layout"]["page_margin_mm"] + 5) * mm
    y = (ph - 25) * mm
    c.setFont(FONT_BOLD, 16)
    c.drawString(x, y, title)
    y -= 9 * mm
    c.setFont(FONT, 9.5)
    for note in notes:
        c.drawString(x, y, note)
        y -= 5 * mm
    y -= 4 * mm
    cols_mm = [0, 14, 36, 62, 92]
    c.setFont(FONT_BOLD, 9.5)
    for dx, head in zip(cols_mm, ["стр.", "значение", "тип", "размер", "где"]):
        c.drawString(x + dx * mm, y, head)
    y -= 2 * mm
    c.line(x, y, (pw - 15) * mm, y)
    y -= 5 * mm
    c.setFont(FONT, 9.5)
    for code, page in zip(codes, pages):
        size = (
            f"{code.symbol_w_mm:g} мм"
            if code.symbology == "QR"
            else f"модуль {code.module_mm:g} мм"
        )
        for dx, text in zip(
            cols_mm, [str(page), code.value, code.symbology, size, code.where()]
        ):
            c.drawString(x + dx * mm, y, text)
        y -= 5.2 * mm
        if y < 30 * mm:
            raise SystemExit(
                "Оглавление не влезает на страницу — уменьшите число кодов"
            )
    draw_footer(c, pw * mm, label, cfg)
    c.showPage()


def write_pdf(
    path: Path, title: str, notes: list[str], codes: list[Code], cfg: dict[str, Any]
) -> list[dict[str, Any]]:
    """Первая страница — оглавление, дальше по коду на страницу. Возвращает строки CSV."""
    total = len(codes) + 1
    pages = list(range(2, total + 1))
    c = Canvas(str(path), invariant=1)
    c.setTitle(title)
    draw_index_page(c, title, notes, codes, pages, f"{path.name} · стр. 1/{total}", cfg)
    rows = []
    for code, page in zip(codes, pages):
        draw_code_page(c, code, f"{path.name} · стр. {page}/{total}", cfg)
        row = asdict(code)
        row.pop("quiet_mm")
        rows.append({**row, "pdf": path.name, "page": page})
    c.save()
    return rows


def main(argv: list[str] | None = None) -> None:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--config", type=Path, default=HERE / "sheets.yaml")
    ap.add_argument("--out", type=Path, default=HERE / "out")
    args = ap.parse_args(argv)
    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    register_fonts()
    args.out.mkdir(parents=True, exist_ok=True)

    heights = ", ".join(f"{h:g}" for h in cfg["shelf"]["shelves_m"])
    ladder = ladder_codes(cfg)
    shelf = shelf_codes(cfg)
    rows = write_pdf(
        args.out / "ladder.pdf",
        "Лесенка размеров для стенда (Э0.4)",
        [
            "Каждый размер — отдельный листок. Значения 99PP01 на стеллаж не вешать.",
            "Замер: аппарат в руках, 1.0 / 1.5 / 2.0 м от листка, для каждого размера",
            "записать, читается ли и как быстро. Итог — какой формат и размер вешать на стеллаж.",
        ],
        ladder,
        cfg,
    )
    rows += write_pdf(
        args.out / "shelf.pdf",
        "Стеллаж: что куда вешать",
        [
            f"Значение CCPPNN: колонка, полка, позиция. Полки на {heights} м.",
            "На каждой позиции QR и Code128 с одним значением висят рядом.",
            "Передняя кромка полки, лицом к стороне полёта. Солнце — за спиной у аппарата.",
        ],
        shelf,
        cfg,
    )

    seen: set[tuple[str, str]] = set()
    for row in rows:
        key = (row["value"], row["symbology"])
        if key in seen:
            raise SystemExit(f"Повтор {key}")
        seen.add(key)

    with (args.out / "expected_codes.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: "" if row[k] is None else row[k] for k in CSV_FIELDS})

    print(
        f"ladder.pdf: {len(ladder)} кодов, shelf.pdf: {len(shelf)} кодов → {args.out}"
    )


if __name__ == "__main__":
    main()
