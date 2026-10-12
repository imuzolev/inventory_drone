#!/usr/bin/env python3
"""Отчёт прохода (Э0.6): CSV читалки + expected_codes.csv → inventory_<stamp>.xlsx.

Листы (real/BARCODE_FIELD.md, «Таблица»):
  «Сводка»     — сколько кодов ожидалось и найдено: всего, по типу (QR / Code128 — их и
                 сравниваем), по полкам; чужие коды; критерий успеха ≥80% в отдельной ячейке.
  «Все чтения» — все строки CSV как есть + файл + «в списке» (есть ли код в сверке).
  «Сверка»     — каждый ожидаемый код: найден / нет, сколько кадров его видели.
Все итоги — формулы Excel по листам «Все чтения» и «Сверка»: правка данных пересчитывает
отчёт. Значения кодов — текст (ведущие нули: 010101).

Запуск на ноутбуке (после полёта CSV забирается с борта):
  py -3 real/report/make_report.py scan_20261012_154451.csv --expected real/print/out/expected_codes.csv
  py -3 real/report/make_report.py scan_*.csv --expected ... --purpose ladder   # лесенка Э0.4
Зависимость: openpyxl (py -3 -m pip install openpyxl).
"""

from __future__ import annotations

import argparse
import csv
import glob
import re
import sys
from dataclasses import dataclass
from pathlib import Path

from openpyxl import Workbook
from openpyxl.comments import Comment
from openpyxl.styles import Alignment, Font, PatternFill
from openpyxl.utils import get_column_letter
from openpyxl.worksheet.worksheet import Worksheet

# Колонки CSV читалки, без которых сверка невозможна (схема — scan_log.COLUMNS).
SCAN_REQUIRED = ("time_utc", "value", "symbology", "reads", "frame", "valid")
EXPECTED_REQUIRED = (
    "value", "symbology", "purpose", "column", "shelf", "shelf_height_m", "position", "size",
)
SUCCESS_SHARE = 0.80  # критерий успеха прохода, real/BARCODE_FIELD.md: «≥80% за один проход»
FONT = "Arial"
HEADER_FILL = PatternFill("solid", start_color="DDE4EE")
INPUT_FILL = PatternFill("solid", start_color="FFFF00")


class ReportError(ValueError):
    """Входные файлы не годятся для отчёта."""


@dataclass(frozen=True)
class ScanRow:
    file: str
    fields: dict[str, str]


def _read_csv(path: Path, required: tuple[str, ...]) -> tuple[list[str], list[dict[str, str]]]:
    """Заголовок и строки CSV. Колонки — из заголовка: у пустого прохода строк нет."""
    try:
        with path.open(encoding="utf-8", newline="") as f:
            reader = csv.DictReader(f)
            fieldnames = list(reader.fieldnames or [])
            missing = [c for c in required if c not in fieldnames]
            if missing:
                raise ReportError(f"{path.name}: нет колонок {missing}")
            return fieldnames, list(reader)
    except (OSError, UnicodeDecodeError) as e:
        raise ReportError(f"{path}: не читается ({e})") from e


def load_scans(paths: list[Path]) -> tuple[list[str], list[ScanRow]]:
    """Строки всех CSV прохода по порядку; колонки — объединение (схема могла расти в хвост)."""
    columns: list[str] = []
    rows: list[ScanRow] = []
    for path in paths:
        fieldnames, recs = _read_csv(path, SCAN_REQUIRED)
        columns.extend(name for name in fieldnames if name not in columns)
        rows.extend(ScanRow(path.name, rec) for rec in recs)
    return columns, rows


def load_expected(path: Path, purposes: set[str]) -> list[dict[str, str]]:
    rows = [r for r in _read_csv(path, EXPECTED_REQUIRED)[1] if r["purpose"] in purposes]
    if not rows:
        raise ReportError(f"{path.name}: нет кодов с purpose из {sorted(purposes)}")
    keys = [(r["value"], r["symbology"]) for r in rows]
    dupes = sorted({k for k in keys if keys.count(k) > 1})
    if dupes:
        raise ReportError(f"{path.name}: коды повторяются {dupes}")
    return rows


def _style_header(ws: Worksheet, ncols: int, row: int = 1) -> None:
    for col in range(1, ncols + 1):
        cell = ws.cell(row=row, column=col)
        cell.font = Font(name=FONT, bold=True)
        cell.fill = HEADER_FILL
        cell.alignment = Alignment(wrap_text=True, vertical="top")


def _widths(ws: Worksheet, widths: dict[str, float]) -> None:
    for col, w in widths.items():
        ws.column_dimensions[col].width = w


def _text(ws: Worksheet, row: int, col: int, value: str) -> None:
    """Записать как текст: '010101' не должно стать числом 10101."""
    cell = ws.cell(row=row, column=col, value=value)
    cell.number_format = "@"


def _number_or_text(raw: str) -> float | int | str:
    if re.fullmatch(r"-?\d+", raw):
        return int(raw)
    if re.fullmatch(r"-?\d+\.\d*", raw):
        return float(raw)
    return raw


@dataclass(frozen=True)
class Layout:
    """Где что лежит — чтобы формулы ссылались на диапазоны, а не на угаданные адреса."""

    reads_last: int  # последняя строка данных на «Все чтения» (≥2)
    expected_last: int  # последняя строка данных на «Сверка»
    reads_value: str  # буквы колонок на «Все чтения»
    reads_sym: str
    reads_reads: str


def write_reads(ws: Worksheet, columns: list[str], rows: list[ScanRow], expected_last: int) -> Layout:
    header = ["file", *columns, "в списке"]
    ws.append(header)
    _style_header(ws, len(header))
    col_of = {name: i + 1 for i, name in enumerate(header)}
    letter = {name: get_column_letter(i) for name, i in col_of.items()}
    in_list = col_of["в списке"]
    for r, scan in enumerate(rows, start=2):
        _text(ws, r, 1, scan.file)
        for name in columns:
            raw = scan.fields.get(name) or ""
            c = col_of[name]
            if name in ("value", "symbology", "time_utc", "frame", "bbox_px"):
                _text(ws, r, c, raw)
            else:
                ws.cell(row=r, column=c, value=_number_or_text(raw) if raw else None)
        # Точное текстовое сравнение (COUNTIF превратил бы «010101» в число).
        ws.cell(
            row=r,
            column=in_list,
            value=(
                f"=IF(SUMPRODUCT((Сверка!$A$2:$A${expected_last}={letter['value']}{r})"
                f"*(Сверка!$B$2:$B${expected_last}={letter['symbology']}{r}))>0,\"да\",\"нет\")"
            ),
        )
    ws.freeze_panes = "A2"
    ws.auto_filter.ref = f"A1:{get_column_letter(len(header))}{max(2, len(rows) + 1)}"
    _widths(ws, {letter["file"]: 26, letter["time_utc"]: 28, letter["value"]: 10, letter["frame"]: 22})
    return Layout(
        reads_last=max(2, len(rows) + 1),
        expected_last=expected_last,
        reads_value=letter["value"],
        reads_sym=letter["symbology"],
        reads_reads=letter["reads"],
    )


EXPECTED_HEADER = (
    "value", "symbology", "purpose", "column", "shelf", "shelf_height_m", "position", "size",
    "найден", "чтений",
)


def write_expected(ws: Worksheet, expected: list[dict[str, str]], lay: Layout) -> None:
    ws.append(list(EXPECTED_HEADER))
    _style_header(ws, len(EXPECTED_HEADER))
    v, s, n = (
        f"'Все чтения'!${lay.reads_value}$2:${lay.reads_value}${lay.reads_last}",
        f"'Все чтения'!${lay.reads_sym}$2:${lay.reads_sym}${lay.reads_last}",
        f"'Все чтения'!${lay.reads_reads}$2:${lay.reads_reads}${lay.reads_last}",
    )
    for r, rec in enumerate(expected, start=2):
        _text(ws, r, 1, rec["value"])
        _text(ws, r, 2, rec["symbology"])
        _text(ws, r, 3, rec["purpose"])
        for c, key in enumerate(("column", "shelf", "shelf_height_m", "position"), start=4):
            raw = rec[key]
            ws.cell(row=r, column=c, value=_number_or_text(raw) if raw else None)
        _text(ws, r, 8, rec["size"])
        ws.cell(row=r, column=9, value=f'=IF(SUMPRODUCT(({v}=A{r})*({s}=B{r}))>0,"да","нет")')
        # reads в CSV накопительный: число кадров с кодом = максимум по его строкам.
        ws.cell(row=r, column=10, value=f"=SUMPRODUCT(MAX(({v}=A{r})*({s}=B{r})*{n}))")
    ws.freeze_panes = "A2"
    ws.auto_filter.ref = f"A1:J{lay.expected_last}"
    _widths(ws, {"A": 10, "B": 11, "C": 9, "F": 15, "H": 12, "I": 9, "J": 9})


def write_summary(
    ws: Worksheet,
    scan_files: list[str],
    expected: list[dict[str, str]],
    lay: Layout,
    foreign: list[tuple[str, str]],
) -> None:
    exp_sym = f"Сверка!$B$2:$B${lay.expected_last}"
    exp_found = f"Сверка!$I$2:$I${lay.expected_last}"
    exp_shelf = f"Сверка!$E$2:$E${lay.expected_last}"
    in_list_col = get_column_letter(ws.parent["Все чтения"].max_column)
    in_list = f"'Все чтения'!${in_list_col}$2:${in_list_col}${lay.reads_last}"
    reads_val = f"'Все чтения'!${lay.reads_value}$2:${lay.reads_value}${lay.reads_last}"

    ws["A1"] = "Инвентаризация: сверка прохода"
    ws["A1"].font = Font(name=FONT, bold=True, size=14)
    ws["A2"] = "Файлы прохода"
    ws["B2"] = ", ".join(scan_files)
    ws["A3"] = "Критерий успеха (доля найденных)"
    ws["B3"] = SUCCESS_SHARE
    ws["B3"].number_format = "0%"
    ws["B3"].fill = INPUT_FILL
    ws["B3"].font = Font(name=FONT, color="0000FF")
    ws["B3"].comment = Comment(
        "Критерий успеха прохода из real/BARCODE_FIELD.md: «колонка прочитана на ≥80% за один "
        "проход». Можно поменять — итог ниже пересчитается.",
        "make_report",
    )

    ws["A5"] = "Тип"
    ws["B5"], ws["C5"], ws["D5"] = "Ожидалось", "Найдено", "Доля"
    _style_header(ws, 4, row=5)
    syms = sorted({r["symbology"] for r in expected})
    row = 6
    for sym in syms:
        ws.cell(row=row, column=1, value=sym)
        ws.cell(row=row, column=2, value=f'=COUNTIF({exp_sym},A{row})')
        ws.cell(row=row, column=3, value=f'=COUNTIFS({exp_sym},A{row},{exp_found},"да")')
        ws.cell(row=row, column=4, value=f'=IF(B{row}=0,"-",C{row}/B{row})')
        row += 1
    total = row
    ws.cell(row=total, column=1, value="Всего")
    ws.cell(row=total, column=2, value=f"=SUM(B6:B{total - 1})")
    ws.cell(row=total, column=3, value=f"=SUM(C6:C{total - 1})")
    ws.cell(row=total, column=4, value=f'=IF(B{total}=0,"-",C{total}/B{total})')
    for c in range(1, 5):
        ws.cell(row=total, column=c).font = Font(name=FONT, bold=True)
    ws.cell(row=total + 1, column=1, value="Итог")
    ws.cell(
        row=total + 1,
        column=2,
        value=f'=IF(B{total}=0,"-",IF(D{total}>=$B$3,"цель достигнута","ниже цели"))',
    )
    ws.cell(row=total + 1, column=2).font = Font(name=FONT, bold=True)

    shelves = sorted(
        {(int(r["shelf"]), r["shelf_height_m"]) for r in expected if r["shelf"]},
    )
    row = total + 3
    if shelves:
        for c, title in enumerate(("Полка", "Высота, м", "Ожидалось", "Найдено", "Доля"), start=1):
            ws.cell(row=row, column=c, value=title)
        _style_header(ws, 5, row=row)
        first = row + 1
        for shelf, height in shelves:
            row += 1
            ws.cell(row=row, column=1, value=shelf)
            ws.cell(row=row, column=2, value=_number_or_text(height))
            ws.cell(row=row, column=3, value=f"=COUNTIF({exp_shelf},A{row})")
            ws.cell(row=row, column=4, value=f'=COUNTIFS({exp_shelf},A{row},{exp_found},"да")')
            ws.cell(row=row, column=5, value=f'=IF(C{row}=0,"-",D{row}/C{row})')
        for r in range(first, row + 1):
            ws.cell(row=r, column=5).number_format = "0%"
        row += 2

    ws.cell(row=row, column=1, value="Строк чтений всего")
    ws.cell(row=row, column=2, value=f"=COUNTA({reads_val})")
    ws.cell(row=row + 1, column=1, value="Из них чужие (нет в сверке)")
    ws.cell(row=row + 1, column=2, value=f'=COUNTIF({in_list},"нет")')
    row += 3
    ws.cell(row=row, column=1, value="Чужие коды (значение / тип)")
    ws.cell(row=row, column=1).font = Font(name=FONT, bold=True)
    for value, sym in foreign:
        row += 1
        _text(ws, row, 1, value)
        _text(ws, row, 2, sym)
    if not foreign:
        ws.cell(row=row + 1, column=1, value="—")

    for r in range(6, total + 1):
        ws.cell(row=r, column=4).number_format = "0%"
    _widths(ws, {"A": 34, "B": 22, "C": 12, "D": 12, "E": 10})


def _apply_font(wb: Workbook) -> None:
    for ws in wb.worksheets:
        for row in ws.iter_rows():
            for cell in row:
                f = cell.font
                if f.name != FONT:
                    cell.font = Font(
                        name=FONT, bold=f.bold, size=f.size, color=f.color, italic=f.italic
                    )


def build_report(scan_paths: list[Path], expected_path: Path, purposes: set[str], out: Path) -> dict:
    """Собрать отчёт. Возвращает сводку для консоли (посчитанную в Python — для сверки)."""
    columns, rows = load_scans(scan_paths)
    expected = load_expected(expected_path, purposes)
    exp_keys = {(r["value"], r["symbology"]) for r in expected}
    seen = {(r.fields["value"], r.fields["symbology"]) for r in rows}
    foreign = sorted(seen - exp_keys)

    wb = Workbook()
    ws_sum = wb.active
    ws_sum.title = "Сводка"
    ws_reads = wb.create_sheet("Все чтения")
    ws_exp = wb.create_sheet("Сверка")
    lay = write_reads(ws_reads, columns, rows, expected_last=len(expected) + 1)
    write_expected(ws_exp, expected, lay)
    write_summary(ws_sum, [p.name for p in scan_paths], expected, lay, foreign)
    _apply_font(wb)
    if out.exists():
        raise ReportError(f"{out} уже есть — не перезаписываю")
    wb.save(out)

    found = exp_keys & seen
    by_sym = {
        sym: (
            sum(1 for k in exp_keys if k[1] == sym),
            sum(1 for k in found if k[1] == sym),
        )
        for sym in sorted({k[1] for k in exp_keys})
    }
    return {
        "expected": len(exp_keys),
        "found": len(found),
        "by_symbology": by_sym,
        "missing": sorted(exp_keys - seen),
        "foreign": foreign,
        "rows": len(rows),
    }


def _default_out(first_csv: Path) -> Path:
    m = re.match(r"scan_(\d{8}_\d{6}(?:_\d+)?)\.csv$", first_csv.name)
    stamp = m.group(1) if m else first_csv.stem
    return first_csv.with_name(f"inventory_{stamp}.xlsx")


def _expand(patterns: list[str]) -> list[Path]:
    """Маски раскрываем сами: PowerShell/cmd не раскрывают scan_*.csv."""
    out: list[Path] = []
    for pat in patterns:
        hits = sorted(glob.glob(pat)) if any(ch in pat for ch in "*?[") else [pat]
        if not hits:
            raise ReportError(f"по маске {pat} файлов нет")
        out.extend(Path(h) for h in hits)
    # perf-CSV лежит рядом и тоже попадает под scan_*.csv — его не берём.
    return [p for p in out if not p.name.endswith("_perf.csv")]


def main(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")  # кириллица в консоли Windows
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("scans", nargs="+", help="CSV прохода (можно маску scan_*.csv)")
    ap.add_argument("--expected", type=Path, required=True, help="expected_codes.csv из real/print/out")
    ap.add_argument(
        "--purpose",
        action="append",
        choices=("shelf", "ladder"),
        help="какие коды сверять (по умолчанию shelf; лесенка Э0.4 — ladder)",
    )
    ap.add_argument("--out", type=Path, help="куда писать .xlsx (по умолчанию рядом с CSV)")
    args = ap.parse_args(argv)
    try:
        scans = _expand(args.scans)
        if not scans:
            raise ReportError("нет CSV прохода (только perf?)")
        out = args.out or _default_out(scans[0])
        res = build_report(scans, args.expected, set(args.purpose or ["shelf"]), out)
    except ReportError as e:
        print(f"ошибка: {e}", file=sys.stderr)
        return 1
    share = res["found"] / res["expected"]
    print(f"Отчёт: {out}")
    print(f"Строк чтений: {res['rows']}. Найдено {res['found']} из {res['expected']} ({share:.0%}).")
    for sym, (exp, fnd) in res["by_symbology"].items():
        print(f"  {sym}: {fnd} из {exp} ({fnd / exp:.0%})")
    if res["missing"]:
        print("Не найдены: " + ", ".join(f"{v} {s}" for v, s in res["missing"]))
    if res["foreign"]:
        print("Чужие коды: " + ", ".join(f"{v} {s}" for v, s in res["foreign"]))
    verdict = "цель достигнута" if share >= SUCCESS_SHARE else "ниже цели"
    print(f"Критерий ≥{SUCCESS_SHARE:.0%}: {verdict}.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
