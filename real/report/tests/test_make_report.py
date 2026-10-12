"""make_report.py: сверка, формулы (вычисляются пакетом formulas), текст с ведущими нулями."""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import pytest
from openpyxl import load_workbook

REPORT = Path(__file__).resolve().parents[1]
ONBOARD = REPORT.parent / "onboard"
for p in (REPORT, ONBOARD):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import make_report  # noqa: E402
from make_report import EXPECTED_REQUIRED, SCAN_REQUIRED, main  # noqa: E402
from scan_log import COLUMNS  # noqa: E402

EXPECTED = [
    # value, symbology, purpose, column, shelf, height, position, size
    ("010101", "QR", "shelf", 1, 1, 0.5, 1, "qr_120mm"),
    ("010101", "Code128", "shelf", 1, 1, 0.5, 1, "c128_1.5mm"),
    ("010102", "QR", "shelf", 1, 1, 0.5, 2, "qr_120mm"),
    ("010102", "Code128", "shelf", 1, 1, 0.5, 2, "c128_1.5mm"),
    ("010201", "QR", "shelf", 1, 2, 1.0, 1, "qr_120mm"),
    ("010201", "Code128", "shelf", 1, 2, 1.0, 1, "c128_1.5mm"),
    ("990101", "QR", "ladder", 99, "", "", "", "qr_80mm"),
]
# Прочитано: 3 из 4 QR полок 1–2 найдены? Нет — найдены 010101 QR (3 кадра), 010101 Code128,
# 010201 QR; не найдены 010102 QR, 010102 Code128, 010201 Code128. Плюс чужой «HELLO» и
# лесенка 990101 (при --purpose shelf — тоже чужая).
SCANS = [
    ("010101", "QR", 1, "f000001_010101.jpg", 1),
    ("010101", "Code128", 1, "f000001_010101.jpg", 1),
    ("010101", "QR", 3, "", 1),
    ("010201", "QR", 1, "f000009_010201.jpg", 1),
    ("HELLO", "QR", 1, "f000011_HELLO.jpg", 0),
    ("990101", "QR", 1, "f000012_990101.jpg", 1),
]


def write_expected(path: Path) -> Path:
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow([*EXPECTED_REQUIRED, "module_mm", "symbol_w_mm", "symbol_h_mm", "pdf", "page"])
        for i, row in enumerate(EXPECTED, start=2):
            w.writerow([*row, 1.5, 100, 45, "shelf.pdf", i])
    return path


def write_scan(path: Path, scans: list[tuple] = SCANS) -> Path:
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for i, (value, sym, reads, frame, valid) in enumerate(scans):
            t = 1791809092.0 + i
            w.writerow(
                ["2026-10-12T12:44:52.000+00:00", value, sym, "", "1,2,3,4", frame, reads, t, 180.0, valid]
            )
    return path


def evaluate(path: Path) -> dict[str, object]:
    """Значения всех ячеек с формулами, посчитанные Python-вычислителем Excel."""
    formulas = pytest.importorskip("formulas")
    sol = formulas.ExcelModel().loads(str(path)).finish().calculate()
    out: dict[str, object] = {}
    for key, val in sol.items():
        ref = str(key).split("]", 1)[-1].replace("'", "")  # «СВОДКА!B6»
        try:
            out[ref.upper()] = val.value[0][0]
        except (AttributeError, IndexError, TypeError):
            out[ref.upper()] = val
    return out


def cell_by_label(ws, label: str, col: int = 2):  # type: ignore[no-untyped-def]
    for row in ws.iter_rows(min_col=1, max_col=1):
        if row[0].value == label:
            return ws.cell(row=row[0].row, column=col).coordinate
    raise KeyError(label)


@pytest.fixture
def report(tmp_path: Path) -> tuple[Path, dict[str, object], int]:
    exp = write_expected(tmp_path / "expected_codes.csv")
    scan = write_scan(tmp_path / "scan_20261012_154451.csv")
    (tmp_path / "scan_20261012_154451_perf.csv").write_text("t_unix\n1\n", encoding="utf-8")
    code = main([str(tmp_path / "scan_*.csv"), "--expected", str(exp)])
    out = tmp_path / "inventory_20261012_154451.xlsx"
    assert scan.exists()
    return out, evaluate(out), code


def test_scan_schema_matches_reader() -> None:
    """Отчёт читает те колонки, что пишет читалка (scan_log.COLUMNS) — схема общая."""
    assert set(SCAN_REQUIRED) <= set(COLUMNS)


def test_summary_numbers(report) -> None:  # type: ignore[no-untyped-def]
    out, vals, code = report
    assert code == 0
    ws = load_workbook(out)["Сводка"]
    get = lambda label, col=2: vals[f"СВОДКА!{cell_by_label(ws, label, col)}"]  # noqa: E731
    assert (get("QR"), get("QR", 3)) == (3, 2)  # 010101, 010201 найдены; 010102 — нет
    assert (get("Code128"), get("Code128", 3)) == (3, 1)
    assert (get("Всего"), get("Всего", 3)) == (6, 3)
    assert get("Всего", 4) == pytest.approx(0.5)
    assert get("Итог") == "ниже цели"
    assert get("Строк чтений всего") == len(SCANS)
    assert get("Из них чужие (нет в сверке)") == 2  # HELLO и лесенка 990101
    shelf1 = cell_by_label(ws, 1, 3)
    assert vals[f"СВОДКА!{shelf1}"] == 4


def test_expected_sheet(report) -> None:  # type: ignore[no-untyped-def]
    out, vals, _ = report
    ws = load_workbook(out)["Сверка"]
    rows = {(ws.cell(r, 1).value, ws.cell(r, 2).value): r for r in range(2, ws.max_row + 1)}
    assert set(rows) == {(v, s) for v, s, p, *_ in EXPECTED if p == "shelf"}
    r = rows[("010101", "QR")]
    assert vals[f"СВЕРКА!I{r}"] == "да" and vals[f"СВЕРКА!J{r}"] == 3  # reads накопительный: max
    r = rows[("010102", "Code128")]
    assert vals[f"СВЕРКА!I{r}"] == "нет" and vals[f"СВЕРКА!J{r}"] == 0


def test_codes_stay_text_with_leading_zero(report) -> None:  # type: ignore[no-untyped-def]
    out, _, _ = report
    wb = load_workbook(out)
    reads = wb["Все чтения"]
    assert reads["C2"].value == "010101" and reads["C2"].number_format == "@"
    assert wb["Сверка"]["A2"].value == "010101"
    assert reads["A2"].value == "scan_20261012_154451.csv"  # perf-CSV под маску не попал
    assert reads.max_row == len(SCANS) + 1


def test_no_formula_errors(report) -> None:  # type: ignore[no-untyped-def]
    _, vals, _ = report
    bad = {k: v for k, v in vals.items() if type(v).__name__ == "XlError" or str(v).startswith("#")}
    assert bad == {}


def test_ladder_purpose(tmp_path: Path) -> None:
    exp = write_expected(tmp_path / "e.csv")
    scan = write_scan(tmp_path / "scan_x.csv")
    out = tmp_path / "ladder.xlsx"
    assert main([str(scan), "--expected", str(exp), "--purpose", "ladder", "--out", str(out)]) == 0
    vals = evaluate(out)
    ws = load_workbook(out)["Сводка"]
    assert vals[f"СВОДКА!{cell_by_label(ws, 'Всего', 4)}"] == pytest.approx(1.0)


def test_empty_pass_is_zero_not_error(tmp_path: Path) -> None:
    exp = write_expected(tmp_path / "e.csv")
    scan = write_scan(tmp_path / "scan_e.csv", scans=[])
    out = tmp_path / "e.xlsx"
    assert main([str(scan), "--expected", str(exp), "--out", str(out)]) == 0
    vals = evaluate(out)
    ws = load_workbook(out)["Сводка"]
    assert vals[f"СВОДКА!{cell_by_label(ws, 'Всего', 3)}"] == 0
    # и формулы на пустых диапазонах — без ошибок:
    assert not [v for v in vals.values() if type(v).__name__ == "XlError"]


def test_bad_inputs_exit_1(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    exp = write_expected(tmp_path / "e.csv")
    bad = tmp_path / "scan_bad.csv"
    bad.write_text("value,symbology\n010101,QR\n", encoding="utf-8")
    assert main([str(bad), "--expected", str(exp)]) == 1
    assert "нет колонок" in capsys.readouterr().err
    assert main([str(tmp_path / "scan_none_*.csv"), "--expected", str(exp)]) == 1


def test_never_overwrites(tmp_path: Path) -> None:
    exp = write_expected(tmp_path / "e.csv")
    scan = write_scan(tmp_path / "scan_o.csv")
    out = tmp_path / "o.xlsx"
    out.write_bytes(b"old")
    assert main([str(scan), "--expected", str(exp), "--out", str(out)]) == 1
    assert out.read_bytes() == b"old"


def test_duplicate_expected_rejected(tmp_path: Path) -> None:
    exp = tmp_path / "e.csv"
    write_expected(exp)
    with exp.open("a", encoding="utf-8", newline="") as f:
        csv.writer(f).writerow([*EXPECTED[0], 1.5, 100, 45, "shelf.pdf", 99])
    with pytest.raises(make_report.ReportError, match="повторяются"):
        make_report.load_expected(exp, {"shelf"})
