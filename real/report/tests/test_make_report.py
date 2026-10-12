"""make_report.py: сверка прохода → Markdown с таблицами."""

from __future__ import annotations

import csv
import re
import sys
from pathlib import Path

import pytest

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
# Найдены 010101 QR (3 кадра), 010101 Code128, 010201 QR; не найдены 010102 QR/Code128 и
# 010201 Code128. Чужие: «A|B» (с «|» — проверка экранирования) и лесенка 990101.
SCANS = [
    ("010101", "QR", 1, "f000001_010101.jpg", 1),
    ("010101", "Code128", 1, "f000001_010101.jpg", 1),
    ("010101", "QR", 3, "", 1),
    ("010201", "QR", 1, "f000009_010201.jpg", 1),
    ("A|B", "QR", 1, "f000011_A_B.jpg", 0),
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
            t = f"2026-10-12T12:44:{52 + i:02d}.000+00:00"
            w.writerow([t, value, sym, "", "1,2,3,4", frame, reads, 1791809092.0 + i, 180.0, valid])
    return path


def section(md: str, title: str) -> str:
    m = re.search(rf"^## {re.escape(title)}\n(.*?)(?=^## |\Z)", md, re.S | re.M)
    assert m, f"нет раздела {title}"
    return m.group(1)


def table(md: str, title: str) -> list[list[str]]:
    """Строки таблицы раздела (без заголовка и выравнивания); «\\|» — часть ячейки."""
    lines = [ln for ln in section(md, title).splitlines() if ln.startswith("|")]
    rows = []
    for ln in lines[2:]:
        cells = re.split(r"(?<!\\)\|", ln.strip())[1:-1]
        rows.append([c.strip().replace("\\|", "|") for c in cells])
    return rows


@pytest.fixture
def report(tmp_path: Path) -> tuple[str, int, str]:
    exp = write_expected(tmp_path / "expected_codes.csv")
    write_scan(tmp_path / "scan_20261012_154451.csv")
    (tmp_path / "scan_20261012_154451_perf.csv").write_text("t_unix\n1\n", encoding="utf-8")
    code = main([str(tmp_path / "scan_*.csv"), "--expected", str(exp)])
    md = (tmp_path / "inventory_20261012_154451.md").read_text(encoding="utf-8")
    return md, code, str(tmp_path)


def test_scan_schema_matches_reader() -> None:
    """Отчёт читает те колонки, что пишет читалка (scan_log.COLUMNS) — схема общая."""
    assert set(SCAN_REQUIRED) <= set(COLUMNS)
    assert set(make_report.READ_COLUMNS) <= set(COLUMNS)


def test_headline_and_by_type(report) -> None:  # type: ignore[no-untyped-def]
    md, code, _ = report
    assert code == 0
    assert "**Найдено 3 из 6 (50%) — ниже цели**" in md
    assert table(md, "По типу") == [
        ["Code128", "3", "1", "33%"],
        ["QR", "3", "2", "67%"],
        ["**Всего**", "6", "3", "50%"],
    ]
    assert table(md, "По полкам") == [["1", "0.5", "4", "2", "50%"], ["2", "1.0", "2", "1", "50%"]]


def test_check_table(report) -> None:  # type: ignore[no-untyped-def]
    md, _, _ = report
    rows = {(r[0], r[1]): r for r in table(md, "Сверка")}
    assert set(rows) == {(v, s) for v, s, p, *_ in EXPECTED if p == "shelf"}
    hit = rows[("010101", "QR")]
    assert hit[6:] == ["да", "3", "2026-10-12T12:44:52.000+00:00", "f000001_010101.jpg"]
    assert rows[("010102", "Code128")][6:8] == ["**нет**", "0"]
    assert "- 010102 QR" in section(md, "Не найдены")


def test_foreign_codes_escaped(report) -> None:  # type: ignore[no-untyped-def]
    md, _, _ = report
    assert table(md, "Чужие коды") == [["990101", "QR", "1", "1"], ["A|B", "QR", "0", "1"]]
    assert "A\\|B" in md  # «|» в значении не ломает таблицу


def test_all_reads_and_leading_zero(report) -> None:  # type: ignore[no-untyped-def]
    md, _, _ = report
    rows = table(md, "Все чтения")
    assert len(rows) == len(SCANS)
    assert rows[0][:3] == ["scan_20261012_154451.csv", "2026-10-12T12:44:52.000+00:00", "010101"]
    assert all(len(r) == 1 + len(make_report.READ_COLUMNS) for r in rows)  # perf-CSV не попал


def test_ladder_purpose(tmp_path: Path) -> None:
    exp = write_expected(tmp_path / "e.csv")
    scan = write_scan(tmp_path / "scan_x.csv")
    out = tmp_path / "ladder.md"
    assert main([str(scan), "--expected", str(exp), "--purpose", "ladder", "--out", str(out)]) == 0
    md = out.read_text(encoding="utf-8")
    assert "**Найдено 1 из 1 (100%) — цель достигнута**" in md
    assert "## По полкам" not in md  # у лесенки полок нет


def test_empty_pass(tmp_path: Path) -> None:
    exp = write_expected(tmp_path / "e.csv")
    scan = write_scan(tmp_path / "scan_e.csv", scans=[])
    out = tmp_path / "e.md"
    assert main([str(scan), "--expected", str(exp), "--out", str(out)]) == 0
    md = out.read_text(encoding="utf-8")
    assert "**Найдено 0 из 6 (0%) — ниже цели**" in md
    assert "Чтений нет." in md and "- Период: чтений нет" in md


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
    out = tmp_path / "o.md"
    out.write_text("old", encoding="utf-8")
    assert main([str(scan), "--expected", str(exp), "--out", str(out)]) == 1
    assert out.read_text(encoding="utf-8") == "old"


def test_duplicate_expected_rejected(tmp_path: Path) -> None:
    exp = tmp_path / "e.csv"
    write_expected(exp)
    with exp.open("a", encoding="utf-8", newline="") as f:
        csv.writer(f).writerow([*EXPECTED[0], 1.5, 100, 45, "shelf.pdf", 99])
    with pytest.raises(make_report.ReportError, match="повторяются"):
        make_report.load_expected(exp, {"shelf"})
