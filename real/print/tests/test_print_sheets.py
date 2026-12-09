"""Тесты печати этикеток (Э0.1): make_sheets.py, check_sheets.py и совместимость с make_report.py."""

from __future__ import annotations

import csv
import os
import subprocess
import sys
from pathlib import Path

import pypdfium2 as pdfium
import pytest
import yaml

PRINT_DIR = Path(__file__).resolve().parents[1]
REAL_DIR = PRINT_DIR.parent
REPORT_DIR = REAL_DIR / "report"
ONBOARD_DIR = REAL_DIR / "onboard"
for p in (PRINT_DIR, REPORT_DIR, ONBOARD_DIR):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import check_sheets
import make_report
import make_sheets
from scan_log import COLUMNS as SCAN_COLUMNS

SHEETS_YAML = PRINT_DIR / "sheets.yaml"
CHECKED_IN_EXPECTED = PRINT_DIR / "out" / "expected_codes.csv"


def _read_csv_rows(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def test_generate_and_100pct_decode_with_cyrillic_path(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Генерация PDF + expected_codes.csv в кириллическом пути и 100% декодирование zxing-cpp."""
    out_dir = tmp_path / "печать_стеллаж_Э0"
    make_sheets.main(["--config", str(SHEETS_YAML), "--out", str(out_dir)])

    ladder_pdf = out_dir / "ladder.pdf"
    shelf_pdf = out_dir / "shelf.pdf"
    expected_csv = out_dir / "expected_codes.csv"
    assert ladder_pdf.is_file() and ladder_pdf.stat().st_size > 0
    assert shelf_pdf.is_file() and shelf_pdf.stat().st_size > 0
    assert expected_csv.is_file()

    # Штатная проверка check_sheets.py (печать + прогноз камеры DV20)
    check_sheets.main(["--config", str(SHEETS_YAML), "--out", str(out_dir)])
    out = capsys.readouterr().out
    assert "Печать: все страницы читаются, лишних кодов нет." in out

    # Независимая постраничная сверка 100% страниц обоих PDF против expected_codes.csv
    rows = _read_csv_rows(expected_csv)
    by_page: dict[tuple[str, int], set[tuple[str, str]]] = {}
    for r in rows:
        by_page.setdefault((r["pdf"], int(r["page"])), set()).add((r["value"], r["symbology"]))

    cfg = yaml.safe_load(SHEETS_YAML.read_text(encoding="utf-8"))
    render_scale = cfg["check"]["render_px_per_mm"] * check_sheets.MM_PER_PT

    for pdf_name in ("ladder.pdf", "shelf.pdf"):
        pdf = pdfium.PdfDocument(str(out_dir / pdf_name))
        try:
            expected_pages = {pg for name, pg in by_page if name == pdf_name}
            # Страница 1 — оглавление, далее по 1 странице на каждый код
            assert len(pdf) == len(expected_pages) + 1
            for page_no in range(1, len(pdf) + 1):
                img = pdf[page_no - 1].render(scale=render_scale, grayscale=True).to_pil().convert("L")
                got = check_sheets.decode(img)
                assert got == by_page.get((pdf_name, page_no), set()), (
                    f"{pdf_name} стр. {page_no}: получено {got}"
                )
        finally:
            pdf.close()


def test_expected_csv_matches_sheets_yaml_and_checked_in_file(tmp_path: Path) -> None:
    """Сгенерированный expected_codes.csv соответствует sheets.yaml и эталону в real/print/out/."""
    out_dir = tmp_path / "сверка_yaml"
    make_sheets.main(["--config", str(SHEETS_YAML), "--out", str(out_dir)])

    cfg = yaml.safe_load(SHEETS_YAML.read_text(encoding="utf-8"))
    rows = _read_csv_rows(out_dir / "expected_codes.csv")

    ladder_rows = [r for r in rows if r["purpose"] == "ladder"]
    shelf_rows = [r for r in rows if r["purpose"] == "shelf"]

    exp_ladder_n = len(cfg["ladder"]["qr_mm"]) + len(cfg["ladder"]["code128_module_mm"])
    exp_shelf_n = (
        len(cfg["shelf"]["columns"])
        * len(cfg["shelf"]["shelves_m"])
        * cfg["shelf"]["positions_per_shelf"]
        * 2
    )
    assert len(ladder_rows) == exp_ladder_n == 6
    assert len(shelf_rows) == exp_shelf_n == 16
    assert len(rows) == exp_ladder_n + exp_shelf_n

    # Уникальность всех пар (value, symbology)
    keys = [(r["value"], r["symbology"]) for r in rows]
    assert len(keys) == len(set(keys))

    # Проверка колонок, высот полок и размеров из sheets.yaml
    assert all(r["column"] == str(cfg["ladder"]["column"]) for r in ladder_rows)
    assert sorted({float(r["shelf_height_m"]) for r in shelf_rows}) == sorted(
        float(h) for h in cfg["shelf"]["shelves_m"]
    )
    qr_shelf = [r for r in shelf_rows if r["symbology"] == "QR"]
    c128_shelf = [r for r in shelf_rows if r["symbology"] == "Code128"]
    assert all(r["size"] == f"qr_{cfg['shelf']['qr_mm']:g}mm" for r in qr_shelf)
    assert all(r["size"] == f"c128_{cfg['shelf']['code128_module_mm']:g}mm" for r in c128_shelf)

    # Эталонный real/print/out/expected_codes.csv синхронизирован с текущим sheets.yaml
    assert CHECKED_IN_EXPECTED.is_file()
    assert rows == _read_csv_rows(CHECKED_IN_EXPECTED)


def test_expected_csv_integrates_with_make_report(tmp_path: Path) -> None:
    """Схема expected_codes.csv совместима с make_report.py для shelf и ladder."""
    assert set(make_report.EXPECTED_REQUIRED) <= set(make_sheets.CSV_FIELDS)

    out_dir = tmp_path / "отчёт_сверка"
    make_sheets.main(["--config", str(SHEETS_YAML), "--out", str(out_dir)])
    exp_csv = out_dir / "expected_codes.csv"

    shelf_expected = make_report.load_expected(exp_csv, {"shelf"})
    ladder_expected = make_report.load_expected(exp_csv, {"ladder"})
    assert len(shelf_expected) == 16
    assert len(ladder_expected) == 6

    # Синтезируем CSV-скан со всеми 16 кодами стеллажа и прогоняем make_report.build_report
    scan_csv = out_dir / "scan_20261209_160000.csv"
    with scan_csv.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(SCAN_COLUMNS)
        for i, row in enumerate(shelf_expected):
            t_iso = f"2026-12-09T13:00:{i:02d}.000+00:00"
            w.writerow([
                t_iso,
                row["value"],
                row["symbology"],
                "",
                "10,20,100,120",
                f"f{i:06d}_{row['value']}.jpg",
                3,
                1796821200.0 + i,
                0.0,
                1,
            ])

    rep = make_report.build_report([scan_csv], exp_csv, {"shelf"})
    assert rep.expected == 16
    assert rep.found == 16
    assert rep.missing == []
    assert rep.foreign == []
    assert "**Найдено 16 из 16 (100%) — цель достигнута**" in rep.markdown
    assert "## По полкам" in rep.markdown


def test_cli_runs_cleanly_under_cp1251_with_cyrillic_path(tmp_path: Path) -> None:
    """Защита от ERR-P-001: make_sheets.py и check_sheets.py не падают под cp1251."""
    out_dir = tmp_path / "папка_с_кириллицей"
    env = {**os.environ, "PYTHONIOENCODING": "cp1251"}
    r1 = subprocess.run(
        [sys.executable, str(PRINT_DIR / "make_sheets.py"), "--out", str(out_dir)],
        capture_output=True,
        text=True,
        encoding="cp1251",
        errors="replace",
        env=env,
        check=False,
    )
    assert r1.returncode == 0, f"make_sheets stderr: {r1.stderr}"

    r2 = subprocess.run(
        [sys.executable, str(PRINT_DIR / "check_sheets.py"), "--out", str(out_dir)],
        capture_output=True,
        text=True,
        encoding="cp1251",
        errors="replace",
        env=env,
        check=False,
    )
    assert r2.returncode == 0, f"check_sheets stderr: {r2.stderr}"


def test_validation_guards() -> None:
    """Граничные проверки make_value, коллизии колонок и размера листа."""
    cfg = yaml.safe_load(SHEETS_YAML.read_text(encoding="utf-8"))

    assert make_sheets.make_value(1, 4, 2) == "010402"
    with pytest.raises(SystemExit):
        make_sheets.make_value(100, 1, 1)
    with pytest.raises(SystemExit):
        make_sheets.make_value(1, -1, 1)

    bad_cfg = yaml.safe_load(SHEETS_YAML.read_text(encoding="utf-8"))
    bad_cfg["shelf"]["columns"] = [99]
    with pytest.raises(SystemExit, match="занята под стенд"):
        make_sheets.shelf_codes(bad_cfg)

    huge = make_sheets.qr_code("010101", 300, cfg, purpose="shelf", column=1, shelf=1, shelf_height_m=0.5, position=1)
    with pytest.raises(SystemExit, match="не влезает"):
        make_sheets.page_for(huge, cfg)
