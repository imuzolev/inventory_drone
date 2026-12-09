"""Тесты привязки «паллетоместо ↔ коробка» и экспорта отчёта инвентаризации в Excel (.xlsx)."""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import openpyxl

REPORT = Path(__file__).resolve().parents[1]
ONBOARD = REPORT.parent / "onboard"
for p in (REPORT, ONBOARD):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import excel_export  # noqa: E402
import make_report  # noqa: E402
from scan_log import COLUMNS  # noqa: E402


def _write_qr_expected(path: Path) -> Path:
    fields = [
        "value", "symbology", "purpose", "column", "shelf", "shelf_height_m",
        "position", "size", "kind", "cell", "expected_box", "section", "line",
        "x_m", "y_m", "z_m",
    ]
    # 6 паллетомест по 3 секциям и 2 ярусам: A1↔A, A2↔B, C1↔C, C2↔D, E1↔E, E2↔F
    slots = [
        ("A1", "A", 1, "A", 1, 0.5, 1),
        ("A2", "B", 1, "A", 2, 1.0, 1),
        ("C1", "C", 2, "C", 1, 0.5, 1),
        ("C2", "D", 2, "C", 2, 1.0, 1),
        ("E1", "E", 3, "E", 1, 0.5, 1),
        ("E2", "F", 3, "E", 2, 1.0, 1),
    ]
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for cell, box, sec, line, sh, sh_m, pos in slots:
            w.writerow({
                "value": cell, "symbology": "QR", "purpose": "shelf",
                "column": sec, "shelf": sh, "shelf_height_m": sh_m,
                "position": pos, "size": "qr_105mm", "kind": "cell",
                "cell": cell, "expected_box": box, "section": sec, "line": line,
                "x_m": 1.638, "y_m": 0.0, "z_m": sh_m - 0.14,
            })
            w.writerow({
                "value": box, "symbology": "QR", "purpose": "shelf",
                "column": sec, "shelf": sh, "shelf_height_m": sh_m,
                "position": pos, "size": "qr_120mm", "kind": "box",
                "cell": cell, "expected_box": box, "section": sec, "line": line,
                "x_m": 1.662, "y_m": 0.0, "z_m": sh_m + 0.085,
            })
    return path


def _write_scan_rows(path: Path, entries: list[tuple[str, str, int, str, float, int]]) -> Path:
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for i, (val, bbox, reads, frame, t_unix, valid) in enumerate(entries):
            t_iso = f"2026-12-09T18:00:{i:02d}.000+00:00"
            w.writerow([t_iso, val, "QR", "", bbox, frame, reads, f"{t_unix:.3f}", "0.0", valid])
    return path


def test_pairing_bbox_ok_mismatch_and_missing(tmp_path: Path) -> None:
    exp = _write_qr_expected(tmp_path / "expected.csv")
    t0 = 1796800000.0
    # A1↔A: OK (в одном кадре, коробка строго над ячейкой: cy_box=350 < cy_cell=620)
    # A2↔B: OK (временной fallback, dt=0.8 с, одна колонка X)
    # C1↔D: НЕСОВПАДЕНИЕ (коробка D наклеена над C1!)
    # C2: ячейка найдена, коробки нет -> не найдено
    # E1/E2: не найдено
    # + чужой код Z99
    scan = _write_scan_rows(
        tmp_path / "scan_20261209_180000.csv",
        [
            ("A1", "400,560,120,120", 4, "f000001_A1.jpg", t0 + 1.0, 1),
            ("A", "395,290,130,130", 5, "f000001_A1.jpg", t0 + 1.0, 1),
            ("A2", "410,570,120,120", 3, "f000002_A2.jpg", t0 + 3.0, 1),
            ("B", "405,280,130,130", 2, "f000003_B.jpg", t0 + 3.8, 1),
            ("C1", "900,580,120,120", 4, "f000004_C1.jpg", t0 + 6.0, 1),
            ("D", "908,300,130,130", 4, "f000004_C1.jpg", t0 + 6.0, 1),
            ("C2", "900,580,120,120", 2, "f000005_C2.jpg", t0 + 9.0, 1),
            ("Z99", "100,100,80,80", 1, "f000006_Z99.jpg", t0 + 11.0, 0),
        ],
    )
    scan_rows = make_report.load_scans([scan])
    exp_rows = make_report.load_expected(exp, {"shelf"})
    pairing = excel_export.pair_cells_and_boxes(scan_rows, exp_rows)

    by_cell = {r.cell: r for r in pairing.records}
    assert by_cell["A1"].observed_box == "A" and by_cell["A1"].status == "OK"
    assert by_cell["A2"].observed_box == "B" and by_cell["A2"].status == "OK"
    assert by_cell["C1"].observed_box == "D" and by_cell["C1"].status == "несовпадение"
    assert by_cell["C2"].status == "не найдено" and by_cell["C2"].cell_found is True
    assert by_cell["E1"].status == "не найдено" and by_cell["E1"].cell_found is False
    assert pairing.matched_ok == 2
    assert pairing.mismatch_count == 1
    assert pairing.missing_count == 3
    assert ("Z99", "QR") in pairing.foreign_codes


def test_make_report_cli_generates_valid_xlsx_workbook(tmp_path: Path) -> None:
    exp = _write_qr_expected(tmp_path / "expected.csv")
    t0 = 1796800100.0
    scan = _write_scan_rows(
        tmp_path / "scan_20261209_181000.csv",
        [
            ("A1", "400,560,120,120", 3, "f000001_A1.jpg", t0 + 1.0, 1),
            ("A", "402,290,130,130", 3, "f000001_A1.jpg", t0 + 1.0, 1),
            ("A2", "400,560,120,120", 3, "f000002_A2.jpg", t0 + 2.0, 1),
            ("B", "405,295,130,130", 3, "f000002_A2.jpg", t0 + 2.0, 1),
            ("C1", "900,560,120,120", 3, "f000003_C1.jpg", t0 + 3.0, 1),
            ("C", "902,290,130,130", 3, "f000003_C1.jpg", t0 + 3.0, 1),
            ("C2", "900,560,120,120", 3, "f000004_C2.jpg", t0 + 4.0, 1),
            ("D", "898,295,130,130", 3, "f000004_C2.jpg", t0 + 4.0, 1),
            ("E1", "1400,560,120,120", 3, "f000005_E1.jpg", t0 + 5.0, 1),
            ("E", "1401,290,130,130", 3, "f000005_E1.jpg", t0 + 5.0, 1),
            ("E2", "1400,560,120,120", 3, "f000006_E2.jpg", t0 + 6.0, 1),
            ("F", "1399,295,130,130", 3, "f000006_E2.jpg", t0 + 6.0, 1),
        ],
    )
    fpv = tmp_path / "fpv_0001.csv"
    with fpv.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow([
            "t_s", "t_unix", "kto", "blok", "rezhim", "sw", "go", "rc_age", "rc_ok", "echo",
            "thr_in", "ovr_roll", "ovr_pitch", "ovr_thr", "ovr_yaw", "alt", "faza", "dist_front_m",
        ])
        for i in range(8):
            w.writerow([
                f"{i:.2f}", f"{t0 + i:.3f}", "pi", 0, "LOITER", 1900, 0, 0.02, 1, 1,
                1500, 1500, 1500, 1600, 1500, f"{0.5 + 0.1 * i:.2f}", "стеллаж: секция 1 подъём", "1.48",
            ])

    meta = tmp_path / "mission_meta.json"
    meta.write_text(
        json.dumps({
            "gps_denied": True,
            "gps_type": 0,
            "gps_fix_max": 0,
            "aruco_landing_error_m": 0.064,
            "aruco_pad_xy": [-1.35, -1.60],
            "landing_xy": [-1.31, -1.55],
        }),
        encoding="utf-8",
    )

    md_out = tmp_path / "report.md"
    xlsx_out = tmp_path / "report.xlsx"
    rc = make_report.main([
        str(scan),
        "--expected", str(exp),
        "--flight-log", str(fpv),
        "--out", str(md_out),
        "--xlsx", str(xlsx_out),
        "--mission-meta", str(meta),
    ])
    assert rc == 0
    assert md_out.is_file() and xlsx_out.is_file()

    wb = openpyxl.load_workbook(str(xlsx_out))
    assert wb.sheetnames == ["Инвентаризация", "Сводка"]

    ws1 = wb["Инвентаризация"]
    assert ws1.max_row == 7  # заголовок + 6 паллетомест
    statuses = [ws1.cell(r, 8).value for r in range(2, 8)]
    assert statuses == ["OK"] * 6
    pairs = [(ws1.cell(r, 1).value, ws1.cell(r, 2).value) for r in range(2, 8)]
    assert pairs == [("A1", "A"), ("A2", "B"), ("C1", "C"), ("C2", "D"), ("E1", "E"), ("E2", "F")]

    ws2 = wb["Сводка"]
    summary_text = "\n".join(
        str(v) for row in ws2.iter_rows(values_only=True) for v in row if v is not None
    )
    assert "6 / 6" in summary_text
    assert "Секция 1" in summary_text and "Секция 3" in summary_text
    assert "Ярус 1" in summary_text and "Ярус 2" in summary_text
    assert "0.064" in summary_text
    assert "GPS_TYPE=0" in summary_text
    wb.close()

    # Повторный запуск не перезаписывает существующий .xlsx
    rc_dup = make_report.main([
        str(scan), "--expected", str(exp), "--out", str(tmp_path / "r2.md"), "--xlsx", str(xlsx_out),
    ])
    assert rc_dup == 1


def test_pairing_empty_pass_duplicates_and_bad_mission_meta(tmp_path: Path) -> None:
    exp = _write_qr_expected(tmp_path / "expected.csv")
    t0 = 1796800200.0

    # 1. Пустой проход -> все ячейки «не найдено», .xlsx валиден
    empty_scan = _write_scan_rows(tmp_path / "scan_empty.csv", [])
    exp_rows = make_report.load_expected(exp, {"shelf"})
    pairing_empty = excel_export.pair_cells_and_boxes(make_report.load_scans([empty_scan]), exp_rows)
    assert pairing_empty.found_cells == 0 and pairing_empty.found_boxes == 0
    assert pairing_empty.missing_count == 6 and pairing_empty.matched_ok == 0
    empty_xlsx = excel_export.export_xlsx(tmp_path / "empty.xlsx", pairing_empty)
    assert empty_xlsx.is_file()

    # 2. Дубликаты + пропуск только ячейки (видна коробка C без ячейки C1) + подмена A1<->B
    scan_edge = _write_scan_rows(
        tmp_path / "scan_edge.csv",
        [
            ("A1", "400,560,120,120", 1, "f1.jpg", t0 + 1.0, 1),
            ("B", "402,290,130,130", 1, "f1.jpg", t0 + 1.0, 1),
            ("A1", "401,558,120,120", 4, "", t0 + 1.2, 1),
            ("B", "403,288,130,130", 5, "", t0 + 1.2, 1),
            ("C", "900,290,130,130", 3, "f2.jpg", t0 + 4.0, 1),
        ],
    )
    pairing_edge = excel_export.pair_cells_and_boxes(make_report.load_scans([scan_edge]), exp_rows)
    by_cell = {r.cell: r for r in pairing_edge.records}
    assert by_cell["A1"].observed_box == "B" and by_cell["A1"].status == "несовпадение"
    assert by_cell["A1"].cell_reads == 4 and by_cell["A1"].box_reads == 5
    assert by_cell["C1"].status == "не найдено" and by_cell["C1"].cell_found is False
    assert "C" in pairing_edge.unpaired_boxes

    # 3. Битый --mission-meta не оставляет недописанный .md
    bad_meta = tmp_path / "bad.json"
    bad_meta.write_text("{broken", encoding="utf-8")
    md_bad = tmp_path / "should_not_exist.md"
    rc_bad = make_report.main([
        str(scan_edge),
        "--expected", str(exp),
        "--out", str(md_bad),
        "--xlsx", str(tmp_path / "should_not_exist.xlsx"),
        "--mission-meta", str(bad_meta),
    ])
    assert rc_bad == 1
    assert not md_bad.exists()


def test_dual_camera_simultaneous_scans_no_cross_pairing_and_side_summary(tmp_path: Path) -> None:
    """Одновременные кадры левой и правой камер с одинаковым t_unix и bbox не перепутываются."""
    exp = tmp_path / "expected_dual.csv"
    fields = [
        "value", "symbology", "purpose", "side", "column", "shelf", "shelf_height_m",
        "position", "size", "kind", "cell", "expected_box", "section", "line",
        "x_m", "y_m", "z_m",
    ]
    slots = [
        ("L", "LA1", "LA", 1, "LA", 1, 0.5, 1),
        ("L", "LB1", "LE", 1, "LB", 1, 0.5, 2),
        ("R", "RA1", "RA", 1, "RA", 1, 0.5, 1),
        ("R", "RB1", "RE", 1, "RB", 1, 0.5, 2),
    ]
    with exp.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for side, cell, box, sec, line, sh, sh_m, pos in slots:
            w.writerow({
                "value": cell, "symbology": "QR", "purpose": "shelf", "side": side,
                "column": sec, "shelf": sh, "shelf_height_m": sh_m, "position": pos,
                "size": "qr_105mm", "kind": "cell", "cell": cell, "expected_box": box,
                "section": sec, "line": line, "x_m": 0.0, "y_m": 1.58 if side == "L" else -1.58,
                "z_m": sh_m - 0.14,
            })
            w.writerow({
                "value": box, "symbology": "QR", "purpose": "shelf", "side": side,
                "column": sec, "shelf": sh, "shelf_height_m": sh_m, "position": pos,
                "size": "qr_120mm", "kind": "box", "cell": cell, "expected_box": box,
                "section": sec, "line": line, "x_m": 0.0, "y_m": 1.60 if side == "L" else -1.60,
                "z_m": sh_m + 0.085,
            })

    t0 = 1796800500.0
    left_dir = tmp_path / "scan_logs_left"
    right_dir = tmp_path / "scan_logs_right"
    left_dir.mkdir()
    right_dir.mkdir()

    # Идентичные имена файлов, одинаковые t_unix и одинаковые bbox_px в двух разных камерах!
    scan_l = _write_scan_rows(
        left_dir / "scan_20261209_220000.csv",
        [
            ("LA1", "500,450,100,100", 4, "f000001_LA1.jpg", t0 + 1.0, 1),
            ("LA", "502,220,110,110", 4, "f000001_LA1.jpg", t0 + 1.0, 1),
            ("LB1", "500,450,100,100", 4, "f000002_LB1.jpg", t0 + 3.0, 1),
            ("LE", "498,220,110,110", 4, "f000002_LB1.jpg", t0 + 3.0, 1),
        ],
    )
    scan_r = _write_scan_rows(
        right_dir / "scan_20261209_220000.csv",
        [
            ("RA1", "500,450,100,100", 4, "f000001_RA1.jpg", t0 + 1.0, 1),
            ("RA", "501,220,110,110", 4, "f000001_RA1.jpg", t0 + 1.0, 1),
            ("RB1", "500,450,100,100", 4, "f000002_RB1.jpg", t0 + 3.0, 1),
            ("RE", "499,220,110,110", 4, "f000002_RB1.jpg", t0 + 3.0, 1),
        ],
    )

    xlsx_out = tmp_path / "dual_report.xlsx"
    rc = make_report.main([
        str(scan_l),
        str(scan_r),
        "--expected", str(exp),
        "--out", str(tmp_path / "dual_report.md"),
        "--xlsx", str(xlsx_out),
    ])
    assert rc == 0
    wb = openpyxl.load_workbook(str(xlsx_out))
    ws1 = wb["Инвентаризация"]
    assert ws1.max_row == 5  # заголовок + 4 паллетоместа (2 L + 2 R)
    assert ws1.cell(1, 14).value == "Сторона"
    statuses = [ws1.cell(r, 8).value for r in range(2, 6)]
    assert statuses == ["OK"] * 4
    pairs = [(ws1.cell(r, 1).value, ws1.cell(r, 2).value, ws1.cell(r, 14).value) for r in range(2, 6)]
    assert ("LA1", "LA", "Левый (L)") in pairs
    assert ("LB1", "LE", "Левый (L)") in pairs
    assert ("RA1", "RA", "Правый (R)") in pairs
    assert ("RB1", "RE", "Правый (R)") in pairs

    ws2 = wb["Сводка"]
    summary_text = "\n".join(
        str(v) for row in ws2.iter_rows(values_only=True) for v in row if v is not None
    )
    assert "Левый (L)" in summary_text and "Правый (R)" in summary_text
    wb.close()
