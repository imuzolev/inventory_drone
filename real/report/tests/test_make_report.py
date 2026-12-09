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


def _write_flight_log(
    path: Path,
    points: list[tuple[float, float]],
    *,
    echo_fail_idx: int | None = None,
    rc_loss_idx: int | None = None,
) -> Path:
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow([
            "t_s", "t_unix", "kto", "blok", "rezhim", "sw", "go", "rc_age", "rc_ok", "echo",
            "thr_in", "ovr_roll", "ovr_pitch", "ovr_thr", "ovr_yaw", "alt", "faza",
        ])
        t0 = points[0][0]
        for i, (t_unix, alt) in enumerate(points):
            w.writerow([
                f"{t_unix - t0:.2f}",
                f"{t_unix:.3f}",
                "pi",
                0,
                "ALT_HOLD",
                1900,
                1900,
                0.02,
                0 if i == rc_loss_idx else 1,
                0 if i == echo_fail_idx else 1,
                1499,
                1500,
                1500,
                1680,
                1500,
                f"{alt:.2f}",
                "стеллаж: подъём",
            ])
    return path


def test_flight_log_altitude_binding_and_tier_mismatch(tmp_path: Path) -> None:
    import json

    exp = write_expected(tmp_path / "expected_codes.csv")
    scan = write_scan(tmp_path / "scan_20261209_120000.csv")
    # В write_scan:
    #   i=0 (t=1791809092.0): 010101 QR (ожидаемая полка 0.5 м)
    #   i=1 (t=1791809093.0): 010101 Code128 (0.5 м)
    #   i=3 (t=1791809095.0): 010201 QR (ожидаемая полка 1.0 м)
    t_base = 1791809092.0
    # На t_base+0: alt=0.52 (ок, Δ=+0.02); на t_base+1: alt=0.54 (ок);
    # на t_base+3: alt=1.60 (ошибка яруса, Δ=+0.60!)
    fpv = _write_flight_log(
        tmp_path / "fpv_0001.csv",
        [
            (t_base - 0.5, 0.48),
            (t_base + 0.0, 0.52),
            (t_base + 1.0, 0.54),
            (t_base + 2.0, 1.00),
            (t_base + 3.0, 1.60),
            (t_base + 5.0, 2.05),
        ],
        echo_fail_idx=2,
        rc_loss_idx=4,
    )
    # meta.json с source="camera" → cam_lag_s=0.10 уже учтена в scan CSV, повторно НЕ вычитается!
    (tmp_path / "scan_20261209_120000_meta.json").write_text(
        json.dumps({"source": "camera", "config": {"timing": {"cam_lag_s": 0.10}}}),
        encoding="utf-8",
    )

    out = tmp_path / "report_sync.md"
    rc = main([str(scan), "--expected", str(exp), "--flight-log", str(fpv), "--out", str(out)])
    assert rc == 0
    md = out.read_text(encoding="utf-8")

    # Секция «Телеметрия прохода»
    tel = section(md, "Телеметрия прохода")
    assert "ALT_HOLD" in tel
    assert "0.48 .. 2.05 м" in tel
    assert "уже учтена в scan CSV" in tel
    assert "срывов эха: 1" in tel
    assert "потерь RC: 1" in tel
    assert "полный перехват 4 осей (RPY): OK" in tel

    # Таблица «Сверка» с фактической высотой и Δ
    rows = {(r[0], r[1]): r for r in table(md, "Сверка")}
    # 010101 QR: план 0.5, факт 0.52, Δ +0.02 (без предупреждения)
    r_ok = rows[("010101", "QR")]
    assert r_ok[3:6] == ["0.5", "0.52", "+0.02"]
    # 010201 QR: план 1.0, факт 1.60, Δ +0.60 → подсвечена возможная ошибка яруса!
    r_bad = rows[("010201", "QR")]
    assert r_bad[3:5] == ["1.0", "1.60"]
    assert "⚠️" in r_bad[5] and "+0.60" in r_bad[5]
    # Не найденный код → прочерки в высоте
    assert rows[("010102", "QR")][4:6] == ["—", "—"]


def test_flight_log_cam_lag_from_meta_video_and_cli_override(tmp_path: Path) -> None:
    import json

    exp = write_expected(tmp_path / "expected_codes.csv")
    scan = write_scan(tmp_path / "scan_20261209_120100.csv")
    t_base = 1791809092.0
    # Линейный подъём: alt(t) = 0.50 + 1.0 * (t - t_base) -> сдвиг времени на -0.30 с даёт -0.30 м!
    fpv = _write_flight_log(
        tmp_path / "fpv_0002.csv",
        [(t_base + dt, 0.50 + dt) for dt in (-1.0, -0.5, 0.0, 0.5, 1.0, 2.0, 3.0, 4.0, 5.0)],
    )
    # 1) meta.json с source="video" и cam_lag_s=0.30 → вычитает 0.30 с: alt(t_base - 0.30) = 0.20 м
    (tmp_path / "scan_20261209_120100_meta.json").write_text(
        json.dumps({"source": "video", "config": {"timing": {"cam_lag_s": 0.30}}}),
        encoding="utf-8",
    )
    out1 = tmp_path / "r1.md"
    assert main([str(scan), "--expected", str(exp), "--flight-log", str(fpv), "--out", str(out1)]) == 0
    rows1 = {(r[0], r[1]): r for r in table(out1.read_text(encoding="utf-8"), "Сверка")}
    assert rows1[("010101", "QR")][4] == "0.20"

    # 2) Явный --cam-lag-s 0.10 перекрывает meta.json → alt(t_base - 0.10) = 0.40 м
    out2 = tmp_path / "r2.md"
    assert (
        main([
            str(scan), "--expected", str(exp), "--flight-log", str(fpv),
            "--cam-lag-s", "0.10", "--out", str(out2),
        ])
        == 0
    )
    rows2 = {(r[0], r[1]): r for r in table(out2.read_text(encoding="utf-8"), "Сверка")}
    assert rows2[("010101", "QR")][4] == "0.40"


def _shelf_scan_rows(keys: list[tuple[str, str]]) -> list[tuple]:
    return [(val, sym, 2, f"f_{val}_{sym}.jpg", 1) for val, sym in keys]


def test_single_pass_omits_multipass_section(report) -> None:  # type: ignore[no-untyped-def]
    """Обратная совместимость: при одном CSV секция «По проходам» не выводится."""
    md, code, _ = report
    assert code == 0
    assert "## По проходам" not in md
    assert "3 прохода подряд" not in md


def test_multipass_three_consecutive_passes_ok(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    exp = write_expected(tmp_path / "expected_codes.csv")
    shelf_keys = [(v, s) for v, s, p, *_ in EXPECTED if p == "shelf"]  # 6 кодов
    # 5/6 (83%), 6/6 (100%), 5/6 (83%) — все три ≥ 80%
    write_scan(tmp_path / "scan_20261209_120001.csv", _shelf_scan_rows(shelf_keys[:5]))
    write_scan(tmp_path / "scan_20261209_120002.csv", _shelf_scan_rows(shelf_keys))
    write_scan(tmp_path / "scan_20261209_120003.csv", _shelf_scan_rows(shelf_keys[1:]))
    (tmp_path / "scan_20261209_120001_perf.csv").write_text("t_unix\n1\n", encoding="utf-8")

    out = tmp_path / "multi_ok.md"
    rc = main([str(tmp_path / "scan_*.csv"), "--expected", str(exp), "--out", str(out)])
    assert rc == 0
    stdout = capsys.readouterr().out
    assert "3 прохода подряд ≥ 80%: ДА" in stdout

    md = out.read_text(encoding="utf-8")
    sec = section(md, "По проходам")
    assert "**3 прохода подряд ≥ 80%: ДА**" in sec
    assert "успешных проходов: 3 из 3" in sec
    assert "макс. серия подряд: 3" in sec
    assert table(md, "По проходам") == [
        ["1", "scan_20261209_120001.csv", "5", "6", "5", "83%", "да"],
        ["2", "scan_20261209_120002.csv", "6", "6", "6", "100%", "да"],
        ["3", "scan_20261209_120003.csv", "5", "6", "5", "83%", "да"],
    ]


def test_multipass_broken_streak_and_recovery_with_empty_pass(tmp_path: Path) -> None:
    exp = write_expected(tmp_path / "expected_codes.csv")
    shelf_keys = [(v, s) for v, s, p, *_ in EXPECTED if p == "shelf"]

    # Серия разорвана: [100%, 50%, 83%, 100%] — 3 успешных всего, но подряд только 2 → НЕТ
    p1 = write_scan(tmp_path / "scan_01.csv", _shelf_scan_rows(shelf_keys))
    p2 = write_scan(tmp_path / "scan_02.csv", _shelf_scan_rows(shelf_keys[:3]))
    p3 = write_scan(tmp_path / "scan_03.csv", _shelf_scan_rows(shelf_keys[:5]))
    p4 = write_scan(tmp_path / "scan_04.csv", _shelf_scan_rows(shelf_keys))
    rep_fail = make_report.build_report([p1, p2, p3, p4], exp, {"shelf"})
    assert rep_fail.series_passed is False
    assert rep_fail.max_consecutive_passes == 2
    assert "**3 прохода подряд ≥ 80%: НЕТ**" in section(rep_fail.markdown, "По проходам")
    assert table(rep_fail.markdown, "По проходам")[1][6] == "**нет**"

    # Пустой проход учитывается как провал (0%), но последующие 3 прохода ≥ 80% дают ДА
    p_empty = write_scan(tmp_path / "scan_empty.csv", [])
    p5 = write_scan(tmp_path / "scan_05.csv", _shelf_scan_rows(shelf_keys[1:]))
    rep_ok = make_report.build_report([p1, p_empty, p3, p4, p5], exp, {"shelf"})
    assert rep_ok.series_passed is True
    assert rep_ok.max_consecutive_passes == 3
    rows = table(rep_ok.markdown, "По проходам")
    assert rows[1] == ["2", "scan_empty.csv", "0", "6", "0", "0%", "**нет**"]
    assert "**3 прохода подряд ≥ 80%: ДА**" in section(rep_ok.markdown, "По проходам")


def test_multipass_two_passes_and_exact_80_percent_boundary(tmp_path: Path) -> None:
    # 2 прохода по 100% — недостаточно для серии из 3
    exp = write_expected(tmp_path / "expected_codes.csv")
    shelf_keys = [(v, s) for v, s, p, *_ in EXPECTED if p == "shelf"]
    a = write_scan(tmp_path / "scan_a.csv", _shelf_scan_rows(shelf_keys))
    b = write_scan(tmp_path / "scan_b.csv", _shelf_scan_rows(shelf_keys))
    rep2 = make_report.build_report([a, b], exp, {"shelf"})
    assert rep2.series_passed is False
    assert rep2.max_consecutive_passes == 2
    assert "**3 прохода подряд ≥ 80%: НЕТ**" in section(rep2.markdown, "По проходам")

    # Граница ровно 80% (4 из 5 кодов) в 3 проходах подряд → ДА
    exp5 = tmp_path / "expected_5.csv"
    with exp5.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow([*EXPECTED_REQUIRED, "module_mm", "symbol_w_mm", "symbol_h_mm", "pdf", "page"])
        for i, row in enumerate(EXPECTED[:5], start=2):
            w.writerow([*row, 1.5, 100, 45, "shelf.pdf", i])
    keys5 = [(v, s) for v, s, *_ in EXPECTED[:5]]
    passes5 = [
        write_scan(tmp_path / f"scan_b{i}.csv", _shelf_scan_rows(keys5[:4])) for i in range(1, 4)
    ]
    rep5 = make_report.build_report(passes5, exp5, {"shelf"})
    assert rep5.series_passed is True
    assert rep5.max_consecutive_passes == 3
    assert all(r[5:] == ["80%", "да"] for r in table(rep5.markdown, "По проходам"))
