"""pass_model.py: модель прохода находит всё на штатном режиме, чувствует смаз, сходится с читалкой."""

from __future__ import annotations

from pathlib import Path

import pytest

from pass_model import LATENCY_LIMIT_S, READER_CFG, PassParams, Wall, run_pass, summary_markdown


@pytest.fixture(scope="module")
def sheets_dir(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return tmp_path_factory.mktemp("sheets")


def test_wall_geometry(sheets_dir: Path) -> None:
    wall = Wall(sheets_dir, 1.5)
    assert len(wall.placed) == 16  # 4 полки × 2 позиции × (QR + Code128)
    for p in wall.placed:  # рамка символа — размер символа на листе (expected_codes.csv)
        want_mm = 120.0 if p.symbology == "QR" else 45.0
        assert (p.box[3] - p.box[1]) / wall.k == pytest.approx(want_mm, rel=0.08), p
    low = min(wall.placed, key=lambda p: p.height_m)
    high = max(wall.placed, key=lambda p: p.height_m)
    # Проход начинается, когда нижнего кода ещё нет в кадре, и кончается, когда верхний ушёл.
    assert not wall.in_view(low, wall.z_lo + 0.2)
    assert not wall.in_view(high, wall.z_hi - 0.2)


def test_params_effective_rate_and_blur() -> None:
    assert PassParams(decode_fps=4.0).fps_eff == pytest.approx(30 / 8)  # шаг по кадрам целый
    assert PassParams(1.5, 0.3, 1 / 500).blur_px() == 0  # меньше 1 px — смаза нет вовсе
    assert PassParams(1.5, 0.5, 1 / 30).blur_px() == 22


def test_nominal_pass_reads_everything(sheets_dir: Path, tmp_path: Path) -> None:
    """План: 1.5 м, 0.3 м/с, Pi ≥5 к/с — всё в CSV быстрее 3 с (без вибрации).

    Расхождение с barcode_reader.py по тому же видео run_pass сам превращает в ошибку.
    """
    r = run_pass(PassParams(1.5, 0.3, 1 / 500, 5.0), tmp_path / "run", sheets_dir)

    assert r.found == 16 and not r.late and not r.foreign
    lat = [c.latency_s for c in r.codes if c.latency_s is not None]
    # В задержке всегда есть задержка DV20 и декод кадра; меньше её быть не может.
    assert min(lat) >= READER_CFG.timing.cam_lag_s and max(lat) <= LATENCY_LIMIT_S
    assert "Найдено 16 из 16" in r.report_md.read_text(encoding="utf-8")
    assert "| 1.5 | 0.3 | 1/500 | 5 | 0 |" in summary_markdown([r])


def test_long_exposure_kills_qr_not_code128(sheets_dir: Path, tmp_path: Path) -> None:
    """Смаз при наборе вертикальный — вдоль штрихов Code128, поперёк модулей QR."""
    r = run_pass(PassParams(1.5, 0.5, 1 / 30, 5.0), tmp_path / "run", sheets_dir)

    qr = [c for c in r.codes if c.placed.symbology == "QR"]
    c128 = [c for c in r.codes if c.placed.symbology == "Code128"]
    assert sum(c.csv_t is not None for c in qr) < len(qr) // 2
    assert all(c.csv_t is not None for c in c128)
