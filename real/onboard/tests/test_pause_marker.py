"""Юнит-тесты маркера паузы читалки штрихкодов для fpv_handoff.py --do shelf (Э3.3)."""

from __future__ import annotations

import logging
import os
import sys
import time
from pathlib import Path

import cv2
import pytest
import yaml

from barcode_reader import PauseMarker, main
from decode import Detection
from reader_config import ConfigError, PauseMarkerConfig, load_config, parse_config, with_overrides
from synth import SheetCode, camera_frame

ONBOARD = Path(__file__).resolve().parents[1]
FLIGHT_ARDUPILOT = Path(__file__).resolve().parents[2] / "flight" / "ardupilot"
POLY = ((10.0, 10.0), (50.0, 10.0), (50.0, 50.0), (10.0, 50.0))


def det(value: str = "010101", symbology: str = "QR", valid: bool = True) -> Detection:
    return Detection(value, symbology, POLY, 0.0, valid)


def test_shipped_profiles_pause_marker_defaults() -> None:
    base = load_config(ONBOARD / "barcode_reader.yaml")
    assert base.pause_marker.enabled is False
    assert base.pause_marker.path == "/dev/shm/inventory-barcode-pause"
    assert base.pause_marker.confirm_reads == 2

    decxin = load_config(ONBOARD / "barcode_reader_op5b_decxin.yaml")
    assert decxin.pause_marker.enabled is True
    assert decxin.pause_marker.path == "/dev/shm/inventory-barcode-pause"
    assert decxin.pause_marker.confirm_reads == 2


def test_pause_marker_section_optional_and_validated() -> None:
    raw = yaml.safe_load((ONBOARD / "barcode_reader.yaml").read_text(encoding="utf-8"))
    raw.pop("pause_marker", None)
    cfg = parse_config(raw)
    assert cfg.pause_marker.enabled is False

    bad_reads = {**raw, "pause_marker": {"enabled": True, "path": "/dev/shm/p", "confirm_reads": 0}}
    with pytest.raises(ConfigError, match="confirm_reads"):
        parse_config(bad_reads)

    bad_path = {**raw, "pause_marker": {"enabled": True, "path": "  ", "confirm_reads": 2}}
    with pytest.raises(ConfigError, match=r"pause_marker\.path"):
        parse_config(bad_path)


def test_pause_marker_cli_overrides() -> None:
    base = load_config(ONBOARD / "barcode_reader.yaml")
    enabled = with_overrides(base, pause_marker="/tmp/my-pause")
    assert enabled.pause_marker.enabled is True
    assert enabled.pause_marker.path == "/tmp/my-pause"
    assert base.pause_marker.enabled is False

    disabled = with_overrides(enabled, pause_marker="off")
    assert disabled.pause_marker.enabled is False


def test_pause_marker_lifecycle_and_fpv_handoff_compat(tmp_path: Path) -> None:
    if str(FLIGHT_ARDUPILOT) not in sys.path:
        sys.path.insert(0, str(FLIGHT_ARDUPILOT))
    from fpv_handoff import read_pause_marker

    marker_path = tmp_path / "inventory-barcode-pause"
    pm = PauseMarker(PauseMarkerConfig(enabled=True, path=str(marker_path), confirm_reads=3))

    reads: dict[tuple[str, str], int] = {}

    # 1. Чужой код (valid=False) паузу не ставит.
    reads[("FOREIGN", "QR")] = 1
    assert pm.update((det("FOREIGN", "QR", valid=False),), lambda v, s: reads.get((v, s), 0)) is False
    assert not marker_path.exists()

    # 2. Первое чтение валидного кода (reads=1 < 3) → маркер создан, fpv_handoff видит паузу.
    reads[("010101", "QR")] = 1
    assert pm.update((det("010101", "QR"),), lambda v, s: reads.get((v, s), 0)) is True
    assert marker_path.exists()
    assert read_pause_marker(str(marker_path), time.time(), ttl=1.5) is True

    # Состарим mtime и проверим, что второе чтение (reads=2 < 3) освежает mtime.
    old_t = time.time() - 10.0
    os.utime(marker_path, (old_t, old_t))
    assert read_pause_marker(str(marker_path), time.time(), ttl=1.5) is False

    reads[("010101", "QR")] = 2
    assert pm.update((det("010101", "QR"),), lambda v, s: reads.get((v, s), 0)) is True
    assert marker_path.stat().st_mtime > old_t + 5.0
    assert read_pause_marker(str(marker_path), time.time(), ttl=1.5) is True

    # 3. Третье чтение (reads=3 >= 3) → все видимые коды подтверждены → маркер снят.
    reads[("010101", "QR")] = 3
    assert pm.update((det("010101", "QR"),), lambda v, s: reads.get((v, s), 0)) is False
    assert not marker_path.exists()
    assert read_pause_marker(str(marker_path), time.time(), ttl=1.5) is False

    # 4. Новый код появился (reads=1) → маркер стоит; кадр стал пустым → маркер снят.
    reads[("010201", "Code128")] = 1
    assert pm.update((det("010201", "Code128"),), lambda v, s: reads.get((v, s), 0)) is True
    assert marker_path.exists()
    assert pm.update((), lambda v, s: reads.get((v, s), 0)) is False
    assert not marker_path.exists()

    # 5. Активный маркер снимается по clear() (вызывается в finally/close).
    assert pm.update((det("010201", "Code128"),), lambda v, s: reads.get((v, s), 0)) is True
    assert marker_path.exists()
    pm.clear()
    assert not marker_path.exists()
    assert pm.active is False


def test_pause_marker_unavailable_dir_does_not_crash_and_rate_limits(
    tmp_path: Path, caplog: pytest.LogCaptureFixture
) -> None:
    missing = tmp_path / "no_such_dir" / "inventory-barcode-pause"
    pm = PauseMarker(
        PauseMarkerConfig(enabled=True, path=str(missing), confirm_reads=2),
        warn_interval_s=60.0,
    )
    with caplog.at_level(logging.WARNING, logger="barcode_reader"):
        for _ in range(5):
            assert pm.update((det("010101", "QR"),), lambda _v, _s: 1) is False
        pm.clear()
    warnings = [r for r in caplog.records if r.levelno == logging.WARNING and "маркер паузы" in r.message]
    assert len(warnings) == 1


def test_reader_main_clears_pause_marker_on_exit(tmp_path: Path, sheets: dict[str, SheetCode]) -> None:
    """Один кадр с новым кодом (reads=1 < 2): при завершении main маркер чисто снят в finally."""
    frames = tmp_path / "frames"
    frames.mkdir()
    bgr = camera_frame(sheets["qr_120mm"], distance_m=1.0, roll_deg=180)
    ok, buf = cv2.imencode(".jpg", bgr)
    assert ok
    buf.tofile(str(frames / "001.jpg"))

    marker = tmp_path / "pause_marker"
    logs = tmp_path / "logs"
    rc = main(
        [
            "--source",
            "images",
            "--input",
            str(frames),
            "--log-dir",
            str(logs),
            "--pause-marker",
            str(marker),
        ]
    )
    assert rc == 0
    assert not marker.exists()
