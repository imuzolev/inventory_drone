"""Журнал (дедуп, reads, частота повторов, целостность после kill, кадры) и проверка конфига."""

from __future__ import annotations

import csv
import subprocess
import sys
import textwrap
import threading
import time
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
import yaml

from decode import Detection
from reader_config import ConfigError, load_config, parse_config, with_overrides
from scan_log import COLUMNS, EvidenceJob, EvidenceWriter, ScanLog

ONBOARD = Path(__file__).resolve().parents[1]
POLY = ((100.0, 100.0), (200.0, 100.0), (200.0, 150.0), (100.0, 150.0))
BLANK = np.full((1080, 1920, 3), 128, np.uint8)


def det(value: str = "990201", symbology: str = "QR", valid: bool = True) -> Detection:
    return Detection(value, symbology, POLY, 180.0, valid)


def rows(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def wait_written(ev: EvidenceWriter, n: int, timeout_s: float = 5.0) -> None:
    t_end = time.monotonic() + timeout_s
    while ev.written + ev.failed < n and time.monotonic() < t_end:
        time.sleep(0.01)


def test_dedup_reads_and_repeat_interval(tmp_path: Path) -> None:
    log = ScanLog(tmp_path, "t", repeat_row_interval_s=2.0, evidence=None)
    for i, t in enumerate((100.0, 100.5, 101.0, 102.1, 102.5, 104.2), start=1):
        log.record(t, t, i, BLANK, (det(),))
    log.close()
    got = rows(tmp_path / "scan_t.csv")
    assert [r["reads"] for r in got] == ["1", "4", "6"]
    assert [r["t_unix"] for r in got] == ["100.000", "102.100", "104.200"]
    assert log.summary() == {("990201", "QR"): 6}
    assert list(got[0]) == list(COLUMNS)
    assert got[0]["bbox_px"] == "100,100,100,50"
    assert got[0]["time_utc"].endswith("+00:00")


def test_same_value_two_symbologies_are_two_codes(tmp_path: Path) -> None:
    log = ScanLog(tmp_path, "t", 2.0, None)
    new = log.record(1.0, 1.0, 1, BLANK, (det("010101", "QR"), det("010101", "Code128")))
    log.close()
    assert len(new) == 2
    assert {(r["value"], r["symbology"]) for r in rows(log.csv_path)} == {
        ("010101", "QR"),
        ("010101", "Code128"),
    }


def test_foreign_code_kept_with_valid_0(tmp_path: Path) -> None:
    log = ScanLog(tmp_path, "t", 2.0, None)
    log.record(1.0, 1.0, 1, BLANK, (det("HELLO", "QR", valid=False),))
    log.close()
    (row,) = rows(log.csv_path)
    assert (row["value"], row["valid"]) == ("HELLO", "0")


def test_evidence_one_jpeg_per_new_frame(tmp_path: Path) -> None:
    ev = EvidenceWriter(rotate_deg=180, jpeg_quality=80, max_queue=4)
    log = ScanLog(tmp_path, "t", 2.0, ev)
    log.record(1.0, 1.0, 7, BLANK, (det("010101"), det("010102")))
    log.record(1.5, 1.5, 8, BLANK, (det("010101"),))  # повтор — без нового кадра
    wait_written(ev, 1)
    ev.close(5.0)
    log.close()
    got = rows(log.csv_path)
    first = [r for r in got if r["reads"] == "1"]
    assert {r["frame"] for r in first} == {"f000007_010101.jpg"}
    assert sorted(p.name for p in log.frames_dir.iterdir()) == ["f000007_010101.jpg"]
    assert ev.written == 1 and ev.failed == 0
    # Итоговая строка при закрытии: у 010101 было 2 чтения, а записана строка только с reads=1.
    assert [(r["value"], r["reads"], r["frame"]) for r in got[2:]] == [("010101", "2", "")]


def test_dropped_evidence_leaves_frame_empty(tmp_path: Path) -> None:
    """Кадр не принят в очередь — в CSV нет ссылки на файл, которого не будет."""
    gate = threading.Event()

    class SlowWriter(EvidenceWriter):
        def _render(self, job: EvidenceJob) -> np.ndarray:
            gate.wait(5.0)
            return super()._render(job)

    ev = SlowWriter(rotate_deg=180, jpeg_quality=80, max_queue=1)
    log = ScanLog(tmp_path, "t", 2.0, ev)
    for i in range(4):
        log.record(float(i), float(i), i, BLANK, (det(f"01010{i}"),))
    gate.set()
    ev.close(5.0)
    log.close()
    got = rows(log.csv_path)
    assert ev.dropped >= 1
    assert sum(r["frame"] == "" for r in got) == ev.dropped
    on_disk = {p.name for p in log.frames_dir.iterdir()}
    assert {r["frame"] for r in got if r["frame"]} == on_disk


def test_repeat_interval_ignores_wall_clock_steps(tmp_path: Path) -> None:
    """NTP отвёл часы назад посреди прохода — повторы всё равно пишутся (интервал по t_mono)."""
    log = ScanLog(tmp_path, "t", 2.0, None)
    log.record(1000.0, 10.0, 1, BLANK, (det(),))
    log.record(400.0, 12.5, 2, BLANK, (det(),))  # t_unix назад на 10 минут, t_mono +2.5 с
    log.close()
    assert [r["reads"] for r in rows(log.csv_path)] == ["1", "2"]


def test_existing_pass_is_never_appended(tmp_path: Path) -> None:
    ScanLog(tmp_path, "t", 2.0, None).close()
    with pytest.raises(FileExistsError):
        ScanLog(tmp_path, "t", 2.0, None)


def test_evidence_overflow_is_counted_not_blocking(tmp_path: Path) -> None:
    gate = threading.Event()

    class SlowWriter(EvidenceWriter):
        def _render(self, job: EvidenceJob) -> np.ndarray:
            gate.wait(5.0)
            return super()._render(job)

    ev = SlowWriter(rotate_deg=0, jpeg_quality=80, max_queue=1)
    jobs = [EvidenceJob(tmp_path / f"{i}.jpg", BLANK, (det(),)) for i in range(4)]
    t0 = time.monotonic()
    accepted = [ev.submit(j) for j in jobs]
    assert time.monotonic() - t0 < 0.5  # главный цикл не ждёт диск
    assert ev.dropped >= 2 and accepted.count(False) == ev.dropped
    gate.set()
    ev.close(5.0)


def test_csv_survives_kill(tmp_path: Path) -> None:
    """Процесс убит посреди записи (os._exit без close) — CSV читается, строки целые."""
    script = textwrap.dedent(
        f"""
        import os, sys
        sys.path.insert(0, {str(ONBOARD)!r})
        import numpy as np
        from decode import Detection
        from scan_log import ScanLog
        log = ScanLog(__import__('pathlib').Path({str(tmp_path)!r}), 'k', 0.0, None)
        poly = ((1.0, 1.0), (2.0, 1.0), (2.0, 2.0), (1.0, 2.0))
        frame = np.zeros((10, 10, 3), np.uint8)
        for i in range(200):
            log.record(float(i), float(i), i, frame, (Detection('%06d' % (i % 7), 'QR', poly, 0.0, True),))
        os._exit(9)
        """
    )
    proc = subprocess.run([sys.executable, "-c", script], check=False, capture_output=True, text=True)
    assert proc.returncode == 9, proc.stderr
    got = rows(tmp_path / "scan_k.csv")
    assert len(got) == 200
    assert all(len(r) == len(COLUMNS) and None not in r.values() for r in got)


# --- конфиг -------------------------------------------------------------------------


@pytest.fixture
def raw_cfg() -> dict:
    return yaml.safe_load((ONBOARD / "barcode_reader.yaml").read_text(encoding="utf-8"))


def test_shipped_config_loads() -> None:
    cfg = load_config(ONBOARD / "barcode_reader.yaml")
    assert cfg.rotate.deg == 180  # камера ровно, вверх ногами (12.10)
    assert cfg.timing.cam_lag_s == pytest.approx(0.32)
    assert cfg.log.dir.startswith("/home/orangepi/")  # не /var/log (zram)


@pytest.mark.parametrize(
    ("mutate", "message"),
    [
        (lambda c: c["camera"].pop("width"), "camera.width: нет ключа"),
        (lambda c: c["camera"].__setitem__("width", "1920"), "camera.width"),
        (lambda c: c["camera"].__setitem__("fps", True), "camera.fps"),
        (lambda c: c["log"].__setitem__("extra", 1), "лишние ключи ['extra']"),
        (lambda c: c.__setitem__("bogus", {}), "лишние ключи ['bogus']"),
        (lambda c: c["decode"].__setitem__("formats", ["QR", "EAN13"]), "EAN13"),
        (lambda c: c["rotate"].__setitem__("deg", 136), "rotate.deg: 136"),
        (lambda c: c["rotate"].__setitem__("deg", 180.0), "rotate.deg"),
        (lambda c: c["rotate"].__setitem__("formats", ["Code128"]), "лишние ключи ['formats']"),
        (lambda c: c["decode"].__setitem__("formats", []), "пустой список"),
        (lambda c: c["camera"].__setitem__("v4l2_controls", {"a,b=1": 1}), "недопустимые имена"),
        (lambda c: c["camera"].__setitem__("device", " "), "camera.device: пустая строка"),
        (lambda c: c["camera"].__setitem__("require_format", "yes"), "camera.require_format"),
        (lambda c: c["camera"].__setitem__("stall_fail_s", 0), "camera.stall_fail_s"),
        (lambda c: c["log"].__setitem__("dir", ""), "log.dir: пустая строка"),
        (lambda c: c["log"].update({1: 1, "x": 2}), "лишние ключи ['1', 'x']"),
        (lambda c: c["decode"].__setitem__("value_pattern", "("), "value_pattern"),
        (lambda c: c["camera"].__setitem__("fourcc", "MJPEG"), "fourcc"),
        (lambda c: c["camera"].__setitem__("v4l2_controls", {"exposure": "fast"}), "v4l2_controls.exposure"),
    ],
)
def test_bad_config_fails_at_start(raw_cfg: dict, mutate, message: str) -> None:  # type: ignore[no-untyped-def]
    mutate(raw_cfg)
    with pytest.raises(ConfigError, match=message.replace("[", r"\[").replace("]", r"\]")):
        parse_config(raw_cfg)


def test_int_accepted_for_float_and_device(raw_cfg: dict) -> None:
    raw_cfg["timing"]["cam_lag_s"] = 0
    raw_cfg["camera"]["device"] = 0
    cfg = parse_config(raw_cfg)
    assert cfg.timing.cam_lag_s == 0.0 and isinstance(cfg.timing.cam_lag_s, float)
    assert cfg.camera.device == 0


def test_overrides_do_not_mutate(raw_cfg: dict) -> None:
    cfg = parse_config(raw_cfg)
    out = with_overrides(cfg, rotate_deg=0, log_dir="logs", device=1)
    assert (out.rotate.deg, out.log.dir, out.camera.device) == (0, "logs", 1)
    assert (cfg.rotate.deg, cfg.camera.device) == (180, raw_cfg["camera"]["device"])
    assert replace(out, rotate=cfg.rotate).rotate.deg == 180
    with pytest.raises(ConfigError):
        with_overrides(cfg, rotate_deg=45)
