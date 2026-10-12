"""CameraSource и главный цикл на поддельной камере: переоткрытие, падение потока захвата,
долгое молчание камеры, не тот формат. Настоящая DV20 проверяется на борту (PLAN_E0_3.md п. 9)."""

from __future__ import annotations

import json
import threading
import time
from collections.abc import Callable
from dataclasses import replace
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest
import yaml

import frame_source
from barcode_reader import main
from frame_source import CameraSource

ONBOARD = Path(__file__).resolve().parents[1]
FRAME = np.full((48, 64, 3), 128, np.uint8)


class FakeCap:
    """Подмена cv2.VideoCapture: read() по сценарию, get() — заданный формат."""

    def __init__(
        self,
        reads: Callable[[int], tuple[bool, np.ndarray | None]],
        fourcc: str = "MJPG",
        size: tuple[int, int] = (1920, 1080),
        opened: bool = True,
    ) -> None:
        self._reads = reads
        self._n = 0
        self._opened = opened
        self._props = {
            cv2.CAP_PROP_FOURCC: float(cv2.VideoWriter_fourcc(*fourcc)),
            cv2.CAP_PROP_FRAME_WIDTH: float(size[0]),
            cv2.CAP_PROP_FRAME_HEIGHT: float(size[1]),
            cv2.CAP_PROP_FPS: 30.0,
        }
        self.released = False

    def set(self, prop: int, value: float) -> bool:
        return True

    def get(self, prop: int) -> float:
        return self._props.get(prop, 0.0)

    def isOpened(self) -> bool:
        return self._opened

    def read(self) -> tuple[bool, np.ndarray | None]:
        self._n += 1
        time.sleep(0.002)
        return self._reads(self._n)

    def release(self) -> None:
        self.released = True


def install(monkeypatch: pytest.MonkeyPatch, caps: list[FakeCap]) -> list[FakeCap]:
    """Каждое открытие камеры берёт следующую поддельную; последняя повторяется."""
    opened: list[FakeCap] = []

    def factory(*_args: Any, **_kwargs: Any) -> FakeCap:
        cap = caps[min(len(opened), len(caps) - 1)]
        opened.append(cap)
        return cap

    monkeypatch.setattr(frame_source.cv2, "VideoCapture", factory)
    return opened


def always(n: int) -> tuple[bool, np.ndarray | None]:
    return True, FRAME


@pytest.fixture
def cam_cfg(reader_cfg):  # type: ignore[no-untyped-def]
    return replace(reader_cfg.camera, device=0, reopen_pause_s=0.05, close_timeout_s=2.0)


def collect(src: CameraSource, n: int, timeout_s: float = 5.0) -> list[int]:
    idx: list[int] = []
    t_end = time.monotonic() + timeout_s
    while len(idx) < n and time.monotonic() < t_end:
        f = src.next_frame(0.5)
        if f is not None:
            idx.append(f.idx)
    return idx


def test_reopens_after_dropout_and_never_repeats_a_frame(monkeypatch, cam_cfg) -> None:  # type: ignore[no-untyped-def]
    first = FakeCap(lambda n: (True, FRAME) if n <= 3 else (False, None))
    second = FakeCap(always)
    install(monkeypatch, [first, second])
    src = CameraSource(cam_cfg)
    src.start()
    try:
        idx = collect(src, 8)
    finally:
        src.close()
    assert len(idx) == 8 and idx == sorted(set(idx)), idx
    assert src.reopens == 1 and first.released
    assert src.error is None


def test_capture_thread_crash_is_reported(monkeypatch, cam_cfg) -> None:  # type: ignore[no-untyped-def]
    def boom(n: int) -> tuple[bool, np.ndarray | None]:
        raise RuntimeError("usb ушёл")

    install(monkeypatch, [FakeCap(boom)])
    src = CameraSource(cam_cfg)
    src.start()
    try:
        t0 = time.monotonic()
        assert src.next_frame(2.0) is None
        assert time.monotonic() - t0 < 1.5  # next_frame разбужен ошибкой, а не таймаутом
        assert src.error is not None and "usb ушёл" in src.error
    finally:
        src.close()


def test_wrong_format_is_an_open_error(monkeypatch, cam_cfg) -> None:  # type: ignore[no-untyped-def]
    cap = FakeCap(always, fourcc="YUYV")
    install(monkeypatch, [cap])
    with pytest.raises(OSError, match="fourcc"):
        CameraSource(cam_cfg).start()
    assert cap.released  # монопольную камеру не держим


def test_wrong_format_tolerated_when_not_required(monkeypatch, cam_cfg) -> None:  # type: ignore[no-untyped-def]
    install(monkeypatch, [FakeCap(always, fourcc="YUYV", size=(640, 480))])
    src = CameraSource(replace(cam_cfg, require_format=False))
    src.start()
    try:
        assert collect(src, 2)
    finally:
        src.close()


def test_close_does_not_open_camera_again(monkeypatch, cam_cfg) -> None:  # type: ignore[no-untyped-def]
    dead = FakeCap(lambda n: (False, None))
    opened = install(monkeypatch, [dead])
    src = CameraSource(replace(cam_cfg, reopen_pause_s=0.3))
    src.start()
    time.sleep(0.1)  # поток в паузе перед переоткрытием
    src.close()
    n = len(opened)
    time.sleep(0.5)
    assert len(opened) == n


# --- главный цикл с поддельной камерой ---------------------------------------------


def write_cfg(tmp_path: Path, **camera: Any) -> Path:
    raw = yaml.safe_load((ONBOARD / "barcode_reader.yaml").read_text(encoding="utf-8"))
    raw["camera"].update({"device": 0, "reopen_pause_s": 0.05, "close_timeout_s": 2.0, **camera})
    raw["log"]["dir"] = str(tmp_path / "logs")
    path = tmp_path / "cfg.yaml"
    path.write_text(yaml.safe_dump(raw, allow_unicode=True), encoding="utf-8")
    return path


def run_main(cfg: Path, *extra: str) -> tuple[int, dict, float]:
    t0 = time.monotonic()
    code = main(["--config", str(cfg), "--source", "camera", *extra])
    elapsed = time.monotonic() - t0
    (meta_path,) = (cfg.parent / "logs").glob("scan_*_meta.json")
    return code, json.loads(meta_path.read_text(encoding="utf-8")), elapsed


def test_main_exits_1_when_capture_thread_dies(monkeypatch, tmp_path) -> None:  # type: ignore[no-untyped-def]
    calls = {"n": 0}

    def flaky(n: int) -> tuple[bool, np.ndarray | None]:
        calls["n"] += 1
        if calls["n"] > 5:
            raise RuntimeError("cv2 упал")
        return True, FRAME

    install(monkeypatch, [FakeCap(flaky)])
    code, meta, elapsed = run_main(write_cfg(tmp_path))
    assert code == 1 and meta["stop_reason"] == "source_failed" and meta["exit_code"] == 1
    assert elapsed < 10


def test_main_exits_1_when_camera_stays_silent(monkeypatch, tmp_path) -> None:  # type: ignore[no-untyped-def]
    install(monkeypatch, [FakeCap(lambda n: (False, None))])
    code, meta, elapsed = run_main(write_cfg(tmp_path, stall_fail_s=1.5))
    assert code == 1 and meta["stop_reason"] == "source_failed"
    assert meta["camera_reopens"] >= 1
    assert elapsed < 10


def test_main_duration_stops_cleanly(monkeypatch, tmp_path) -> None:  # type: ignore[no-untyped-def]
    install(monkeypatch, [FakeCap(always)])
    code, meta, _ = run_main(write_cfg(tmp_path), "--duration-s", "0.5")
    assert code == 0 and meta["stop_reason"] == "duration"
    assert meta["frames_decoded"] > 0 and meta["camera_actual"]["fourcc"] == "MJPG"


def test_main_wrong_format_exit_1(monkeypatch, tmp_path) -> None:  # type: ignore[no-untyped-def]
    install(monkeypatch, [FakeCap(always, fourcc="YUYV")])
    code, meta, _ = run_main(write_cfg(tmp_path))
    assert code == 1 and meta["stop_reason"] == "error"


def test_threads_do_not_leak(monkeypatch, tmp_path) -> None:  # type: ignore[no-untyped-def]
    before = {t.name for t in threading.enumerate()}
    install(monkeypatch, [FakeCap(always)])
    run_main(write_cfg(tmp_path), "--duration-s", "0.3")
    alive = [t.name for t in threading.enumerate() if t.name in ("capture", "evidence")]
    assert not alive or set(alive) <= before, alive
