"""Производительность читалки — `scan_<stamp>_perf.csv`, строка раз в perf.interval_s.

Нужна для Э0.4: хватает ли Orange Pi (A55) на ≥5 к/с декода 1080p, не греется ли.
CPU% — по /proc/stat (вся система), температура — максимум по /sys/class/thermal; на ноутбуке
под Windows эти колонки пустые.
"""

from __future__ import annotations

import csv
import glob
import os
import time
from pathlib import Path

import numpy as np

PERF_COLUMNS = (
    "t_unix",
    "capture_fps",
    "decode_fps",
    "decode_ms_p50",
    "decode_ms_p95",
    "loop_ms_p95",
    "cpu_pct",
    "temp_c",
    "detections",
    "evidence_dropped",
    "evidence_failed",
    "camera_reopens",
)


def _read_proc_stat() -> tuple[int, int] | None:
    """(busy, total) тиков CPU из /proc/stat или None, если файла нет."""
    try:
        with open("/proc/stat", encoding="ascii") as f:
            parts = f.readline().split()
    except OSError:
        return None
    if not parts or parts[0] != "cpu":
        return None
    vals = [int(v) for v in parts[1:]]
    idle = vals[3] + (vals[4] if len(vals) > 4 else 0)  # idle + iowait
    total = sum(vals)
    return total - idle, total


def read_temp_c() -> float | None:
    temps = []
    for path in glob.glob("/sys/class/thermal/thermal_zone*/temp"):
        try:
            with open(path, encoding="ascii") as f:
                temps.append(int(f.read().strip()) / 1000.0)
        except (OSError, ValueError):
            continue
    return max(temps) if temps else None


def _pct(values: list[float], q: float) -> str:
    return f"{float(np.percentile(values, q)):.1f}" if values else ""


class PerfMeter:
    def __init__(self, path: Path, interval_s: float) -> None:
        self.path = path
        self._interval = interval_s
        self._f = path.open("x", newline="", encoding="utf-8")
        self._w = csv.writer(self._f)
        self._w.writerow(PERF_COLUMNS)
        self._f.flush()
        self._t0 = time.monotonic()
        self._captured0 = 0
        self._decoded = 0
        self._detections = 0
        self._dec: list[float] = []
        self._loop: list[float] = []
        self._cpu0 = _read_proc_stat()
        self.rows = 0

    def add(self, decode_ms: float, loop_ms: float, detections: int) -> None:
        self._decoded += 1
        self._detections += detections
        self._dec.append(decode_ms)
        self._loop.append(loop_ms)

    def tick(
        self,
        captured: int,
        evidence_dropped: int,
        evidence_failed: int,
        camera_reopens: int,
        force: bool = False,
    ) -> None:
        now = time.monotonic()
        dt = now - self._t0
        if dt < self._interval and not force:
            return
        if dt <= 0:
            return
        cpu = ""
        cpu1 = _read_proc_stat()
        if cpu1 is not None and self._cpu0 is not None and cpu1[1] > self._cpu0[1]:
            cpu = f"{100.0 * (cpu1[0] - self._cpu0[0]) / (cpu1[1] - self._cpu0[1]):.0f}"
        temp = read_temp_c()
        self._w.writerow(
            (
                f"{time.time():.3f}",
                f"{(captured - self._captured0) / dt:.1f}",
                f"{self._decoded / dt:.1f}",
                _pct(self._dec, 50),
                _pct(self._dec, 95),
                _pct(self._loop, 95),
                cpu,
                "" if temp is None else f"{temp:.1f}",
                self._detections,
                evidence_dropped,
                evidence_failed,
                camera_reopens,
            )
        )
        self._f.flush()
        os.fsync(self._f.fileno())
        self.rows += 1
        self._t0, self._captured0, self._cpu0 = now, captured, cpu1
        self._decoded = self._detections = 0
        self._dec, self._loop = [], []

    def close(self) -> None:
        self._f.close()
