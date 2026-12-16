"""Тесты TcpStreamSource (`--source stream`) без Gazebo и реальной камеры."""

from __future__ import annotations

import csv
import socket
import threading
import time
from pathlib import Path

import numpy as np
import pytest
import segno

import barcode_reader
from frame_source import STREAM_HEADER, STREAM_MAGIC, TcpStreamSource, _parse_tcp_url


def _qr_frame(value: str, size: int = 320) -> np.ndarray:
    mat = segno.make(value, error="H", micro=False, boost_error=False).matrix
    n = len(mat)
    img = np.full((size, size, 3), 255, dtype=np.uint8)
    cell = 8
    pad = (size - n * cell) // 2
    for r, row in enumerate(mat):
        for c, bit in enumerate(row):
            if bit:
                img[pad + r * cell : pad + (r + 1) * cell, pad + c * cell : pad + (c + 1) * cell] = 0
    return img


def _serve_frames(
    frames: list[np.ndarray], interval_s: float = 0.03, *, send_rest: threading.Event | None = None
) -> tuple[int, threading.Event, threading.Thread]:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", 0))
    srv.listen(2)
    srv.settimeout(0.2)
    port = srv.getsockname()[1]
    stop = threading.Event()

    def run() -> None:
        try:
            while not stop.is_set():
                try:
                    conn, _ = srv.accept()
                except TimeoutError:
                    continue
                with conn:
                    for i, img in enumerate(frames):
                        if stop.is_set():
                            break
                        h, w = img.shape[:2]
                        raw = img.tobytes()
                        hdr = STREAM_HEADER.pack(STREAM_MAGIC, w, h, len(raw), time.time())
                        try:
                            conn.sendall(hdr + raw)
                        except OSError:
                            break
                        if send_rest is not None and i == 0:
                            if not send_rest.wait(2.0):
                                return
                        else:
                            time.sleep(interval_s)
                    if send_rest is not None:
                        # Keep this stream open so reconnect cannot replay the first frame.
                        stop.wait(2.0)
                        return
        finally:
            srv.close()

    t = threading.Thread(target=run, daemon=True)
    t.start()
    return port, stop, t


def test_parse_tcp_url() -> None:
    assert _parse_tcp_url("tcp://127.0.0.1:5600") == ("127.0.0.1", 5600)
    assert _parse_tcp_url("127.0.0.1:5601") == ("127.0.0.1", 5601)
    with pytest.raises(ValueError):
        _parse_tcp_url("http://127.0.0.1:5600")


def test_tcp_stream_source_latest_frame() -> None:
    f1 = np.full((64, 96, 3), 10, dtype=np.uint8)
    f2 = np.full((64, 96, 3), 200, dtype=np.uint8)
    send_rest = threading.Event()
    port, stop, thr = _serve_frames([f1, f1, f1, f2], interval_s=0, send_rest=send_rest)
    src = TcpStreamSource(f"tcp://127.0.0.1:{port}", reopen_pause_s=0.05)
    try:
        src.start()
        got = src.next_frame(2.0)
        assert got is not None
        assert got.bgr.shape == (64, 96, 3)
        assert got.idx == 1
        send_rest.set()
        deadline = time.monotonic() + 2.0
        while src.captured < 4 and time.monotonic() < deadline:
            time.sleep(0.005)
        got2 = src.next_frame(2.0)
        assert got2 is not None
        assert got2.idx == 4
        assert int(got2.bgr[0, 0, 0]) == 200
    finally:
        send_rest.set()
        src.close()
        stop.set()
        thr.join(2.0)


def test_barcode_reader_e2e_stream(tmp_path: Path) -> None:
    img = _qr_frame("010101")
    port, stop, thr = _serve_frames([img] * 25, interval_s=0.03)
    log_dir = tmp_path / "logs"
    marker = tmp_path / "pause"
    try:
        rc = barcode_reader.main(
            [
                "--config",
                str(Path(barcode_reader.__file__).resolve().parent / "barcode_reader.yaml"),
                "--source",
                "stream",
                "--input",
                f"tcp://127.0.0.1:{port}",
                "--log-dir",
                str(log_dir),
                "--rotate-deg",
                "0",
                "--pause-marker",
                str(marker),
                "--duration-s",
                "0.6",
            ]
        )
        assert rc == 0
    finally:
        stop.set()
        thr.join(2.0)

    csvs = list(log_dir.glob("scan_*.csv"))
    scan_csv = next(p for p in csvs if not p.name.endswith("_perf.csv"))
    with scan_csv.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert any(r["value"] == "010101" and r["symbology"] == "QR" for r in rows)
    assert not marker.exists()
