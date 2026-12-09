#!/usr/bin/env python3
"""Мост камеры Gazebo Harmonic (`gz.transport13` / `gz.msgs10`) -> TCP-поток сырых BGR-кадров.

Отдаёт кадры в формате `FRM1` (`<4sIIQd` + BGR bytes) для `real/onboard/barcode_reader.py --source stream`.
Использует политику latest-frame (не копит очередь на медленном клиенте), поддерживает
переподключение читалки, опциональный поворот `--rotate-deg 180` (имитация перевёрнутой DV20)
и опциональную задержку `--sim-lag-s` (имитация `cam_lag_s`).
"""

from __future__ import annotations

import argparse
import os
import signal
import socket
import struct
import sys
import threading
import time
from collections import deque

# Обход конфликта системных gz.msgs10 *_pb2.py и нового google.protobuf в ~/.local (WSL Ubuntu 22.04).
os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

import cv2  # noqa: E402
import gz.transport13 as gzt  # noqa: E402
import numpy as np  # noqa: E402
from gz.msgs10.image_pb2 import Image  # noqa: E402

STREAM_MAGIC = b"FRM1"
STREAM_HEADER = struct.Struct("<4sIIQd")


class GzCamBridge:
    def __init__(
        self,
        topic: str,
        host: str = "127.0.0.1",
        port: int = 5600,
        rotate_deg: int = 0,
        sim_lag_s: float = 0.0,
        max_fps: float = 0.0,
    ) -> None:
        self.topic = topic
        self.host = host
        self.port = port
        self.rotate_deg = rotate_deg
        self.sim_lag_s = max(0.0, float(sim_lag_s))
        self.min_interval = (1.0 / max_fps) if max_fps > 0 else 0.0

        self._stop = threading.Event()
        self._cond = threading.Condition()
        self._seq = 0
        self._latest: tuple[int, float, np.ndarray] | None = None
        self._lag_buf: deque[tuple[float, float, np.ndarray]] = deque(maxlen=64)
        self._last_accept_mono = 0.0
        self._frames_in = 0
        self._frames_out = 0
        self._node: gzt.Node | None = None
        self._srv: socket.socket | None = None

    def _rotate(self, bgr: np.ndarray) -> np.ndarray:
        if self.rotate_deg == 180:
            return cv2.rotate(bgr, cv2.ROTATE_180)
        if self.rotate_deg == 90:
            return cv2.rotate(bgr, cv2.ROTATE_90_CLOCKWISE)
        if self.rotate_deg == 270:
            return cv2.rotate(bgr, cv2.ROTATE_90_COUNTERCLOCKWISE)
        return bgr

    def _on_image(self, msg: Image) -> None:
        if self._stop.is_set():
            return
        now_mono = time.monotonic()
        if self.min_interval > 0 and (now_mono - self._last_accept_mono) < self.min_interval:
            return
        self._last_accept_mono = now_mono

        w, h = int(msg.width), int(msg.height)
        if w <= 0 or h <= 0 or len(msg.data) < w * h * 3:
            return
        rgb = np.frombuffer(msg.data, dtype=np.uint8, count=w * h * 3).reshape((h, w, 3))
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        if self.rotate_deg:
            bgr = self._rotate(bgr)
        t_capture = time.time()
        self._frames_in += 1

        if self.sim_lag_s > 0:
            self._lag_buf.append((now_mono + self.sim_lag_s, t_capture, bgr))
            return

        with self._cond:
            self._seq += 1
            self._latest = (self._seq, t_capture, bgr)
            self._cond.notify_all()

    def _lag_pump(self) -> None:
        while not self._stop.is_set():
            now = time.monotonic()
            pushed = False
            while self._lag_buf and self._lag_buf[0][0] <= now:
                _, t_cap, bgr = self._lag_buf.popleft()
                with self._cond:
                    self._seq += 1
                    self._latest = (self._seq, t_cap, bgr)
                    self._cond.notify_all()
                pushed = True
            if not pushed:
                self._stop.wait(0.005)

    def _serve_client(self, conn: socket.socket) -> None:
        sent_seq = 0
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.settimeout(2.0)
            while not self._stop.is_set():
                with self._cond:
                    self._cond.wait_for(
                        lambda: self._stop.is_set()
                        or (self._latest is not None and self._latest[0] > sent_seq),
                        timeout=0.5,
                    )
                    if self._stop.is_set():
                        return
                    if self._latest is None or self._latest[0] <= sent_seq:
                        continue
                    seq, t_unix, bgr = self._latest
                sent_seq = seq
                h, w = bgr.shape[:2]
                raw = bgr.tobytes()
                hdr = STREAM_HEADER.pack(STREAM_MAGIC, w, h, len(raw), t_unix)
                conn.sendall(hdr)
                conn.sendall(raw)
                self._frames_out += 1
        except (OSError, BrokenPipeError, ConnectionResetError):
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def run(self) -> int:
        self._node = gzt.Node()
        if not self._node.subscribe(Image, self.topic, self._on_image):
            print(f"[gz_cam_bridge] ERROR: cannot subscribe to {self.topic}", file=sys.stderr, flush=True)
            return 1

        if self.sim_lag_s > 0:
            threading.Thread(target=self._lag_pump, name="lag-pump", daemon=True).start()

        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(4)
        srv.settimeout(0.5)
        self._srv = srv
        print(
            f"[gz_cam_bridge] listening tcp://{self.host}:{self.port} <- {self.topic} "
            f"(rotate={self.rotate_deg}, lag={self.sim_lag_s:.2f}s)",
            flush=True,
        )

        try:
            while not self._stop.is_set():
                try:
                    conn, addr = srv.accept()
                except socket.timeout:
                    continue
                except OSError:
                    break
                print(f"[gz_cam_bridge] client connected: {addr}", flush=True)
                threading.Thread(
                    target=self._serve_client, args=(conn,), name="cam-client", daemon=True
                ).start()
        finally:
            self.stop()
        return 0

    def stop(self) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        if self._srv is not None:
            try:
                self._srv.close()
            except OSError:
                pass
            self._srv = None


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--topic", default="/iris_inventory/camera/image")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5600)
    ap.add_argument("--rotate-deg", type=int, choices=(0, 90, 180, 270), default=0)
    ap.add_argument("--sim-lag-s", type=float, default=0.0)
    ap.add_argument("--max-fps", type=float, default=0.0)
    args = ap.parse_args(argv)

    bridge = GzCamBridge(
        topic=args.topic,
        host=args.host,
        port=args.port,
        rotate_deg=args.rotate_deg,
        sim_lag_s=args.sim_lag_s,
        max_fps=args.max_fps,
    )

    def _on_sig(_s: int, _f: object) -> None:
        bridge.stop()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, _on_sig)

    return bridge.run()


if __name__ == "__main__":
    raise SystemExit(main())
