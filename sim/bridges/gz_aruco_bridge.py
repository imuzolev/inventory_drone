#!/usr/bin/env python3
"""Мост нижней камеры дрона -> детектор ArUco -> `/dev/shm/inventory-aruco-target.json`.

Подписывается на `/iris_inventory/down_camera/image` (800×450 @ 15 Гц, HFOV 86°)
и опционально `/iris_inventory/mtf01/scan` (высота до пола), запускает реальный
`real/flight/ardupilot/aruco_landing.py` (`ArucoDetector`) и атомарно публикует
текущее смещение ArUco-маркера для `fpv_handoff.py`.
"""

from __future__ import annotations

import argparse
import math
import os
import signal
import sys
import threading
import time
from pathlib import Path

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

import cv2  # noqa: E402
import gz.transport13 as gzt  # noqa: E402
import numpy as np  # noqa: E402
from gz.msgs10.image_pb2 import Image  # noqa: E402
from gz.msgs10.laserscan_pb2 import LaserScan  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "real" / "flight" / "ardupilot"))
from aruco_landing import (  # noqa: E402
    DEFAULT_ARUCO_DICT,
    DEFAULT_ARUCO_FILE,
    ArucoDetector,
    write_aruco_target_atomic,
)


class GzArucoBridge:
    def __init__(
        self,
        *,
        image_topic: str = "/iris_inventory/down_camera/image",
        scan_topic: str = "/iris_inventory/mtf01/scan",
        out_file: str = DEFAULT_ARUCO_FILE,
        dict_name: str = DEFAULT_ARUCO_DICT,
        target_id: int = 0,
        marker_size_m: float = 0.40,
        hfov_rad: float = 1.5009832,
        log_interval_s: float = 5.0,
    ) -> None:
        self.image_topic = image_topic
        self.scan_topic = scan_topic
        self.out_file = out_file
        self.log_interval_s = float(log_interval_s)
        self.detector = ArucoDetector(
            dict_name=dict_name,
            target_id=target_id,
            marker_size_m=marker_size_m,
            hfov_rad=hfov_rad,
        )
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._alt_m: float | None = None
        self._frames = 0
        self._hits = 0
        self._last_det = None

    def _on_scan(self, msg: LaserScan) -> None:
        valid = [float(r) for r in msg.ranges if math.isfinite(r) and 0.02 <= r <= 8.0]
        if valid:
            with self._lock:
                self._alt_m = min(valid)

    def _on_image(self, msg: Image) -> None:
        if self._stop.is_set():
            return
        w, h = int(msg.width), int(msg.height)
        if w <= 0 or h <= 0 or len(msg.data) < w * h * 3:
            return
        rgb = np.frombuffer(msg.data, dtype=np.uint8, count=w * h * 3).reshape((h, w, 3))
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        with self._lock:
            alt_m = self._alt_m
        det = self.detector.detect(bgr, alt_m=alt_m)
        write_aruco_target_atomic(self.out_file, det, t_unix=time.time())
        with self._lock:
            self._frames += 1
            if det.found:
                self._hits += 1
            self._last_det = det

    def stop(self) -> None:
        self._stop.set()

    def run(self) -> int:
        node = gzt.Node()
        ok = bool(node.subscribe(Image, self.image_topic, self._on_image))
        node.subscribe(LaserScan, self.scan_topic, self._on_scan)
        if not ok:
            print(f"[gz_aruco_bridge] ERROR: failed to subscribe {self.image_topic}", file=sys.stderr, flush=True)
            return 1
        print(
            f"[gz_aruco_bridge] subscribed {self.image_topic} -> {self.out_file} "
            f"(dict={self.detector.dict_name}, id={self.detector.target_id})",
            flush=True,
        )
        t_log = time.monotonic()
        try:
            while not self._stop.is_set():
                now = time.monotonic()
                if self.log_interval_s > 0 and now - t_log >= self.log_interval_s:
                    t_log = now
                    with self._lock:
                        fr, hi, det = self._frames, self._hits, self._last_det
                    if det is not None and det.found:
                        print(
                            f"[gz_aruco_bridge] frames={fr} hits={hi} "
                            f"FOUND id={det.marker_id} R={det.err_right_m:+.2f}m F={det.err_fwd_m:+.2f}m "
                            f"size={det.size_px:.0f}px",
                            flush=True,
                        )
                    else:
                        print(f"[gz_aruco_bridge] frames={fr} hits={hi} (searching)", flush=True)
                self._stop.wait(0.1)
        finally:
            try:
                if os.path.exists(self.out_file):
                    os.unlink(self.out_file)
            except OSError:
                pass
        return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--image-topic", default="/iris_inventory/down_camera/image")
    ap.add_argument("--scan-topic", default="/iris_inventory/mtf01/scan")
    ap.add_argument("--out-file", default=DEFAULT_ARUCO_FILE)
    ap.add_argument("--dict", dest="dict_name", default=DEFAULT_ARUCO_DICT)
    ap.add_argument("--target-id", type=int, default=0)
    ap.add_argument("--marker-size", type=float, default=0.40)
    ap.add_argument("--hfov-rad", type=float, default=1.5009832)
    ap.add_argument("--log-interval", type=float, default=5.0)
    args = ap.parse_args(argv)

    bridge = GzArucoBridge(
        image_topic=args.image_topic,
        scan_topic=args.scan_topic,
        out_file=args.out_file,
        dict_name=args.dict_name,
        target_id=args.target_id,
        marker_size_m=args.marker_size,
        hfov_rad=args.hfov_rad,
        log_interval_s=args.log_interval,
    )

    def _on_sig(_s: int, _f: object) -> None:
        bridge.stop()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, _on_sig)

    return bridge.run()


if __name__ == "__main__":
    raise SystemExit(main())
