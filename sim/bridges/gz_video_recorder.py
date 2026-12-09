#!/usr/bin/env python3
"""Запись синхронных MP4-видео с камер Gazebo Harmonic + live JPEG-поток 2x2 для просмотрщика.

Режимы сетки `overview_quad.mp4` (`1280x720`, H.264 `yuv420p`):
  * `--mode corridor` (по умолчанию для двухстороннего коридора):
      - верх-лево  (слот 1): `LEFT CAM (QR)`     — левая камера (`/iris_inventory/cam_left/image`) + live QR bbox
      - верх-право (слот 2): `RIGHT CAM (QR)`    — правая камера (`/iris_inventory/cam_right/image`) + live QR bbox
      - низ-лево   (слот 3): `DOWNWARD (ARUCO)`  — нижняя камера (`/iris_inventory/down_camera/image`) + оверлей ArUco
      - низ-право  (слот 4): `3RD PERSON (AISLE)` — обзор коридора с обоими стеллажами (`/observer/cam_third_person/image`)
      + дополнительно пишется отдельный `cam_top.mp4` (вид сверху на весь коридор).
  * `--mode single` (S1/S2 с одной фронтальной камерой):
      - `ONBOARD (DV20)` | `3RD PERSON` / `DOWNWARD (ARUCO)` | `TOP VIEW`.
"""

from __future__ import annotations

import argparse
import math
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

import cv2  # noqa: E402
import gz.transport13 as gzt  # noqa: E402
import numpy as np  # noqa: E402
from gz.msgs10.image_pb2 import Image  # noqa: E402
from gz.msgs10.odometry_pb2 import Odometry  # noqa: E402

try:
    import zxingcpp  # noqa: E402
except ImportError:
    zxingcpp = None  # type: ignore[assignment]

QR_CELL_RE = re.compile(r"^[A-Z]{1,2}\d+$", re.ASCII)
QR_BOX_RE = re.compile(r"^[A-Z]{1,2}$", re.ASCII)

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "real" / "flight" / "ardupilot"))
from aruco_landing import DEFAULT_ARUCO_FILE, ArucoDetector, draw_aruco_overlay, read_aruco_target  # noqa: E402

JPG_MAGIC = b"JPG1"
JPG_HEADER = struct.Struct("<4sI")

# Сетка 2x2 для двухстороннего коридора (S3):
CORRIDOR_QUAD_SPECS = [
    ("cam_left", "/iris_inventory/cam_left/image", "cam_left.mp4", (960, 540), "LEFT CAM (QR)"),
    ("cam_right", "/iris_inventory/cam_right/image", "cam_right.mp4", (960, 540), "RIGHT CAM (QR)"),
    ("downward", "/iris_inventory/down_camera/image", "cam_downward.mp4", (800, 450), "DOWNWARD (ARUCO)"),
    ("third_person", "/observer/cam_third_person/image", "cam_3rd_person.mp4", (800, 450), "3RD PERSON (AISLE)"),
]
CORRIDOR_EXTRA_SPECS = [
    ("top", "/observer/cam_top/image", "cam_top.mp4", (800, 450), "TOP VIEW"),
]

# Сетка 2x2 для односторонней конфигурации (S1/S2):
SINGLE_QUAD_SPECS = [
    ("onboard", "/iris_inventory/camera/image", "cam_onboard.mp4", (960, 540), "ONBOARD (DV20)"),
    ("third_person", "/observer/cam_third_person/image", "cam_3rd_person.mp4", (800, 450), "3RD PERSON"),
    ("downward", "/iris_inventory/down_camera/image", "cam_downward.mp4", (800, 450), "DOWNWARD (ARUCO)"),
    ("top", "/observer/cam_top/image", "cam_top.mp4", (800, 450), "TOP VIEW"),
]
SINGLE_EXTRA_SPECS = [
    ("side", "/observer/cam_side/image", "cam_side.mp4", (800, 450), "SIDE VIEW"),
]


class _FfmpegWriter:
    """Пишет BGR-кадры в MP4 (H.264 yuv420p) через ffmpeg или fallback на cv2.VideoWriter."""

    def __init__(self, path: Path, width: int, height: int, fps: float) -> None:
        self.path = path
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps)
        self.frames = 0
        self._proc: subprocess.Popen | None = None
        self._cv_writer: cv2.VideoWriter | None = None

        ffmpeg = shutil.which("ffmpeg")
        if ffmpeg:
            cmd = [
                ffmpeg,
                "-y",
                "-loglevel",
                "error",
                "-f",
                "rawvideo",
                "-vcodec",
                "rawvideo",
                "-pix_fmt",
                "bgr24",
                "-s",
                f"{self.width}x{self.height}",
                "-r",
                f"{self.fps:.2f}",
                "-i",
                "-",
                "-an",
                "-c:v",
                "libx264",
                "-preset",
                "ultrafast",
                "-threads",
                "1",
                "-crf",
                "23",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(self.path),
            ]
            self._proc = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
        else:
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            self._cv_writer = cv2.VideoWriter(
                str(self.path), fourcc, self.fps, (self.width, self.height)
            )

    def write(self, bgr: np.ndarray) -> None:
        if bgr.shape[1] != self.width or bgr.shape[0] != self.height:
            bgr = cv2.resize(bgr, (self.width, self.height), interpolation=cv2.INTER_AREA)
        if self._proc is not None and self._proc.stdin is not None:
            try:
                self._proc.stdin.write(bgr.tobytes())
                self.frames += 1
            except (BrokenPipeError, OSError):
                pass
        elif self._cv_writer is not None:
            self._cv_writer.write(bgr)
            self.frames += 1

    def close(self) -> None:
        if self._proc is not None:
            proc = self._proc
            self._proc = None
            if proc.stdin is not None:
                try:
                    proc.stdin.flush()
                except OSError:
                    pass
                try:
                    proc.stdin.close()
                except OSError:
                    pass
            try:
                rc = proc.wait(timeout=20.0)
                if rc != 0:
                    print(
                        f"[gz_video_recorder] WARN: ffmpeg({self.path.name}) rc={rc}",
                        file=sys.stderr,
                        flush=True,
                    )
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait(timeout=2.0)
        if self._cv_writer is not None:
            self._cv_writer.release()
            self._cv_writer = None


def _draw_badge(img: np.ndarray, text: str, x: int = 10, y: int = 24) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = 0.54
    thickness = 1
    (tw, th), _ = cv2.getTextSize(text, font, scale, thickness)
    cv2.rectangle(img, (x - 6, y - th - 6), (x + tw + 8, y + 6), (18, 22, 28), -1)
    cv2.putText(img, text, (x, y), font, scale, (240, 245, 250), thickness, cv2.LINE_AA)


def _placeholder(width: int, height: int, label: str) -> np.ndarray:
    canvas = np.full((height, width, 3), (28, 32, 38), dtype=np.uint8)
    _draw_badge(canvas, f"{label} (waiting...)", 14, 30)
    return canvas


def _draw_qr_overlay(
    bgr: np.ndarray,
    seen_qrs: set[str],
    *,
    total_expected: int = 96,
    prefix: str = "QR",
) -> np.ndarray:
    """Распознать все QR-коды в кадре камеры и выделить их bbox + расшифрованным значением."""
    out = bgr.copy()
    if zxingcpp is None:
        return out
    gray = cv2.cvtColor(out, cv2.COLOR_BGR2GRAY)
    hits = [
        b
        for b in zxingcpp.read_barcodes(
            gray, formats=zxingcpp.BarcodeFormat.QRCode, try_rotate=True
        )
        if b.valid and b.text
    ]
    h, w = out.shape[:2]
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale_k = max(0.85, w / 960.0)
    thick = max(2, round(3.0 * scale_k))
    font_scale = 0.65 * scale_k
    font_thick = max(2, round(1.8 * scale_k))

    live_count = 0
    for b in hits:
        txt = b.text.strip()
        p = b.position
        pts = np.array(
            [
                [p.top_left.x, p.top_left.y],
                [p.top_right.x, p.top_right.y],
                [p.bottom_right.x, p.bottom_right.y],
                [p.bottom_left.x, p.bottom_left.y],
            ],
            dtype=np.int32,
        )
        x0 = max(0, int(pts[:, 0].min()))
        y0 = max(0, int(pts[:, 1].min()))
        x1 = min(w - 1, int(pts[:, 0].max()))
        y1 = min(h - 1, int(pts[:, 1].max()))

        if QR_CELL_RE.fullmatch(txt):
            color = (0, 235, 80)  # ярко-зелёный для QR ячейки
            tag = f"CELL {txt}"
            seen_qrs.add(txt)
            live_count += 1
        elif QR_BOX_RE.fullmatch(txt):
            color = (0, 215, 255)  # ярко-жёлтый для QR коробки
            tag = f"BOX {txt}"
            seen_qrs.add(txt)
            live_count += 1
        else:
            color = (255, 160, 60)
            tag = f"QR {txt}"

        cv2.rectangle(out, (x0, y0), (x1, y1), color, thick, cv2.LINE_AA)
        cv2.polylines(out, [pts.reshape((-1, 1, 2))], True, (255, 255, 255), max(1, thick // 2), cv2.LINE_AA)

        (tw, th), _ = cv2.getTextSize(tag, font, font_scale, font_thick)
        pad = round(5 * scale_k)
        ly1 = max(th + 2 * pad, y0 - round(4 * scale_k))
        ly0 = ly1 - th - 2 * pad
        lx0 = min(max(0, x0), max(0, w - tw - 2 * pad - 1))
        lx1 = min(w - 1, lx0 + tw + 2 * pad)
        cv2.rectangle(out, (lx0, ly0), (lx1, ly1), (16, 22, 26), -1)
        cv2.rectangle(out, (lx0, ly0), (lx1, ly1), color, max(1, thick // 2))
        cv2.putText(out, tag, (lx0 + pad, ly1 - pad), font, font_scale, color, font_thick, cv2.LINE_AA)

    hud_txt = f"{prefix}: {len(seen_qrs)}/{total_expected} (live:{live_count})"
    hud_scale = 0.58 * scale_k
    hud_thick = max(1, round(1.5 * scale_k))
    (hw, hh), _ = cv2.getTextSize(hud_txt, font, hud_scale, hud_thick)
    hpad = round(7 * scale_k)
    hx0 = max(10, w - hw - 2 * hpad - round(10 * scale_k))
    hy0 = round(10 * scale_k)
    cv2.rectangle(out, (hx0, hy0), (hx0 + hw + 2 * hpad, hy0 + hh + 2 * hpad), (18, 26, 22), -1)
    cv2.putText(
        out,
        hud_txt,
        (hx0 + hpad, hy0 + hh + hpad),
        font,
        hud_scale,
        (110, 255, 150) if live_count > 0 else (220, 230, 240),
        hud_thick,
        cv2.LINE_AA,
    )
    return out


class GzVideoRecorder:
    def __init__(
        self,
        out_dir: Path,
        fps: float = 12.0,
        mode: str = "corridor",
        preview_host: str = "0.0.0.0",
        preview_port: int = 0,
        jpeg_quality: int = 82,
        record_side: bool = False,
        aruco_file: str = DEFAULT_ARUCO_FILE,
    ) -> None:
        self.out_dir = out_dir
        self.fps = max(1.0, float(fps))
        self.mode = mode
        self.preview_host = preview_host
        self.preview_port = int(preview_port)
        self.jpeg_quality = int(jpeg_quality)
        self.aruco_file = aruco_file

        if mode == "corridor":
            self.quad_specs = CORRIDOR_QUAD_SPECS
            self.specs = CORRIDOR_QUAD_SPECS + CORRIDOR_EXTRA_SPECS
            self.qr_cam_keys = ("cam_left", "cam_right")
            self.total_expected_qrs = 96
        else:
            self.quad_specs = SINGLE_QUAD_SPECS
            self.specs = SINGLE_QUAD_SPECS + (SINGLE_EXTRA_SPECS if record_side else [])
            self.qr_cam_keys = ("onboard",)
            self.total_expected_qrs = 48

        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._frames: dict[str, np.ndarray | None] = {spec[0]: None for spec in self.specs}
        self._rx_counts: dict[str, int] = {spec[0]: 0 for spec in self.specs}
        self._odom = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw_deg": 0.0, "ready": False}
        self._aruco_detector = ArucoDetector(target_id=0, marker_size_m=0.40, hfov_rad=1.5009832)

        self._seen_qrs: set[str] = set()
        self._last_qr_rx: dict[str, int] = {k: -1 for k in self.qr_cam_keys}
        self._last_qr_annot: dict[str, np.ndarray | None] = {k: None for k in self.qr_cam_keys}

        self._preview_cond = threading.Condition()
        self._preview_seq = 0
        self._preview_jpg: bytes | None = None
        self._preview_srv: socket.socket | None = None

    def _make_cam_cb(self, key: str):
        def _cb(msg: Image) -> None:
            if self._stop.is_set():
                return
            w, h = int(msg.width), int(msg.height)
            if w <= 0 or h <= 0 or len(msg.data) < w * h * 3:
                return
            rgb = np.frombuffer(msg.data, dtype=np.uint8, count=w * h * 3).reshape((h, w, 3))
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            with self._lock:
                self._frames[key] = bgr
                self._rx_counts[key] += 1

        return _cb

    def _on_odom(self, msg: Odometry) -> None:
        qx = float(msg.pose.orientation.x)
        qy = float(msg.pose.orientation.y)
        qz = float(msg.pose.orientation.z)
        qw = float(msg.pose.orientation.w)
        siny = 2.0 * (qw * qz + qx * qy)
        cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw_deg = math.degrees(math.atan2(siny, cosy))
        with self._lock:
            self._odom["x"] = float(msg.pose.position.x)
            self._odom["y"] = float(msg.pose.position.y)
            self._odom["z"] = float(msg.pose.position.z)
            self._odom["yaw_deg"] = yaw_deg
            self._odom["ready"] = True

    def _serve_preview_client(self, conn: socket.socket) -> None:
        sent_seq = 0
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.settimeout(2.0)
            while not self._stop.is_set():
                with self._preview_cond:
                    self._preview_cond.wait_for(
                        lambda: self._stop.is_set()
                        or (self._preview_jpg is not None and self._preview_seq > sent_seq),
                        timeout=0.5,
                    )
                    if self._stop.is_set():
                        return
                    if self._preview_jpg is None or self._preview_seq <= sent_seq:
                        continue
                    seq = self._preview_seq
                    payload = self._preview_jpg
                sent_seq = seq
                conn.sendall(JPG_HEADER.pack(JPG_MAGIC, len(payload)))
                conn.sendall(payload)
        except (OSError, BrokenPipeError, ConnectionResetError):
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def _preview_accept_loop(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.preview_host, self.preview_port))
        srv.listen(4)
        srv.settimeout(0.5)
        self._preview_srv = srv
        print(
            f"[gz_video_recorder] live preview server listening on tcp://{self.preview_host}:{self.preview_port}",
            flush=True,
        )
        while not self._stop.is_set():
            try:
                conn, addr = srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            print(f"[gz_video_recorder] preview viewer connected: {addr}", flush=True)
            threading.Thread(
                target=self._serve_preview_client,
                args=(conn,),
                name="preview-client",
                daemon=True,
            ).start()

    def _annotate_downward(self, raw: np.ndarray, alt_m: float | None) -> np.ndarray:
        det = read_aruco_target(self.aruco_file, time.time(), ttl=0.8) if self.aruco_file else None
        if det is None:
            det = self._aruco_detector.detect(raw, alt_m=alt_m)
        return draw_aruco_overlay(raw, det)

    def _annotate_qr_cam(self, key: str, raw: np.ndarray, rx_count: int) -> np.ndarray:
        if rx_count == self._last_qr_rx.get(key, -1) and self._last_qr_annot.get(key) is not None:
            return self._last_qr_annot[key]  # type: ignore[return-value]
        annot = _draw_qr_overlay(
            raw,
            self._seen_qrs,
            total_expected=self.total_expected_qrs,
            prefix="QR",
        )
        self._last_qr_rx[key] = rx_count
        self._last_qr_annot[key] = annot
        return annot

    def _build_quad(
        self,
        snap: dict[str, np.ndarray | None],
        qr_annots: dict[str, np.ndarray | None],
        downward_annot: np.ndarray | None,
        elapsed_s: float,
        odom: dict,
    ) -> np.ndarray:
        tw, th = 640, 360
        tiles: list[np.ndarray] = []
        for key, _topic, _fname, _size, label in self.quad_specs:
            if key in qr_annots:
                raw = qr_annots[key]
            elif key == "downward":
                raw = downward_annot
            else:
                raw = snap.get(key)
            if raw is None:
                tile = _placeholder(tw, th, label)
            else:
                tile = cv2.resize(raw, (tw, th), interpolation=cv2.INTER_AREA)
                _draw_badge(tile, label, 10, 24)
            tiles.append(tile)

        top_row = np.hstack((tiles[0], tiles[1]))
        bot_row = np.hstack((tiles[2], tiles[3]))
        quad = np.vstack((top_row, bot_row))

        cv2.line(quad, (tw, 0), (tw, th * 2 - 1), (45, 52, 62), 2)
        cv2.line(quad, (0, th), (tw * 2 - 1, th), (45, 52, 62), 2)

        if odom["ready"]:
            hud = (
                f"t={elapsed_s:5.1f}s | X={odom['x']:+0.2f} Y={odom['y']:+0.2f} "
                f"Z={odom['z']:0.2f}m | yaw={odom['yaw_deg']:+0.0f}deg"
            )
        else:
            hud = f"t={elapsed_s:5.1f}s"
        (hud_w, _), _ = cv2.getTextSize(hud, cv2.FONT_HERSHEY_SIMPLEX, 0.54, 1)
        # В режиме corridor слот 4 (низ-право) — 3RD PERSON, размещаем HUD внизу справа без наезда на счётчики QR
        if self.mode == "corridor":
            _draw_badge(quad, hud, max(tw + 10, tw * 2 - hud_w - 12), th * 2 - 12)
        else:
            _draw_badge(quad, hud, max(tw + 135, tw * 2 - hud_w - 14), 24)
        return quad

    def stop(self) -> None:
        self._stop.set()
        with self._preview_cond:
            self._preview_cond.notify_all()
        if self._preview_srv is not None:
            try:
                self._preview_srv.close()
            except OSError:
                pass
            self._preview_srv = None

    def run(self) -> int:
        self.out_dir.mkdir(parents=True, exist_ok=True)
        node = gzt.Node()
        for key, topic, _fname, _size, _label in self.specs:
            ok = node.subscribe(Image, topic, self._make_cam_cb(key))
            if not ok:
                print(f"[gz_video_recorder] WARN: failed to subscribe {topic}", file=sys.stderr, flush=True)
        node.subscribe(Odometry, "/iris_inventory/odometry", self._on_odom)

        if self.preview_port > 0:
            threading.Thread(target=self._preview_accept_loop, name="preview-srv", daemon=True).start()

        writers: dict[str, _FfmpegWriter] = {}
        quad_writer: _FfmpegWriter | None = None

        print(
            f"[gz_video_recorder] mode={self.mode}, waiting for camera frames -> {self.out_dir} @ {self.fps:.1f} fps",
            flush=True,
        )

        t_wait = time.monotonic()
        while not self._stop.is_set() and (time.monotonic() - t_wait) < 20.0:
            with self._lock:
                got_any = any(v is not None for v in self._frames.values())
            if got_any:
                break
            self._stop.wait(0.1)

        if self._stop.is_set():
            self.stop()
            return 0

        for key, _topic, fname, (w, h), _label in self.specs:
            writers[key] = _FfmpegWriter(self.out_dir / fname, w, h, self.fps)
        quad_writer = _FfmpegWriter(self.out_dir / "overview_quad.mp4", 1280, 720, self.fps)

        t0 = time.monotonic()
        period = 1.0 / self.fps
        next_tick = t0
        frame_idx = 0

        try:
            while not self._stop.is_set():
                now = time.monotonic()
                if now < next_tick:
                    self._stop.wait(min(0.05, next_tick - now))
                    continue
                next_tick += period
                if now - next_tick > 0.5:
                    next_tick = now + period

                with self._lock:
                    snap = {k: v for k, v in self._frames.items()}
                    rx_snap = dict(self._rx_counts)
                    odom = dict(self._odom)

                elapsed = now - t0
                qr_annots: dict[str, np.ndarray | None] = {}
                for qkey in self.qr_cam_keys:
                    raw_q = snap.get(qkey)
                    qr_annots[qkey] = (
                        self._annotate_qr_cam(qkey, raw_q, rx_snap.get(qkey, 0))
                        if raw_q is not None
                        else None
                    )
                down_raw = snap.get("downward")
                down_annot = (
                    self._annotate_downward(down_raw, odom["z"] if odom["ready"] else None)
                    if down_raw is not None
                    else None
                )

                for key, _topic, _fname, (w, h), label in self.specs:
                    if key in qr_annots:
                        frame = qr_annots[key] if qr_annots[key] is not None else _placeholder(w, h, label)
                    elif key == "downward":
                        frame = down_annot if down_annot is not None else _placeholder(w, h, label)
                    else:
                        raw = snap.get(key)
                        frame = raw if raw is not None else _placeholder(w, h, label)
                    writers[key].write(frame)

                quad = self._build_quad(snap, qr_annots, down_annot, elapsed, odom)
                quad_writer.write(quad)
                frame_idx += 1

                if self.preview_port > 0:
                    ok_enc, buf = cv2.imencode(
                        ".jpg", quad, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality]
                    )
                    if ok_enc:
                        jpg_bytes = buf.tobytes()
                        with self._preview_cond:
                            self._preview_seq += 1
                            self._preview_jpg = jpg_bytes
                            self._preview_cond.notify_all()
        finally:
            self.stop()
            for w_obj in writers.values():
                w_obj.close()
            if quad_writer is not None:
                quad_writer.close()

        summary = []
        for _key, _topic, fname, _size, _label in self.specs:
            p = self.out_dir / fname
            kb = (p.stat().st_size // 1024) if p.exists() else 0
            summary.append(f"{fname}={kb}KB")
        qp = self.out_dir / "overview_quad.mp4"
        qkb = (qp.stat().st_size // 1024) if qp.exists() else 0
        summary.append(f"overview_quad.mp4={qkb}KB")
        print(
            f"[gz_video_recorder] saved {frame_idx} frames ({frame_idx / self.fps:.1f}s), "
            f"qr_seen={len(self._seen_qrs)}/{self.total_expected_qrs}, "
            f"rx={self._rx_counts}: {', '.join(summary)}",
            flush=True,
        )
        return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out-dir", type=Path, required=True, help="каталог для сохранения MP4")
    ap.add_argument("--fps", type=float, default=12.0, help="частота кадров записи")
    ap.add_argument(
        "--mode",
        choices=("corridor", "single"),
        default="corridor",
        help="раскладка камер: corridor (левая+правая+нижняя+3rd person) или single (S1/S2)",
    )
    ap.add_argument("--preview-host", default="0.0.0.0", help="хост live-сервера")
    ap.add_argument("--preview-port", type=int, default=0, help="TCP-порт live-просмотра (0 = выкл)")
    ap.add_argument("--jpeg-quality", type=int, default=82, help="качество JPEG live-потока")
    ap.add_argument("--with-side", action="store_true", help="в режиме single также писать cam_side.mp4")
    ap.add_argument("--aruco-file", default=DEFAULT_ARUCO_FILE, help="JSON детекции ArUco для оверлея")
    args = ap.parse_args(argv)

    rec = GzVideoRecorder(
        out_dir=args.out_dir,
        fps=args.fps,
        mode=args.mode,
        preview_host=args.preview_host,
        preview_port=args.preview_port,
        jpeg_quality=args.jpeg_quality,
        record_side=args.with_side,
        aruco_file=args.aruco_file,
    )

    def _on_sig(_s: int, _f: object) -> None:
        rec.stop()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, _on_sig)

    return rec.run()


if __name__ == "__main__":
    raise SystemExit(main())
