#!/usr/bin/env python3
"""Единый мост UE 5.2 (Cosys-AirSim) -> реальные модули `real/` и `live_viewer.py`.

Заменяет 4 Gazebo-моста (`gz_cam_bridge`, `gz_sensors_bridge`, `gz_aruco_bridge`,
`gz_video_recorder`) одним синхронным процессом поверх Cosys-AirSim RPC:
  1. Сенсоры -> ArduCopter SITL (`SERIAL2`, по умолчанию `tcp:127.0.0.1:5773`):
     - `DISTANCE_SENSOR` (`orient=25` вниз MTF-01, `0` вперёд, `6` влево, `2` вправо);
     - `OPTICAL_FLOW` (`FLOW_TYPE=5`) из кинематики AirSim + высоты `dist_down`;
     - однократная установка `SET_GPS_GLOBAL_ORIGIN` для честного GPS-denied (`GPS_TYPE=0`).
  2. Левая и правая камеры (`cam_left`, `cam_right`) -> TCP-потоки `FRM1`
     (`:5601` и `:5602`) для двух реальных экземпляров `real/onboard/barcode_reader.py --source stream`.
  3. Нижняя камера (`cam_down`) -> `real/flight/ardupilot/aruco_landing.py` (`ArucoDetector`)
     -> атомарный `/dev/shm/inventory-aruco-target.json` для `fpv_handoff.py`.
  4. Сетка 2x2 (`LEFT CAM (QR)` | `RIGHT CAM (QR)` / `DOWNWARD (ARUCO)` | `3RD PERSON (UE5)`) ->
     поток `JPG1` на `--preview-port` (для нативного `sim/bridges/live_viewer.py`) и
     запись MP4 (`overview_quad.mp4`, `cam_left.mp4`, `cam_right.mp4`, `cam_downward.mp4`, `cam_3rd_person.mp4`).
"""

from __future__ import annotations

import argparse
import math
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

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "real" / "flight" / "ardupilot"))
from aruco_landing import (
    DEFAULT_ARUCO_DICT,
    DEFAULT_ARUCO_FILE,
    ArucoDetection,
    ArucoDetector,
    draw_aruco_overlay,
    write_aruco_target_atomic,
)

try:
    import zxingcpp
except ImportError:
    zxingcpp = None  # type: ignore[assignment]

STREAM_MAGIC = b"FRM1"
STREAM_HEADER = struct.Struct("<4sIIQd")
JPG_MAGIC = b"JPG1"
JPG_HEADER = struct.Struct("<4sI")

MAV_DISTANCE_SENSOR_LASER = 0
ORIENT_FORWARD = 0
ORIENT_RIGHT = 2
ORIENT_LEFT = 6
ORIENT_DOWN = 25

MTF01_MIN_M = 0.02
MTF01_MAX_M = 8.00
MTF01_FLOW_MIN_M = 0.08
MTF01_FLOW_MAX_M = 8.00
MTF01_POS_Z_FRD = 0.05
TFLUNA_MIN_M = 0.20
TFLUNA_MAX_M = 8.00

QR_CELL_RE = re.compile(r"^[A-Z]{1,2}\d+$", re.ASCII)
QR_BOX_RE = re.compile(r"^[A-Z]{1,2}$", re.ASCII)


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def quat_ned_to_body_frd(
    vx: float, vy: float, vz: float, qx: float, qy: float, qz: float, qw: float
) -> tuple[float, float, float]:
    """Повернуть вектор скорости из мировой NED в связанную FRD (обратный кватернион q*)."""
    ix, iy, iz, iw = -qx, -qy, -qz, qw
    tx = 2.0 * (iy * vz - iz * vy)
    ty = 2.0 * (iz * vx - ix * vz)
    tz = 2.0 * (ix * vy - iy * vx)
    rx = vx + iw * tx + (iy * tz - iz * ty)
    ry = vy + iw * ty + (iz * tx - ix * tz)
    rz = vz + iw * tz + (ix * ty - iy * tx)
    return rx, ry, rz


def quat_to_roll_pitch_rad(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float]:
    """Извлечь углы крена (roll, +правое крыло вниз) и тангажа (pitch, +нос вверх) в рад из кватерниона NED."""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = _clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0)
    pitch = math.asin(sinp)
    return roll, pitch


def compensate_aruco_tilt(
    det: ArucoDetection,
    roll_rad: float,
    pitch_rad: float,
    alt_m: float | None = None,
) -> ArucoDetection:
    """Компенсировать наклон жёстко закреплённой нижней камеры (`err_right`, `err_fwd`) по крену/тангажу.

    При крене `roll > 0` (правое крыло вниз) оптическая ось уходит влево, поэтому маркер в кадре
    смещается вправо на `+H * tan(roll)`; при тангаже `pitch > 0` (нос вверх) оптическая ось уходит
    вперёд, смещая маркер в кадре назад на `-H * tan(pitch)`.
    """
    if not det.found:
        return det
    h = float(alt_m) if (alt_m is not None and alt_m > 0.05) else (det.est_alt_m or 0.0)
    if h <= 0.05:
        return det
    max_tilt = math.radians(25.0)
    r = _clamp(float(roll_rad), -max_tilt, max_tilt)
    p = _clamp(float(pitch_rad), -max_tilt, max_tilt)
    return ArucoDetection(
        found=det.found,
        marker_id=det.marker_id,
        center_px=det.center_px,
        norm_err_x=det.norm_err_x,
        norm_err_y=det.norm_err_y,
        err_right_m=det.err_right_m - h * math.tan(r),
        err_fwd_m=det.err_fwd_m + h * math.tan(p),
        size_px=det.size_px,
        est_alt_m=det.est_alt_m,
        corners_px=det.corners_px,
    )


def quat_body_frd_to_ned(
    vx: float, vy: float, vz: float, qx: float, qy: float, qz: float, qw: float
) -> tuple[float, float, float]:
    """Повернуть вектор из связанной системы FRD в мировую NED (кватернион q)."""
    return quat_ned_to_body_frd(vx, vy, vz, -qx, -qy, -qz, qw)


def _ray_corridor_distance(
    ox: float,
    oy: float,
    oz: float,
    dx: float,
    dy: float,
    dz: float,
    *,
    max_range: float,
    floor_z: float,
    ceil_z: float,
    west_x: float,
    east_x: float,
    west_y_span: tuple[float, float],
    east_y_span: tuple[float, float],
    rack_top_z: float,
) -> float:
    """Аналитическое пересечение 3D-луча с геометрией пола, потолка и стеллажей `factory.umap`."""
    best = float(max_range)
    # Пол и потолок
    if dz > 1e-4:
        t = (floor_z - oz) / dz
        if 0.0 < t < best:
            best = t
    elif dz < -1e-4:
        t = (ceil_z - oz) / dz
        if 0.0 < t < best:
            best = t
    # Передняя грань западного (ответного) стеллажа: X = west_x
    if abs(dx) > 1e-4:
        t = (west_x - ox) / dx
        if 0.0 < t < best:
            hy = oy + t * dy
            hz = oz + t * dz
            if west_y_span[0] <= hy <= west_y_span[1] and rack_top_z <= hz <= floor_z + 0.05:
                best = t
        # Передняя грань восточного (штатного) стеллажа: X = east_x
        t = (east_x - ox) / dx
        if 0.0 < t < best:
            hy = oy + t * dy
            hz = oz + t * dz
            if east_y_span[0] <= hy <= east_y_span[1] and rack_top_z <= hz <= floor_z + 0.05:
                best = t
    return best


def compute_corridor_rangefinders_ned(
    pos_rel_ned: tuple[float, float, float],
    q_xyzw: tuple[float, float, float, float],
    *,
    start_ned: tuple[float, float, float] = (2.0, -26.0, 0.20),
    floor_z_ned: float = 0.472,
    west_rack_x: float = 0.25,
    east_rack_x: float = 3.75,
) -> tuple[float, float, float, float]:
    """Точные показания 4 лазерных дальномеров `(down, front, left, right)` в коридоре `factory.umap`.

    Используется вместо штатного `DistanceSimple` Cosys-AirSim, у которого
    `UnrealDistanceSensor::getRayLength()` не игнорирует собственного актора дрона
    (самопересечение `0.0 м`) и зашит шум `uncorrelated_noise_sigma = 0.20 м`.
    """
    wx = float(start_ned[0]) + float(pos_rel_ned[0])
    wy = float(start_ned[1]) + float(pos_rel_ned[1])
    wz = float(start_ned[2]) + float(pos_rel_ned[2])
    qx, qy, qz, qw = q_xyzw
    geom = dict(
        floor_z=float(floor_z_ned),
        ceil_z=float(floor_z_ned) - 6.80,
        west_x=float(west_rack_x),
        east_x=float(east_rack_x),
        west_y_span=(-40.25, -26.85),
        east_y_span=(-45.50, -5.50),
        rack_top_z=float(floor_z_ned) - 5.90,
    )

    def _cast(off_frd: tuple[float, float, float], dir_frd: tuple[float, float, float], max_r: float) -> float:
        rox, roy, roz = quat_body_frd_to_ned(*off_frd, qx, qy, qz, qw)
        rdx, rdy, rdz = quat_body_frd_to_ned(*dir_frd, qx, qy, qz, qw)
        return _ray_corridor_distance(
            wx + rox, wy + roy, wz + roz, rdx, rdy, rdz, max_range=max_r, **geom
        )

    d_down = _cast((0.0, 0.0, MTF01_POS_Z_FRD), (0.0, 0.0, 1.0), MTF01_MAX_M)
    d_front = _cast((0.45, 0.0, 0.0), (1.0, 0.0, 0.0), TFLUNA_MAX_M)
    d_left = _cast((0.0, -0.45, 0.0), (0.0, -1.0, 0.0), TFLUNA_MAX_M)
    d_right = _cast((0.0, 0.45, 0.0), (0.0, 1.0, 0.0), TFLUNA_MAX_M)
    return d_down, d_front, d_left, d_right


def compute_optflow_rates_frd(
    vx_frd: float,
    vy_frd: float,
    gx_frd: float,
    gy_frd: float,
    range_m: float,
    pos_z_frd: float = MTF01_POS_Z_FRD,
) -> tuple[float, float]:
    """Угловые скорости оптического потока (рад/с) в конвенции `AP_OpticalFlow_SITL`."""
    vsx = vx_frd + gy_frd * pos_z_frd
    vsy = vy_frd - gx_frd * pos_z_frd
    r = max(range_m, MTF01_FLOW_MIN_M)
    return (-vsy / r + gx_frd, +vsx / r + gy_frd)


def encode_mav_optflow_int16(
    flow_rate_x: float, flow_rate_y: float, dt_s: float, flow_scaler: float = -800.0
) -> tuple[int, int]:
    """Кодирование рад/с -> int16 `(flow_x, flow_y)` для драйвера `AP_OpticalFlow_MAV`."""
    scale = max(0.05, 1.0 + 0.001 * float(flow_scaler))
    denom = max(1e-4, scale * _clamp(dt_s, 0.01, 0.25))
    fx = int(round(_clamp(flow_rate_x / denom, -32000.0, 32000.0)))
    fy = int(round(_clamp(flow_rate_y / denom, -32000.0, 32000.0)))
    return fx, fy


def encode_frm1_packet(bgr: np.ndarray, seq: int = 0, t_unix: float = 0.0) -> bytes:
    """Упаковать BGR-кадр в пакет протокола `FRM1` для `barcode_reader.py --source stream`.

    Заголовок `<4sIIQd`: `(b"FRM1", width, height, nbytes, t_unix)` — в точности соответствует
    `real/onboard/frame_source.py` (`TcpStreamSource`).
    """
    _ = seq  # сохранено для обратной совместимости сигнатуры
    h, w = bgr.shape[:2]
    raw = np.ascontiguousarray(bgr).tobytes()
    hdr = STREAM_HEADER.pack(STREAM_MAGIC, int(w), int(h), len(raw), float(t_unix))
    return hdr + raw


def encode_jpg1_packet(bgr: np.ndarray, quality: int = 82) -> bytes | None:
    """Упаковать кадр в пакет протокола `JPG1` для `sim/bridges/live_viewer.py`."""
    ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        return None
    payload = buf.tobytes()
    return JPG_HEADER.pack(JPG_MAGIC, len(payload)) + payload


def _patch_msgpack_limits(max_bytes: int = 32 * 1024 * 1024) -> None:
    """Поднять лимит `max_bin_len` у `msgpack.Unpacker` (по умолчанию 1 МБ) под HD-кадры AirSim."""
    try:
        import msgpack
    except ImportError:
        return
    if getattr(msgpack, "_ue5_bridge_patched", False):
        return
    orig_unpacker = msgpack.Unpacker

    def _patched_unpacker(*args, **kwargs):
        kwargs.setdefault("max_bin_len", max_bytes)
        kwargs.setdefault("max_str_len", max_bytes)
        kwargs.setdefault("max_array_len", 1024 * 1024)
        return orig_unpacker(*args, **kwargs)

    msgpack.Unpacker = _patched_unpacker  # type: ignore[misc]
    msgpack._ue5_bridge_patched = True  # type: ignore[attr-defined]


def decode_airsim_bgr(raw_bytes: bytes, width: int, height: int) -> np.ndarray | None:
    """Преобразовать несжатый буфер `ImageResponse` Cosys-AirSim (`RGB`/`RGBA`) в OpenCV `BGR`."""
    w, h = int(width), int(height)
    if w <= 0 or h <= 0:
        return None
    n = len(raw_bytes)
    if n == w * h * 3:
        rgb = np.frombuffer(raw_bytes, dtype=np.uint8).reshape((h, w, 3))
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if n == w * h * 4:
        rgba = np.frombuffer(raw_bytes, dtype=np.uint8).reshape((h, w, 4))
        return cv2.cvtColor(rgba, cv2.COLOR_RGBA2BGR)
    return None


class _Frm1TcpServer:
    """TCP-сервер latest-frame для `real/onboard/barcode_reader.py --source stream`."""

    def __init__(self, host: str, port: int, name: str) -> None:
        self.host = host
        self.port = int(port)
        self.name = name
        self._stop = threading.Event()
        self._cond = threading.Condition()
        self._seq = 0
        self._latest: tuple[int, float, np.ndarray] | None = None
        self._srv: socket.socket | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(4)
        srv.settimeout(0.5)
        self._srv = srv
        self._thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._thread.start()

    def push(self, bgr: np.ndarray, t_unix: float) -> None:
        with self._cond:
            self._seq += 1
            self._latest = (self._seq, t_unix, bgr)
            self._cond.notify_all()

    def _accept_loop(self) -> None:
        assert self._srv is not None
        while not self._stop.is_set():
            try:
                conn, _ = self._srv.accept()
            except TimeoutError:
                continue
            except OSError:
                break
            threading.Thread(target=self._serve_client, args=(conn,), daemon=True).start()

    def _serve_client(self, conn: socket.socket) -> None:
        sent_seq = 0
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.settimeout(2.0)
            while not self._stop.is_set():
                with self._cond:
                    self._cond.wait_for(
                        lambda: self._stop.is_set()
                        or (self._latest is not None and self._latest[0] != sent_seq),
                        timeout=0.5,
                    )
                    if self._stop.is_set() or self._latest is None or self._latest[0] == sent_seq:
                        continue
                    seq, t_unix, bgr = self._latest
                conn.sendall(encode_frm1_packet(bgr, seq, t_unix))
                sent_seq = seq
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def stop(self) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        if self._srv is not None:
            try:
                self._srv.close()
            except OSError:
                pass


class _Jpg1PreviewServer:
    """TCP-сервер `JPG1` для нативного окна `sim/bridges/live_viewer.py`."""

    def __init__(self, host: str, port: int) -> None:
        self.host = host
        self.port = int(port)
        self._stop = threading.Event()
        self._cond = threading.Condition()
        self._seq = 0
        self._pkt: bytes | None = None
        self._srv: socket.socket | None = None

    def start(self) -> None:
        if self.port <= 0:
            return
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.host, self.port))
        srv.listen(2)
        srv.settimeout(0.5)
        self._srv = srv
        threading.Thread(target=self._accept_loop, daemon=True).start()

    def push(self, bgr: np.ndarray) -> None:
        if self.port <= 0:
            return
        pkt = encode_jpg1_packet(bgr)
        if pkt is None:
            return
        with self._cond:
            self._seq += 1
            self._pkt = pkt
            self._cond.notify_all()

    def _accept_loop(self) -> None:
        assert self._srv is not None
        while not self._stop.is_set():
            try:
                conn, _ = self._srv.accept()
            except TimeoutError:
                continue
            except OSError:
                break
            threading.Thread(target=self._serve_client, args=(conn,), daemon=True).start()

    def _serve_client(self, conn: socket.socket) -> None:
        sent_seq = 0
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.settimeout(2.0)
            while not self._stop.is_set():
                with self._cond:
                    self._cond.wait_for(
                        lambda: self._stop.is_set()
                        or (self._pkt is not None and self._seq != sent_seq),
                        timeout=0.5,
                    )
                    if self._stop.is_set() or self._pkt is None or self._seq == sent_seq:
                        continue
                    pkt, seq = self._pkt, self._seq
                conn.sendall(pkt)
                sent_seq = seq
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def stop(self) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()
        if self._srv is not None:
            try:
                self._srv.close()
            except OSError:
                pass


class _Mp4Writer:
    """Запись BGR-кадров в MP4 (H.264 через ffmpeg или fallback на cv2.VideoWriter)."""

    def __init__(self, path: Path, width: int, height: int, fps: float) -> None:
        self.path = path
        self.width = int(width)
        self.height = int(height)
        self._proc: subprocess.Popen | None = None
        self._cv: cv2.VideoWriter | None = None
        path.parent.mkdir(parents=True, exist_ok=True)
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
                f"{fps:.2f}",
                "-i",
                "-",
                "-an",
                "-vcodec",
                "libx264",
                "-preset",
                "veryfast",
                "-crf",
                "22",
                "-pix_fmt",
                "yuv420p",
                "-movflags",
                "+faststart",
                str(path),
            ]
            self._proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
        else:
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            self._cv = cv2.VideoWriter(str(path), fourcc, fps, (self.width, self.height))

    def write(self, bgr: np.ndarray) -> None:
        if bgr.shape[1] != self.width or bgr.shape[0] != self.height:
            bgr = cv2.resize(bgr, (self.width, self.height))
        if self._proc is not None and self._proc.stdin is not None:
            try:
                self._proc.stdin.write(np.ascontiguousarray(bgr).tobytes())
            except BrokenPipeError:
                pass
        elif self._cv is not None:
            self._cv.write(bgr)

    def close(self) -> None:
        if self._proc is not None:
            try:
                if self._proc.stdin is not None:
                    self._proc.stdin.close()
                self._proc.wait(timeout=10.0)
            except Exception:
                self._proc.kill()
            self._proc = None
        if self._cv is not None:
            self._cv.release()
            self._cv = None


def _draw_qr_overlay(bgr: np.ndarray, title: str) -> np.ndarray:
    out = bgr.copy()
    if zxingcpp is not None:
        try:
            for r in zxingcpp.read_barcodes(out):
                txt = (r.text or "").strip()
                pos = r.position
                pts = np.array(
                    [
                        [pos.top_left.x, pos.top_left.y],
                        [pos.top_right.x, pos.top_right.y],
                        [pos.bottom_right.x, pos.bottom_right.y],
                        [pos.bottom_left.x, pos.bottom_left.y],
                    ],
                    dtype=np.int32,
                )
                color = (0, 230, 80) if QR_CELL_RE.match(txt) else (0, 210, 255)
                cv2.polylines(out, [pts], True, color, 2)
                cv2.putText(
                    out,
                    txt,
                    (int(pts[0][0]), max(22, int(pts[0][1]) - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    color,
                    2,
                    cv2.LINE_AA,
                )
        except Exception:
            pass
    cv2.rectangle(out, (0, 0), (out.shape[1], 28), (18, 22, 28), -1)
    cv2.putText(out, title, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (235, 240, 245), 1, cv2.LINE_AA)
    return out


def _tile_panel(bgr: np.ndarray | None, w: int, h: int, label: str) -> np.ndarray:
    if bgr is None:
        panel = np.full((h, w, 3), 24, dtype=np.uint8)
        cv2.putText(panel, f"{label} (waiting...)", (20, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (160, 170, 180), 1)
        return panel
    return cv2.resize(bgr, (w, h))


class Ue5Bridge:
    def __init__(
        self,
        *,
        airsim_host: str = "127.0.0.1",
        airsim_port: int = 41451,
        vehicle_name: str = "Copter",
        mavlink_addr: str = "tcp:127.0.0.1:5773",
        cam_left_port: int = 5601,
        cam_right_port: int = 5602,
        preview_port: int = 5610,
        aruco_file: str = DEFAULT_ARUCO_FILE,
        video_dir: Path | None = None,
        sensor_hz: float = 25.0,
        cam_hz: float = 12.0,
        flow_scaler: float = -800.0,
    ) -> None:
        self.airsim_host = airsim_host
        self.airsim_port = int(airsim_port)
        self.vehicle_name = vehicle_name
        self.mavlink_addr = mavlink_addr
        self.aruco_file = aruco_file
        self.video_dir = video_dir
        self.sensor_hz = max(5.0, float(sensor_hz))
        self.cam_hz = max(2.0, float(cam_hz))
        self.flow_scaler = float(flow_scaler)

        self._stop = threading.Event()
        self._srv_left = _Frm1TcpServer("0.0.0.0", cam_left_port, "cam_left")
        self._srv_right = _Frm1TcpServer("0.0.0.0", cam_right_port, "cam_right")
        self._srv_preview = _Jpg1PreviewServer("0.0.0.0", preview_port)
        self._aruco = ArucoDetector(
            dict_name=DEFAULT_ARUCO_DICT,
            target_id=0,
            marker_size_m=0.52,
            hfov_rad=math.radians(86.0),
        )
        self._last_down_m = 0.25
        self._last_roll_rad = 0.0
        self._last_pitch_rad = 0.0
        self._writers: dict[str, _Mp4Writer] = {}

    def stop(self) -> None:
        self._stop.set()

    def _send_dist(self, mav, t_ms: int, orient: int, dist_m: float, lo: float, hi: float, sid: int) -> None:
        valid = math.isfinite(dist_m) and lo <= dist_m <= hi
        cur_cm = int(round(_clamp(dist_m, lo, hi) * 100.0)) if valid else int(round(hi * 100.0))
        qual = 100 if valid else 0
        mav.mav.distance_sensor_send(
            t_ms,
            int(round(lo * 100.0)),
            int(round(hi * 100.0)),
            cur_cm,
            MAV_DISTANCE_SENSOR_LASER,
            sid,
            orient,
            0,
            0.0,
            0.0,
            [0.0, 0.0, 0.0, 0.0],
            qual,
        )

    def _sensor_loop(self) -> None:
        _patch_msgpack_limits()
        import cosysairsim as airsim
        from pymavlink import mavutil

        client = airsim.MultirotorClient(ip=self.airsim_host, port=self.airsim_port)
        client.confirmConnection()
        mav = None
        deadline = time.monotonic() + 35.0
        while not self._stop.is_set() and time.monotonic() < deadline:
            cand = None
            try:
                cand = mavutil.mavlink_connection(self.mavlink_addr, source_system=250, source_component=191)
                if cand.wait_heartbeat(timeout=8.0) is not None:
                    mav = cand
                    break
            except Exception:
                pass
            if cand is not None:
                try:
                    cand.close()
                except Exception:
                    pass
            self._stop.wait(0.5)
        if mav is None:
            print(f"[ue5_bridge] ERR: MAVLink connect failed ({self.mavlink_addr})", flush=True)
            return
        print(f"[ue5_bridge] MAVLink connected ({self.mavlink_addr})", flush=True)

        dt_target = 1.0 / self.sensor_hz
        t_prev = time.monotonic()
        t0 = t_prev
        t_stat = t0
        origin_sent_at = 0.0
        origin_sent_count = 0
        while not self._stop.is_set():
            now = time.monotonic()
            # Вычитываем входящий MAVLink, чтобы TCP-буфер SITL не переполнялся
            while mav.recv_match(blocking=False) is not None:
                pass
            # Повторяем EKF origin 3 раза с шагом 3 с (на случай, пока EKF3 калибрует гиро)
            if origin_sent_count < 3 and (now - origin_sent_at) >= 3.0:
                origin_sent_at = now
                origin_sent_count += 1
                try:
                    mav.mav.set_gps_global_origin_send(
                        mav.target_system,
                        int(47.641468 * 1e7),
                        int(-122.140165 * 1e7),
                        122000,
                        int(time.time() * 1e6),
                    )
                    print(f"[ue5_bridge] EKF origin sent ({origin_sent_count}/3)", flush=True)
                except Exception:
                    pass
            dt = max(0.01, now - t_prev)
            t_prev = now
            t_ms = int((now - t0) * 1000.0) & 0xFFFFFFFF
            try:
                kin = client.simGetGroundTruthKinematics(vehicle_name=self.vehicle_name)
            except Exception as exc:
                print(f"[ue5_bridge] sensor poll warn: {exc}", flush=True)
                self._stop.wait(0.2)
                continue

            p = kin.position
            v = kin.linear_velocity
            q = kin.orientation
            w = kin.angular_velocity
            self._last_roll_rad, self._last_pitch_rad = quat_to_roll_pitch_rad(
                q.x_val, q.y_val, q.z_val, q.w_val
            )
            d_down, d_front, d_left, d_right = compute_corridor_rangefinders_ned(
                (p.x_val, p.y_val, p.z_val),
                (q.x_val, q.y_val, q.z_val, q.w_val),
            )
            if math.isfinite(d_down) and MTF01_MIN_M <= d_down <= MTF01_MAX_M:
                self._last_down_m = d_down
            self._send_dist(mav, t_ms, ORIENT_DOWN, d_down, MTF01_MIN_M, MTF01_MAX_M, 1)
            self._send_dist(mav, t_ms, ORIENT_FORWARD, d_front, TFLUNA_MIN_M, TFLUNA_MAX_M, 2)
            self._send_dist(mav, t_ms, ORIENT_LEFT, d_left, TFLUNA_MIN_M, TFLUNA_MAX_M, 3)
            self._send_dist(mav, t_ms, ORIENT_RIGHT, d_right, TFLUNA_MIN_M, TFLUNA_MAX_M, 4)

            vx, vy, _ = quat_ned_to_body_frd(v.x_val, v.y_val, v.z_val, q.x_val, q.y_val, q.z_val, q.w_val)
            frx, fry = compute_optflow_rates_frd(vx, vy, w.x_val, w.y_val, self._last_down_m)
            fx, fy = encode_mav_optflow_int16(frx, fry, dt, flow_scaler=self.flow_scaler)
            qual = 255 if MTF01_FLOW_MIN_M <= self._last_down_m <= MTF01_FLOW_MAX_M else 0
            mav.mav.optical_flow_send(
                int(time.time() * 1e6),
                0,
                fx,
                fy,
                0.0,
                0.0,
                qual,
                float(self._last_down_m),
                float(frx),
                float(fry),
            )
            if now - t_stat >= 5.0 or t_stat == t0:
                t_stat = now
                print(
                    f"[ue5_bridge] pos=({p.x_val:+.2f},{p.y_val:+.2f},{p.z_val:+.2f}) "
                    f"down={d_down:.2f}m front={d_front:.2f}m L={d_left:.2f}m R={d_right:.2f}m "
                    f"flow=({frx:+.2f},{fry:+.2f})",
                    flush=True,
                )
            sleep_s = dt_target - (time.monotonic() - now)
            if sleep_s > 0:
                self._stop.wait(sleep_s)

    def _camera_loop(self) -> None:
        _patch_msgpack_limits()
        import cosysairsim as airsim

        client = airsim.MultirotorClient(ip=self.airsim_host, port=self.airsim_port)
        client.confirmConnection()
        reqs = [
            airsim.ImageRequest("cam_left", airsim.ImageType.Scene, False, False),
            airsim.ImageRequest("cam_right", airsim.ImageType.Scene, False, False),
            airsim.ImageRequest("cam_down", airsim.ImageType.Scene, False, False),
            airsim.ImageRequest("cam_3rd", airsim.ImageType.Scene, False, False),
        ]
        if self.video_dir is not None:
            self._writers = {
                "cam_left": _Mp4Writer(self.video_dir / "cam_left.mp4", 960, 540, self.cam_hz),
                "cam_right": _Mp4Writer(self.video_dir / "cam_right.mp4", 960, 540, self.cam_hz),
                "cam_downward": _Mp4Writer(self.video_dir / "cam_downward.mp4", 800, 450, self.cam_hz),
                "cam_3rd_person": _Mp4Writer(self.video_dir / "cam_3rd_person.mp4", 800, 450, self.cam_hz),
                "quad": _Mp4Writer(self.video_dir / "overview_quad.mp4", 1280, 720, self.cam_hz),
            }

        dt_target = 1.0 / self.cam_hz
        print(f"[ue5_bridge] Camera loop started ({self.cam_hz:.1f} Hz)", flush=True)
        while not self._stop.is_set():
            t0 = time.monotonic()
            t_unix = time.time()
            try:
                resps = client.simGetImages(reqs, vehicle_name=self.vehicle_name)
            except Exception as exc:
                print(f"[ue5_bridge] cam poll warn: {exc}", flush=True)
                self._stop.wait(0.2)
                continue
            if len(resps) < 4:
                self._stop.wait(0.05)
                continue

            img_l = decode_airsim_bgr(resps[0].image_data_uint8, resps[0].width, resps[0].height)
            img_r = decode_airsim_bgr(resps[1].image_data_uint8, resps[1].width, resps[1].height)
            img_d = decode_airsim_bgr(resps[2].image_data_uint8, resps[2].width, resps[2].height)
            img_3 = decode_airsim_bgr(resps[3].image_data_uint8, resps[3].width, resps[3].height)

            if img_l is not None:
                self._srv_left.push(img_l, t_unix)
            if img_r is not None:
                self._srv_right.push(img_r, t_unix)

            det = None
            if img_d is not None:
                det_raw = self._aruco.detect(img_d, alt_m=self._last_down_m)
                det = compensate_aruco_tilt(
                    det_raw,
                    self._last_roll_rad,
                    self._last_pitch_rad,
                    alt_m=self._last_down_m,
                )
                write_aruco_target_atomic(self.aruco_file, det, t_unix=t_unix)

            vis_l = _draw_qr_overlay(img_l, "LEFT CAM (UE5 QR)") if img_l is not None else None
            vis_r = _draw_qr_overlay(img_r, "RIGHT CAM (UE5 QR)") if img_r is not None else None
            vis_d = draw_aruco_overlay(img_d, det) if (img_d is not None and det is not None) else img_d
            if vis_d is not None:
                cv2.rectangle(vis_d, (0, 0), (vis_d.shape[1], 28), (18, 22, 28), -1)
                cv2.putText(vis_d, "DOWNWARD (UE5 ARUCO)", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (235, 240, 245), 1)
            vis_3 = img_3.copy() if img_3 is not None else None
            if vis_3 is not None:
                cv2.rectangle(vis_3, (0, 0), (vis_3.shape[1], 28), (18, 22, 28), -1)
                cv2.putText(vis_3, "3RD PERSON (UE 5.2 WAREHOUSE)", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (235, 240, 245), 1)

            top_row = np.hstack([_tile_panel(vis_l, 640, 360, "LEFT"), _tile_panel(vis_r, 640, 360, "RIGHT")])
            bot_row = np.hstack([_tile_panel(vis_d, 640, 360, "DOWN"), _tile_panel(vis_3, 640, 360, "3RD")])
            quad = np.vstack([top_row, bot_row])
            self._srv_preview.push(quad)

            if self._writers:
                if vis_l is not None:
                    self._writers["cam_left"].write(vis_l)
                if vis_r is not None:
                    self._writers["cam_right"].write(vis_r)
                if vis_d is not None:
                    self._writers["cam_downward"].write(vis_d)
                if vis_3 is not None:
                    self._writers["cam_3rd_person"].write(vis_3)
                self._writers["quad"].write(quad)

            sleep_s = dt_target - (time.monotonic() - t0)
            if sleep_s > 0:
                self._stop.wait(sleep_s)

    def run(self) -> int:
        self._srv_left.start()
        self._srv_right.start()
        self._srv_preview.start()
        t_sens = threading.Thread(target=self._sensor_loop, daemon=True)
        t_cam = threading.Thread(target=self._camera_loop, daemon=True)
        t_sens.start()
        t_cam.start()
        try:
            while not self._stop.is_set() and (t_sens.is_alive() or t_cam.is_alive()):
                self._stop.wait(0.25)
        finally:
            self._stop.set()
            t_sens.join(timeout=3.0)
            t_cam.join(timeout=3.0)
            self._srv_left.stop()
            self._srv_right.stop()
            self._srv_preview.stop()
            for w in self._writers.values():
                w.close()
        return 0


def main(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--airsim-host", default="127.0.0.1")
    ap.add_argument("--airsim-port", type=int, default=41451)
    ap.add_argument("--vehicle", default="Copter")
    ap.add_argument("--mavlink", default="tcp:127.0.0.1:5773")
    ap.add_argument("--cam-left-port", type=int, default=5601)
    ap.add_argument("--cam-right-port", type=int, default=5602)
    ap.add_argument("--preview-port", type=int, default=5610)
    ap.add_argument("--aruco-file", default=DEFAULT_ARUCO_FILE)
    ap.add_argument("--video-dir", type=Path, default=None)
    ap.add_argument("--sensor-hz", type=float, default=25.0)
    ap.add_argument("--cam-hz", type=float, default=12.0)
    args = ap.parse_args(argv)

    bridge = Ue5Bridge(
        airsim_host=args.airsim_host,
        airsim_port=args.airsim_port,
        vehicle_name=args.vehicle,
        mavlink_addr=args.mavlink,
        cam_left_port=args.cam_left_port,
        cam_right_port=args.cam_right_port,
        preview_port=args.preview_port,
        aruco_file=args.aruco_file,
        video_dir=args.video_dir,
        sensor_hz=args.sensor_hz,
        cam_hz=args.cam_hz,
    )
    signal.signal(signal.SIGINT, lambda *_: bridge.stop())
    signal.signal(signal.SIGTERM, lambda *_: bridge.stop())
    return bridge.run()


if __name__ == "__main__":
    sys.exit(main())
