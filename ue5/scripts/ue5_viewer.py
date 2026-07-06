#!/usr/bin/env python3
"""ue5_viewer — Windows-native 4-панельный viewer (план S6).

Паттерн interceptor/ue5_camera_viewer.py: ноль GUI из WSL. Подключается к
viz_pusher.py (WSL, TCP 127.0.0.1:9017), рисует одно окно 2×2:

  +----------------+----------------+
  | Camera Forward | Camera Down    |
  +----------------+----------------+
  | SLAM Map       | Lidar + status |
  +----------------+----------------+

Клик по SLAM-карте → {"type":"click","wx","wy"} обратно в пушер →
/clicked_point (для goto, Task 11). Запись: --record [path] — mp4 пишет сам
viewer (cv2.VideoWriter), никакого ffmpeg/moov-каскада.

Запуск (Windows): py -3 ue5\\scripts\\ue5_viewer.py [--record[=path]]
Зависимости: pip install opencv-python numpy (ROS не нужен).
Горячие клавиши: F — fullscreen, ESC/Q — выход.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import socket
import struct
import sys
import threading
import time
from datetime import datetime

import cv2
import numpy as np

HOST = os.environ.get("UE5_VIEWER_HOST", "127.0.0.1")
PORT = int(os.environ.get("UE5_VIEWER_PORT", "9017"))

PW, PH = 640, 480  # панель
CANVAS_W, CANVAS_H = PW * 2, PH * 2
WINDOW = "CORTEXIS UE5 — Explore"


class State:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.cam_f: np.ndarray | None = None
        self.cam_d: np.ndarray | None = None
        self.map_img: np.ndarray | None = None
        self.map_meta: dict | None = None
        self.scan: dict | None = None
        self.status: dict = {}
        self.connected = False
        self.sock: socket.socket | None = None


STATE = State()


def _recv_exact(sock: socket.socket, n: int) -> bytes | None:
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf += chunk
    return buf


def rx_loop() -> None:
    while True:
        try:
            sock = socket.create_connection((HOST, PORT), timeout=5)
            sock.settimeout(None)
        except OSError:
            with STATE.lock:
                STATE.connected = False
            time.sleep(2)
            continue
        with STATE.lock:
            STATE.sock = sock
            STATE.connected = True
        try:
            while True:
                raw = _recv_exact(sock, 4)
                if raw is None:
                    break
                (hlen,) = struct.unpack(">I", raw)
                hdr_b = _recv_exact(sock, hlen)
                if hdr_b is None:
                    break
                hdr = json.loads(hdr_b.decode("utf-8"))
                payload = b""
                n = int(hdr.get("n", 0))
                if n:
                    payload = _recv_exact(sock, n) or b""
                    if len(payload) != n:
                        break
                _handle(hdr, payload)
        except (OSError, ValueError):
            pass
        with STATE.lock:
            STATE.connected = False
            STATE.sock = None
        try:
            sock.close()
        except OSError:
            pass
        time.sleep(1)


def _decode(payload: bytes) -> np.ndarray | None:
    arr = np.frombuffer(payload, dtype=np.uint8)
    return cv2.imdecode(arr, cv2.IMREAD_COLOR)


def _handle(hdr: dict, payload: bytes) -> None:
    t = hdr.get("t")
    if t == "cam_f":
        img = _decode(payload)
        if img is not None:
            with STATE.lock:
                STATE.cam_f = img
    elif t == "cam_d":
        img = _decode(payload)
        if img is not None:
            with STATE.lock:
                STATE.cam_d = img
    elif t == "map":
        img = _decode(payload)
        if img is not None:
            with STATE.lock:
                STATE.map_img = img
                STATE.map_meta = hdr
    elif t == "scan":
        with STATE.lock:
            STATE.scan = hdr
    elif t == "status":
        with STATE.lock:
            STATE.status = hdr


def _fit(img: np.ndarray | None, label: str) -> np.ndarray:
    panel = np.zeros((PH, PW, 3), dtype=np.uint8)
    if img is not None:
        ih, iw = img.shape[:2]
        scale = min(PW / iw, PH / ih)
        nw, nh = int(iw * scale), int(ih * scale)
        resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_NEAREST)
        x0, y0 = (PW - nw) // 2, (PH - nh) // 2
        panel[y0:y0 + nh, x0:x0 + nw] = resized
    cv2.putText(panel, label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (255, 255, 255), 1, cv2.LINE_AA)
    return panel


# геометрия последней отрисовки карты — для кликов
_map_draw = {"x0": 0, "y0": 0, "scale": 1.0}


def _fit_map(img: np.ndarray | None) -> np.ndarray:
    panel = np.zeros((PH, PW, 3), dtype=np.uint8)
    if img is not None:
        ih, iw = img.shape[:2]
        scale = min(PW / iw, PH / ih)
        nw, nh = max(1, int(iw * scale)), max(1, int(ih * scale))
        resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_NEAREST)
        x0, y0 = (PW - nw) // 2, (PH - nh) // 2
        panel[y0:y0 + nh, x0:x0 + nw] = resized
        _map_draw.update(x0=x0, y0=y0, scale=scale)
    cv2.putText(panel, "SLAM Map (click = goto)", (10, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    return panel


def _lidar_panel() -> np.ndarray:
    panel = np.zeros((PH, PW, 3), dtype=np.uint8)
    with STATE.lock:
        scan = STATE.scan
        status = dict(STATE.status)
        connected = STATE.connected
    cx, cy = PW // 2, PH // 2
    ppm = 28.0  # px на метр (~11 м радиус в панель)
    for r_m in (1, 2, 5):
        cv2.circle(panel, (cx, cy), int(r_m * ppm), (50, 50, 50), 1)
        cv2.putText(panel, f"{r_m}m", (cx + int(r_m * ppm) - 18, cy - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (90, 90, 90), 1, cv2.LINE_AA)
    if scan:
        yaw = float(scan.get("yaw", 0.0))
        a = float(scan["amin"])
        inc = float(scan["ainc"])
        for r in scan["ranges"]:
            if r and r > 0:
                wa = yaw + a
                px = cx + int(math.cos(wa) * r * ppm)
                py = cy - int(math.sin(wa) * r * ppm)
                if 0 <= px < PW and 0 <= py < PH:
                    panel[py, px] = (0, 220, 220)
            a += inc
        cv2.arrowedLine(
            panel, (cx, cy),
            (cx + int(math.cos(yaw) * 14), cy - int(math.sin(yaw) * 14)),
            (0, 0, 230), 2, tipLength=0.4,
        )
    lines = ["Lidar bird's-eye", ""]
    lines.append("link: " + ("OK" if connected else "connecting..."))
    if status:
        if "x" in status:
            lines.append(f"pos: ({status['x']:.1f}, {status['y']:.1f})  alt: {status.get('alt', 0):.2f} m")
            lines.append(f"yaw: {status.get('yaw_deg', 0):.0f} deg")
        if "map_wh_m" in status:
            mw, mh = status["map_wh_m"]
            lines.append(f"map: {mw} x {mh} m")
        lines.append(f"t+{status.get('up_sec', 0):.0f}s")
    y = 24
    for ln in lines:
        cv2.putText(panel, ln, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 1, cv2.LINE_AA)
        y += 20
    return panel


def on_mouse(event: int, x: int, y: int, flags: int, param) -> None:
    if event != cv2.EVENT_LBUTTONDOWN:
        return
    # карта — нижняя левая панель
    if not (0 <= x < PW and PH <= y < PH * 2):
        return
    with STATE.lock:
        meta = STATE.map_meta
        sock = STATE.sock
    if meta is None or sock is None:
        return
    lx = x - _map_draw["x0"]
    ly = (y - PH) - _map_draw["y0"]
    scale = _map_draw["scale"]
    if scale <= 0:
        return
    px = lx / scale
    py = ly / scale
    w, h = meta["w"], meta["h"]
    if not (0 <= px < w and 0 <= py < h):
        return
    wx = meta["ox"] + px * meta["res"]
    wy = meta["oy"] + (h - 1 - py) * meta["res"]
    try:
        sock.sendall((json.dumps({"type": "click", "wx": wx, "wy": wy}) + "\n").encode())
        print(f"[viewer] click -> ({wx:.2f}, {wy:.2f})")
    except OSError:
        pass


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", nargs="?", const="", default=None)
    args = ap.parse_args()

    rec_path = None
    writer = None
    if args.record is not None:
        rec_path = args.record or os.path.join(
            r"C:\CORTEXIS\Drone_new_method\recordings",
            f"explore_ue5_{datetime.now().strftime('%d%m_%H%M')}.mp4",
        )
        os.makedirs(os.path.dirname(rec_path), exist_ok=True)

    threading.Thread(target=rx_loop, daemon=True).start()

    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW, CANVAS_W, CANVAS_H)
    cv2.setMouseCallback(WINDOW, on_mouse)
    fullscreen = False

    try:
        while True:
            with STATE.lock:
                cam_f = STATE.cam_f
                cam_d = STATE.cam_d
                map_img = STATE.map_img
            top = np.hstack([_fit(cam_f, "Camera Forward"), _fit(cam_d, "Camera Down")])
            bottom = np.hstack([_fit_map(map_img), _lidar_panel()])
            canvas = np.vstack([top, bottom])

            if rec_path and writer is None:
                writer = cv2.VideoWriter(
                    rec_path, cv2.VideoWriter_fourcc(*"mp4v"), 10.0,
                    (CANVAS_W, CANVAS_H),
                )
                print(f"[viewer] recording -> {rec_path}")
            if writer is not None:
                writer.write(canvas)

            cv2.imshow(WINDOW, canvas)
            k = cv2.waitKey(60) & 0xFF
            if k in (27, ord("q")):
                break
            if k == ord("f"):
                fullscreen = not fullscreen
                cv2.setWindowProperty(
                    WINDOW, cv2.WND_PROP_FULLSCREEN,
                    cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL,
                )
            try:
                if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
            except cv2.error:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if writer is not None:
            writer.release()
            print(f"[viewer] saved {rec_path}")
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
