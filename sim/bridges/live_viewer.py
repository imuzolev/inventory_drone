#!/usr/bin/env python3
"""Нативный live-просмотрщик 4 ракурсов симуляции (Windows / Linux, tkinter + Pillow).

Подключается к TCP-потоку `JPG1` от `sim/bridges/gz_video_recorder.py --preview-port 5610`
и открывает нативное окно ОС с 4 синхронными видами:
  - ONBOARD (DV20)   | 3RD PERSON
  - DOWNWARD (ARUCO) | TOP VIEW

Клавиши / кнопки в окне:
  0 — сетка 2x2 (все 4 камеры)
  1 — только ONBOARD (DV20)
  2 — только 3RD PERSON
  3 — только DOWNWARD (ARUCO)
  4 — только TOP VIEW
  q / Esc — закрыть окно (симуляция продолжит работу)
"""

from __future__ import annotations

import argparse
import io
import socket
import struct
import sys
import threading
import time
import tkinter as tk

from PIL import Image, ImageDraw, ImageTk

JPG_MAGIC = b"JPG1"
JPG_HEADER = struct.Struct("<4sI")
WIN_TITLE = "Inventory Drone 3D Sim - 4 Views (0: Quad, 1-4: Single, Q: Quit)"


def _recv_exact(sock: socket.socket, n: int) -> bytes | None:
    buf = bytearray(n)
    view = memoryview(buf)
    got = 0
    while got < n:
        chunk = sock.recv(n - got)
        if not chunk:
            return None
        view[got : got + len(chunk)] = chunk
        got += len(chunk)
    return bytes(buf)


def _make_splash(text: str, w: int = 1280, h: int = 720) -> Image.Image:
    img = Image.new("RGB", (w, h), (24, 28, 34))
    draw = ImageDraw.Draw(img)
    draw.text((420, 320), "Inventory Drone 3D Simulation", fill=(235, 240, 245))
    draw.text((420, 355), text, fill=(140, 200, 250))
    return img


def _crop_view(img: Image.Image, mode: int) -> Image.Image:
    if mode == 0:
        return img
    w, h = img.size
    hw, hh = w // 2, h // 2
    boxes = {
        1: (0, 0, hw, hh),
        2: (hw, 0, w, hh),
        3: (0, hh, hw, h),
        4: (hw, hh, w, h),
    }
    box = boxes.get(mode)
    if box is None:
        return img
    return img.crop(box).resize((w, h), Image.Resampling.BILINEAR)


class LiveViewerApp:
    def __init__(
        self,
        host: str,
        port: int,
        wait_timeout: float,
        linger_sec: float,
        layout: str = "corridor",
    ) -> None:
        self.host = host
        self.port = port
        self.wait_timeout = wait_timeout
        self.linger_sec = linger_sec

        self.root = tk.Tk()
        self.root.title(WIN_TITLE)
        self.root.configure(bg="#181c22")
        self.root.geometry("1280x760")

        self.view_mode = 0
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._latest_jpg: bytes | None = None
        self._latest_seq = 0
        self._shown_seq = 0
        self._stream_started = False
        self._stream_finished = False
        self._finish_time = 0.0
        self._status_text = f"Connecting to {host}:{port}..."

        # Панель кнопок сверху
        bar = tk.Frame(self.root, bg="#1f252e", height=36)
        bar.pack(fill=tk.X, side=tk.TOP)
        if layout == "corridor":
            btn_specs = (
                (0, "0: All 4 Views"),
                (1, "1: Left Cam (QR)"),
                (2, "2: Right Cam (QR)"),
                (3, "3: Downward ArUco"),
                (4, "4: 3rd Person Aisle"),
            )
        else:
            btn_specs = (
                (0, "0: All 4 Views"),
                (1, "1: Onboard DV20"),
                (2, "2: 3rd Person"),
                (3, "3: Downward ArUco"),
                (4, "4: Top View"),
            )
        for idx, label in btn_specs:
            btn = tk.Button(
                bar,
                text=label,
                command=lambda m=idx: self._set_mode(m),
                bg="#2d3644",
                fg="#eef2f6",
                activebackground="#3f4d61",
                activeforeground="#ffffff",
                relief=tk.FLAT,
                padx=10,
                pady=4,
            )
            btn.pack(side=tk.LEFT, padx=4, pady=4)

        self.status_lbl = tk.Label(bar, text=self._status_text, bg="#1f252e", fg="#9ac2f0")
        self.status_lbl.pack(side=tk.RIGHT, padx=10)

        self.img_lbl = tk.Label(self.root, bg="#181c22")
        self.img_lbl.pack(fill=tk.BOTH, expand=True)
        self._photo: ImageTk.PhotoImage | None = None
        self._last_pil: Image.Image | None = None

        self._show_pil(_make_splash(self._status_text))

        self.root.bind("<Key>", self._on_key)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

        # Выводим окно поверх остальных при старте, затем отпускаем topmost
        self.root.lift()
        self.root.attributes("-topmost", True)
        self.root.after(700, lambda: self.root.attributes("-topmost", False))

        self._net_thread = threading.Thread(target=self._rx_loop, name="live-rx", daemon=True)
        self._net_thread.start()
        self.root.after(30, self._ui_tick)

    def _set_mode(self, mode: int) -> None:
        self.view_mode = mode
        if self._last_pil is not None:
            self._show_pil(_crop_view(self._last_pil, self.view_mode))

    def _on_key(self, event: tk.Event) -> None:
        ch = (event.char or "").lower()
        if ch in ("q",) or event.keysym == "Escape":
            self._on_close()
        elif ch in ("0", "1", "2", "3", "4"):
            self._set_mode(int(ch))

    def _on_close(self) -> None:
        self._stop.set()
        try:
            self.root.destroy()
        except Exception:
            pass

    def _show_pil(self, img: Image.Image) -> None:
        w = max(320, self.img_lbl.winfo_width())
        h = max(180, self.img_lbl.winfo_height())
        if w > 10 and h > 10 and (abs(w - img.width) > 4 or abs(h - img.height) > 4):
            scale = min(w / img.width, h / img.height)
            nw, nh = max(1, int(img.width * scale)), max(1, int(img.height * scale))
            img = img.resize((nw, nh), Image.Resampling.BILINEAR)
        self._photo = ImageTk.PhotoImage(img)
        self.img_lbl.configure(image=self._photo)

    def _rx_loop(self) -> None:
        t0 = time.monotonic()
        sock: socket.socket | None = None
        try:
            while not self._stop.is_set():
                if sock is None:
                    try:
                        s = socket.create_connection((self.host, self.port), timeout=0.4)
                        s.settimeout(1.0)
                        sock = s
                        with self._lock:
                            self._status_text = f"LIVE: {self.host}:{self.port}"
                    except OSError:
                        if self._stream_started:
                            with self._lock:
                                self._stream_finished = True
                                self._finish_time = time.monotonic()
                                self._status_text = "Simulation finished"
                            return
                        if time.monotonic() - t0 > self.wait_timeout:
                            with self._lock:
                                self._stream_finished = True
                                self._finish_time = time.monotonic()
                                self._status_text = "Stream timeout"
                            return
                        time.sleep(0.25)
                        continue

                try:
                    hdr = _recv_exact(sock, JPG_HEADER.size)
                    if hdr is None:
                        raise OSError("EOF")
                    magic, length = JPG_HEADER.unpack(hdr)
                    if magic != JPG_MAGIC or length <= 0 or length > 10_000_000:
                        raise OSError("bad header")
                    payload = _recv_exact(sock, length)
                    if payload is None:
                        raise OSError("EOF payload")
                    with self._lock:
                        self._latest_jpg = payload
                        self._latest_seq += 1
                        self._stream_started = True
                except socket.timeout:
                    continue
                except OSError:
                    try:
                        sock.close()
                    except OSError:
                        pass
                    sock = None
                    if self._stream_started:
                        with self._lock:
                            self._stream_finished = True
                            self._finish_time = time.monotonic()
                            self._status_text = "Simulation finished"
                        return
        finally:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass

    def _ui_tick(self) -> None:
        if self._stop.is_set():
            return
        with self._lock:
            seq = self._latest_seq
            jpg = self._latest_jpg if seq != self._shown_seq else None
            status = self._status_text
            finished = self._stream_finished
            fin_t = self._finish_time

        self.status_lbl.configure(text=status)

        if jpg is not None:
            self._shown_seq = seq
            try:
                pil = Image.open(io.BytesIO(jpg))
                pil.load()
                self._last_pil = pil
                self._show_pil(_crop_view(pil, self.view_mode))
            except Exception:
                pass

        if finished and self.linger_sec >= 0 and (time.monotonic() - fin_t) >= self.linger_sec:
            self._on_close()
            return

        self.root.after(25, self._ui_tick)

    def run(self) -> int:
        self.root.mainloop()
        self._stop.set()
        return 0


def main(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")

    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5610)
    ap.add_argument("--wait-timeout", type=float, default=90.0)
    ap.add_argument("--linger-sec", type=float, default=8.0)
    ap.add_argument("--layout", choices=("corridor", "single"), default="corridor")
    args = ap.parse_args(argv)

    return LiveViewerApp(
        host=args.host,
        port=args.port,
        wait_timeout=args.wait_timeout,
        linger_sec=args.linger_sec,
        layout=args.layout,
    ).run()


if __name__ == "__main__":
    raise SystemExit(main())
