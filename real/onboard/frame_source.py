"""Источники кадров: камера DV20 (V4L2 + MJPG), видеофайл, папка картинок.

Общий интерфейс: `next_frame(timeout_s)` → Frame или None; `finished` — кадров больше не будет.
Камера отдаёт последний кадр (поток захвата крутится сам, декод берёт свежий и не копит
очередь — иначе задержка росла бы при медленном декоде). Файлы отдают каждый кадр по порядку.
"""

from __future__ import annotations

import logging
import shutil
import socket
import struct
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol
from urllib.parse import urlparse

import cv2
import numpy as np

from reader_config import CameraConfig

log = logging.getLogger(__name__)

IMAGE_SUFFIXES = (".jpg", ".jpeg", ".png", ".bmp")


@dataclass(frozen=True)
class Frame:
    t_unix: float  # время прихода кадра (time.time()), до поправки на задержку камеры
    t_mono: float  # time.monotonic() в тот же момент
    idx: int  # номер кадра с начала работы источника, с 1
    bgr: np.ndarray


class FrameSource(Protocol):
    kind: str

    @property
    def finished(self) -> bool: ...

    @property
    def captured(self) -> int: ...

    @property
    def reopens(self) -> int: ...

    @property
    def error(self) -> str | None:
        """Источник сломался насовсем (поток захвата упал) — причина; иначе None."""
        ...

    def start(self) -> None: ...

    def next_frame(self, timeout_s: float) -> Frame | None: ...

    def close(self) -> None: ...


def _device_index(device: str | int) -> int | None:
    """Номер камеры, если device — число (в т.ч. строка "0" из YAML), иначе None."""
    if isinstance(device, int):
        return device
    return int(device) if device.isdigit() else None


def _device_path(device: str | int) -> str:
    idx = _device_index(device)
    return f"/dev/video{idx}" if idx is not None else str(device)


def apply_v4l2_controls(device: str | int, controls: dict[str, int], timeout_s: float) -> bool:
    """Выставить управление камерой через v4l2-ctl. False — не вышло (причина в логе)."""
    if not controls:
        return True
    if not sys.platform.startswith("linux"):
        log.warning("v4l2_controls %s пропущены: не Linux", controls)
        return False
    exe = shutil.which("v4l2-ctl")
    if exe is None:
        log.error("v4l2_controls %s не выставлены: нет v4l2-ctl (apt install v4l-utils)", controls)
        return False
    spec = ",".join(f"{k}={v}" for k, v in controls.items())
    try:
        proc = subprocess.run(
            [exe, "-d", _device_path(device), "-c", spec],
            check=False,
            capture_output=True,
            text=True,
            timeout=timeout_s,
        )
    except (subprocess.TimeoutExpired, OSError) as e:
        log.error("v4l2-ctl -c %s не отработал: %s", spec, e)
        return False
    if proc.returncode != 0:
        log.error("v4l2-ctl -c %s: код %d, %s", spec, proc.returncode, proc.stderr.strip())
        return False
    log.info("v4l2_controls выставлены: %s", spec)
    return True


class CameraSource:
    """USB-камера через OpenCV; поток захвата держит последний кадр и переоткрывает камеру."""

    kind = "camera"

    def __init__(self, cfg: CameraConfig) -> None:
        self._cfg = cfg
        self._cap: cv2.VideoCapture | None = None
        self._lock = threading.Condition()
        self._latest: Frame | None = None
        self._returned_idx = 0
        self._idx = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._reopens = 0
        self._error: str | None = None
        self.controls_applied: bool | None = None
        self.controls_failures = 0
        self.actual: dict[str, object] = {}

    @property
    def finished(self) -> bool:
        return self._stop.is_set()

    @property
    def captured(self) -> int:
        return self._idx

    @property
    def reopens(self) -> int:
        return self._reopens

    @property
    def error(self) -> str | None:
        return self._error

    def _open(self) -> cv2.VideoCapture:
        c = self._cfg
        if sys.platform.startswith("linux"):
            cap = cv2.VideoCapture(_device_path(c.device), cv2.CAP_V4L2)
        else:
            idx = _device_index(c.device)  # ноутбук: индекс веб-камеры
            cap = cv2.VideoCapture(idx if idx is not None else str(c.device))
        # Порядок важен: сначала FOURCC, потом размер — иначе DV20 договаривается на YUYV.
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*c.fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, c.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c.height)
        cap.set(cv2.CAP_PROP_FPS, c.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            cap.release()
            raise OSError(f"камера {c.device!r} не открылась")
        try:
            self._check_format(cap)
            self.controls_applied = apply_v4l2_controls(
                c.device, c.v4l2_controls, c.v4l2_ctl_timeout_s
            )
            if not self.controls_applied:
                self.controls_failures += 1
        except BaseException:
            cap.release()  # камера монопольная: не держать её открытой при ошибке
            raise
        return cap

    def _check_format(self, cap: cv2.VideoCapture) -> None:
        c = self._cfg
        fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
        self.actual = {
            "width": int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
            "height": int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
            "fps": cap.get(cv2.CAP_PROP_FPS),
            "fourcc": "".join(chr((fourcc >> (8 * i)) & 0xFF) for i in range(4)),
        }
        wanted = {"width": c.width, "height": c.height, "fourcc": c.fourcc}
        wrong = {k: self.actual[k] for k, v in wanted.items() if self.actual[k] != v}
        if not wrong:
            log.info("камера открыта: %s", self.actual)
        elif c.require_format:
            # YUYV у DV20 виснет, другое разрешение меняет px/мм — работать так нельзя.
            raise OSError(f"камера дала {wrong} вместо {wanted}")
        else:
            log.warning("камера дала %s вместо %s (require_format: false)", wrong, wanted)

    def start(self) -> None:
        self._cap = self._open()  # первая ошибка открытия — сразу наверх, без молчаливых повторов
        self._thread = threading.Thread(target=self._run, name="capture", daemon=True)
        self._thread.start()

    def _reopen(self) -> None:
        if self._cap is not None:
            self._cap.release()
            self._cap = None
        while not self._stop.is_set():
            if self._stop.wait(self._cfg.reopen_pause_s):
                return  # пока ждали — пришла остановка: камеру не открывать
            try:
                self._cap = self._open()
                self._reopens += 1
                log.warning("камера переоткрыта (раз %d)", self._reopens)
                return
            except (OSError, cv2.error) as e:
                log.warning("камера не открылась, повтор через %.1f с: %s", self._cfg.reopen_pause_s, e)

    def _run(self) -> None:
        try:
            self._capture_loop()
        except BaseException as e:
            # Не умирать молча: главный цикл видит error и завершает читалку с кодом 1.
            self._error = f"поток захвата упал: {e!r}"
            log.exception("поток захвата упал")
            with self._lock:
                self._lock.notify_all()

    def _capture_loop(self) -> None:
        while not self._stop.is_set():
            cap = self._cap
            ok, bgr = cap.read() if cap is not None else (False, None)
            if not ok or bgr is None:
                log.warning("кадр не прочитан — камера отвалилась? переоткрываю")
                self._reopen()
                continue
            t_unix, t_mono = time.time(), time.monotonic()
            with self._lock:
                self._idx += 1
                self._latest = Frame(t_unix, t_mono, self._idx, bgr)
                self._lock.notify_all()

    def next_frame(self, timeout_s: float) -> Frame | None:
        with self._lock:
            ok = self._lock.wait_for(
                lambda: self._stop.is_set()
                or self._error is not None
                or (self._latest is not None and self._latest.idx > self._returned_idx),
                timeout_s,
            )
            if not ok or self._latest is None or self._latest.idx <= self._returned_idx:
                return None
            self._returned_idx = self._latest.idx
            return self._latest

    def close(self) -> None:
        self._stop.set()
        with self._lock:
            self._lock.notify_all()
        if self._thread is not None:
            self._thread.join(self._cfg.close_timeout_s)
            if self._thread.is_alive():
                # Поток висит внутри cap.read(): release() из-под него может уронить OpenCV.
                log.error("поток захвата не остановился за %.0f с — камеру освободит выход процесса",
                          self._cfg.close_timeout_s)
                return
        if self._cap is not None:
            self._cap.release()


class VideoFileSource:
    """Видеофайл (например, с телефона): все кадры по порядку, без пропусков."""

    kind = "video"

    def __init__(self, path: Path) -> None:
        self._path = path
        self._cap: cv2.VideoCapture | None = None
        self._idx = 0
        self._done = False

    @property
    def finished(self) -> bool:
        return self._done

    @property
    def captured(self) -> int:
        return self._idx

    @property
    def reopens(self) -> int:
        return 0

    @property
    def error(self) -> str | None:
        return None

    def start(self) -> None:
        self._cap = cv2.VideoCapture(str(self._path))
        if not self._cap.isOpened():
            raise OSError(f"видео {self._path} не открылось")

    def next_frame(self, timeout_s: float) -> Frame | None:
        if self._done or self._cap is None:
            return None
        ok, bgr = self._cap.read()
        if not ok:
            self._done = True
            return None
        self._idx += 1
        return Frame(time.time(), time.monotonic(), self._idx, bgr)

    def close(self) -> None:
        if self._cap is not None:
            self._cap.release()


class ImageDirSource:
    """Картинки из папки (или один файл), по имени; битая картинка — ошибка, а не пропуск."""

    kind = "images"

    def __init__(self, path: Path) -> None:
        if path.is_dir():
            self._files = sorted(p for p in path.iterdir() if p.suffix.lower() in IMAGE_SUFFIXES)
        else:
            self._files = [path]
        self._idx = 0

    @property
    def finished(self) -> bool:
        return self._idx >= len(self._files)

    @property
    def captured(self) -> int:
        return self._idx

    @property
    def reopens(self) -> int:
        return 0

    @property
    def error(self) -> str | None:
        return None

    @property
    def files(self) -> list[Path]:
        return list(self._files)

    def start(self) -> None:
        if not self._files:
            raise OSError("в источнике нет картинок (.jpg/.jpeg/.png/.bmp)")

    def next_frame(self, timeout_s: float) -> Frame | None:
        if self.finished:
            return None
        path = self._files[self._idx]
        # imdecode вместо imread: imread на Windows не читает пути с кириллицей.
        data = np.fromfile(str(path), dtype=np.uint8)
        bgr = cv2.imdecode(data, cv2.IMREAD_COLOR)
        if bgr is None:
            raise OSError(f"картинка {path} не читается")
        self._idx += 1
        return Frame(time.time(), time.monotonic(), self._idx, bgr)

    def close(self) -> None:
        return None


STREAM_MAGIC = b"FRM1"
STREAM_HEADER = struct.Struct("<4sIIQd")
STREAM_MAX_BYTES = 64 * 1024 * 1024


def _parse_tcp_url(url: str) -> tuple[str, int]:
    """Разобрать `tcp://host:port` или `host:port` в `(host, port)`."""
    parsed = urlparse(url if "://" in url else f"tcp://{url}")
    if parsed.scheme != "tcp" or not parsed.hostname or not parsed.port:
        raise ValueError(f"неверный адрес потока {url!r}: ожидается tcp://host:port")
    return parsed.hostname, parsed.port


def _recv_exact(sock: socket.socket, n: int) -> bytes | None:
    buf = bytearray(n)
    view = memoryview(buf)
    got = 0
    while got < n:
        chunk = sock.recv_into(view[got:])
        if chunk == 0:
            return None
        got += chunk
    return bytes(buf)


class TcpStreamSource:
    """Поток сырых BGR-кадров по локальному TCP (например, от моста Gazebo).

    Формат пакета: `<4sIIQd` (`b"FRM1"`, width, height, nbytes, t_unix) + `nbytes` байт BGR.
    Политика latest-frame как у CameraSource: декодер всегда берёт свежий кадр без очереди.
    """

    kind = "stream"

    def __init__(self, url: str, reopen_pause_s: float = 0.5, close_timeout_s: float = 3.0) -> None:
        self._host, self._port = _parse_tcp_url(url)
        self._reopen_pause_s = reopen_pause_s
        self._close_timeout_s = close_timeout_s
        self._sock: socket.socket | None = None
        self._lock = threading.Condition()
        self._latest: Frame | None = None
        self._returned_idx = 0
        self._idx = 0
        self._reopens = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._error: str | None = None

    @property
    def finished(self) -> bool:
        return self._stop.is_set()

    @property
    def captured(self) -> int:
        return self._idx

    @property
    def reopens(self) -> int:
        return self._reopens

    @property
    def error(self) -> str | None:
        return self._error

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="tcp-stream", daemon=True)
        self._thread.start()

    def _connect(self) -> socket.socket | None:
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self._host, self._port), timeout=2.0)
                sock.settimeout(1.0)
                return sock
            except OSError:
                if self._stop.wait(self._reopen_pause_s):
                    return None
        return None

    def _run(self) -> None:
        first = True
        try:
            while not self._stop.is_set():
                sock = self._connect()
                if sock is None:
                    return
                if not first:
                    self._reopens += 1
                first = False
                self._sock = sock
                try:
                    self._read_loop(sock)
                finally:
                    self._sock = None
                    try:
                        sock.close()
                    except OSError:
                        pass
        except BaseException as e:
            self._error = f"поток кадров упал: {e!r}"
            log.exception("tcp-stream упал")
            with self._lock:
                self._lock.notify_all()

    def _read_loop(self, sock: socket.socket) -> None:
        while not self._stop.is_set():
            try:
                hdr = _recv_exact(sock, STREAM_HEADER.size)
            except TimeoutError:
                continue
            except OSError:
                return
            if hdr is None:
                return
            magic, width, height, nbytes, t_unix = STREAM_HEADER.unpack(hdr)
            expected = width * height * 3
            if magic != STREAM_MAGIC or expected == 0 or nbytes != expected or nbytes > STREAM_MAX_BYTES:
                log.warning("tcp-stream: битый заголовок (%r %dx%d %d)", magic, width, height, nbytes)
                return
            try:
                payload = _recv_exact(sock, nbytes)
            except (TimeoutError, OSError):
                return
            if payload is None:
                return
            bgr = np.frombuffer(payload, dtype=np.uint8).reshape((height, width, 3)).copy()
            now_unix = t_unix if t_unix > 0 else time.time()
            now_mono = time.monotonic()
            with self._lock:
                self._idx += 1
                self._latest = Frame(now_unix, now_mono, self._idx, bgr)
                self._lock.notify_all()

    def next_frame(self, timeout_s: float) -> Frame | None:
        with self._lock:
            ok = self._lock.wait_for(
                lambda: self._stop.is_set()
                or self._error is not None
                or (self._latest is not None and self._latest.idx > self._returned_idx),
                timeout_s,
            )
            if not ok or self._latest is None or self._latest.idx <= self._returned_idx:
                return None
            self._returned_idx = self._latest.idx
            return self._latest

    def close(self) -> None:
        self._stop.set()
        sock = self._sock
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        with self._lock:
            self._lock.notify_all()
        if self._thread is not None:
            self._thread.join(self._close_timeout_s)
