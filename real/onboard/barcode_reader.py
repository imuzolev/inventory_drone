#!/usr/bin/env python3
"""Читалка штрихкодов Э0.3: камера/видео/картинки → zxing-cpp → CSV + кадры-доказательства.

Летать не умеет и с полётником не говорит — её можно гонять где угодно, хоть в руках.
План и замеры: real/onboard/PLAN_E0_3.md, трек: real/BARCODE_FIELD.md.

Запуск:
  на борту     python3 barcode_reader.py --config barcode_reader.yaml
  ноутбук      py -3 barcode_reader.py --source camera --device 0 --rotate-deg 0 --log-dir logs
  видео        py -3 barcode_reader.py --source video --input pass.mp4 --log-dir logs
  картинки     py -3 barcode_reader.py --source images --input frames/ --log-dir logs

В лог-папке: scan_<stamp>.csv, scan_<stamp>_frames/, scan_<stamp>_perf.csv,
scan_<stamp>_meta.json, scan_<stamp>.log. Код выхода 0 — штатно (конец файлов,
--duration-s, Ctrl+C/SIGTERM), 1 — ошибка (причина в .log и stderr).
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import platform
import signal
import sys
import threading
import time
from collections.abc import Callable
from dataclasses import asdict
from datetime import datetime, timezone
from importlib import metadata
from pathlib import Path
from typing import Any

import cv2

from decode import Decoder, Detection
from frame_source import (
    CameraSource,
    FrameSource,
    ImageDirSource,
    TcpStreamSource,
    VideoFileSource,
)
from perf import PerfMeter
from reader_config import (
    ConfigError,
    PauseMarkerConfig,
    ReaderConfig,
    load_config,
    with_overrides,
)
from scan_log import EvidenceWriter, ScanLog

HERE = Path(__file__).resolve().parent
log = logging.getLogger("barcode_reader")
FRAME_WAIT_S = 1.0  # сколько ждать кадр от камеры, прежде чем проверить флаг остановки
STALL_WARN_S = 5.0  # нет кадров дольше — предупреждение в лог; выход — camera.stall_fail_s


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--config", type=Path, default=HERE / "barcode_reader.yaml")
    ap.add_argument("--source", choices=("camera", "video", "images", "stream"), default="camera")
    ap.add_argument("--input", help="видеофайл, папка/файл картинок или tcp://host:port для stream")
    ap.add_argument("--log-dir", help="вместо log.dir из конфига")
    ap.add_argument(
        "--rotate-deg",
        type=int,
        choices=(0, 90, 180, 270),
        help="вместо rotate.deg (0 — веб-камера ноутбука)",
    )
    ap.add_argument("--device", help="вместо camera.device (число — индекс камеры)")
    ap.add_argument(
        "--pause-marker",
        help="путь к файлу-маркеру паузы для fpv_handoff.py --do shelf (или off для отключения)",
    )
    ap.add_argument("--duration-s", type=float, help="остановиться через столько секунд")
    args = ap.parse_args(argv)
    if args.source != "camera" and args.input is None:
        ap.error(f"--source {args.source} требует --input")
    if args.duration_s is not None and args.duration_s <= 0:
        ap.error("--duration-s должен быть > 0")
    return args


def _device_arg(raw: str | None) -> str | int | None:
    if raw is None:
        return None
    return int(raw) if raw.isdigit() else raw


def make_source(args: argparse.Namespace, cfg: ReaderConfig) -> FrameSource:
    if args.source == "camera":
        return CameraSource(cfg.camera)
    if args.source == "stream":
        return TcpStreamSource(
            str(args.input),
            reopen_pause_s=cfg.camera.reopen_pause_s,
            close_timeout_s=cfg.camera.close_timeout_s,
        )
    if args.source == "video":
        return VideoFileSource(Path(args.input))
    return ImageDirSource(Path(args.input))


def setup_logging(log_file: Path) -> list[logging.Handler]:
    fmt = logging.Formatter("%(asctime)s %(levelname)s %(name)s: %(message)s")
    root = logging.getLogger()
    root.setLevel(logging.INFO)
    handlers: list[logging.Handler] = [
        logging.StreamHandler(sys.stderr),
        logging.FileHandler(log_file, encoding="utf-8"),
    ]
    for handler in handlers:
        handler.setFormatter(fmt)
        root.addHandler(handler)
    return handlers


def teardown_logging(handlers: list[logging.Handler]) -> None:
    root = logging.getLogger()
    for handler in handlers:
        root.removeHandler(handler)
        handler.close()


def _versions() -> dict[str, str]:
    out = {"python": platform.python_version(), "opencv": cv2.__version__}
    for pkg in ("zxing-cpp", "numpy", "PyYAML"):
        try:
            out[pkg] = metadata.version(pkg)
        except metadata.PackageNotFoundError:
            out[pkg] = "?"
    return out


def unique_stamp(log_dir: Path, base: str) -> str:
    """Имя прохода, которого ещё нет в папке (у Pi нет RTC: после обрыва питания часы откатываются)."""
    stamp, n = base, 1
    while any(log_dir.glob(f"scan_{stamp}*")):
        n += 1
        stamp = f"{base}_{n}"
    return stamp


def write_json_atomic(path: Path, data: dict[str, Any]) -> None:
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
    os.replace(tmp, path)


class SourceFailed(RuntimeError):
    """Источник кадров сломался насовсем: читалка завершается с кодом 1."""


class PauseMarker:
    """Атомарный файл-маркер паузы для `fpv_handoff.py --do shelf`.

    Пока в кадре есть валидный код с числом чтений < confirm_reads, маркер обновляется
    атомарным os.replace (свежий mtime < shelf_pause_ttl). Когда все видимые коды
    подтверждены, кадр пуст или процесс завершается, маркер чисто удаляется.
    Ошибки ФС (например, отсутствие /dev/shm на Windows) не роняют основной цикл.
    """

    def __init__(self, cfg: PauseMarkerConfig, warn_interval_s: float = 30.0) -> None:
        self._enabled = cfg.enabled
        self._path = Path(cfg.path)
        self._confirm_reads = cfg.confirm_reads
        self._warn_interval_s = warn_interval_s
        self._last_warn_mono = -1e9
        self._active = False

    @property
    def active(self) -> bool:
        return self._active

    def _warn(self, action: str, err: OSError) -> None:
        now = time.monotonic()
        if now - self._last_warn_mono >= self._warn_interval_s:
            self._last_warn_mono = now
            log.warning("маркер паузы (%s %s): %s", action, self._path, err)

    def _write_atomic(self, content: str) -> bool:
        tmp = self._path.with_name(f".{self._path.name}.{os.getpid()}.tmp")
        try:
            with open(tmp, "w", encoding="utf-8") as f:
                f.write(content)
                f.flush()
            os.replace(tmp, self._path)
            return True
        except OSError as e:
            try:
                tmp.unlink()
            except OSError:
                pass
            self._warn("запись", e)
            return False

    def update(
        self,
        detections: tuple[Detection, ...],
        reads_of: Callable[[str, str], int],
    ) -> bool:
        if not self._enabled:
            return False
        need_pause = any(
            det.valid and reads_of(det.value, det.symbology) < self._confirm_reads
            for det in detections
        )
        if need_pause:
            if self._write_atomic("1\n"):
                self._active = True
            return self._active
        if self._active:
            self.clear()
        return False

    def clear(self) -> None:
        if not self._enabled:
            return
        try:
            self._path.unlink()
        except FileNotFoundError:
            pass
        except OSError as e:
            if not self._write_atomic("0\n"):
                self._warn("снятие", e)
        self._active = False


class Reader:
    """Главный цикл: кадр → декод → журнал → perf. Вся логика здесь, сигналы только ставят флаг."""

    def __init__(self, cfg: ReaderConfig, source: FrameSource, stamp: str, log_dir: Path) -> None:
        self.cfg = cfg
        self.source = source
        self.stop = threading.Event()
        self.evidence = EvidenceWriter(
            cfg.rotate.deg, cfg.log.evidence_jpeg_quality, cfg.log.evidence_queue
        )
        self.scan = ScanLog(log_dir, stamp, cfg.log.repeat_row_interval_s, self.evidence)
        self.perf = PerfMeter(log_dir / f"scan_{stamp}_perf.csv", cfg.perf.interval_s)
        self.decoder = Decoder(cfg.decode)
        self.pause_marker = PauseMarker(cfg.pause_marker)
        self.frames = 0
        # Поправка на скрытую задержку — только у живой камеры; у файлов времени съёмки нет.
        self._lag_s = cfg.timing.cam_lag_s if source.kind == "camera" else 0.0

    def _check_stall(self, last_frame_t: float, last_warn_t: float) -> float:
        """Нет кадра: ошибка источника или слишком долгое молчание камеры → SourceFailed."""
        if self.source.error is not None:
            raise SourceFailed(self.source.error)
        now = time.monotonic()
        silent_s = now - last_frame_t
        if self.source.kind in ("camera", "stream") and silent_s > self.cfg.camera.stall_fail_s:
            raise SourceFailed(f"нет кадров {silent_s:.0f} с (camera.stall_fail_s)")
        if silent_s > STALL_WARN_S and now - last_warn_t > STALL_WARN_S:
            log.warning("нет кадров %.0f с", silent_s)
            return now
        return last_warn_t

    def run(self, duration_s: float | None) -> str:
        t_end = None if duration_s is None else time.monotonic() + duration_s
        last_frame_t = last_warn_t = time.monotonic()
        while not self.stop.is_set():
            if t_end is not None and time.monotonic() >= t_end:
                return "duration"
            frame = self.source.next_frame(FRAME_WAIT_S)
            if frame is None:
                if self.source.finished and self.source.error is None:
                    return "end_of_input"
                last_warn_t = self._check_stall(last_frame_t, last_warn_t)
                self._tick()
                continue
            last_frame_t = time.monotonic()
            t_loop = time.perf_counter()
            gray = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2GRAY)
            res = self.decoder.decode(gray)
            self.scan.record(
                frame.t_unix - self._lag_s, frame.t_mono, frame.idx, frame.bgr, res.detections
            )
            self.pause_marker.update(res.detections, self.scan.reads_of)
            self.frames += 1
            self.perf.add(
                res.decode_ms,
                (time.perf_counter() - t_loop) * 1000.0,
                len(res.detections),
            )
            self._tick()
        return "signal"

    def _tick(self, force: bool = False) -> None:
        self.perf.tick(
            self.source.captured,
            self.evidence.dropped,
            self.evidence.failed,
            self.source.reopens,
            force,
        )

    def close(self) -> bool:
        """Закрыть всё; каждая часть отдельно, чтобы сбой одной не оставил другие открытыми."""
        ok = True
        steps = (
            ("маркер паузы", self.pause_marker.clear),
            ("perf: последняя строка", lambda: self._tick(force=True)),
            ("кадры-доказательства", lambda: self.evidence.close(self.cfg.log.close_timeout_s)),
            ("CSV прохода", self.scan.close),
            ("perf-CSV", self.perf.close),
        )
        for name, step in steps:
            try:
                step()
            except Exception:
                ok = False
                log.exception("не закрылось: %s", name)
        return ok


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        cfg = with_overrides(
            load_config(args.config),
            rotate_deg=args.rotate_deg,
            log_dir=args.log_dir,
            device=_device_arg(args.device),
            pause_marker=args.pause_marker,
        )
    except ConfigError as e:
        print(f"конфиг: {e}", file=sys.stderr)
        return 1

    log_dir = Path(cfg.log.dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    stamp = unique_stamp(log_dir, datetime.now().strftime("%Y%m%d_%H%M%S"))
    handlers = setup_logging(log_dir / f"scan_{stamp}.log")
    try:
        return _run(args, cfg, log_dir, stamp, argv)
    finally:
        teardown_logging(handlers)


def _run(
    args: argparse.Namespace,
    cfg: ReaderConfig,
    log_dir: Path,
    stamp: str,
    argv: list[str] | None,
) -> int:
    meta_path = log_dir / f"scan_{stamp}_meta.json"
    meta: dict[str, Any] = {
        "started_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "host": platform.node(),
        "argv": sys.argv if argv is None else argv,
        "source": args.source,
        "input": None if args.input is None else str(args.input),
        "config": asdict(cfg),
        "versions": _versions(),
    }
    write_json_atomic(meta_path, meta)

    source = make_source(args, cfg)
    reader: Reader | None = None
    exit_code, reason = 0, "?"
    old_handlers = {}
    try:
        source.start()
        reader = Reader(cfg, source, stamp, log_dir)
        stop = reader.stop

        def on_signal(signum: int, _frame: object) -> None:
            log.info("сигнал %d — останавливаюсь", signum)
            stop.set()

        for sig in (signal.SIGINT, signal.SIGTERM):
            old_handlers[sig] = signal.signal(sig, on_signal)
        log.info("старт: источник %s, журнал %s", args.source, reader.scan.csv_path)
        reason = reader.run(args.duration_s)
    except SourceFailed as e:
        log.error("источник кадров отказал: %s", e)
        exit_code, reason = 1, "source_failed"
    except Exception:
        log.exception("читалка упала")
        exit_code, reason = 1, "error"
    finally:
        try:
            exit_code = _shutdown(source, reader, meta, reason, exit_code, old_handlers)
        finally:
            meta.update(
                stopped_utc=datetime.now(timezone.utc).isoformat(timespec="seconds"),
                stop_reason=reason,
                exit_code=exit_code,
            )
            write_json_atomic(meta_path, meta)
    return exit_code


def _shutdown(
    source: FrameSource,
    reader: Reader | None,
    meta: dict[str, Any],
    reason: str,
    exit_code: int,
    old_handlers: dict[Any, Any],
) -> int:
    """Вернуть сигналы, закрыть источник и журнал, собрать итог в meta. Возвращает код выхода."""
    for sig, handler in old_handlers.items():
        signal.signal(sig, handler)
    try:
        source.close()
    except Exception:
        log.exception("источник кадров не закрылся")
        exit_code = 1
    if isinstance(source, CameraSource):
        meta.update(
            camera_actual=source.actual,  # после последнего переоткрытия
            v4l2_controls_applied=source.controls_applied,
            v4l2_controls_failures=source.controls_failures,
        )
    if reader is None:
        return exit_code
    if not reader.close():
        exit_code = 1
    summary = reader.scan.summary()
    meta.update(
        frames_decoded=reader.frames,
        frames_captured=source.captured,
        camera_reopens=source.reopens,
        csv_rows=reader.scan.rows,
        evidence_written=reader.evidence.written,
        evidence_dropped=reader.evidence.dropped,
        evidence_failed=reader.evidence.failed,
        codes={f"{v}/{s}": n for (v, s), n in sorted(summary.items())},
    )
    log.info(
        "стоп (%s): кадров %d, кодов %d: %s",
        reason,
        reader.frames,
        len(summary),
        ", ".join(f"{v} {s}×{n}" for (v, s), n in sorted(summary.items())) or "—",
    )
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
