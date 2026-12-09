"""Журнал прохода: CSV чтений + кадры-доказательства.

CSV пишется только дописыванием, каждая строка — flush + fsync: обрыв питания на борту
теряет не больше строки, которая писалась в момент обрыва. Схема — COLUMNS, её читает
make_report.py (Э0.6); новые колонки добавлять только в хвост.

Строка появляется при первом чтении кода (с именем кадра-доказательства в `frame`; пусто, если
кадр не принят в очередь записи) и при повторных — не чаще `repeat_row_interval_s` на код
(`frame` пустой). `reads` — сколько кадров с этим кодом было с начала прохода, накопительно.
При штатном закрытии по каждому коду с незаписанными чтениями дописывается итоговая строка —
итог `reads` в последней строке кода; при обрыве питания теряются только чтения после неё.
"""

from __future__ import annotations

import csv
import logging
import os
import queue
import threading
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

from decode import Detection, upright, upright_points

log = logging.getLogger(__name__)

COLUMNS = (
    "time_utc",  # момент съёмки кадра, ISO 8601 UTC
    "value",
    "symbology",
    "alt_rel_m",  # высота от старта упражнения; пусто, пока нет полётника (Э2 — по t_unix)
    "bbox_px",  # x,y,w,h в исходном кадре камеры
    "frame",  # файл кадра-доказательства (только у первого чтения)
    "reads",
    "t_unix",  # момент съёмки, с: приход кадра − timing.cam_lag_s
    "orientation_deg",
    "valid",  # 1 — совпало с decode.value_pattern, 0 — чужой код
)


def iso_utc(t_unix: float) -> str:
    return datetime.fromtimestamp(t_unix, tz=timezone.utc).isoformat(timespec="milliseconds")


def bbox_of(det: Detection) -> tuple[int, int, int, int]:
    xs = [p[0] for p in det.polygon_px]
    ys = [p[1] for p in det.polygon_px]
    x0, y0 = int(min(xs)), int(min(ys))
    return x0, y0, int(max(xs)) - x0, int(max(ys)) - y0


@dataclass(frozen=True)
class EvidenceJob:
    path: Path
    bgr: np.ndarray
    detections: tuple[Detection, ...]


class EvidenceWriter:
    """Фоновая запись кадров-доказательств: развернуть верхом вверх, обвести коды, JPEG.

    Очередь ограничена: если диск или CPU не успевают, кадр не пишется, счётчик `dropped`
    растёт и это видно в логе и в perf-CSV, — главный цикл не ждёт диск.
    """

    def __init__(self, rotate_deg: int, jpeg_quality: int, max_queue: int) -> None:
        self._deg = rotate_deg
        self._quality = jpeg_quality
        self._q: queue.Queue[EvidenceJob | None] = queue.Queue(maxsize=max_queue)
        self.dropped = 0
        self.failed = 0
        self.written = 0
        self._thread = threading.Thread(target=self._run, name="evidence", daemon=True)
        self._thread.start()

    def submit(self, job: EvidenceJob) -> bool:
        try:
            self._q.put_nowait(job)
            return True
        except queue.Full:
            self.dropped += 1
            log.warning("кадр-доказательство %s не записан: очередь полна", job.path.name)
            return False

    def _render(self, job: EvidenceJob) -> np.ndarray:
        h, w = job.bgr.shape[:2]
        img = upright(job.bgr, self._deg)
        for det in job.detections:
            moved = upright_points(list(det.polygon_px), self._deg, w, h)
            pts = np.asarray(moved, dtype=np.int32)
            cv2.polylines(img, [pts], isClosed=True, color=(0, 200, 0), thickness=3)
            x, y = int(pts[:, 0].min()), int(pts[:, 1].min())
            cv2.putText(
                img,
                f"{det.value} {det.symbology}",
                (x, max(30, y - 10)),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.0,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )
        return img

    def _run(self) -> None:
        while True:
            job = self._q.get()
            if job is None:
                return
            try:
                img = self._render(job)
                # imencode + tofile вместо imwrite: imwrite на Windows не пишет кириллические пути.
                ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self._quality])
                if not ok:
                    raise OSError(f"cv2.imencode не сжал кадр для {job.path}")
                with open(job.path, "wb") as f:  # fsync: кадр не пустой после обрыва питания
                    f.write(buf.tobytes())
                    f.flush()
                    os.fsync(f.fileno())
                self.written += 1
            except Exception:
                self.failed += 1
                log.exception("кадр-доказательство %s не записан", job.path.name)

    def close(self, timeout_s: float) -> None:
        try:
            self._q.put(None, timeout=timeout_s)  # очередь полна и диск встал — не висеть вечно
        except queue.Full:
            log.error("очередь кадров-доказательств не освободилась за %.0f с", timeout_s)
            return
        self._thread.join(timeout_s)
        if self._thread.is_alive():
            log.error("запись кадров-доказательств не закончилась за %.0f с", timeout_s)


@dataclass
class _CodeState:
    reads: int
    rows_reads: int  # reads в последней записанной строке
    last_row_mono: float  # по монотонным часам: шаг NTP не подавляет и не множит повторы
    last_det: Detection
    last_t_unix: float


class ScanLog:
    """CSV прохода `scan_<stamp>.csv` и папка кадров `scan_<stamp>_frames/` рядом."""

    def __init__(
        self,
        log_dir: Path,
        stamp: str,
        repeat_row_interval_s: float,
        evidence: EvidenceWriter | None,
    ) -> None:
        log_dir.mkdir(parents=True, exist_ok=True)
        self.csv_path = log_dir / f"scan_{stamp}.csv"
        self.frames_dir = log_dir / f"scan_{stamp}_frames"
        self.frames_dir.mkdir()
        self._repeat_s = repeat_row_interval_s
        self._evidence = evidence
        self._codes: dict[tuple[str, str], _CodeState] = {}
        self.rows = 0
        # "x": файл прохода только новый. Совпадение имени (часы Pi без RTC откатились) —
        # ошибка, а не тихое дописывание в чужой проход; уникальный stamp выбирает main.
        self._f = self.csv_path.open("x", newline="", encoding="utf-8")
        self._w = csv.writer(self._f)
        self._write(COLUMNS)

    def _write(self, row: tuple[object, ...]) -> None:
        self._w.writerow(row)
        self._f.flush()
        os.fsync(self._f.fileno())

    def _row(self, det: Detection, t_unix: float, frame: str, reads: int) -> tuple[object, ...]:
        x, y, w, h = bbox_of(det)
        return (
            iso_utc(t_unix),
            det.value,
            det.symbology,
            "",
            f"{x},{y},{w},{h}",
            frame,
            reads,
            f"{t_unix:.3f}",
            f"{det.orientation_deg:.1f}",
            1 if det.valid else 0,
        )

    def record(
        self,
        t_unix: float,
        t_mono: float,
        frame_idx: int,
        bgr: np.ndarray,
        detections: tuple[Detection, ...],
    ) -> list[Detection]:
        """Учесть коды одного кадра. Возвращает коды, прочитанные в этом проходе впервые."""
        new: list[Detection] = []
        for det in detections:
            state = self._codes.get((det.value, det.symbology))
            if state is None:
                new.append(det)
                continue
            state.reads += 1
            state.last_det, state.last_t_unix = det, t_unix
            if t_mono - state.last_row_mono >= self._repeat_s:
                state.last_row_mono = t_mono
                state.rows_reads = state.reads
                self._write(self._row(det, t_unix, "", state.reads))
                self.rows += 1
        if new:
            frame_name = ""
            if self._evidence is not None:
                name = f"f{frame_idx:06d}_{_safe(new[0].value)}.jpg"
                if self._evidence.submit(EvidenceJob(self.frames_dir / name, bgr, tuple(new))):
                    frame_name = name
            for det in new:
                self._codes[(det.value, det.symbology)] = _CodeState(1, 1, t_mono, det, t_unix)
                self._write(self._row(det, t_unix, frame_name, 1))
                self.rows += 1
                log.info(
                    "новый код %s %s (valid=%d) кадр %d",
                    det.value,
                    det.symbology,
                    det.valid,
                    frame_idx,
                )
        return new

    def reads_of(self, value: str, symbology: str) -> int:
        state = self._codes.get((value, symbology))
        return 0 if state is None else state.reads

    def summary(self) -> dict[tuple[str, str], int]:
        return {k: s.reads for k, s in self._codes.items()}

    def close(self) -> None:
        try:
            for state in self._codes.values():
                if state.reads > state.rows_reads:
                    self._write(self._row(state.last_det, state.last_t_unix, "", state.reads))
                    state.rows_reads = state.reads
                    self.rows += 1
        finally:
            self._f.close()


def _safe(text: str) -> str:
    """Значение кода в имени файла: только буквы/цифры, не длиннее 24 символов."""
    cleaned = "".join(ch if ch.isalnum() else "_" for ch in text)
    return cleaned[:24] or "code"
