#!/usr/bin/env python3
"""Модель прохода вдоль колонки (Э0.5/Э2 без железа): синтетическое видео DV20 → читалка → задержки.

Колонка — 16 листков стеллажа из make_sheets.py (4 полки × 2 позиции × QR 120 мм + Code128 1.5 мм)
на своих высотах. Камера DV20 (1080p, 52°, вверх ногами) смотрит на колонку в упор с дистанции
distance_m и едет вверх со скоростью speed_mps. Кадр: вырез стены → смаз за выдержку
(скорость × выдержка) → оптика → поворот 180° → MJPG q80 (одно сжатие, как у камеры: кадры
пишутся в видео, и модель декодирует то, что из него прочитано). Pi декодирует не каждый кадр
камеры, а последний пришедший — модель: каждый stride-й, stride = round(30 / decode_fps).

Для каждого кода: когда он появился в кадре (вошла хоть часть символа — строже, чем «целиком»:
Code128 читается и по полосе через все штрихи) и когда попал в CSV: момент съёмки первого
прочитанного кадра + скрытая задержка DV20 (timing.cam_lag_s) + время декода одного кадра
(1 / фактическая частота декода). Критерий PLAN_E0_3.md: «в CSV ≤3 с после появления в кадре».
Те же кадры — видеофайлом через barcode_reader.py (расхождение с моделью — ошибка) и отчётом
make_report.py.

Не моделируется (меряет стенд Э0.4/Э0.5): вибрация, перспектива и наклон, свет и блики,
rolling shutter, автоэкспозиция DV20, настоящая скорость декода на A55 (задаётся decode_fps).

Запуск на ноутбуке:
  py -3 real/onboard/tests/pass_model.py --out <папка>                 один проход (параметры ниже)
  py -3 real/onboard/tests/pass_model.py --out <папка> --matrix        сетка MATRIX → сводка .md
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import math
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from datetime import datetime
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np
import zxingcpp

HERE = Path(__file__).resolve().parent
ONBOARD = HERE.parent
for _p in (ONBOARD, HERE):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from barcode_reader import main as reader_main  # noqa: E402
from decode import Decoder  # noqa: E402
from reader_config import load_config  # noqa: E402
from synth import (  # noqa: E402
    CANVAS_GRAY,
    FRAME_H,
    FRAME_W,
    HFOV_DEG,
    RENDER_PX_PER_MM,
    SheetCode,
    _render_page,
    build_sheets,
    camera_px_per_mm,
    motion_blur,
)

CAM_FPS = 30.0
LATENCY_LIMIT_S = 3.0  # PLAN_E0_3.md, «Готово, когда»
SHEET_W_MM = 210.0  # листок — страница A4 целиком (с подписью и метками реза)
SHEET_GAP_MM = 20.0
WALL_SIDE_MM = 300.0  # серое поле стены слева и справа от листков
MARGIN_M = 0.1  # проход начинается и кончается, когда крайний код на столько за кадром
PASS_PAD_M = 0.2  # запас стены выше и ниже прохода (кадр не выходит за стену)
OPTICS_BLUR_PX = 0.8
JPEG_QUALITY = 80
REPORT = ONBOARD.parent / "report" / "make_report.py"
READER_CFG = load_config(ONBOARD / "barcode_reader.yaml")
# Сетка --matrix: дистанция по плану 1.5 м (и 1.0 для сравнения), скорость набора 0.2–0.3 м/с,
# выдержка DV20 неизвестна: 1/500 — солнце, 1/100 — пасмурно; декод: все кадры / 5 к/с на Pi.
MATRIX = {
    "distance_m": (1.0, 1.5),
    "speed_mps": (0.2, 0.3),
    "exposure_s": (1 / 500, 1 / 100),
    "decode_fps": (30.0, 5.0),
}

Key = tuple[str, str]  # (значение, тип)


@dataclass(frozen=True)
class PassParams:
    distance_m: float = 1.5
    speed_mps: float = 0.3
    exposure_s: float = 1 / 500
    decode_fps: float = 5.0

    @property
    def stride(self) -> int:
        return max(1, round(CAM_FPS / self.decode_fps))

    @property
    def fps_eff(self) -> float:
        """Частота декода, которую модель даёт на деле (шаг по кадрам камеры целый)."""
        return CAM_FPS / self.stride

    def blur_px(self) -> int:
        """Смаз, который реально ложится на кадр (motion_blur берёт целые px; ≤1 — без смаза)."""
        b = round(self.speed_mps * self.exposure_s * 1000 * camera_px_per_mm(self.distance_m))
        return b if b > 1 else 0

    def label(self) -> str:
        return (
            f"{self.distance_m:g} м, {self.speed_mps:g} м/с, 1/{round(1 / self.exposure_s)} с, "
            f"декод {self.fps_eff:.3g} к/с"
        )


@dataclass(frozen=True)
class Placed:
    """Код на стене: значение, тип, полка и рамка символа в пикселях стены."""

    value: str
    symbology: str
    shelf: int
    height_m: float
    box: tuple[float, float, float, float]  # x0, y0, x1, y1

    @property
    def key(self) -> Key:
        return self.value, self.symbology


@dataclass(frozen=True)
class CodeResult:
    placed: Placed
    visible_t: float | None  # с от начала прохода: в кадр вошла хоть часть символа
    csv_t: float | None  # с от начала прохода: код попал в CSV

    @property
    def latency_s(self) -> float | None:
        if self.visible_t is None or self.csv_t is None:
            return None
        return self.csv_t - self.visible_t


@dataclass(frozen=True)
class PassResult:
    params: PassParams
    codes: tuple[CodeResult, ...]
    foreign: frozenset[Key]  # прочитано, но такого кода на стене нет (ложные чтения)
    decoded_frames: int
    report_md: Path

    @property
    def found(self) -> int:
        return sum(c.csv_t is not None for c in self.codes)

    @property
    def late(self) -> list[CodeResult]:
        return [c for c in self.codes if c.latency_s is not None and c.latency_s > LATENCY_LIMIT_S]


@lru_cache(maxsize=64)
def _symbol_box_mm(pdf: Path, page: int, symbol_h_mm: float) -> tuple[float, float, float, float]:
    """Где на странице сам символ, мм от левого верхнего угла (ищем zxing по рендеру)."""
    img = _render_page(pdf, page)
    fmt = zxingcpp.BarcodeFormat
    found = zxingcpp.read_barcodes(img, formats=[fmt.QRCode, fmt.Code128])
    if len(found) != 1:
        raise RuntimeError(f"{pdf.name} стр. {page}: zxing нашёл {len(found)} кодов, ждём 1")
    p = found[0].position
    xs = [c.x for c in (p.top_left, p.top_right, p.bottom_right, p.bottom_left)]
    ys = [c.y for c in (p.top_left, p.top_right, p.bottom_right, p.bottom_left)]
    h_px = symbol_h_mm * RENDER_PX_PER_MM
    if max(ys) - min(ys) < 0.5 * h_px:
        # Если zxing вернул только линию сканирования — высота штрихов из листа, вокруг неё.
        mid = (max(ys) + min(ys)) / 2
        ys = [mid - h_px / 2, mid + h_px / 2]
    x0, y0, x1, y1 = (v / RENDER_PX_PER_MM for v in (min(xs), min(ys), max(xs), max(ys)))
    return x0, y0, x1, y1


def view_mm(distance_m: float) -> tuple[float, float]:
    w = 2 * distance_m * 1000 * math.tan(math.radians(HFOV_DEG / 2))
    return w, w * FRAME_H / FRAME_W


@lru_cache(maxsize=4)
def _shelf_sheets(sheets_dir: Path) -> tuple[tuple[SheetCode, ...], dict[Key, dict[str, str]]]:
    """Листки стеллажа (make_sheets.py, один раз на папку) и их строки expected_codes.csv."""
    codes = build_sheets(sheets_dir)
    with (sheets_dir / "expected_codes.csv").open(encoding="utf-8") as f:
        meta = {(r["value"], r["symbology"]): r for r in csv.DictReader(f) if r["purpose"] == "shelf"}
    return tuple(c for c in codes if (c.value, c.symbology) in meta), meta


class Wall:
    """Колонка листков в масштабе камеры на дистанции distance_m; z — высота, м."""

    def __init__(self, sheets_dir: Path, distance_m: float) -> None:
        self.k = camera_px_per_mm(distance_m)  # px стены на мм
        _, view_h = view_mm(distance_m)
        shelf, meta = _shelf_sheets(sheets_dir)
        heights = [float(meta[(c.value, c.symbology)]["shelf_height_m"]) for c in shelf]
        self.z_lo = min(heights) - view_h / 2000 - MARGIN_M - PASS_PAD_M
        self.z_hi = max(heights) + view_h / 2000 + MARGIN_M + PASS_PAD_M
        self.slots = 2 * max(int(meta[(c.value, c.symbology)]["position"]) for c in shelf)
        width_mm = self.slots * SHEET_W_MM + (self.slots - 1) * SHEET_GAP_MM + 2 * WALL_SIDE_MM
        self.width = round(width_mm * self.k)
        self.height = round((self.z_hi - self.z_lo) * 1000 * self.k)
        self.img = np.full((self.height, self.width), CANVAS_GRAY, np.uint8)
        taken = np.zeros_like(self.img, dtype=bool)
        placed: list[Placed] = []
        for c, h in zip(shelf, heights, strict=True):
            r = meta[(c.value, c.symbology)]
            slot = (int(r["position"]) - 1) * 2 + (0 if c.symbology == "QR" else 1)
            placed.append(self._paste(c, r, h, slot, taken))
        self.placed = tuple(placed)

    def _paste(
        self, code: SheetCode, row: dict[str, str], height_m: float, slot: int, taken: np.ndarray
    ) -> Placed:
        page = _render_page(code.pdf, code.page)
        s = self.k / RENDER_PX_PER_MM
        size = (round(page.shape[1] * s), round(page.shape[0] * s))
        small = cv2.resize(page, size, interpolation=cv2.INTER_AREA)
        sx0, sy0, sx1, sy1 = _symbol_box_mm(code.pdf, code.page, float(row["symbol_h_mm"]))
        # Центр символа — на высоте полки, листки в ряд по центру стены.
        left_mm = (slot - (self.slots - 1) / 2) * (SHEET_W_MM + SHEET_GAP_MM) - (sx0 + sx1) / 2
        x0 = round(self.width / 2 + left_mm * self.k)
        y0 = round(self.row(height_m) - (sy0 + sy1) / 2 * self.k)
        h, w = small.shape
        if x0 < 0 or y0 < 0 or x0 + w > self.width or y0 + h > self.height:
            raise RuntimeError(f"листок {code.value} {code.symbology} не влезает в стену")
        if taken[y0 : y0 + h, x0 : x0 + w].any():
            raise RuntimeError(f"листок {code.value} {code.symbology} налезает на соседний")
        taken[y0 : y0 + h, x0 : x0 + w] = True
        self.img[y0 : y0 + h, x0 : x0 + w] = small
        box = (x0 + sx0 * self.k, y0 + sy0 * self.k, x0 + sx1 * self.k, y0 + sy1 * self.k)
        return Placed(code.value, code.symbology, int(row["shelf"]), height_m, box)

    def row(self, z_m: float) -> float:
        return (self.z_hi - z_m) * 1000 * self.k

    def crop_origin(self, z_cam: float) -> tuple[float, float]:
        return self.width / 2 - FRAME_W / 2, self.row(z_cam) - FRAME_H / 2

    def in_view(self, p: Placed, z_cam: float) -> bool:
        """Хоть часть символа в кадре."""
        ox, oy = self.crop_origin(z_cam)
        x0, y0, x1, y1 = p.box
        return x1 > ox and x0 < ox + FRAME_W and y1 > oy and y0 < oy + FRAME_H

    def frame(self, z_cam: float, blur_px: int) -> np.ndarray:
        """Кадр DV20 (BGR, вверх ногами) с камеры на высоте z_cam — до сжатия MJPG."""
        ox, oy = self.crop_origin(z_cam)
        m = np.float32([[1, 0, -ox], [0, 1, -oy]])
        gray = cv2.warpAffine(
            self.img, m, (FRAME_W, FRAME_H), flags=cv2.INTER_LINEAR, borderValue=CANVAS_GRAY
        )
        gray = motion_blur(gray, blur_px)
        gray = cv2.GaussianBlur(gray, (0, 0), OPTICS_BLUR_PX)
        return cv2.cvtColor(cv2.rotate(gray, cv2.ROTATE_180), cv2.COLOR_GRAY2BGR)


def run_pass(params: PassParams, out_dir: Path, sheets_dir: Path) -> PassResult:
    """Один проход; sheets_dir — папка для листов make_sheets.py (там же expected_codes.csv)."""
    wall = Wall(sheets_dir, params.distance_m)
    z0 = wall.z_lo + PASS_PAD_M
    duration = (wall.z_hi - wall.z_lo - 2 * PASS_PAD_M) / params.speed_mps
    n_cam = int(duration * CAM_FPS) + 1
    visible: dict[Placed, float] = {}
    for i in range(n_cam):
        for p in wall.placed:
            if p not in visible and wall.in_view(p, z0 + params.speed_mps * i / CAM_FPS):
                visible[p] = i / CAM_FPS
    # В CSV код попадает через скрытую задержку DV20 и декод одного кадра после съёмки.
    to_csv_s = READER_CFG.timing.cam_lag_s + 1 / params.fps_eff
    out_dir.mkdir(parents=True, exist_ok=False)
    video = out_dir / "pass.avi"
    times = _write_video(video, wall, params, z0, n_cam)
    decoded, shot = _decode_video(video, times)
    logs = out_dir / "logs"
    reader_found, reader_frames = _reader_pass(video, logs)
    if reader_found != set(shot) or reader_frames != decoded:
        raise RuntimeError(
            f"читалка по видео разошлась с моделью: коды {sorted(reader_found ^ set(shot))}, "
            f"кадры {reader_frames} против {decoded} — журнал в {logs}"
        )
    on_wall = {p.key for p in wall.placed}
    codes = tuple(
        CodeResult(p, visible.get(p), shot[p.key] + to_csv_s if p.key in shot else None)
        for p in sorted(wall.placed, key=lambda p: (p.shelf, p.value, p.symbology))
    )
    report = _report(logs, sheets_dir / "expected_codes.csv")
    return PassResult(params, codes, frozenset(set(shot) - on_wall), decoded, report)


def _write_video(video: Path, wall: Wall, params: PassParams, z0: float, n_cam: int) -> list[float]:
    """Кадры, которые дойдут до декода, — в MJPG q80; возвращает моменты их съёмки, с."""
    fourcc = cv2.VideoWriter_fourcc(*"MJPG")
    writer = cv2.VideoWriter(str(video), fourcc, params.fps_eff, (FRAME_W, FRAME_H))
    if not writer.isOpened():
        raise RuntimeError(f"VideoWriter не открыл {video}")
    writer.set(cv2.VIDEOWRITER_PROP_QUALITY, JPEG_QUALITY)
    times: list[float] = []
    blur = params.blur_px()
    for i in range(0, n_cam, params.stride):
        times.append(i / CAM_FPS)
        writer.write(wall.frame(z0 + params.speed_mps * times[-1], blur))
    writer.release()
    return times


def _decode_video(video: Path, times: list[float]) -> tuple[int, dict[Key, float]]:
    """Декодер читалки по кадрам из видеофайла: (кадров, {код: момент съёмки первого чтения})."""
    decoder = Decoder(READER_CFG.decode)
    shot: dict[Key, float] = {}
    cap = cv2.VideoCapture(str(video))
    if not cap.isOpened():
        raise RuntimeError(f"видео {video} не открылось")
    n = 0
    try:
        while True:
            ok, bgr = cap.read()
            if not ok:
                break
            if n >= len(times):
                raise RuntimeError(f"в {video} кадров больше, чем записано ({len(times)})")
            for d in decoder.decode(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)).detections:
                shot.setdefault((d.value, d.symbology), times[n])
            n += 1
    finally:
        cap.release()
    if n != len(times):
        raise RuntimeError(f"из {video} прочитано {n} кадров, записано {len(times)}")
    return n, shot


def _one(where: Path, pattern: str) -> Path:
    found = sorted(where.glob(pattern))
    if len(found) != 1:
        raise RuntimeError(f"{where}/{pattern}: найдено {len(found)}, ждём 1")
    return found[0]


def _reader_pass(video: Path, logs: Path) -> tuple[set[Key], int]:
    code = reader_main(["--source", "video", "--input", str(video), "--log-dir", str(logs)])
    if code != 0:
        raise RuntimeError(f"barcode_reader.py по видео завершился с кодом {code}, журнал в {logs}")
    with _one(logs, "scan_*[0-9].csv").open(encoding="utf-8", newline="") as f:
        found = {(r["value"], r["symbology"]) for r in csv.DictReader(f)}
    meta = json.loads(_one(logs, "scan_*_meta.json").read_text(encoding="utf-8"))
    return found, int(meta["frames_decoded"])


def _report(logs: Path, expected_csv: Path) -> Path:
    scan = _one(logs, "scan_*[0-9].csv")
    proc = subprocess.run(
        [sys.executable, str(REPORT), str(scan), "--expected", str(expected_csv), "--purpose", "shelf"],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(f"make_report.py упал:\n{proc.stderr}")
    return _one(logs, "inventory_*.md")


def _fmt(v: float | None) -> str:
    return "—" if v is None else f"{v:.1f}"


def pass_markdown(r: PassResult) -> str:
    lines = [
        f"### {r.params.label()}",
        "",
        f"Найдено {r.found} из {len(r.codes)}; кадров на декод {r.decoded_frames}; "
        f"в CSV позже {LATENCY_LIMIT_S:g} с: {len(r.late)}; ложных чтений: {len(r.foreign)}"
        + (f" ({', '.join(f'{v}/{s}' for v, s in sorted(r.foreign))})" if r.foreign else "")
        + ". barcode_reader.py по тому же видео прочёл ровно то же.",
        "",
        "| Полка | Код | Тип | Появился, с | В CSV, с | Задержка, с |",
        "| ---: | --- | --- | ---: | ---: | ---: |",
    ]
    for c in r.codes:
        p = c.placed
        cells = (p.shelf, p.value, p.symbology, _fmt(c.visible_t), _fmt(c.csv_t), _fmt(c.latency_s))
        lines.append("| " + " | ".join(str(x) for x in cells) + " |")
    return "\n".join(lines) + "\n"


def summary_markdown(results: list[PassResult]) -> str:
    lines = [
        "# Модель прохода вдоль колонки",
        "",
        f"Сгенерировано `real/onboard/tests/pass_model.py` {datetime.now():%Y-%m-%d %H:%M}. Синтетика:",
        "вибрация, перспектива, свет, автоэкспозиция и настоящая скорость декода на A55 не",
        "моделируются. Задержка — от момента, когда в кадр вошла хоть часть символа, до строки",
        f"в CSV (съёмка + {READER_CFG.timing.cam_lag_s:g} с задержки DV20 + декод кадра); критерий",
        f"≤{LATENCY_LIMIT_S:g} с. Выдержка DV20 не замерена — оценки (солнце / пасмурно).",
        "",
        "| Дистанция, м | Скорость, м/с | Выдержка | Декод, к/с | Смаз, px | QR | Code128 | Всего "
        "| Задержка макс, с | >3 с | Ложных |",
        "| ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for r in results:
        qr = [c for c in r.codes if c.placed.symbology == "QR"]
        c128 = [c for c in r.codes if c.placed.symbology == "Code128"]
        lat = [c.latency_s for c in r.codes if c.latency_s is not None]
        cells = (
            f"{r.params.distance_m:g}",
            f"{r.params.speed_mps:g}",
            f"1/{round(1 / r.params.exposure_s)}",
            f"{r.params.fps_eff:.3g}",
            r.params.blur_px(),
            f"{sum(c.csv_t is not None for c in qr)}/{len(qr)}",
            f"{sum(c.csv_t is not None for c in c128)}/{len(c128)}",
            f"{r.found}/{len(r.codes)}",
            _fmt(max(lat) if lat else None),
            len(r.late),
            len(r.foreign),
        )
        lines.append("| " + " | ".join(str(x) for x in cells) + " |")
    lines += ["", "## Проходы по кодам", ""]
    lines += [pass_markdown(r) for r in results]
    return "\n".join(lines)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", type=Path, required=True, help="папка результатов (видео, CSV, отчёты)")
    ap.add_argument(
        "--matrix", action="store_true", help="сетка MATRIX вместо одного прохода (параметры ниже не берутся)"
    )
    d = PassParams()
    ap.add_argument("--distance-m", type=float, default=d.distance_m)
    ap.add_argument("--speed-mps", type=float, default=d.speed_mps)
    ap.add_argument("--exposure-s", type=float, default=d.exposure_s)
    ap.add_argument("--decode-fps", type=float, default=d.decode_fps, help=f"≤ {CAM_FPS:g} (частота камеры)")
    args = ap.parse_args(argv)
    if min(args.distance_m, args.speed_mps, args.exposure_s, args.decode_fps) <= 0:
        ap.error("параметры прохода должны быть > 0")
    if args.decode_fps > CAM_FPS:
        ap.error(f"--decode-fps не больше частоты камеры {CAM_FPS:g}")
    return args


def main(argv: list[str] | None = None) -> int:
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    args = parse_args(argv)
    if args.matrix:
        combos = itertools.product(*MATRIX.values())
        grid = [PassParams(**dict(zip(MATRIX, vals, strict=True))) for vals in combos]
    else:
        grid = [PassParams(args.distance_m, args.speed_mps, args.exposure_s, args.decode_fps)]
    out = args.out / f"pass_model_{datetime.now():%Y%m%d_%H%M%S}"
    out.mkdir(parents=True, exist_ok=False)
    results: list[PassResult] = []
    with tempfile.TemporaryDirectory(prefix="sheets_") as tmp:
        for i, params in enumerate(grid, start=1):
            print(f"[{i}/{len(grid)}] {params.label()}", flush=True)
            results.append(run_pass(params, out / f"run_{i:02d}", Path(tmp)))
    summary = out / "summary.md"
    summary.write_text(summary_markdown(results), encoding="utf-8")
    print(f"сводка: {summary}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
