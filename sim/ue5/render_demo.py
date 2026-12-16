"""Offline synchronized UE / SurveyLidar replay. The controller is never run here."""

import argparse
import csv
import json
import math
import subprocess
from functools import lru_cache
from pathlib import Path
from types import SimpleNamespace

import aisles_map as am
import cv2
import numpy as np
from aisles_scene import BASE, FLOOR, OBSTACLES
from demo_frames import detect, load_image
from PIL import Image, ImageDraw, ImageFont
from record_demo import CAMERAS, run

FPS = 30
FILES = [
    "01_inventory_four_cameras",
    "02_lidar_3d_mapping",
    "03_inventory_ue_lidar_combined",
    "04_obstacle_pallet",
    "05_obstacle_beam",
    "06_obstacle_transfer",
    "07_lidar_loss",
    "08_position_loss",
    "09_localization_ambiguous",
    "10_map_memory_relocalization",
    "11_highlights",
]
CASES = {
    "pallet": "Паллет в проходе",
    "beam": "Балка над дроном",
    "transfer": "Перекрытый переход",
    "sensor": "Потеря данных лидара",
    "position": "Потеря позиции",
    "ambiguous": "Неоднозначная локализация",
}
PHASE = {
    "start": "Подготовка",
    "takeoff": "Взлёт",
    "entry": "Переход к проходу",
    "scan": "Инвентаризация",
    "turn": "Разворот",
    "exit": "Выход из прохода",
    "transfer": "Переход между проходами",
    "descend": "Снижение для перехода",
    "return": "Возвращение на базу",
    "align": "Поиск посадочного маркера",
    "land": "Точная посадка",
    "brake": "Торможение",
    "hold": "Ожидание лидара",
}
BG = (24, 15, 8)
PANEL = (45, 30, 17)
WHITE = (250, 247, 237)
MUTED = (205, 183, 148)
CYAN = (228, 238, 55)
BLUE = (244, 178, 97)
GREEN = (142, 243, 67)
RED = (83, 82, 255)
ORANGE = (35, 147, 255)
YELLOW = (74, 220, 255)
OLD = (201, 135, 166)
AA = cv2.LINE_AA


@lru_cache(40)
def font(size, bold):
    return ImageFont.truetype(
        "C:/Windows/Fonts/segoeui" + ("b" if bold else "") + ".ttf", size
    )


@lru_cache(1500)
def glyph(s, size, bold):
    f = font(size, bold)
    mask = Image.new("L", (math.ceil(f.getlength(s)) + 5, int(size * 1.6)))
    ImageDraw.Draw(mask).text((1, 0), s, 255, font=f)
    return np.asarray(mask)


def label(im, x, y, s, size=22, color=WHITE, bold=False, plate=False):
    m = glyph(str(s), size, bold)
    h, w = m.shape
    x, y = int(x), int(y)
    if plate:
        x = max(6, min(x, im.shape[1] - w - 7))
        y = max(2, min(y, im.shape[0] - h - 2))
        cv2.rectangle(im, (x - 6, y - 2), (x + w + 5, y + h - 1), BG, -1)
    roi = im[y : y + h, x : x + w]
    if roi.shape[:2] != (h, w):
        raise ValueError((s, x, y, im.shape, w, h))
    # Composite a cached antialiased glyph without converting the video frame.
    for i, c in enumerate(color):
        roi[:, :, i] = cv2.add(
            cv2.multiply(roi[:, :, i], cv2.bitwise_not(m), scale=1 / 255),
            cv2.convertScaleAbs(m, alpha=c / 255),
        )


def nearest(stamps, t):
    j = int(np.searchsorted(stamps, t))
    if j == 0 or (j < len(stamps) and stamps[j] - t < t - stamps[j - 1]):
        return j
    return j - 1


def counts(reads):
    hits = set()
    out = []
    confirmed = set()
    for _, t, codes, *associations in reads:
        if associations:
            confirmed.update(associations[0])
            hits.update(codes)
            out.append((t, len(hits), len(confirmed)))
            continue
        hits.update(codes)
        out.append(
            (t, len(hits), sum(c.startswith("C") and "B" + c[1:] in hits for c in hits))
        )
    return out


class Replay:
    def __init__(self, folder):
        self.folder = folder

        def read(name):
            return json.loads((folder / (name + ".json")).read_text())

        self.report = r = read("report")
        self.case = r["scenario"]
        self.industrial = r.get("layout") == "industrial"
        if self.industrial:
            run.layout.industrial_layout()
        self.rows = r.get("requested", 5)
        self.total = r.get("expected_pairs", self.rows * 48)
        self.scans = read("scans")
        self.states = read("states")
        self.ts = np.array([s[0] for s in self.states])
        self.path = np.array([s[4:7] for s in self.states])
        self.commands = read("commands")
        self.ct = np.array([c[0] for c in self.commands])
        self.qr = counts(read("reads"))
        self.qt = np.array([h[0] for h in self.qr])
        with (folder / "track.csv").open() as f:
            self.track = list(csv.DictReader(f))
        self.tt = np.array([float(i["time"]) for i in self.track])
        self.times = (
            np.loadtxt(
                folder / "frames.csv", delimiter=",", skiprows=1, dtype=np.int64
            )[:, 1:]
            * 1e-9
        )
        self.ft = self.times.mean(axis=1)
        if np.any(np.diff(self.times, axis=0) <= 0):
            raise ValueError("Non-monotonic camera timestamps")
        self.start = max(self.ft[3], self.ts[0] - 0.10)
        self.end = self.ft[-1]
        self.stop = r.get(
            "blocked_time",
            next(
                (
                    float(i["time"])
                    for i in self.track
                    if i["phase"] in ("hold", "brake")
                ),
                self.ts[-1],
            ),
        )
        self.begin = (
            max(self.start, self.stop - 9) if self.case == "transfer" else self.start
        )
        self.duration = self.end - self.begin
        self.frames = round(self.duration * FPS)
        self.match_time = (
            self.ts[1] if r.get("match") and len(self.ts) > 1 else self.ts[0]
        )
        self.gaps = [float(i["gap"]) if i["gap"] else None for i in self.track]
        self.stats = {
            "fps": ((len(self.ft) - 1) / (self.times[-1] - self.times[0])).tolist(),
            "max_batch_skew_ms": float(np.ptp(self.times, axis=1).max() * 1000),
            "max_frame_gap_ms": float(np.diff(self.ft).max() * 1000),
            "first": self.begin,
            "last": self.end,
            "frames": self.frames,
            "batches": len(self.ft),
        }
        (folder / "timing.json").write_text(json.dumps(self.stats, indent=2))

    def at(self, t):
        i = max(0, int(np.searchsorted(self.ts, t, side="right")) - 1)
        s = self.states[i]
        phase, row, tier = s[1:4]
        j = int(np.searchsorted(self.tt, t, side="right")) - 1
        gap = self.gaps[j] if j >= 0 else None
        if j >= 0 and self.track[j]["phase"] == "hold" and phase != "brake":
            phase = "hold"
        pos = self.path[i]
        v = np.array(s[7:10])
        q = np.array(s[10:14])
        k = int(np.searchsorted(self.qt, t, side="right")) - 1
        qr, pairs = self.qr[k][1:] if k >= 0 else (0, 0)
        c = int(np.searchsorted(self.ct, t, side="right")) - 1
        cmd = np.array(self.commands[c][2:5]) if c >= 0 else np.zeros(3)
        # A blocking decision sends the brake command before the next state sample.
        if c >= 0 and self.commands[c][1] == "brake":
            phase = "brake"
        title = PHASE[phase]
        if phase == "turn" and v[2] < -0.25:
            title = "Подъём на следующий ярус"
        if phase == "transfer" and row == 1:
            title = "Переход к проходу"
        if self.report["result"] == "landed" and t >= self.ts[-1]:
            title = "Миссия завершена"
        if self.case == "ambiguous" and t >= self.ts[0]:
            title = "Взлёт запрещён"
        if phase == "brake" and np.linalg.norm(v) < 0.1:
            title = "Остановка"
        if t < self.ts[0]:
            title = "Подготовка"
        return SimpleNamespace(
            t=t,
            dt=max(0, t - self.ts[0]),
            seq=nearest(self.ft, t),
            i=i,
            phase=phase,
            row=row,
            tier=tier,
            pos=pos,
            v=v,
            q=q,
            cmd=cmd,
            title=title,
            qr=qr,
            pairs=pairs,
            gap=gap,
            height=FLOOR - pos[2],
            speed=np.linalg.norm(v),
            fault=t >= self.report.get("injected_time", math.inf),
        )

    def header(self, im, s):
        im[:78] = PANEL
        im[76:78] = CYAN
        time = f"{int(round(s.dt, 1) // 60):02}:{round(s.dt, 1) % 60:04.1f}"
        label(im, 25, 14, time, 30, CYAN, True)
        label(im, 174, 15, s.title, 27, WHITE, True)
        lidar = (
            "нет данных"
            if s.fault and self.case == "sensor"
            else ("ожидание" if s.phase == "hold" or s.t < self.ts[0] else "активен")
        )
        local = (
            "поиск"
            if s.t < self.match_time
            else (
                "отказ"
                if (s.fault and self.case == "position") or self.case == "ambiguous"
                else "позиция есть"
            )
        )
        items = [
            (590, "ПРОХОД", f"{s.row or '–'} / {self.rows}"),
            (700, "ЯРУС", f"{s.tier or '–'} / 4"),
            (800, "ВЫСОТА", f"{s.height:.2f} м"),
            (930, "СКОРОСТЬ", f"{s.speed:.2f} м/с"),
            (1080, "QR", f"{s.qr} / {self.total * 2}"),
            (1220, "ПАРЫ", f"{s.pairs} / {self.total}"),
            (1360, "МИН. ЗАЗОР", f"{s.gap:.2f} м" if s.gap is not None else "—"),
            (1500, "ЛИДАР", lidar),
            (1680, "ЛОКАЛИЗАЦИЯ", local),
        ]
        for x, key, val in items:
            label(im, x, 6, key, 16, MUTED, True)
            label(
                im,
                x,
                27,
                val,
                24,
                RED if val in ("отказ", "нет данных") else WHITE,
                True,
            )

    def tiles(self, s, corners):
        tiles = [load_image(self.folder, s.seq, i) for i in range(4)]
        for camera, im in enumerate(tiles[:2]):
            found = corners[camera]
            for code, pts in found.items():
                cv2.polylines(im, [np.array(pts, np.int32)], True, GREEN, 3, AA)
                x, y = np.min(pts, axis=0)
                label(im, x, y - 34, code, 21, GREEN, True, True)
            side = ("LR" if s.tier % 2 else "RL")[camera] if s.phase == "scan" else "–"
            label(
                im,
                18,
                8,
                ("ЛЕВАЯ", "ПРАВАЯ")[camera]
                + f"    /    СТОРОНА {side}    /    QR В КАДРЕ  {len(found)}",
                20,
                WHITE,
                True,
                True,
            )
        down = tiles[2]
        det = corners[2]
        cv2.drawMarker(down, (400, 225), CYAN, cv2.MARKER_CROSS, 44, 2, AA)
        desc = "Нижняя камера"
        if det:
            pts = np.array(det["corners_px"], np.int32)
            cv2.polylines(down, [pts], True, GREEN, 3, AA)
            u, v = map(int, det["center_px"])
            cv2.line(down, (400, 225), (u, v), YELLOW, 2, AA)
            desc = f"ArUco  {det['marker_id']}    /    Δx {u - 400:+d}   Δy {v - 225:+d} пкс"
        label(down, 14, 7, f"{desc}    /    {s.height:.2f} м", 18, WHITE, True, True)
        label(
            tiles[3],
            18,
            8,
            "ВНЕШНЯЯ    /    UE 5.2.1    •    SimpleFlight",
            20,
            WHITE,
            True,
            True,
        )
        return tiles


def quad(header, tiles):
    out = np.empty((1080, 1920, 3), np.uint8)
    cv2.rectangle(out, (0, 0), (1919, 1079), BG, -1)
    out[:78] = header
    for i, tile in enumerate(tiles):
        x = 76 + (i % 2) * 888
        y = 82 + (i // 2) * 499
        cv2.resize(
            tile,
            (880, 495),
            dst=out[y : y + 495, x : x + 880],
            interpolation=cv2.INTER_LINEAR,
        )
    return out


def blocked_points(points, p, v, cmd, pad=0):
    """Return only the hits intersecting the same swept cylinder as clearance()."""
    points = points[points[:, 2] < FLOOR - 0.14]
    d = points - p
    hit = np.zeros(len(d), bool)
    for vec in (v, cmd):
        path = vec * (am.DELAY + np.linalg.norm(vec) / (2 * am.BRAKE))
        t = np.clip((d @ path) / max(1e-8, path @ path), 0, 1)
        near = d - t[:, None] * path
        hit |= (np.linalg.norm(near[:, :2], axis=1) < am.RADIUS + pad + 0.10) & (
            abs(near[:, 2]) < am.VERTICAL + pad + 0.10
        )
    return points[hit]


def projector(centre, angle, dist):
    # NED world, camera looking forward and down. Perspective pinhole projection.
    c, s = math.cos(angle), math.sin(angle)
    right = np.array([c, s, 0])
    forward = np.array([s * 0.8, -c * 0.8, 0.6])
    down = np.cross(right, forward) * -1
    matrix = np.vstack(
        [right * 1430 + forward * 742, down * 1430 + forward * 566, forward]
    )
    t = matrix @ (forward * dist - centre)
    return np.column_stack((matrix, t)).astype(np.float32)


def project(points, m):
    points = np.asarray(points, np.float32).reshape(-1, 3)
    if not len(points):
        return np.empty((0, 2), np.int32)
    return (
        cv2.perspectiveTransform(points[:, None, :], m)[:, 0]
        .clip(-10000, 10000)
        .astype(np.int32)
    )


def cloud(im, points, m, color, size=1):
    if not len(points):
        return
    xy = project(points, m)
    x, y = xy.T
    valid = (x > 2) & (x < im.shape[1] - 3) & (y > 2) & (y < im.shape[0] - 3)
    x = x[valid]
    y = y[valid]
    im[y, x] = color
    if size > 1:
        im[y + 1, x] = im[y, x + 1] = im[y + 1, x + 1] = color
    if size > 2:
        im[y - 1, x] = im[y, x - 1] = im[y - 1, x - 1] = im[y - 1, x + 1] = im[
            y + 1, x - 1
        ] = color


def ring(p, r, z=0):
    a = np.linspace(0, math.tau, 33)
    return p + np.column_stack([np.cos(a) * r, np.sin(a) * r, np.full_like(a, z)])


class Mapping:
    def __init__(self, replay):
        self.r = replay
        self.n = 0
        self.points = np.empty((0, 3))
        self.old = np.empty((0, 3))
        self.alert = np.empty((0, 3))
        self.grid = am.Grid()
        self.accumulated = np.empty((0, 3), np.float32)
        self.seen = np.zeros(am.SHAPE, bool)
        if replay.report["source_map"]:
            self.grid = am.Grid.load(replay.folder.parent / "map.npz")
            self.old = (
                am.ORIGIN + (np.argwhere(self.grid.data == am.HIT) + 0.5) * am.CELL
            ).astype(np.float32)
        self.bg = np.empty((1080, 1920, 3), np.uint8)
        self.bg[:] = np.linspace([27, 15, 8], [41, 27, 13], 1080, dtype=np.uint8)[
            :, None, :
        ]
        self.last = -math.inf
        self.stats = (len(self.old), np.count_nonzero(self.grid.data == am.FREE))

    def advance(self, t):
        while self.n < len(self.r.scans):
            scan = self.r.scans[self.n]
            if scan["received"] > t:
                break
            pts = np.load(self.r.folder / "scans" / f"{self.n:05}.npy")
            self.points = pts
            self.last = scan["time"]
            self.n += 1
            if "integrated" in scan:
                origin = np.array(scan["origin"])
                if scan["integrated"] == "close":
                    pts = pts[np.linalg.norm(pts - origin, axis=1) < 3.5]
                self.grid.update(origin, pts)
                idx = am.indices(pts)
                ok = am.inside(idx)
                idx = idx[ok]
                fresh = ~self.seen[tuple(idx.T)]
                self.seen[tuple(idx.T)] = True
                # One measured return per new voxel. Never use final occupancy here.
                if fresh.any():
                    first = np.unique(
                        np.ravel_multi_index(idx[fresh].T, am.SHAPE), return_index=True
                    )[1]
                    self.accumulated = np.vstack(
                        [self.accumulated, pts[ok][fresh][first].astype(np.float32)]
                    )
                self.stats = tuple(
                    np.count_nonzero(self.grid.data == v) for v in (am.HIT, am.FREE)
                )

    def obstacle(self, s):
        r = self.r
        if not len(self.alert) and "blocked_time" in r.report and s.t >= r.stop:
            k = nearest(r.ts, r.stop)
            v = np.array(r.states[k][7:10])
            p = r.path[k]
            cmd = np.array(r.report["blocking_command"])
            self.alert = np.vstack(
                [
                    blocked_points(self.points, p, v, cmd),
                    blocked_points(self.grid.nearby(p), p, v, cmd, 0.13),
                ]
            )
            if len(self.alert):
                self.alert_time = s.t
        return self.alert

    def draw(self, s):
        self.advance(s.t)
        im = self.bg.copy()
        p = s.pos
        r = self.r
        centre = p.copy()
        centre[2] = 0.44 * p[2] - 0.84
        if r.case == "clean":
            dist = 10.6 + 1.6 * math.cos(s.dt * 0.082)
        else:
            dist = 7.1
        m = projector(centre, 0.68 + 0.23 * math.sin(s.dt * 0.13), dist)

        def line(pts, col, width=1, closed=False):
            cv2.polylines(im, [project(pts, m)], closed, col, width, AA)

        for x in range(-10, 6):
            line([[x, -35, FLOOR], [x, -4, FLOOR]], (63, 43, 24))
        for y in range(-35, -3):
            line([[-10, y, FLOOR], [5, y, FLOOR]], (63, 43, 24))
        pad = BASE[:2] + np.array([[-0.4, -0.4], [0.4, -0.4], [0.4, 0.4], [-0.4, 0.4]])
        polygon = project(np.column_stack([pad, np.full(4, FLOOR - 0.01)]), m)
        cv2.fillConvexPoly(im, polygon, (65, 123, 24), AA)
        cv2.polylines(im, [polygon], True, GREEN, 3, AA)
        cloud(im, self.old, m, OLD, 2)
        cloud(im, self.accumulated, m, BLUE, 2)
        if self.last > -math.inf and (r.case != "sensor" or s.t - self.last <= 0.30):
            cloud(im, self.points, m, CYAN, 3)
        if s.i >= 1:
            line(r.path[: s.i + 1 : 3], GREEN, 4)
        goal = r.states[s.i][-1]
        if goal and s.phase not in ("land", "align", "brake", "hold"):
            cv2.arrowedLine(im, *project([p, goal], m), YELLOW, 4, AA, tipLength=0.08)
        for z in (-am.VERTICAL, am.VERTICAL):
            line(ring(p, am.RADIUS, z), WHITE, 2)
        vec = max([s.v, s.cmd], key=np.linalg.norm)
        path = vec * (am.DELAY + np.linalg.norm(vec) / (2 * am.BRAKE))
        if np.linalg.norm(path) > 0.035:
            for z in (-am.VERTICAL - 0.1, am.VERTICAL + 0.1):
                a = ring(p, am.RADIUS + 0.1, z)
                line(a + path, ORANGE, 2)
                for k in range(0, 32, 8):
                    line([a[k], a[k] + path], ORANGE, 2)
        for k in range(0, 32, 8):
            v = ring(p, am.RADIUS)[k]
            line([v - [0, 0, am.VERTICAL], v + [0, 0, am.VERTICAL]], WHITE, 1)
        # Body axes and rotor planes follow the measured quaternion.
        arm_len = 0.0825 if getattr(r, "industrial", False) else 0.22
        for x in (-arm_len, arm_len):
            for y in (-arm_len, arm_len):
                arm = np.array([x, y, 0.0])
                line([p, am.transform([arm], p, s.q)[0]], WHITE, 2)
                line(
                    am.transform(
                        ring(arm, 0.071 if getattr(r, "industrial", False) else 0.115),
                        p,
                        s.q,
                    ),
                    CYAN if x > 0 else WHITE,
                    2,
                )
        cv2.arrowedLine(
            im,
            *project([p, am.transform([[0.5, 0, 0]], p, s.q)[0]], m),
            WHITE,
            4,
            AA,
            tipLength=0.4,
        )
        alert = self.obstacle(s)
        if len(alert):
            uv = project(alert, m)
            radius = 3 if len(uv) > 100 else 7
            for x, y in uv:
                cv2.circle(im, (x, y), radius, RED, -1, AA)
            x, y = uv.mean(axis=0).astype(int)
            cv2.circle(im, (x, y), 43, RED, 4, AA)
            label(im, x - 80, y - 92, "БЛОКИРОВКА", 25, RED, True, True)
        im[78:, 1490:] = PANEL
        label(im, 36, 101, "SurveyLidar    /    3D", 32, WHITE, True, True)
        label(
            im,
            36,
            164,
            f"Скан  {self.n}     •     {len(self.points):,} точек".replace(",", " "),
            23,
            CYAN,
            True,
            True,
        )
        label(im, 1518, 101, "КАРТА ЗАНЯТОСТИ", 28, WHITE, True)
        label(im, 1518, 148, f"Срез на высоте {s.height:.2f} м   /   15 см", 21, MUTED)
        i, j, k = am.indices(p)
        layer = self.grid.data[i - 30 : i + 30, j - 30 : j + 30, k].T
        colors = np.array([[24, 15, 8], [113, 77, 34], BLUE], np.uint8)
        im[203:563, 1525:1885] = cv2.resize(
            colors[layer], (360, 360), interpolation=cv2.INTER_NEAREST
        )
        cv2.circle(im, (1705, 383), 7, GREEN, -1, AA)
        if len(alert):
            for x, y, _ in am.indices(alert):
                cv2.circle(im, (1705 + 6 * (x - i), 383 + 6 * (y - j)), 5, RED, -1)
        entries = [("Занято", BLUE), ("Свободно", (128, 89, 42)), ("Неизвестно", BG)]
        for a, (name, color) in enumerate(entries):
            x = [1517, 1634, 1772][a]
            cv2.rectangle(im, (x, 592), (x + 15, 607), color, -1)
            label(im, x + 21, 586, name, 17)
        label(
            im,
            1520,
            630,
            f"{self.stats[0]} занятых   /   {self.stats[1]} свободных",
            20,
            MUTED,
        )
        im[683:685, 1520:1890] = MUTED
        for i, (name, col) in enumerate(
            [
                ("Текущий скан", CYAN),
                ("Накопленные точки", BLUE),
                ("Траектория и база", GREEN),
                ("Цель участка", YELLOW),
                ("Защитный габарит", WHITE),
                ("Зона торможения", ORANGE),
                ("Сохранённая карта", OLD) if len(self.old) else ("Блокировка", RED),
            ]
        ):
            y = 707 + i * 49
            cv2.line(im, (1524, y + 18), (1560, y + 18), col, 5, AA)
            label(im, 1575, y, name, 24, col, True)
        r.header(im, s)
        return im


def trial(r, s, mapping):
    """Split view and speed trace. Fixture geometry is for after-the-fact scoring only."""
    data = r.report
    im = np.empty((1080, 1920, 3), np.uint8)
    cv2.rectangle(im, (0, 0), (1919, 1079), BG, -1)
    r.header(im, s)
    label(im, 46, 99, CASES[r.case], 42, WHITE, True)
    label(im, 1030, 115, "СОХРАНЁННАЯ КАРТА", 22, OLD, True)
    label(im, 1340, 115, "НОВЫЙ СКАН", 22, CYAN, True)
    label(im, 1570, 115, "БЛОКИРОВКА", 22, RED, True)
    ext = load_image(r.folder, s.seq, 3)
    im[185:725, 0:960] = ext
    view = mapping.draw(s)
    im[185:725, 960:] = cv2.resize(view[205:1042, :1488], (960, 540))
    label(im, 26, 202, "UE 5.2.1    /    SimpleFlight", 23, WHITE, True, True)
    label(im, 986, 202, "SurveyLidar    /    3D", 23, WHITE, True, True)
    if r.case == "ambiguous":
        label(im, 52, 765, "Сопоставление стартового скана с картой", 32, WHITE, True)
        if s.t >= r.ts[0]:
            for i, (score, pt) in enumerate(data["matches"][:2]):
                y = 838 + i * 84
                label(im, 52, y, f"Место {i + 1}     {score:.1%}", 27, WHITE, True)
                cv2.rectangle(
                    im, (330, y + 5), (330 + int(600 * score), y + 34), CYAN, -1
                )
                label(im, 985, y, f"X  {pt[0]:.1f} м     Y  {pt[1]:.1f} м", 26)
            label(im, 1395, 840, "Отрыв менее 12 п. п.", 32, RED, True)
            label(im, 1395, 901, "Дрон остался на базе", 29)
            label(
                im,
                52,
                1004,
                "Для проверки в карту добавлена копия измеренного участка базы.",
                24,
                MUTED,
            )
        return im
    if r.case in OBSTACLES:
        desc = "Препятствие в UE" if s.fault else "Контроль пути"
        reading = f"{run.obstacle_gap(s.pos[None], r.case):.3f} м" if s.fault else "—"
        metric = "Зазор до объекта по геометрии UE"
    else:
        desc = (
            ("Скан заморожен" if r.case == "sensor" else "Координата недействительна")
            if s.fault
            else "Контроль данных"
        )
        reading = (
            f"{np.linalg.norm(s.pos - data['injected_at']):.3f} м" if s.fault else "—"
        )
        metric = "Смещение с момента отказа"
    if s.t >= r.stop:
        desc = "Торможение" if s.speed >= 0.1 else "Остановка"
        if r.case in OBSTACLES:
            desc = "Путь перекрыт   /   " + desc
    label(im, 45, 755, desc, 36, RED if s.fault else CYAN, True)
    label(im, 45, 845, metric, 25, MUTED)
    label(im, 45, 890, reading, 47, WHITE, True)
    if r.case in OBSTACLES and s.t >= r.stop:
        label(im, 45, 975, "Красным отмечены точки в зоне торможения", 23, RED)
    if r.case == "transfer":
        # Travel is sideways on this leg. Show the real left camera facing the obstruction.
        im[813:1020, 570:938] = cv2.resize(load_image(r.folder, s.seq, 0), (368, 207))
        label(im, 576, 821, "ЛЕВАЯ КАМЕРА", 16, WHITE, True, True)
    label(im, 965, 756, "Скорость, м/с", 27, WHITE, True)
    label(im, 1470, 758, f"{s.speed:.3f} м/с", 28, GREEN, True)
    x0 = 970

    def ix(t):
        return x0 + int(870 * (t - r.begin) / r.duration)

    for k in range(3):
        y = 1000 - 75 * k
        cv2.line(im, (x0, y), (1840, y), PANEL, 2)
        label(im, 1853, y - 17, f"{0.5 * k:.1f}", 19, MUTED)
    for stamp, col, name in [
        (data["injected_time"], ORANGE, "Событие"),
        (r.stop, RED, "Торможение"),
    ]:
        if r.begin <= stamp <= s.t:
            x = ix(stamp)
            cv2.line(im, (x, 823), (x, 1000), col, 2)
            label(im, x - 110 if col == ORANGE else x, 1010, name, 19, col, True)
    lo = np.searchsorted(r.ts, r.begin)
    part = r.states[lo : s.i + 1]
    if part:
        pts = [
            (ix(row[0]), 1000 - int(150 * np.linalg.norm(row[7:10]))) for row in part
        ]
        cv2.polylines(im, [np.array(pts, np.int32)], False, GREEN, 3, AA)
    return im


ENCODE = [
    "-c:v",
    "h264_nvenc",
    "-preset",
    "p2",
    "-rc",
    "vbr",
    "-cq",
    "18",
    "-b:v",
    "0",
    "-pix_fmt",
    "yuv420p",
    "-movflags",
    "+faststart",
]


class Writer:
    def __init__(self, root, index):
        self.path = root / (FILES[index - 1] + ".mp4")
        self.p = subprocess.Popen(
            [
                "ffmpeg",
                "-v",
                "error",
                "-y",
                "-f",
                "rawvideo",
                "-pix_fmt",
                "bgr24",
                "-s",
                "1920x1080",
                "-r",
                str(FPS),
                "-i",
                "-",
                *ENCODE,
                str(self.path),
            ],
            stdin=subprocess.PIPE,
        )

    def write(self, im):
        self.p.stdin.write(np.ascontiguousarray(im))

    def close(self):
        self.p.stdin.close()
        if self.p.wait():
            raise RuntimeError(self.path)


def originals(root, r):
    for k, name in enumerate(CAMERAS):
        # Millisecond VFR retains one frame per real capture, including warm-up.
        times = r.times[:, k]
        with (r.folder / "stream.ffconcat").open("w") as log:
            log.write("ffconcat version 1.0\n")
            for i, t in enumerate(times):
                log.write(f"file {name}/{i:06}.jpg\noption framerate 1000\n")
                if i + 1 < len(times):
                    log.write(f"duration {times[i + 1] - t:.8f}\n")
        subprocess.run(
            [
                "ffmpeg",
                "-v",
                "error",
                "-y",
                "-f",
                "concat",
                "-safe",
                "0",
                "-i",
                str(r.folder / "stream.ffconcat"),
                "-fps_mode",
                "vfr",
                *ENCODE,
                str(root / (name + ".mp4")),
            ],
            check=True,
        )
        print(name, flush=True)


def trial_folder(root, case):
    # Older captures may have a second, wider take of the overhead obstacle.
    if case == "beam" and (root / "beam_wide").is_dir():
        return root / "beam_wide"
    return root / case


def render(root, index):
    case = list(CASES)[index - 4] if index >= 4 else "flight"
    folder = trial_folder(root, case)
    r = Replay(folder)
    print("Source", folder.name, flush=True)
    if not r.report["passed"]:
        raise RuntimeError(r.report)
    if not index:
        return originals(root, r)
    if index == 1:
        if not (folder / "corners.jsonl").exists():
            detect(folder)
        corners = [
            json.loads(line)
            for line in (folder / "corners.jsonl").read_text().splitlines()
        ]
        if len(corners) != len(r.ft):
            raise ValueError("Frame/overlay mismatch")
    else:
        mapping = Mapping(r)
    writer = Writer(root, index)
    try:
        for i in range(r.frames):
            s = r.at(r.begin + i / FPS)
            if index == 1:
                header = np.zeros((78, 1920, 3), np.uint8)
                r.header(header, s)
                im = quad(header, r.tiles(s, corners[s.seq]))
            elif index == 2:
                im = mapping.draw(s)
            else:
                im = trial(r, s, mapping)
            writer.write(im)
            if i % 600 == 0:
                print(index, i, r.frames, flush=True)
    finally:
        writer.close()
    if index == 2:
        mapping.advance(r.end)
        if not np.array_equal(mapping.grid.data, am.Grid.load(folder / "map.npz").data):
            raise ValueError("Map replay diverged")
        print("Exact occupancy replay", mapping.stats, flush=True)
        (folder / "map_replay.json").write_text(
            json.dumps(
                {
                    "identical": True,
                    "scans": mapping.n,
                    "occupied": int(mapping.stats[0]),
                    "free": int(mapping.stats[1]),
                }
            )
        )
    if index in (4, 5, 6) and not len(mapping.alert):
        raise ValueError("No matching blocking points")


def combine(root):
    # Both inputs have identical start and 30 Hz output grid.
    subprocess.run(
        [
            "ffmpeg",
            "-v",
            "error",
            "-y",
            "-i",
            str(root / (FILES[0] + ".mp4")),
            "-i",
            str(root / (FILES[1] + ".mp4")),
            "-filter_complex",
            (
                "[0:v]split=3[base][e][q];[e]crop=880:495:964:581:exact=1[ext];"
                "[q]crop=1768:495:76:82:exact=1[qr];[1:v]crop=1488:837:0:78:exact=1,scale=880:495[map];"
                "[base][ext]overlay=76:82[a];[a][map]overlay=964:82[b];[b][qr]overlay=76:581[out]"
            ),
            "-map",
            "[out]",
            *ENCODE,
            str(root / (FILES[2] + ".mp4")),
        ],
        check=True,
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("index", type=int, choices=range(10))
    args = parser.parse_args()
    cv2.setNumThreads(1)
    if args.index == 3:
        combine(args.root)
    else:
        render(args.root, args.index)
