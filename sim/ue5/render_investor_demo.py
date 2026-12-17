"""Continuous 4-camera UE 5.2 flight renderer and investor demo video composer.

Produces a single continuous 1920x1080 @ 30 fps 2x2 quad-camera video from a
``inventory_survey.py --record-quad`` capture using a C1-smooth speed curve
(real-time 1.0x on takeoff and ArUco landing, smooth cruise acceleration in
between, zero cuts) and composes it with the web dashboard recording and
optional ElevenLabs voiceover.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import inventory_survey as srv
import aisles_map as am
import ue5_bridge as bridge
from aisles_scene import BASE, FLOOR

FPS = 30
CAMERAS = ("cam_left", "cam_right", "cam_down", "cam_external")

# Dark enterprise palette matching the 3D web dashboard (BGR for OpenCV)
BG = (23, 13, 8)          # #080d17
PANEL = (38, 22, 14)      # #0e1626
PANEL_ALT = (48, 30, 19)  # #131e30
BORDER = (72, 52, 36)
WHITE = (249, 245, 241)   # #f1f5f9
MUTED = (176, 152, 132)   # #8498b0
CYAN = (248, 189, 56)     # #38bdf8
BLUE = (246, 130, 59)     # #3b82f6
GREEN = (128, 222, 74)    # #4ade80
AMBER = (36, 191, 251)    # #fbbf24
ORANGE = (35, 147, 255)
AA = cv2.LINE_AA

PHASE_TITLES = {
    "start": "Подготовка к вылету",
    "takeoff": "Автономный взлёт с площадки ArUco",
    "entry": "Вход в проход склада",
    "scan": "Автономное сканирование стеллажей",
    "turn": "Разворот и подъём на следующий ярус",
    "exit": "Выход из прохода",
    "transfer": "Переход между проходами",
    "descend": "Снижение для перехода",
    "return": "Возврат к базовой площадке ArUco",
    "align": "Захват маркера ArUco · Выравнивание",
    "land": "Точная автономная посадка на ArUco",
    "brake": "Торможение",
    "hold": "Ожидание лидара",
}


@lru_cache(40)
def _font(size: int, bold: bool) -> ImageFont.FreeTypeFont:
    name = "segoeuib.ttf" if bold else "segoeui.ttf"
    return ImageFont.truetype(f"C:/Windows/Fonts/{name}", size)


@lru_cache(2000)
def _glyph(text: str, size: int, bold: bool) -> np.ndarray:
    f = _font(size, bold)
    w = max(4, math.ceil(f.getlength(text)) + 6)
    h = max(4, int(size * 1.48))
    mask = Image.new("L", (w, h), 0)
    ImageDraw.Draw(mask).text((2, 0), text, 255, font=f)
    return np.asarray(mask)


def draw_text(
    im: np.ndarray,
    x: int,
    y: int,
    text: str,
    size: int = 20,
    color: tuple[int, int, int] = WHITE,
    bold: bool = False,
    pill: bool = False,
    pill_alpha: float = 0.78,
) -> tuple[int, int]:
    m = _glyph(str(text), size, bold)
    h, w = m.shape
    x = int(x)
    y = int(y)
    if pill:
        pad_x, pad_y = 10, 4
        x0 = max(4, min(x - pad_x, im.shape[1] - w - pad_x * 2 - 4))
        y0 = max(4, min(y - pad_y, im.shape[0] - h - pad_y * 2 - 4))
        x1 = min(im.shape[1] - 2, x0 + w + pad_x * 2)
        y1 = min(im.shape[0] - 2, y0 + h + pad_y * 2)
        roi_bg = im[y0:y1, x0:x1]
        plate = np.full_like(roi_bg, PANEL)
        cv2.addWeighted(plate, pill_alpha, roi_bg, 1.0 - pill_alpha, 0.0, dst=roi_bg)
        cv2.rectangle(im, (x0, y0), (x1 - 1, y1 - 1), BORDER, 1, AA)
        x = x0 + pad_x
        y = y0 + pad_y

    if x < 0 or y < 0 or x + w > im.shape[1] or y + h > im.shape[0]:
        x = max(0, min(x, im.shape[1] - w))
        y = max(0, min(y, im.shape[0] - h))
    roi = im[y : y + h, x : x + w]
    if roi.shape[:2] != (h, w):
        return w, h
    inv_m = cv2.bitwise_not(m)
    for i, c in enumerate(color):
        roi[:, :, i] = cv2.add(
            cv2.multiply(roi[:, :, i], inv_m, scale=1.0 / 255.0),
            cv2.convertScaleAbs(m, alpha=c / 255.0),
        )
    return w, h


def load_jpg(path: Path) -> np.ndarray:
    img = cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError(f"Cannot decode image: {path}")
    return img


def build_smooth_time_map(
    t_start: float,
    t_end: float,
    target_duration_s: float,
    fps: int = FPS,
    takeoff_real_s: float = 5.5,
    landing_real_s: float = 7.5,
    ramp_s: float = 4.0,
) -> np.ndarray:
    """Return ``sim_times`` of length ``round(target_duration_s * fps)``.

    Uses a C1-smooth cosine speed profile:
      * 1.0x real-time during takeoff (``takeoff_real_s``),
      * smooth cosine ramp up to cruise speed ``v_cruise``,
      * smooth cosine ramp back down to 1.0x for ArUco alignment & landing
        (``landing_real_s``).
    Binary-searches ``v_cruise`` so the total mapped duration matches
    ``target_duration_s`` to sub-millisecond accuracy with zero jumps or cuts.
    """
    sim_total = t_end - t_start
    n_out = max(2, round(target_duration_s * fps))
    if sim_total <= 0.5 or target_duration_s <= 0.5:
        return np.linspace(t_start, t_end, n_out)

    # Fine integration grid in simulation time
    n_grid = 20000
    s_grid = np.linspace(0.0, sim_total, n_grid)
    ds = s_grid[1] - s_grid[0]

    # Blend weight w(s) in [0, 1]: 0 at takeoff & landing, 1 during cruise
    def smooth_weight(s: np.ndarray) -> np.ndarray:
        w = np.ones_like(s)
        # Takeoff ramp: 0 on [0, t0_end], cosine 0->1 on [t0_end, t0_end + ramp]
        t0_end = min(takeoff_real_s, sim_total * 0.15)
        r0 = min(ramp_s, sim_total * 0.10)
        w = np.where(s <= t0_end, 0.0, w)
        m_up = (s > t0_end) & (s < t0_end + r0)
        if r0 > 1e-6:
            w = np.where(
                m_up, 0.5 * (1.0 - np.cos(math.pi * (s - t0_end) / r0)), w
            )
        # Landing ramp: cosine 1->0 on [t1_start - ramp, t1_start], 0 on [t1_start, sim_total]
        t1_start = max(t0_end + r0 + 1.0, sim_total - min(landing_real_s, sim_total * 0.22))
        r1 = min(ramp_s, max(0.5, (t1_start - (t0_end + r0)) * 0.5))
        m_dn = (s > t1_start - r1) & (s < t1_start)
        if r1 > 1e-6:
            w = np.where(
                m_dn, 0.5 * (1.0 + np.cos(math.pi * (s - (t1_start - r1)) / r1)), w
            )
        w = np.where(s >= t1_start, 0.0, w)
        return w

    w_grid = smooth_weight(s_grid)

    def duration_for_cruise(v_cruise: float) -> float:
        v = 1.0 + (v_cruise - 1.0) * w_grid
        return float(np.trapezoid(1.0 / v, s_grid))

    # If target duration >= sim_total, just use uniform slow/real speed
    if duration_for_cruise(1.0) <= target_duration_s:
        return np.linspace(t_start, t_end, n_out)

    lo, hi = 1.0, 25.0
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if duration_for_cruise(mid) > target_duration_s:
            lo = mid
        else:
            hi = mid
    v_cruise = 0.5 * (lo + hi)
    v_grid = 1.0 + (v_cruise - 1.0) * w_grid

    # Cumulative output time tau(s) = integral_0^s (1 / v(u)) du
    inv_v = 1.0 / v_grid
    tau_grid = np.zeros_like(s_grid)
    tau_grid[1:] = np.cumsum(0.5 * (inv_v[:-1] + inv_v[1:]) * ds)
    # Normalize endpoints cleanly
    tau_grid *= target_duration_s / tau_grid[-1]

    out_taus = np.linspace(0.0, target_duration_s, n_out, endpoint=False)
    mapped_s = np.interp(out_taus, tau_grid, s_grid)
    return t_start + mapped_s


def _detect_one_frame(args: tuple[Path, int, str]) -> dict[str, Any]:
    folder, seq, phase = args
    left_boxes: list[dict[str, Any]] = []
    right_boxes: list[dict[str, Any]] = []
    if phase == "scan":
        for cam_name, bucket in (("cam_left", left_boxes), ("cam_right", right_boxes)):
            img = load_jpg(folder / cam_name / f"{seq:06d}.jpg")
            dets = srv.decode_qr_instances(img)
            for d in dets:
                bucket.append(
                    {
                        "text": d.text,
                        "corners": [[round(c[0], 1), round(c[1], 1)] for c in d.corners],
                        "is_sku": d.text.startswith("SKU-"),
                    }
                )
    aruco_det = None
    if phase in ("start", "takeoff", "entry", "return", "align", "land"):
        down_img = load_jpg(folder / "cam_down" / f"{seq:06d}.jpg")
        det = bridge.ArucoDetector().detect(down_img)
        if det.found:
            aruco_det = det.to_dict()
    return {
        "seq": seq,
        "cam_left": left_boxes,
        "cam_right": right_boxes,
        "aruco": aruco_det,
    }


def ensure_corners_cache(
    folder: Path,
    frame_times: np.ndarray,
    state_times: np.ndarray,
    state_phases: list[str],
) -> list[dict[str, Any]]:
    cache_path = folder / "corners_survey.jsonl"
    if cache_path.exists():
        lines = cache_path.read_text(encoding="utf-8").splitlines()
        if len(lines) == len(frame_times):
            return [json.loads(line) for line in lines]

    print(
        f"[render] detecting QR & ArUco overlays across {len(frame_times)} frames...",
        flush=True,
    )
    tasks: list[tuple[Path, int, str]] = []
    for seq, ft in enumerate(frame_times):
        idx = max(0, int(np.searchsorted(state_times, ft, side="right")) - 1)
        tasks.append((folder, seq, state_phases[idx]))

    results: list[dict[str, Any]] = []
    with ThreadPoolExecutor(max_workers=8) as pool:
        for done_i, res in enumerate(pool.map(_detect_one_frame, tasks), 1):
            results.append(res)
            if done_i % 500 == 0 or done_i == len(tasks):
                print(f"[render] overlay scan {done_i}/{len(tasks)}", flush=True)

    with cache_path.open("w", encoding="utf-8") as f:
        for row in results:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")
    return results


def _lidar_projector(centre: np.ndarray, angle: float, dist: float, w: int, h: int) -> np.ndarray:
    """Perspective projection matrix for the 3D LiDAR tile (AirSim NED coords)."""
    c, s = math.cos(angle), math.sin(angle)
    right = np.array([c, s, 0.0], dtype=np.float64)
    forward = np.array([s * 0.80, -c * 0.80, 0.60], dtype=np.float64)
    down = np.cross(right, forward) * -1.0
    focal = 780.0 * (w / 944.0)
    cx = w * 0.44
    cy = h * 0.54
    matrix = np.vstack(
        [right * focal + forward * cx, down * focal + forward * cy, forward]
    )
    t = matrix @ (forward * dist - centre)
    return np.column_stack((matrix, t)).astype(np.float32)


def _lidar_project(points: np.ndarray, m: np.ndarray) -> np.ndarray:
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if len(pts) == 0:
        return np.empty((0, 2), dtype=np.int32)
    return (
        cv2.perspectiveTransform(pts[:, None, :], m)[:, 0]
        .clip(-10000, 10000)
        .astype(np.int32)
    )


def _lidar_cloud(
    im: np.ndarray,
    points: np.ndarray,
    m: np.ndarray,
    color: tuple[int, int, int],
    size: int = 1,
) -> None:
    if len(points) == 0:
        return
    xy = _lidar_project(points, m)
    x, y = xy.T
    h, w = im.shape[:2]
    valid = (x > 2) & (x < w - 3) & (y > 2) & (y < h - 3)
    x = x[valid]
    y = y[valid]
    im[y, x] = color
    if size > 1:
        im[y + 1, x] = color
        im[y, x + 1] = color
        im[y + 1, x + 1] = color
    if size > 2:
        im[y - 1, x] = color
        im[y, x - 1] = color


def _lidar_ring(p: np.ndarray, r: float, z: float = 0.0) -> np.ndarray:
    a = np.linspace(0.0, math.tau, 29)
    return p + np.column_stack([np.cos(a) * r, np.sin(a) * r, np.full_like(a, z)])


class LidarTileRenderer:
    """Real-time 3D LiDAR SLAM map & sensor tile rendered from recorded map.npz + state/track."""

    def __init__(
        self,
        capture_dir: Path,
        st_t: np.ndarray,
        states: list[dict[str, str]],
        tile_w: int,
        tile_h: int,
    ) -> None:
        self.w = tile_w
        self.h = tile_h
        self.grid = am.Grid.load(capture_dir / "map.npz")
        occ = self.grid.data
        hit_idx = np.argwhere(occ == am.HIT)
        self.all_pts = (am.ORIGIN + (hit_idx + 0.5) * am.CELL).astype(np.float32)

        # Full drone trajectory from state.csv
        self.path = np.array(
            [[float(r["x"]), float(r["y"]), float(r["z"])] for r in states],
            dtype=np.float32,
        )
        self.st_t = st_t

        # Real LiDAR min clearance (gap) from track.csv
        self.track_t = np.empty(0, dtype=float)
        self.track_gap: list[float | None] = []
        track_path = capture_dir / "track.csv"
        if track_path.exists():
            with track_path.open("r", encoding="utf-8") as f:
                t_rows = list(csv.DictReader(f))
            self.track_t = np.array([float(r["time"]) for r in t_rows], dtype=float)
            self.track_gap = [float(r["gap"]) if r.get("gap") else None for r in t_rows]

        # Precompute when each real LiDAR voxel first enters the drone's 3D LiDAR FOV
        n_pts = len(self.all_pts)
        first_seen = np.full(n_pts, np.inf, dtype=np.float64)
        step = max(1, len(self.path) // 320)
        sample_indices = list(range(0, len(self.path), step))
        if sample_indices[-1] != len(self.path) - 1:
            sample_indices.append(len(self.path) - 1)
        range_sq = 6.0 ** 2
        for idx in sample_indices:
            t_cur = float(st_t[idx])
            p_cur = self.path[idx]
            unseen = np.isinf(first_seen)
            if not np.any(unseen):
                break
            u_idx = np.flatnonzero(unseen)
            d = self.all_pts[u_idx] - p_cur
            dist_sq = (d[:, 0] ** 2) + (d[:, 1] ** 2) + (d[:, 2] ** 2)
            vis = (dist_sq <= range_sq) & (np.abs(d[:, 2]) <= 2.8)
            if np.any(vis):
                first_seen[u_idx[vis]] = t_cur
        self.first_seen_t = first_seen

        # Smooth dark gradient background for LiDAR tile
        self.bg = np.empty((tile_h, tile_w, 3), dtype=np.uint8)
        self.bg[:] = np.linspace(
            [24, 14, 8], [38, 24, 13], tile_h, dtype=np.uint8
        )[:, None, :]

        # Floor grid endpoints (NED: racks live around x in [-6, 4], y in [-20, -6])
        self.grid_lines: list[np.ndarray] = []
        for x in range(-9, 6):
            self.grid_lines.append(np.array([[x, -22.0, FLOOR], [x, -5.0, FLOOR]], dtype=np.float32))
        for y in range(-22, -4):
            self.grid_lines.append(np.array([[-9.0, y, FLOOR], [5.0, y, FLOOR]], dtype=np.float32))

        pad_xy = BASE[:2] + np.array([[-0.42, -0.42], [0.42, -0.42], [0.42, 0.42], [-0.42, 0.42]])
        self.pad_3d = np.column_stack([pad_xy, np.full(4, FLOOR - 0.01)]).astype(np.float32)

    def render(self, t_sim: float, dt_sim: float, si: int, sr: dict[str, str]) -> np.ndarray:
        im = self.bg.copy()
        p = self.path[si].astype(np.float64)
        v = np.array([float(sr["vx"]), float(sr["vy"]), float(sr["vz"])], dtype=np.float64)
        q = np.array(
            [float(sr["qx"]), float(sr["qy"]), float(sr["qz"]), float(sr["qw"])],
            dtype=np.float64,
        )
        qn = float(np.linalg.norm(q))
        if qn > 1e-6:
            q /= qn
        else:
            q = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)

        centre = p.copy()
        centre[2] = 0.45 * p[2] - 0.80
        dist = 10.2 + 1.3 * math.cos(dt_sim * 0.085)
        angle = 0.68 + 0.22 * math.sin(dt_sim * 0.12)
        m = _lidar_projector(centre, angle, dist, self.w, self.h)

        def draw_line(pts: Any, col: tuple[int, int, int], width: int = 1, closed: bool = False) -> None:
            cv2.polylines(im, [_lidar_project(pts, m)], closed, col, width, AA)

        # Metric floor grid
        for gl in self.grid_lines:
            draw_line(gl, (56, 38, 22), 1)

        # ArUco home pad
        poly = _lidar_project(self.pad_3d, m)
        cv2.fillConvexPoly(im, poly, (55, 108, 24), AA)
        cv2.polylines(im, [poly], True, GREEN, 2, AA)

        # Accumulated 3D LiDAR point cloud (floor dimmed, racks crisp blue, active scan bright cyan)
        seen_mask = self.first_seen_t <= t_sim
        seen_pts = self.all_pts[seen_mask]
        if len(seen_pts) > 0:
            above_floor = seen_pts[:, 2] < (FLOOR - 0.22)
            _lidar_cloud(im, seen_pts[~above_floor], m, (118, 72, 38), size=1)
            rack_pts = seen_pts[above_floor]
            _lidar_cloud(im, rack_pts, m, BLUE, size=1)
            d_live = rack_pts - p.astype(np.float32)
            live_dist_sq = (d_live[:, 0] ** 2) + (d_live[:, 1] ** 2) + (d_live[:, 2] ** 2)
            live_pts = rack_pts[(live_dist_sq <= 4.6 ** 2) & (np.abs(d_live[:, 2]) <= 1.6)]
            _lidar_cloud(im, live_pts, m, CYAN, size=2)
        else:
            live_pts = np.empty((0, 3), dtype=np.float32)

        # Drone trajectory trail
        if si >= 2:
            draw_line(self.path[: si + 1 : 2], GREEN, 2)

        # Safety guard cylinder & velocity braking envelope
        for z_off in (-am.VERTICAL, am.VERTICAL):
            draw_line(_lidar_ring(p, am.RADIUS, z_off), WHITE, 1)
        for k in range(0, 28, 7):
            rk = _lidar_ring(p, am.RADIUS)[k]
            draw_line([rk - [0, 0, am.VERTICAL], rk + [0, 0, am.VERTICAL]], WHITE, 1)

        speed = float(np.linalg.norm(v))
        stop_vec = v * (am.DELAY + speed / (2.0 * am.BRAKE))
        if float(np.linalg.norm(stop_vec)) > 0.05:
            for z_off in (-am.VERTICAL - 0.08, am.VERTICAL + 0.08):
                ring_p = _lidar_ring(p, am.RADIUS + 0.08, z_off)
                draw_line(ring_p + stop_vec, ORANGE, 1)

        # Quadcopter arms & rotors following measured quaternion
        arm_len = 0.20
        for ax in (-arm_len, arm_len):
            for ay in (-arm_len, arm_len):
                arm = np.array([ax, ay, 0.0])
                tip = am.transform([arm], p, q)[0]
                draw_line([p, tip], WHITE, 2)
                rot_ring = am.transform(_lidar_ring(arm, 0.11), p, q)
                draw_line(rot_ring, CYAN if ax > 0 else WHITE, 1)
        nose = am.transform([[0.46, 0.0, 0.0]], p, q)[0]
        nose_uv = _lidar_project([p, nose], m)
        cv2.arrowedLine(im, tuple(nose_uv[0]), tuple(nose_uv[1]), WHITE, 2, AA, tipLength=0.35)

        # Right-side compact 2D occupancy slice inset at drone altitude
        inset_w = 190
        ix0 = self.w - inset_w - 10
        iy0 = 10
        ix1 = self.w - 10
        iy1 = self.h - 10
        roi = im[iy0:iy1, ix0:ix1]
        plate = np.full_like(roi, PANEL)
        cv2.addWeighted(plate, 0.86, roi, 0.14, 0.0, dst=roi)
        cv2.rectangle(im, (ix0, iy0), (ix1 - 1, iy1 - 1), BORDER, 1, AA)

        height_m = max(0.0, FLOOR - float(p[2]))
        draw_text(im, ix0 + 10, iy0 + 8, "КАРТА ЗАНЯТОСТИ", size=14, color=WHITE, bold=True)
        draw_text(im, ix0 + 10, iy0 + 28, f"Срез {height_m:.2f} м · 15 см", size=12, color=MUTED)

        gi, gj, gk = am.indices(p)
        gi = int(np.clip(gi, 26, am.SHAPE[0] - 27))
        gj = int(np.clip(gj, 26, am.SHAPE[1] - 27))
        gk = int(np.clip(gk, 0, am.SHAPE[2] - 1))
        sl = self.grid.data[gi - 26 : gi + 26, gj - 26 : gj + 26, gk].T
        palette = np.array([[20, 12, 7], [92, 62, 28], list(BLUE)], dtype=np.uint8)
        map_sz = 166
        mx0 = ix0 + 12
        my0 = iy0 + 52
        im[my0 : my0 + map_sz, mx0 : mx0 + map_sz] = cv2.resize(
            palette[sl], (map_sz, map_sz), interpolation=cv2.INTER_NEAREST
        )
        cv2.rectangle(im, (mx0, my0), (mx0 + map_sz - 1, my0 + map_sz - 1), BORDER, 1)
        cv2.circle(im, (mx0 + map_sz // 2, my0 + map_sz // 2), 4, GREEN, -1, AA)

        # Compact legend inside inset
        legend = [
            ("Текущий скан", CYAN),
            ("3D-карта", BLUE),
            ("Траектория", GREEN),
            ("Зона торможения", ORANGE),
        ]
        ly = my0 + map_sz + 14
        for lname, lcol in legend:
            cv2.line(im, (ix0 + 12, ly + 8), (ix0 + 28, ly + 8), lcol, 3, AA)
            draw_text(im, ix0 + 34, ly, lname, size=12, color=lcol, bold=True)
            ly += 22

        # Live voxel & clearance stats
        gap_val: float | None = None
        if len(self.track_t) > 0:
            ti = int(np.searchsorted(self.track_t, t_sim, side="right")) - 1
            if 0 <= ti < len(self.track_gap):
                gap_val = self.track_gap[ti]
        draw_text(
            im,
            ix0 + 10,
            iy1 - 54,
            f"Точек карты: {len(seen_pts):,}".replace(",", " "),
            size=12,
            color=WHITE,
            bold=True,
        )
        draw_text(
            im,
            ix0 + 10,
            iy1 - 34,
            f"Скан: {len(live_pts):,} · Зазор: {gap_val:.2f} м".replace(",", " ")
            if gap_val is not None
            else f"Активный скан: {len(live_pts):,}".replace(",", " "),
            size=12,
            color=CYAN,
        )

        # Top-left pill badge matching camera tiles
        lbl = "3D ЛИДАР · ПОСТРОЕНИЕ КАРТЫ"
        if gap_val is not None:
            lbl += f"   |   МИН. ЗАЗОР {gap_val:.2f} м"
        draw_text(im, 16, 12, lbl, size=17, color=WHITE, bold=True, pill=True)
        return im


def render_quad_video(
    capture_dir: Path,
    out_mp4: Path,
    target_duration_s: float = 50.0,
    takeoff_real_s: float = 5.5,
    landing_real_s: float = 7.5,
    crf: int = 18,
    use_lidar_tile: bool = True,
) -> dict[str, Any]:
    capture_dir = capture_dir.resolve()
    out_mp4 = out_mp4.resolve()
    out_mp4.parent.mkdir(parents=True, exist_ok=True)

    # Load frames.csv
    raw_frames = np.loadtxt(
        capture_dir / "frames.csv", delimiter=",", skiprows=1, dtype=np.int64
    )
    frame_times_all = raw_frames[:, 1:] * 1e-9
    ft = frame_times_all.mean(axis=1)

    # Load state.csv
    with (capture_dir / "state.csv").open("r", encoding="utf-8") as f:
        states = list(csv.DictReader(f))
    st_t = np.array([float(r["time"]) for r in states], dtype=float)
    st_phases = [r["phase"] for r in states]

    # Load inventory_result.json for authoritative totals
    inv = json.loads((capture_dir / "inventory_result.json").read_text(encoding="utf-8"))
    total_places = int(inv["summary"]["total_places"])
    return_err_mm = float(inv["flight"]["return_error_m"]) * 1000.0

    corners = ensure_corners_cache(capture_dir, ft, st_t, st_phases)

    # Trim warm-up to just 0.3s before flight starts; end cleanly at final captured frame
    t_start = max(float(ft[2]), float(st_t[0]) - 0.3)
    t_end = float(ft[-1])

    sim_times = build_smooth_time_map(
        t_start=t_start,
        t_end=t_end,
        target_duration_s=target_duration_s,
        fps=FPS,
        takeoff_real_s=takeoff_real_s,
        landing_real_s=landing_real_s,
    )
    n_out = len(sim_times)
    print(
        f"[render] rendering {n_out} frames ({n_out / FPS:.2f}s @ {FPS}fps) from "
        f"{t_end - t_start:.1f}s flight -> {out_mp4}",
        flush=True,
    )

    cmd = [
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
        "-c:v",
        "libx264",
        "-preset",
        "medium",
        "-crf",
        str(crf),
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out_mp4),
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    assert proc.stdin is not None

    # Tile geometry: 1920x1080 = 78px top HUD + 2x2 grid of 944x490 tiles (10px gaps)
    # 11 + 944 + 10 + 944 + 11 = 1920; 86 + 490 + 10 + 490 + 4 = 1080
    tile_w, tile_h = 944, 490
    tile_pos = [
        (11, 86),
        (965, 86),
        (11, 586),
        (965, 586),
    ]

    lidar_renderer = (
        LidarTileRenderer(capture_dir, st_t, states, tile_w, tile_h)
        if use_lidar_tile and (capture_dir / "map.npz").exists()
        else None
    )

    last_seq = -1
    cached_raw_tiles: list[np.ndarray] = []

    try:
        for fi, t_sim in enumerate(sim_times):
            # Nearest frame index
            j = int(np.searchsorted(ft, t_sim))
            if j == 0:
                seq = 0
            elif j >= len(ft):
                seq = len(ft) - 1
            else:
                seq = j if (ft[j] - t_sim) < (t_sim - ft[j - 1]) else j - 1

            # Nearest state <= t_sim
            si = max(0, int(np.searchsorted(st_t, t_sim, side="right")) - 1)
            sr = states[si]
            phase = sr["phase"]
            row = int(sr["row"])
            tier = int(sr["tier"])
            height = max(0.0, FLOOR - float(sr["z"]))
            speed = math.sqrt(
                float(sr["vx"]) ** 2 + float(sr["vy"]) ** 2 + float(sr["vz"]) ** 2
            )
            confirmed_skus = int(sr["confirmed_skus"])
            observed_slots = int(sr["observed_slots"])
            dt_sim = max(0.0, t_sim - float(st_t[0]))

            is_landed_done = t_sim >= float(st_t[-1]) - 0.15
            if is_landed_done:
                phase_title = f"Посадка на ArUco завершена · точность {return_err_mm:.1f} мм"
            elif phase == "transfer" and row == 1:
                phase_title = "Выход к первому проходу"
            else:
                phase_title = PHASE_TITLES.get(phase, phase)

            if seq != last_seq:
                cached_raw_tiles = [
                    None if (ci == 2 and lidar_renderer is not None) else load_jpg(capture_dir / name / f"{seq:06d}.jpg")
                    for ci, name in enumerate(CAMERAS)
                ]
                last_seq = seq

            canvas = np.full((1080, 1920, 3), BG, dtype=np.uint8)

            # Top dark telemetry bar
            canvas[:78, :] = PANEL
            canvas[76:78, :] = CYAN

            mm = int(dt_sim // 60)
            ss = dt_sim % 60.0
            draw_text(canvas, 20, 14, f"{mm:02d}:{ss:04.1f}", size=30, color=CYAN, bold=True)
            draw_text(canvas, 170, 17, phase_title, size=24, color=WHITE, bold=True)

            hud_items = [
                (820, "ПРОХОД", f"{row if row > 0 else '—'} / 2", WHITE),
                (945, "ЯРУС", f"{tier if tier > 0 else '—'} / 4", WHITE),
                (1065, "ВЫСОТА", f"{height:.2f} м", WHITE),
                (1210, "СКОРОСТЬ", f"{speed:.2f} м/с", WHITE),
                (1370, "МЕСТА", f"{observed_slots} / {total_places}", CYAN),
                (1525, "SKU", f"{confirmed_skus}", GREEN),
                (1640, "НАВИГАЦИЯ", "3D LiDAR · БЕЗ GPS", GREEN),
            ]
            for hx, h_lbl, h_val, h_col in hud_items:
                draw_text(canvas, hx, 7, h_lbl, size=14, color=MUTED, bold=True)
                draw_text(canvas, hx, 29, h_val, size=22, color=h_col, bold=True)

            # Compose 4 tiles (left cam, right cam, 3D LiDAR or down cam, external cam)
            c_info = corners[seq]
            for ci, cam_name in enumerate(CAMERAS):
                tx, ty = tile_pos[ci]
                if ci == 2 and lidar_renderer is not None:
                    canvas[ty : ty + tile_h, tx : tx + tile_w] = lidar_renderer.render(
                        t_sim, dt_sim, si, sr
                    )
                    cv2.rectangle(
                        canvas,
                        (tx, ty),
                        (tx + tile_w - 1, ty + tile_h - 1),
                        BORDER,
                        1,
                    )
                    continue

                im = cached_raw_tiles[ci].copy()
                if ci in (0, 1):
                    dets = c_info[cam_name]
                    for d in dets:
                        pts = np.asarray(d["corners"], dtype=np.int32)
                        col = GREEN if d["is_sku"] else CYAN
                        cv2.polylines(im, [pts], True, col, 3, AA)
                        bx, by = int(pts[:, 0].min()), int(pts[:, 1].min())
                        draw_text(
                            im,
                            bx,
                            max(46, by - 32),
                            d["text"],
                            size=19,
                            color=col,
                            bold=True,
                            pill=True,
                        )
                    lbl = (
                        "ЛЕВАЯ КАМЕРА · QR + ГЛУБИНА"
                        if ci == 0
                        else "ПРАВАЯ КАМЕРА · QR + ГЛУБИНА"
                    )
                    if dets:
                        lbl += f"   |   QR: {len(dets)}"
                    draw_text(im, 20, 14, lbl, size=20, color=WHITE, bold=True, pill=True)
                elif ci == 2:
                    # cam_down fallback: ArUco reticle & detection box
                    h_d, w_d = im.shape[:2]
                    cx0, cy0 = w_d // 2, h_d // 2
                    cv2.drawMarker(im, (cx0, cy0), CYAN, cv2.MARKER_CROSS, 40, 2, AA)
                    det = c_info.get("aruco")
                    lbl = "НИЖНЯЯ КАМЕРА · ARUCO"
                    if det:
                        pts = np.asarray(det["corners_px"], dtype=np.int32)
                        cv2.polylines(im, [pts], True, GREEN, 3, AA)
                        u, v = map(int, det["center_px"])
                        cv2.line(im, (cx0, cy0), (u, v), AMBER, 2, AA)
                        lbl += f"   |   ID {det['marker_id']}   Δx {u - cx0:+d}  Δy {v - cy0:+d} пкс"
                    draw_text(im, 16, 12, lbl, size=17, color=WHITE, bold=True, pill=True)
                else:
                    draw_text(
                        im,
                        18,
                        12,
                        "ВИД СО СТОРОНЫ",
                        size=18,
                        color=WHITE,
                        bold=True,
                        pill=True,
                    )

                cv2.resize(
                    im,
                    (tile_w, tile_h),
                    dst=canvas[ty : ty + tile_h, tx : tx + tile_w],
                    interpolation=cv2.INTER_AREA,
                )
                cv2.rectangle(
                    canvas,
                    (tx, ty),
                    (tx + tile_w - 1, ty + tile_h - 1),
                    BORDER,
                    1,
                )

            proc.stdin.write(np.ascontiguousarray(canvas))
            if (fi + 1) % 300 == 0 or fi + 1 == n_out:
                print(f"[render] encoded {fi + 1}/{n_out} frames", flush=True)
    finally:
        proc.stdin.close()
        rc = proc.wait()
        if rc != 0:
            raise RuntimeError(f"ffmpeg failed with exit code {rc}")

    return {
        "out_mp4": str(out_mp4),
        "frames": n_out,
        "duration_s": round(n_out / FPS, 3),
        "sim_duration_s": round(t_end - t_start, 2),
        "avg_speedup": round((t_end - t_start) / (n_out / FPS), 2),
    }


def ffprobe_info(path: Path) -> dict[str, Any]:
    raw = subprocess.check_output(
        [
            "ffprobe",
            "-v",
            "error",
            "-print_format",
            "json",
            "-show_format",
            "-show_streams",
            str(path),
        ],
        text=True,
    )
    return json.loads(raw)


def compose_final_video(
    flight_mp4: Path,
    web_mp4: Path,
    out_mp4: Path,
    xfade_s: float = 0.6,
    audio_path: Path | None = None,
    crf: int = 18,
) -> dict[str, Any]:
    """Combine continuous flight video + continuous web tour via one smooth xfade."""
    flight_info = ffprobe_info(flight_mp4)
    web_info = ffprobe_info(web_mp4)
    flight_dur = float(flight_info["format"]["duration"])
    web_dur = float(web_info["format"]["duration"])
    offset = max(0.1, flight_dur - xfade_s)

    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    v_filter = (
        f"[0:v]fps={FPS},scale=1920:1080:flags=lanczos,format=yuv420p,settb=AVTB,setpts=PTS-STARTPTS[v0];"
        f"[1:v]fps={FPS},scale=1920:1080:flags=lanczos,format=yuv420p,settb=AVTB,setpts=PTS-STARTPTS[v1];"
        f"[v0][v1]xfade=transition=fade:duration={xfade_s:.3f}:offset={offset:.3f}[vout]"
    )

    cmd = ["ffmpeg", "-v", "error", "-y", "-i", str(flight_mp4), "-i", str(web_mp4)]
    if audio_path is not None:
        cmd += ["-i", str(audio_path)]
        fc = (
            v_filter
            + ";[2:a]loudnorm=I=-16:TP=-1.5:LRA=11[aout]"
        )
        cmd += [
            "-filter_complex",
            fc,
            "-map",
            "[vout]",
            "-map",
            "[aout]",
            "-c:v",
            "libx264",
            "-preset",
            "medium",
            "-crf",
            str(crf),
            "-pix_fmt",
            "yuv420p",
            "-r",
            str(FPS),
            "-c:a",
            "aac",
            "-b:a",
            "192k",
            "-ar",
            "48000",
            "-movflags",
            "+faststart",
            str(out_mp4),
        ]
    else:
        cmd += [
            "-filter_complex",
            v_filter,
            "-map",
            "[vout]",
            "-an",
            "-c:v",
            "libx264",
            "-preset",
            "medium",
            "-crf",
            str(crf),
            "-pix_fmt",
            "yuv420p",
            "-r",
            str(FPS),
            "-movflags",
            "+faststart",
            str(out_mp4),
        ]

    subprocess.run(cmd, check=True)
    final_info = ffprobe_info(out_mp4)
    return {
        "out_mp4": str(out_mp4),
        "flight_dur_s": round(flight_dur, 3),
        "web_dur_s": round(web_dur, 3),
        "xfade_offset_s": round(offset, 3),
        "final_dur_s": round(float(final_info["format"]["duration"]), 3),
        "streams": [
            {
                "codec_type": s.get("codec_type"),
                "codec_name": s.get("codec_name"),
                "width": s.get("width"),
                "height": s.get("height"),
                "r_frame_rate": s.get("r_frame_rate"),
                "pix_fmt": s.get("pix_fmt"),
                "bit_rate": s.get("bit_rate"),
            }
            for s in final_info.get("streams", [])
        ],
    }


def analyze_voiceover(audio_path: Path, noise_db: float = -32.0, min_sil: float = 0.45) -> dict[str, Any]:
    info = ffprobe_info(audio_path)
    dur = float(info["format"]["duration"])
    res = subprocess.run(
        [
            "ffmpeg",
            "-hide_banner",
            "-i",
            str(audio_path),
            "-af",
            f"silencedetect=noise={noise_db}dB:d={min_sil}",
            "-f",
            "null",
            "-",
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    pauses: list[dict[str, float]] = []
    cur_start: float | None = None
    for line in res.stderr.splitlines():
        if "silence_start:" in line:
            cur_start = float(line.split("silence_start:")[1].strip().split()[0])
        elif "silence_end:" in line and cur_start is not None:
            parts = line.split("silence_end:")[1].strip().split()
            end = float(parts[0])
            pauses.append({"start": round(cur_start, 3), "end": round(end, 3), "dur": round(end - cur_start, 3)})
            cur_start = None
    return {"path": str(audio_path), "duration_s": round(dur, 3), "pauses": pauses}


def main(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    parser = argparse.ArgumentParser(description="Render & compose continuous investor demo video.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_quad = sub.add_parser("render-quad", help="Render 2x2 continuous flight video from --record-quad capture.")
    p_quad.add_argument("capture_dir", type=Path)
    p_quad.add_argument("out_mp4", type=Path)
    p_quad.add_argument("--duration", type=float, default=50.0, help="Target output duration in seconds.")
    p_quad.add_argument("--takeoff-real", type=float, default=5.5)
    p_quad.add_argument("--landing-real", type=float, default=7.5)
    p_quad.add_argument("--crf", type=int, default=18)
    p_quad.add_argument("--cam-down", action="store_true", help="Use cam_down instead of 3D LiDAR tile.")

    p_comp = sub.add_parser("compose", help="Crossfade flight + web videos and optionally mix voiceover.")
    p_comp.add_argument("--flight", type=Path, required=True)
    p_comp.add_argument("--web", type=Path, required=True)
    p_comp.add_argument("--out", type=Path, required=True)
    p_comp.add_argument("--audio", type=Path, default=None)
    p_comp.add_argument("--xfade", type=float, default=0.6)
    p_comp.add_argument("--crf", type=int, default=18)

    p_vo = sub.add_parser("analyze-voiceover", help="Inspect voiceover duration and speech pauses.")
    p_vo.add_argument("audio", type=Path)
    p_vo.add_argument("--noise-db", type=float, default=-32.0)
    p_vo.add_argument("--min-sil", type=float, default=0.45)

    args = parser.parse_args(argv)
    if args.cmd == "render-quad":
        res = render_quad_video(
            args.capture_dir,
            args.out_mp4,
            target_duration_s=args.duration,
            takeoff_real_s=args.takeoff_real,
            landing_real_s=args.landing_real,
            crf=args.crf,
            use_lidar_tile=not args.cam_down,
        )
    elif args.cmd == "compose":
        res = compose_final_video(
            args.flight,
            args.web,
            args.out,
            xfade_s=args.xfade,
            audio_path=args.audio,
            crf=args.crf,
        )
    else:
        res = analyze_voiceover(args.audio, noise_db=args.noise_db, min_sil=args.min_sil)

    print(json.dumps(res, ensure_ascii=False, indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
