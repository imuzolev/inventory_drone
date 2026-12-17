"""UE 5.2 SKU inventory flight, DepthPlanar presence/empty detection, and JSON report.

Runs the 3-rack (С1/С2/С3 = A/B/C, 96 locations) warehouse survey in UE 5.2 /
Cosys-AirSim SimpleFlight without modifying the baseline simulation files.

Key capabilities:
  * Generates uniform cardboard boxes with SKU-only QR decals (SKU-001..SKU-018)
    and permanent shelf index QR decals (C1R11..C2L64) on beams.
  * Multi-instance QR detection & 1-to-1 spatial association (handles identical
    SKUs visible side-by-side in the same camera frame and flags SKU conflicts).
  * Synchronized RGB + DepthPlanar observation from side cameras + LiDAR volume
    cross-check to independently classify:
      - sku_confirmed    (box present + unambiguous SKU linked to cell)
      - empty_confirmed  (unobscured free space confirmed to rear of shelf)
      - box_unidentified (box physically present, SKU QR unreadable/missing)
      - unconfirmed      (occluded or insufficient unobstructed observations)
      - sku_conflict     (two different SKUs linked to same slot in one flight)
  * Exports a single self-contained JSON report for the 3D web dashboard and
    optionally evaluates sensor classifications against physical ground truth.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import shutil
import subprocess
import sys
import threading
import time
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any

import aisles_scene as layout
import cv2
import industrial as wh
import inventory_catalog as cat
import numpy as np
import record_demo as rec
import run_aisles as run
import zxingcpp
from aisles_scene import FLOOR, VEHICLE

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[1]

# Optical & depth decision thresholds (calibrated on UE 5.2 cam_left/cam_right 1280x720 FOV 51 deg)
SIDE_CAM_WIDTH = 1280
SIDE_CAM_HEIGHT = 720
SIDE_CAM_FOV_DEG = 51.0
SIDE_CAM_EXTRINSICS: dict[str, tuple[np.ndarray, float]] = {
    "cam_left": (np.array([0.0, -0.147, 0.025], dtype=float), -90.0),
    "cam_right": (np.array([0.0, 0.147, 0.025], dtype=float), 90.0),
}

# Depth delta relative to rack front plane (d_measured - d_rack_front), in metres.
DEPTH_OCCLUDED_MAX_M = -0.20
DEPTH_BOX_MIN_M = -0.10
DEPTH_BOX_MAX_M = 0.42
DEPTH_EMPTY_MIN_M = 0.55

OCCLUDED_RATIO_REJECT = 0.25
BOX_RATIO_CONFIRM = 0.50
EMPTY_RATIO_CONFIRM = 0.65
MIN_VALID_FRAMES_FOR_EMPTY = 1


@dataclass(frozen=True)
class QrDetection:
    """Single physical QR detection instance in image coordinates."""

    text: str
    corners: tuple[tuple[float, float], ...]
    cx: float
    cy: float
    width_px: float


def decode_qr_instances(frame_bgr: np.ndarray) -> list[QrDetection]:
    """Decode ALL QR instances in a BGR frame without collapsing duplicate text."""
    gray = np.maximum.reduce(cv2.split(frame_bgr))
    detections: list[QrDetection] = []
    for code in zxingcpp.read_barcodes(gray, formats=zxingcpp.BarcodeFormat.QRCode):
        if not code.valid:
            continue
        p = code.position
        corners = tuple(
            (float(c.x), float(c.y))
            for c in (p.top_left, p.top_right, p.bottom_right, p.bottom_left)
        )
        pts = np.asarray(corners, dtype=float)
        width_px = float(np.linalg.norm(pts[1] - pts[0]))
        cx, cy = float(pts[:, 0].mean()), float(pts[:, 1].mean())
        detections.append(
            QrDetection(
                text=code.text.strip(),
                corners=corners,
                cx=cx,
                cy=cy,
                width_px=width_px,
            )
        )
    return detections


def associate_sku_instances(
    detections: list[QrDetection],
) -> list[tuple[QrDetection, QrDetection]]:
    """Unambiguously pair cell QR instances with SKU QR instances directly above them.

    Unlike dict-keyed association, this matches physical detection *instances*,
    so two adjacent bays carrying the exact same SKU in one frame are both
    paired accurately with their respective shelf cells.
    """
    cell_dets = [d for d in detections if d.text in cat.SLOTS_BY_QR]
    sku_dets = [d for d in detections if d.text in cat.CATALOG_BY_SKU]
    if not cell_dets or not sku_dets:
        return []

    edges: list[tuple[int, int, float]] = []
    for ci, cell in enumerate(cell_dets):
        for si, sku in enumerate(sku_dets):
            if cell.width_px <= 1.0 or sku.width_px <= 1.0:
                continue
            span = 0.5 * (cell.width_px + sku.width_px)
            dy = cell.cy - sku.cy  # box QR sits above beam QR -> smaller y in image
            dx = abs(cell.cx - sku.cx)
            if (
                0.55 * cell.width_px <= sku.width_px <= 1.50 * cell.width_px
                and dx <= 1.85 * span
                and 1.80 * span <= dy <= 6.20 * span
            ):
                edges.append((ci, si, dx / span))

    # Keep strictly 1-to-1 unambiguous instance pairs (no shared cell or shared SKU instance).
    cell_deg = Counter(ci for ci, _, _ in edges)
    sku_deg = Counter(si for _, si, _ in edges)
    return [
        (cell_dets[ci], sku_dets[si])
        for ci, si, _ in edges
        if cell_deg[ci] == 1 and sku_deg[si] == 1
    ]


def sku_label_image(text: str) -> np.ndarray:
    """Render high-contrast QR decal for either a cell index (`C...`) or `SKU-NNN`."""
    qr = np.pad(cv2.QRCodeEncoder_create().encode(text), 2, constant_values=255)
    img = np.full((320, 410, 3), 249, np.uint8)
    img[15:305, 10:300] = cv2.resize(qr, (290, 290), interpolation=cv2.INTER_NEAREST)[
        :, :, None
    ]
    strip = np.full((110, 320, 3), 249, np.uint8)
    is_cell = text.startswith("C")
    scale = 2.55 if is_cell else 1.72
    thick = 4 if is_cell else 3
    cv2.putText(
        strip,
        text,
        (10, 62),
        cv2.FONT_HERSHEY_DUPLEX,
        scale,
        (22, 22, 22),
        thick,
        cv2.LINE_AA,
    )
    cv2.putText(
        strip,
        "LOC" if is_cell else "SKU",
        (14, 98),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.82,
        (63, 59, 48),
        2,
        cv2.LINE_AA,
    )
    img[:, 300:] = cv2.rotate(strip, cv2.ROTATE_90_CLOCKWISE)
    return img


def blank_patch_image() -> np.ndarray:
    """Plain kraft-tape patch used when hiding a box's SKU QR for acceptance test 4."""
    img = np.full((320, 410, 3), (124, 152, 182), np.uint8)
    cv2.rectangle(img, (8, 8), (402, 312), (108, 134, 164), 6)
    return img


def inventory_geometry(
    out: Path,
    effective: dict[str, dict[str, Any]],
) -> list[str]:
    """Generate UE 5.2 rack.txt plan for the 3-rack warehouse with uniform SKU boxes."""
    lines: list[str] = []
    written_textures: set[str] = set()

    def part(
        mat: str,
        x: float,
        y: float,
        h: float,
        sx: float,
        sy: float,
        sz: float,
        yaw: float = 0,
        roll: float = 0,
        mesh: str = wh.CUBE,
        solid: bool = True,
    ) -> None:
        lines.append(
            " ".join(map(str, (mesh, mat, int(solid), x, y, h, sx, sy, sz, yaw, roll)))
        )

    def ensure_tex(filename: str, img: np.ndarray) -> str:
        if filename not in written_textures:
            cv2.imencode(".png", img)[1].tofile(out / filename)
            written_textures.add(filename)
        return filename

    def decal(
        filename: str,
        img: np.ndarray,
        x: float,
        y: float,
        h: float,
        yaw: float,
        sign_board: bool = False,
    ) -> None:
        ensure_tex(filename, img)
        part(
            filename,
            x,
            y,
            h,
            0.001,
            0.46 if sign_board else 0.205,
            0.46 if sign_board else 0.16,
            yaw,
            solid=False,
        )

    def pallet(x: float, y: float, h: float) -> None:
        part(
            "-",
            x,
            y,
            h + wh.PALLET[2] / 2.0,
            *wh.PALLET,
            mesh="/Game/warehouse/meshes/SM_wooden_pallet",
        )

    def uniform_box(x: float, y: float, bottom_h: float) -> None:
        w, d, z = cat.UNIFORM_BOX_DIMS_M
        part(
            "-",
            x,
            y,
            bottom_h + z / 2.0,
            w,
            d,
            z,
            0,
            mesh="/Game/warehouse/meshes/SM_box_04",
        )

    # 1. Steel rack structures identical to published industrial.py
    for row, side, s, f in wh.faces():
        for j in range(4):
            x = wh.CENTER + (2 * j - 3) * wh.BAY
            for d in (0.045, wh.DEPTH - 0.045):
                part(wh.K, x, f + s * d, 2.925, 0.084, 0.085, 5.85)
                part(wh.Y, x, f + s * d, 0.16, 0.112, 0.112, 0.32)
                part(wh.K, x, f + s * d, 0.24, 0.114, 0.114, 0.035)
                part(wh.K, x, f + s * d, 0.012, 0.16, 0.16, 0.024)
            for k in range(6):
                run_d = wh.DEPTH - 0.17
                part(
                    wh.K,
                    x,
                    f + s * wh.DEPTH / 2.0,
                    0.67 + 0.9 * k,
                    0.042,
                    math.hypot(run_d, 0.9),
                    0.045,
                    roll=(-1) ** k * math.degrees(math.atan2(0.9, run_d)),
                )
            if row == 1 and side == "L":
                for z in (0.35, 2.82, 5.45):
                    part(wh.K, x, sum(wh.ROWS) / 2.0, z, 0.06, 0.12, 0.06)
        part(wh.Y, wh.CENTER, f - s * 0.24, 0.003, 6 * wh.BAY, 0.069, 0.004, solid=False)

        for _tier, h in enumerate(wh.HEIGHTS, 1):
            beam = h - 0.27
            top = beam + 0.105
            for j in (-2, 0, 2):
                x = wh.CENTER + j * wh.BAY
                for d in (0.044, wh.DEPTH - 0.044):
                    part(wh.Y, x, f + s * d, beam, 2 * wh.BAY - 0.084, 0.088, 0.21)
                    for lip in (-1, 1):
                        part(
                            wh.Y,
                            x,
                            f + s * (d - 0.048),
                            beam + 0.098 * lip,
                            2 * wh.BAY - 0.084,
                            0.008,
                            0.014,
                        )
                    for edge in (-1, 1):
                        part(
                            wh.Y,
                            x + edge * (wh.BAY - 0.065),
                            f + s * (d - 0.047),
                            beam,
                            0.046,
                            0.006,
                            0.26,
                        )
                        for dz in (-0.08, 0.08):
                            part(
                                wh.K,
                                x + edge * (wh.BAY - 0.065),
                                f + s * (d - 0.052),
                                beam + dz,
                                0.018,
                                0.006,
                                0.018,
                            )
                for k in range(9):
                    part(
                        wh.K,
                        x + (k - 4) * 0.26,
                        f + s * wh.DEPTH / 2.0,
                        top - 0.026,
                        0.055,
                        wh.DEPTH - 0.176,
                        0.052,
                    )

    # 2. Permanent shelf QRs + uniform boxes (or empty slot) + optional occluder
    blank_img = blank_patch_image()
    for slot in cat.ALL_SLOTS:
        st = effective[slot.cell_qr]
        s = slot.sign
        f = slot.front_y_m
        # Permanent shelf QR always stays on the yellow beam.
        decal(
            f"{slot.cell_qr}.png",
            sku_label_image(slot.cell_qr),
            slot.x_m,
            f - s * 0.001,
            slot.beam_z_m,
            -s * 90,
        )
        if st["has_box"]:
            pallet(slot.x_m, f + s * 0.52, slot.shelf_top_z_m)
            uniform_box(slot.x_m, slot.box_center_y_m, slot.box_bottom_z_m)
            qr_z = slot.box_bottom_z_m + 0.24
            qr_y = slot.box_front_y_m - s * 0.002
            if st["qr_visible"] and st["sku"]:
                sku = st["sku"]
                decal(f"{sku}.png", sku_label_image(sku), slot.x_m, qr_y, qr_z, -s * 90)
            else:
                decal("MASK_BLANK.png", blank_img, slot.x_m, qr_y, qr_z, -s * 90)
        if st["occluded"]:
            # Opaque curtain hanging in front of this single bay (outside lidar cylinder
            # clearance and non-colliding so flight continues safely while blocking camera).
            part(
                wh.K,
                slot.x_m,
                f - s * 0.34,
                slot.scan_height_m + 0.06,
                0.96,
                0.02,
                1.08,
                solid=False,
            )

    # 3. Rack sign boards (A, B, C) & lane floor stripes
    for name, y in zip(
        "ABC", (wh.ROWS[0] + wh.HALF + 0.52, sum(wh.ROWS) / 2.0, wh.ROWS[1] - wh.HALF - 0.52)
    ):
        x = wh.CENTER - 3 * wh.BAY
        part(wh.K, x - 0.055, y, 5.43, 0.04, 1.10, 0.086)
        img = np.full((420, 420, 3), (56, 36, 19), np.uint8)
        cv2.rectangle(img, (7, 7), (413, 413), (26, 183, 244), 13)
        cv2.putText(
            img, name, (91, 331), cv2.FONT_HERSHEY_DUPLEX, 11, (252, 252, 252), 22, cv2.LINE_AA
        )
        decal(f"SIGN_{name}.png", img, x - 0.077, y, 5.43, 0, sign_board=True)

    for j in range(14):
        part(wh.Y, wh.LANE + 0.76, wh.HOME - 0.85 * j, 0.003, 0.075, 0.49, 0.004, solid=False)

    return lines


def prepare_inventory_plan(
    out: Path,
    cfg: dict[str, Any],
    effective: dict[str, dict[str, Any]],
) -> Path:
    """Write ``rack.txt`` and ``rack.txt.origin`` for UE 5.2 FWarehouseModule."""
    plan = out / "rack.txt"
    plan.write_text("\n".join(inventory_geometry(out, effective)), encoding="utf-8")
    veh = cfg["Vehicles"][VEHICLE]
    (out / "rack.txt.origin").write_text(
        f"X={veh['X']} Y={veh['Y']} Z={layout.scene.FACTORY_FLOOR_Z_NED - veh['Z']}",
        encoding="utf-8",
    )
    return plan


def quat_rotate(q_xyzw: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate 3D vector ``v`` by unit quaternion ``q = [x, y, z, w]``."""
    qv = q_xyzw[:3]
    qw = float(q_xyzw[3])
    return v + 2.0 * np.cross(qv, np.cross(qv, v) + qw * v)


def camera_world_basis(
    drone_pos_ned: np.ndarray,
    drone_q_xyzw: np.ndarray,
    camera_name: str,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return ``(cam_pos_ned, forward_ned, right_ned, down_ned)`` in world NED."""
    offset_b, yaw_deg = SIDE_CAM_EXTRINSICS[camera_name]
    yaw = math.radians(yaw_deg)
    fwd_b = np.array([math.cos(yaw), math.sin(yaw), 0.0], dtype=float)
    right_b = np.array([-math.sin(yaw), math.cos(yaw), 0.0], dtype=float)
    down_b = np.array([0.0, 0.0, 1.0], dtype=float)

    cam_pos = drone_pos_ned + quat_rotate(drone_q_xyzw, offset_b)
    return (
        cam_pos,
        quat_rotate(drone_q_xyzw, fwd_b),
        quat_rotate(drone_q_xyzw, right_b),
        quat_rotate(drone_q_xyzw, down_b),
    )


def project_world_point(
    point_ned: np.ndarray,
    cam_pos: np.ndarray,
    fwd: np.ndarray,
    right: np.ndarray,
    down: np.ndarray,
    width: int = SIDE_CAM_WIDTH,
    height: int = SIDE_CAM_HEIGHT,
    fov_deg: float = SIDE_CAM_FOV_DEG,
) -> tuple[float, float, float] | None:
    """Project a world NED point into ``(u, v, planar_depth_m)``; None if behind camera."""
    rel = point_ned - cam_pos
    zc = float(np.dot(rel, fwd))
    if zc <= 0.05:
        return None
    xc = float(np.dot(rel, right))
    yc = float(np.dot(rel, down))
    fx = (width / 2.0) / math.tan(math.radians(fov_deg / 2.0))
    u = (width / 2.0) + fx * (xc / zc)
    v = (height / 2.0) + fx * (yc / zc)
    return u, v, zc


@dataclass
class DepthSample:
    seq: int
    camera: str
    occluded: bool
    occluded_ratio: float
    box_ratio: float
    empty_ratio: float
    median_delta_m: float
    pixel_count: int


@dataclass
class SlotAccumulator:
    cell_qr: str
    cell_qr_reads: int = 0
    sku_reads: Counter[str] = field(default_factory=Counter)
    depth_samples: list[DepthSample] = field(default_factory=list)
    lidar_box_hits: int = 0
    lidar_deep_hits: int = 0
    best_evidence_seq: int | None = None
    best_evidence_camera: str | None = None
    best_evidence_score: float = -1.0
    evidence_image: str | None = None


class InventoryObserver:
    """Accumulates synchronized RGB QR, DepthPlanar, and LiDAR observations per slot."""

    def __init__(self, evidence_dir: Path | None = None) -> None:
        self.evidence_dir = evidence_dir
        if evidence_dir is not None:
            evidence_dir.mkdir(parents=True, exist_ok=True)
        self.slots: dict[str, SlotAccumulator] = {
            s.cell_qr: SlotAccumulator(cell_qr=s.cell_qr) for s in cat.ALL_SLOTS
        }
        self.same_frame_duplicate_sku_events: list[dict[str, Any]] = []

    def observe_camera_frame(
        self,
        seq: int,
        camera_name: str,
        frame_bgr: np.ndarray,
        depth_planar: np.ndarray | None,
        drone_pos_ned: np.ndarray,
        drone_q_xyzw: np.ndarray,
    ) -> list[tuple[str, str]]:
        """Process one synchronized RGB + DepthPlanar side camera frame."""
        # 1. Multi-instance QR detection & 1-to-1 spatial association
        detections = decode_qr_instances(frame_bgr)
        for det in detections:
            if det.text in self.slots:
                self.slots[det.text].cell_qr_reads += 1

        paired = associate_sku_instances(detections)
        sku_counts_in_frame = Counter(sku_det.text for _, sku_det in paired)
        for sku, cnt in sku_counts_in_frame.items():
            if cnt >= 2:
                cells = sorted(c_det.text for c_det, s_det in paired if s_det.text == sku)
                self.same_frame_duplicate_sku_events.append(
                    {"seq": seq, "camera": camera_name, "sku": sku, "cells": cells}
                )

        cam_pos, fwd, right, down = camera_world_basis(
            drone_pos_ned, drone_q_xyzw, camera_name
        )

        # Save crisp evidence frame for newly paired or well-centered cells
        for cell_det, sku_det in paired:
            acc = self.slots[cell_det.text]
            acc.sku_reads[sku_det.text] += 1
            score = 10.0 - abs(cell_det.cx - frame_bgr.shape[1] / 2.0) / 100.0
            self._maybe_save_evidence(acc, seq, camera_name, score, frame_bgr)

        # 2. DepthPlanar box presence / empty / occlusion observation per visible slot
        if depth_planar is not None:
            h_img, w_img = depth_planar.shape[:2]
            drone_h = FLOOR - float(cam_pos[2])
            for slot in cat.ALL_SLOTS:
                # Camera must look toward this rack face and be roughly opposite the slot.
                rack_inward = np.array([0.0, float(slot.sign), 0.0], dtype=float)
                if float(np.dot(fwd, rack_inward)) < 0.88:
                    continue
                if abs(float(cam_pos[0]) - slot.x_m) > 0.72:
                    continue
                if abs(drone_h - slot.scan_height_m) > 0.45:
                    continue
                # Must be in the same aisle (front distance ~ 1.2..2.2 m).
                d_rack_front = (slot.front_y_m - float(cam_pos[1])) * slot.sign
                if not (1.05 <= d_rack_front <= 2.35):
                    continue

                # Project inner box presence rectangle on the rack front plane.
                z_lo = slot.box_bottom_z_m + 0.10
                z_hi = slot.box_bottom_z_m + 0.36
                corners_w = [
                    np.array([slot.x_m - 0.25, slot.front_y_m, FLOOR - z_hi]),
                    np.array([slot.x_m + 0.25, slot.front_y_m, FLOOR - z_hi]),
                    np.array([slot.x_m + 0.25, slot.front_y_m, FLOOR - z_lo]),
                    np.array([slot.x_m - 0.25, slot.front_y_m, FLOOR - z_lo]),
                ]
                proj = [
                    project_world_point(pt, cam_pos, fwd, right, down, w_img, h_img)
                    for pt in corners_w
                ]
                if any(p is None for p in proj):
                    continue
                us = [p[0] for p in proj if p is not None]
                vs = [p[1] for p in proj if p is not None]
                u0, u1 = math.floor(min(us)), math.ceil(max(us))
                v0, v1 = math.floor(min(vs)), math.ceil(max(vs))
                mx = max(6, w_img // 64)
                my = max(6, h_img // 40)
                if u0 < mx or u1 > w_img - mx or v0 < my or v1 > h_img - my:
                    continue
                if (u1 - u0) < max(10, w_img // 55) or (v1 - v0) < max(8, h_img // 45):
                    continue

                patch = depth_planar[v0:v1, u0:u1]
                valid_px = patch[np.isfinite(patch) & (patch > 0.05)]
                if valid_px.size < max(24, (w_img * h_img) // 9000):
                    continue

                delta = valid_px - d_rack_front
                occ_ratio = float(np.mean(delta < DEPTH_OCCLUDED_MAX_M))
                box_ratio = float(
                    np.mean((delta >= DEPTH_BOX_MIN_M) & (delta <= DEPTH_BOX_MAX_M))
                )
                empty_ratio = float(np.mean(delta >= DEPTH_EMPTY_MIN_M))
                med_delta = float(np.median(delta))

                acc = self.slots[slot.cell_qr]
                acc.depth_samples.append(
                    DepthSample(
                        seq=seq,
                        camera=camera_name,
                        occluded=occ_ratio > OCCLUDED_RATIO_REJECT,
                        occluded_ratio=occ_ratio,
                        box_ratio=box_ratio,
                        empty_ratio=empty_ratio,
                        median_delta_m=med_delta,
                        pixel_count=int(valid_px.size),
                    )
                )
                # Save best centered frame as visual evidence even for empty / occluded slots.
                center_score = 5.0 - abs(float(cam_pos[0]) - slot.x_m)
                self._maybe_save_evidence(acc, seq, camera_name, center_score, frame_bgr)

        return [(c.text, s.text) for c, s in paired]

    def _maybe_save_evidence(
        self,
        acc: SlotAccumulator,
        seq: int,
        camera_name: str,
        score: float,
        frame_bgr: np.ndarray,
    ) -> None:
        if score <= acc.best_evidence_score:
            return
        acc.best_evidence_score = score
        acc.best_evidence_seq = seq
        acc.best_evidence_camera = camera_name
        if self.evidence_dir is not None:
            rel = f"evidence/{acc.cell_qr}.jpg"
            small = cv2.resize(frame_bgr, (640, 360), interpolation=cv2.INTER_AREA)
            cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 84])[1].tofile(
                self.evidence_dir / f"{acc.cell_qr}.jpg"
            )
            acc.evidence_image = rel

    def observe_lidar(self, points_ned: np.ndarray) -> None:
        """Cross-check LiDAR returns inside each slot's box zone vs deep rear zone."""
        if len(points_ned) == 0:
            return
        xs = points_ned[:, 0]
        ys = points_ned[:, 1]
        hs = FLOOR - points_ned[:, 2]
        for slot in cat.ALL_SLOTS:
            mask_xz = (
                (np.abs(xs - slot.x_m) <= 0.30)
                & (hs >= slot.box_bottom_z_m + 0.08)
                & (hs <= slot.box_bottom_z_m + 0.56)
            )
            if not np.any(mask_xz):
                continue
            dy = (ys[mask_xz] - slot.front_y_m) * slot.sign
            box_hits = int(np.count_nonzero((dy >= 0.02) & (dy <= 0.52)))
            deep_hits = int(np.count_nonzero((dy >= 0.62) & (dy <= 1.02)))
            if box_hits:
                self.slots[slot.cell_qr].lidar_box_hits += box_hits
            if deep_hits:
                self.slots[slot.cell_qr].lidar_deep_hits += deep_hits

    def classify_slot(self, slot: cat.SlotSpec) -> dict[str, Any]:
        """Derive final location status strictly from observed sensor evidence."""
        acc = self.slots[slot.cell_qr]
        valid_depth = [d for d in acc.depth_samples if not d.occluded]
        occluded_depth = [d for d in acc.depth_samples if d.occluded]

        if valid_depth:
            mean_box = float(np.mean([d.box_ratio for d in valid_depth]))
            mean_empty = float(np.mean([d.empty_ratio for d in valid_depth]))
            med_delta = float(np.median([d.median_delta_m for d in valid_depth]))
        else:
            mean_box = 0.0
            mean_empty = 0.0
            med_delta = float("nan")

        depth_sees_box = bool(valid_depth) and mean_box >= BOX_RATIO_CONFIRM
        depth_sees_empty = (
            len(valid_depth) >= MIN_VALID_FRAMES_FOR_EMPTY
            and mean_empty >= EMPTY_RATIO_CONFIRM
            and mean_box < 0.25
        )
        distinct_skus = sorted(acc.sku_reads.keys())

        conflict_skus: list[str] = []
        sku: str | None = None

        if len(distinct_skus) >= 2:
            status = cat.STATUS_SKU_CONFLICT
            conflict_skus = distinct_skus
            basis = (
                f"За один облёт к месту {slot.index} привязано несколько разных SKU "
                f"({', '.join(distinct_skus)}). Требуется ручная проверка; "
                "в подтверждённый остаток не включено."
            )
        elif len(distinct_skus) == 1 and (depth_sees_box or not valid_depth):
            status = cat.STATUS_SKU_CONFIRMED
            sku = distinct_skus[0]
            reads = acc.sku_reads[sku]
            if valid_depth:
                basis = (
                    f"Коробка подтверждена по карте глубины "
                    f"(заполнение зоны {mean_box * 100:.0f}%, Δ={med_delta:+.2f} м), "
                    f"товарный QR {sku} однозначно связан с индексом {slot.cell_qr} "
                    f"(чтений: {reads})."
                )
            else:
                basis = (
                    f"Товарный QR {sku} однозначно связан с индексом {slot.cell_qr} "
                    f"по кадрам боковой камеры (чтений: {reads})."
                )
        elif depth_sees_box:
            status = cat.STATUS_BOX_UNIDENTIFIED
            basis = (
                f"Коробка физически видна по карте глубины "
                f"(заполнение зоны {mean_box * 100:.0f}%, Δ={med_delta:+.2f} м, "
                f"кадров: {len(valid_depth)}), но товарный QR не считан или перекрыт. "
                "Требуется проверка."
            )
        elif depth_sees_empty and not distinct_skus:
            status = cat.STATUS_EMPTY_CONFIRMED
            basis = (
                f"Зона ячейки осмотрена без перекрытий ({len(valid_depth)} кадр.): "
                f"свободное пространство до задней границы полки "
                f"({mean_empty * 100:.0f}%, Δ={med_delta:+.2f} м), "
                f"индекс полки {slot.cell_qr} читается."
            )
        else:
            status = cat.STATUS_UNCONFIRMED
            if occluded_depth and not valid_depth:
                max_occ = max(d.occluded_ratio for d in occluded_depth)
                basis = (
                    f"Ячейка перекрыта перед фронтом стеллажа "
                    f"(перекрытие зоны до {max_occ * 100:.0f}% в {len(occluded_depth)} кадр.), "
                    "достоверно осмотреть место не удалось."
                )
            else:
                basis = (
                    "Недостаточно достоверных наблюдений зоны ячейки за облёт "
                    f"(валидных кадров глубины: {len(valid_depth)}, "
                    f"перекрытых: {len(occluded_depth)})."
                )

        needs_review = status in (
            cat.STATUS_BOX_UNIDENTIFIED,
            cat.STATUS_UNCONFIRMED,
            cat.STATUS_SKU_CONFLICT,
        )
        return {
            "index": slot.index,
            "ascii_index": slot.ascii_index,
            "cell_qr": slot.cell_qr,
            "rack_id": slot.rack_id,
            "rack_label": slot.rack_label,
            "rack_ue_name": slot.rack_ue_name,
            "face_id": slot.face_id,
            "aisle": slot.aisle,
            "tier": slot.tier,
            "col": slot.col,
            "position": slot.position,
            "coords_m": {
                "x": slot.x_m,
                "front_y": slot.front_y_m,
                "center_y": slot.center_y_m,
                "scan_height": slot.scan_height_m,
                "beam_z": slot.beam_z_m,
                "shelf_top_z": slot.shelf_top_z_m,
                "box_bottom_z": slot.box_bottom_z_m,
                "box_center_z": slot.box_center_z_m,
                "box_front_y": slot.box_front_y_m,
                "box_center_y": slot.box_center_y_m,
                "sign": slot.sign,
            },
            "status": status,
            "status_label": cat.STATUS_LABELS_RU[status],
            "sku": sku,
            "product_name": cat.CATALOG_BY_SKU.get(sku) if sku else None,
            "needs_review": needs_review,
            "conflict_skus": conflict_skus,
            "basis": basis,
            "evidence": {
                "cell_qr_reads": acc.cell_qr_reads,
                "sku_reads": dict(acc.sku_reads),
                "depth_valid_frames": len(valid_depth),
                "depth_occluded_frames": len(occluded_depth),
                "depth_box_ratio": round(mean_box, 3),
                "depth_empty_ratio": round(mean_empty, 3),
                "depth_median_delta_m": (
                    round(med_delta, 3) if math.isfinite(med_delta) else None
                ),
                "lidar_box_hits": acc.lidar_box_hits,
                "lidar_deep_hits": acc.lidar_deep_hits,
                "camera": acc.best_evidence_camera,
                "evidence_image": acc.evidence_image,
            },
        }

    def build_result(
        self,
        *,
        flight_id: str,
        flight_meta: dict[str, Any],
        source_commit: str,
        scenario_label: str,
        ground_truth: dict[str, dict[str, Any]] | None = None,
    ) -> dict[str, Any]:
        """Assemble the single machine-readable JSON consumed by the web dashboard."""
        locations = [self.classify_slot(slot) for slot in cat.ALL_SLOTS]

        # Aggregate confirmed boxes per SKU (deduplicated per location index!).
        sku_locations: dict[str, list[str]] = defaultdict(list)
        for loc in locations:
            if loc["status"] == cat.STATUS_SKU_CONFIRMED and loc["sku"]:
                sku_locations[loc["sku"]].append(loc["index"])

        catalog_rows = []
        for item in cat.DEMO_CATALOG:
            sku = item["sku"]
            locs = sorted(sku_locations.get(sku, []))
            catalog_rows.append(
                {
                    "sku": sku,
                    "name": item["name"],
                    "confirmed_boxes": len(locs),
                    "locations": locs,
                }
            )

        counts = Counter(loc["status"] for loc in locations)
        needs_review = sum(1 for loc in locations if loc["needs_review"])
        confirmed_boxes = counts[cat.STATUS_SKU_CONFIRMED]
        distinct_skus_found = sum(1 for r in catalog_rows if r["confirmed_boxes"] > 0)
        zero_stock_skus = sum(1 for r in catalog_rows if r["confirmed_boxes"] == 0)

        # LiDAR vs DepthPlanar coverage summary for engineering report
        depth_covered = sum(
            1
            for loc in locations
            if loc["evidence"]["depth_valid_frames"] > 0
            or loc["evidence"]["depth_occluded_frames"] > 0
        )
        lidar_box_covered = sum(
            1 for loc in locations if loc["evidence"]["lidar_box_hits"] > 0
        )

        sensor_eval: dict[str, Any] = {
            "depth_observed_slots": depth_covered,
            "lidar_box_hit_slots": lidar_box_covered,
            "same_frame_duplicate_sku_events": len(self.same_frame_duplicate_sku_events),
            "same_frame_duplicate_sku_samples": self.same_frame_duplicate_sku_events[:10],
        }

        if ground_truth is not None:
            matched_status = 0
            matched_sku = 0
            mismatches = []
            lidar_present_tp = 0
            lidar_present_total = 0
            for loc in locations:
                gt = ground_truth[loc["cell_qr"]]
                ok_status = loc["status"] == gt["expected_status"]
                expected_sku = (
                    gt["sku"] if gt["expected_status"] == cat.STATUS_SKU_CONFIRMED else None
                )
                ok_sku = loc["sku"] == expected_sku
                matched_status += int(ok_status)
                matched_sku += int(ok_sku)
                if gt["has_box"] and not gt["occluded"]:
                    lidar_present_total += 1
                    if loc["evidence"]["lidar_box_hits"] > 0:
                        lidar_present_tp += 1
                if not (ok_status and ok_sku):
                    mismatches.append(
                        {
                            "index": loc["index"],
                            "cell_qr": loc["cell_qr"],
                            "observed_status": loc["status"],
                            "expected_status": gt["expected_status"],
                            "observed_sku": loc["sku"],
                            "expected_sku": expected_sku,
                        }
                    )
            sensor_eval["ground_truth_check"] = {
                "slots_total": len(locations),
                "status_accuracy": round(matched_status / len(locations), 4),
                "sku_accuracy": round(matched_sku / len(locations), 4),
                "exact_matches": sum(
                    1
                    for loc in locations
                    if loc["status"] == ground_truth[loc["cell_qr"]]["expected_status"]
                    and loc["sku"]
                    == (
                        ground_truth[loc["cell_qr"]]["sku"]
                        if ground_truth[loc["cell_qr"]]["expected_status"]
                        == cat.STATUS_SKU_CONFIRMED
                        else None
                    )
                ),
                "mismatches": mismatches,
                "lidar_box_recall": (
                    round(lidar_present_tp / lidar_present_total, 4)
                    if lidar_present_total
                    else None
                ),
                "physical_layout": cat.layout_summary(ground_truth),
            }

        now = datetime.now()
        return {
            "schema_version": "1.0",
            "flight_id": flight_id,
            "scenario_label": scenario_label,
            "date": now.strftime("%d.%m.%Y"),
            "timestamp_iso": now.isoformat(timespec="seconds"),
            "stack": "UE 5.2 / Cosys-AirSim SimpleFlight",
            "source_commit": source_commit,
            "flight": flight_meta,
            "warehouse": cat.warehouse_geometry_schema(),
            "summary": {
                "total_places": len(locations),
                "full_load_qr_capacity": len(locations) * 2,
                "confirmed_boxes": confirmed_boxes,
                "empty_confirmed": counts[cat.STATUS_EMPTY_CONFIRMED],
                "box_unidentified": counts[cat.STATUS_BOX_UNIDENTIFIED],
                "unconfirmed": counts[cat.STATUS_UNCONFIRMED],
                "sku_conflict": counts[cat.STATUS_SKU_CONFLICT],
                "needs_review": needs_review,
                "distinct_skus_found": distinct_skus_found,
                "catalog_skus_total": len(catalog_rows),
                "zero_stock_skus": zero_stock_skus,
                "sensor_eval": sensor_eval,
            },
            "catalog": catalog_rows,
            "locations": locations,
        }


def decode_depth_planar(frame: Any) -> np.ndarray | None:
    """Convert AirSim float DepthPlanar response into 2D float32 numpy array (metres)."""
    if not frame.image_data_float or frame.width <= 0 or frame.height <= 0:
        return None
    arr = np.asarray(frame.image_data_float, dtype=np.float32)
    expected = int(frame.width) * int(frame.height)
    if arr.size != expected:
        return None
    return arr.reshape((int(frame.height), int(frame.width)))


def _save_quad_jpg(out_dir: Path, seq: int, cam_name: str, frame: Any) -> np.ndarray:
    """Decode one AirSim RGB frame and write a Unicode-safe JPEG to ``out_dir/cam_name``."""
    bgr = run.bridge.decode_airsim_bgr(frame.image_data_uint8, frame.width, frame.height)
    if bgr is None:
        raise RuntimeError(f"Failed to decode AirSim frame for {cam_name}")
    ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 94])
    if not ok:
        raise RuntimeError(f"Failed to JPEG-encode frame for {cam_name}")
    buf.tofile(out_dir / cam_name / f"{seq:06d}.jpg")
    return bgr


class SurveyCameraThread(threading.Thread):
    """Dedicated AirSim client thread capturing synchronized RGB + DepthPlanar.

    When ``record_quad_dir`` is provided, continuously captures all 4 cameras
    (``cam_left``, ``cam_right``, ``cam_down``, ``cam_external``) to disk along
    with ``frames.csv``, while still attaching ``DepthPlanar`` during active
    scanning legs.
    """

    def __init__(self, a: Any, record_quad_dir: Path | None = None) -> None:
        super().__init__(daemon=True)
        self.a = a
        self.record_quad_dir = record_quad_dir
        self.end = threading.Event()
        self.active = threading.Event()
        self.lock = threading.Lock()
        self.latest: tuple[int, float, dict[str, tuple[np.ndarray, np.ndarray | None]]] | None = None
        self.latest_quad: tuple[int, float, dict[str, np.ndarray]] | None = None
        self.error: Exception | None = None
        if record_quad_dir is not None:
            for cam_name in rec.CAMERAS:
                (record_quad_dir / cam_name).mkdir(parents=True, exist_ok=True)

    def run(self) -> None:
        if self.record_quad_dir is not None:
            self._run_quad()
            return
        try:
            a = self.a
            client = a.MultirotorClient(port=run.PORT, timeout_value=15)
            requests = [
                a.ImageRequest("cam_left", a.ImageType.Scene, False, False),
                a.ImageRequest("cam_left", a.ImageType.DepthPlanar, True, False),
                a.ImageRequest("cam_right", a.ImageType.Scene, False, False),
                a.ImageRequest("cam_right", a.ImageType.DepthPlanar, True, False),
            ]
            seq = 0
            while not self.end.is_set():
                if not self.active.is_set():
                    time.sleep(0.03)
                    continue
                frames = client.simGetImages(requests, VEHICLE)
                if len(frames) != 4 or frames[0].time_stamp <= 0:
                    time.sleep(0.01)
                    continue
                bundle: dict[str, tuple[np.ndarray, np.ndarray | None]] = {}
                ok = True
                for cam_name, f_rgb, f_dep in (
                    ("cam_left", frames[0], frames[1]),
                    ("cam_right", frames[2], frames[3]),
                ):
                    bgr = run.bridge.decode_airsim_bgr(
                        f_rgb.image_data_uint8, f_rgb.width, f_rgb.height
                    )
                    if bgr is None:
                        ok = False
                        break
                    bundle[cam_name] = (bgr, decode_depth_planar(f_dep))
                if not ok:
                    continue
                seq += 1
                stamp_s = frames[0].time_stamp * 1e-9
                with self.lock:
                    self.latest = (seq, stamp_s, bundle)
        except Exception as exc:  # noqa: BLE001 - propagate RPC errors to flight loop
            self.error = exc

    def _run_quad(self) -> None:
        assert self.record_quad_dir is not None
        out_dir = self.record_quad_dir
        try:
            a = self.a
            client = a.MultirotorClient(port=run.PORT, timeout_value=15)
            req_rgb = [
                a.ImageRequest(n, a.ImageType.Scene, False, False) for n in rec.CAMERAS
            ]
            req_rgb_depth = [
                *req_rgb,
                a.ImageRequest("cam_left", a.ImageType.DepthPlanar, True, False),
                a.ImageRequest("cam_right", a.ImageType.DepthPlanar, True, False),
            ]
            with (
                ThreadPoolExecutor(4) as pool,
                (out_dir / "frames.csv").open("w", encoding="utf-8", newline="") as log,
            ):
                log.write("seq," + ",".join(rec.CAMERAS) + "\n")
                seq = 0
                while not self.end.is_set():
                    want_depth = self.active.is_set()
                    frames = client.simGetImages(
                        req_rgb_depth if want_depth else req_rgb, VEHICLE
                    )
                    expected_len = 6 if want_depth else 4
                    if len(frames) != expected_len:
                        time.sleep(0.008)
                        continue
                    stamps = [f.time_stamp for f in frames[:4]]
                    if min(stamps) <= 0:
                        time.sleep(0.008)
                        continue
                    jobs = [
                        pool.submit(_save_quad_jpg, out_dir, seq, n, f)
                        for n, f in zip(rec.CAMERAS, frames[:4])
                    ]
                    images = [j.result() for j in jobs]
                    quad_map = dict(zip(rec.CAMERAS, images))
                    stamp_s = stamps[0] * 1e-9
                    log.write(",".join(map(str, [seq, *stamps])) + "\n")
                    if seq % 100 == 0:
                        log.flush()
                    if want_depth:
                        bundle = {
                            "cam_left": (images[0], decode_depth_planar(frames[4])),
                            "cam_right": (images[1], decode_depth_planar(frames[5])),
                        }
                        with self.lock:
                            self.latest_quad = (seq, stamp_s, quad_map)
                            self.latest = (seq, stamp_s, bundle)
                    else:
                        with self.lock:
                            self.latest_quad = (seq, stamp_s, quad_map)
                    seq += 1
        except Exception as exc:  # noqa: BLE001 - propagate RPC errors to flight loop
            self.error = exc

    def wait_quad_frame(self, after: int = -1, timeout_s: float = 12.0) -> tuple[int, float, dict[str, np.ndarray]]:
        """Block until a quad RGB frame newer than ``after`` arrives."""
        deadline = time.monotonic() + timeout_s
        while True:
            if self.error is not None:
                raise self.error
            with self.lock:
                if self.latest_quad is not None and self.latest_quad[0] > after:
                    return self.latest_quad
            if time.monotonic() > deadline:
                raise RuntimeError("Quad camera capture stalled")
            time.sleep(0.003)

    def latest_after(
        self, last_seq: int
    ) -> tuple[int, float, dict[str, tuple[np.ndarray, np.ndarray | None]]] | None:
        if self.error is not None:
            raise self.error
        with self.lock:
            if self.latest is None or self.latest[0] <= last_seq:
                return None
            return self.latest


class InventorySurveyFlight(run.Flight):
    """Autonomous 2-aisle / 4-tier UE 5.2 survey capturing RGB + DepthPlanar + LiDAR."""

    def __init__(
        self,
        a: Any,
        c: Any,
        args: argparse.Namespace,
        out: Path,
        observer: InventoryObserver,
        cams: SurveyCameraThread,
        record_quad: bool = False,
    ) -> None:
        super().__init__(a, c, args, out)
        self.observer = observer
        self.cams = cams
        self.record_quad = record_quad
        self.last_cam_seq = -1
        self.last_quad_seq = -1
        self.state_rows: list[list[Any]] = []

    def _observed_slot_count(self) -> int:
        return sum(
            1
            for acc in self.observer.slots.values()
            if acc.sku_reads or acc.depth_samples
        )

    def state(self) -> Any:
        st = super().state()
        if self.record_quad:
            q = self.history[-1][2]
            self.state_rows.append(
                [
                    self.now,
                    self.phase,
                    self.row,
                    self.tier,
                    float(self.pos[0]),
                    float(self.pos[1]),
                    float(self.pos[2]),
                    float(self.vel[0]),
                    float(self.vel[1]),
                    float(self.vel[2]),
                    float(q[0]),
                    float(q[1]),
                    float(q[2]),
                    float(q[3]),
                    len(self.hits),
                    self._observed_slot_count(),
                ]
            )
        return st

    def capture(self, names: Any) -> Any:
        if self.record_quad:
            seq, _stamp_s, images = self.cams.wait_quad_frame(self.last_quad_seq)
            self.last_quad_seq = seq
            self.frames += 1
            return (images[n] for n in names)
        return super().capture(names)

    def lidar(self) -> bool:
        fresh = super().lidar()
        if fresh and self.phase == "scan":
            self.observer.observe_lidar(self.points)
        return fresh

    def leg(self, target: Any, yaw: float) -> None:
        if self.phase == "scan":
            self.cams.active.set()
        else:
            self.cams.active.clear()
        return super().leg(target, yaw)

    def land(self) -> None:
        # Stop DepthPlanar capture cleanly before cam_down ArUco alignment & landing.
        self.cams.active.clear()
        if not self.record_quad:
            self.cams.end.set()
            self.cams.join(timeout=5.0)
        return super().land()

    def read(self) -> None:
        """Consume latest synchronized RGB + DepthPlanar frame without blocking control."""
        item = self.cams.latest_after(self.last_cam_seq)
        if item is None:
            return
        seq, stamp_s, bundle = item
        self.last_cam_seq = seq
        self.frames += 1

        # Interpolate drone pose at the exact AirSim frame timestamp
        pos, q = run.scan_pose(self.history, stamp_s + 0.05)

        for cam_name in ("cam_left", "cam_right"):
            bgr, depth = bundle[cam_name]
            paired = self.observer.observe_camera_frame(
                seq=seq,
                camera_name=cam_name,
                frame_bgr=bgr,
                depth_planar=depth,
                drone_pos_ned=pos,
                drone_q_xyzw=q,
            )
            for cell_qr, sku in paired:
                self.hits[cell_qr] = sku

        self.last_frame = self.now

    def finish_tier(self, yaw: float) -> None:
        """Revisit any slot on this tier whose observation or QR read is still incomplete."""
        for col in range(6) if yaw == 180 else reversed(range(6)):
            cells = [f"C{self.row}{side}{col + 1}{self.tier}" for side in "LR"]
            incomplete = []
            for c in cells:
                acc = self.observer.slots[c]
                if acc.sku_reads:
                    continue
                valid_d = [d for d in acc.depth_samples if not d.occluded]
                sees_box = any(d.box_ratio >= BOX_RATIO_CONFIRM for d in valid_d)
                # Revisit if we haven't seen enough frames yet OR if depth sees a box
                # whose SKU QR wasn't decoded in motion (gives a stationary hover read).
                if len(acc.depth_samples) < 2 or sees_box:
                    incomplete.append(c)
            if not incomplete:
                continue
            self.leg(
                (
                    layout.START + layout.BAY * col,
                    layout.ROWS[self.row - 1],
                    layout.HEIGHTS[self.tier - 1],
                ),
                yaw,
            )
            for _ in range(3):
                self.read()
                self.state()
                self.protect(np.zeros(3))
                self.send(np.zeros(3), 0)
        self.done.append([self.row, self.tier])


def git_head_sha() -> str:
    try:
        out = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=REPO_ROOT, text=True
        ).strip()
        return out
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def launch_inventory_ue(
    editor: str,
    settings_path: Path,
    plan_path: Path,
    out: Path,
) -> subprocess.Popen[Any]:
    project = REPO_ROOT / "ue5/Blocks/Blocks.uproject"
    return subprocess.Popen(
        [
            editor,
            str(project),
            "factory",
            "-game",
            f"-Warehouse={plan_path}",
            "-ExecCmds=r.AntiAliasingMethod 1,r.DepthOfFieldQuality 0,r.ScreenPercentage 100,r.Tonemapper.Sharpen 0.6",
            f"-settings={settings_path}",
            "-RenderOffscreen",
            "-ResX=480",
            "-ResY=270",
            "-nosplash",
            "-unattended",
            "-NoSound",
            f"-abslog={out / 'ue.log'}",
        ],
        cwd=project.parent,
        creationflags=subprocess.CREATE_NO_WINDOW,
    )


def run_survey(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    parser = argparse.ArgumentParser(
        description="Run UE 5.2 SKU inventory survey and export JSON for the web dashboard."
    )
    parser.add_argument("--out", type=Path, help="Output directory (defaults to sim/out/survey_...).")
    parser.add_argument(
        "--label",
        default="Штатный облёт склада",
        help="Human-readable scenario label written to inventory_result.json.",
    )
    parser.add_argument(
        "--remove-box",
        action="append",
        default=[],
        help="Remove box before flight without editing baseline (e.g. C1L41 or С2–Я1–04).",
    )
    parser.add_argument(
        "--hide-qr",
        action="append",
        default=[],
        help="Keep physical box but hide its SKU QR (e.g. C2R22 or С2–Я2–08).",
    )
    parser.add_argument(
        "--occlude-slot",
        action="append",
        default=[],
        help="Place an occluding screen in front of slot (e.g. C2L53 or С3–Я3–05).",
    )
    parser.add_argument(
        "--speed",
        type=float,
        default=0.32,
        help="AirSim ClockSpeed multiplier (lower = slower sim clock, sharper frames).",
    )
    parser.add_argument(
        "--publish-to",
        type=Path,
        help="Optional destination directory (e.g. web/public/flights/<id>) to copy JSON + evidence.",
    )
    parser.add_argument(
        "--record-quad",
        action="store_true",
        help=(
            "Continuously record synchronized 4-camera frames "
            "(cam_left, cam_right, cam_down, cam_external) plus frames.csv, "
            "track.csv, and state.csv for 2x2 investor video rendering."
        ),
    )
    parser.add_argument(
        "--editor",
        default=r"C:\Program Files\Epic Games\UE_5.2\Engine\Binaries\Win64\UnrealEditor.exe",
    )
    args = parser.parse_args(argv)

    overrides = cat.ScenarioOverrides.from_raw(
        remove_boxes=args.remove_box,
        hide_qr=args.hide_qr,
        occlude_slots=args.occlude_slot,
    )
    effective = cat.build_effective_layout(overrides)

    stamp = datetime.now().strftime("%d-%m-%Y_%H%M%S")
    flight_id = f"ue5_survey_{stamp}"
    out = (args.out or (REPO_ROOT / "sim/out" / flight_id)).resolve()
    out.mkdir(parents=True, exist_ok=True)

    layout.industrial_layout()
    settings_path = rec.configure(out, args.speed, case="clean", industrial=True)
    cfg = json.loads(settings_path.read_text(encoding="utf-8"))
    # Ensure DepthPlanar capture setting matches side camera FOV (640x360 for fast RPC).
    cams = cfg["Vehicles"][VEHICLE]["Cameras"]
    for cam_name in ("cam_left", "cam_right"):
        base_cap = dict(cams[cam_name]["CaptureSettings"][0])
        depth_cap = dict(base_cap, ImageType=1, Width=640, Height=360)
        cams[cam_name]["CaptureSettings"] = [base_cap, depth_cap]
    settings_path.write_text(json.dumps(cfg, indent=2), encoding="utf-8")

    plan_path = prepare_inventory_plan(out, cfg, effective)
    layout.scene._patch_msgpack_limits()
    import cosysairsim as a

    print(f"[survey] launching UE 5.2 -> {out}", flush=True)
    proc = launch_inventory_ue(args.editor, settings_path, plan_path, out)
    try:
        c = run.connect(a, proc)
        for _ in range(300):
            if (out / "rack.txt.ready").exists():
                break
            time.sleep(0.1)
        else:
            raise RuntimeError(
                "Warehouse module did not signal ready. Run sim/ue5/build_warehouse.ps1 first."
            )
        layout.spawn(c, a, out, industrial=True)
        # Wait for SimpleFlight kinematics to settle on the pad and SurveyLidar to deliver a fresh scan.
        deadline = time.monotonic() + 12.0
        while time.monotonic() < deadline:
            st = c.getMultirotorState(VEHICLE)
            ld = c.getLidarData("SurveyLidar", VEHICLE)
            z_rel = abs(st.kinematics_estimated.position.z_val)
            age_s = (st.timestamp - ld.time_stamp) * 1e-9
            if z_rel < 0.35 and ld.time_stamp > 0 and len(ld.point_cloud) >= 1500 and -0.05 <= age_s <= 0.25:
                break
            time.sleep(0.1)
        time.sleep(0.15)

        flight_args = argparse.Namespace(
            case="clean",
            rows=2,
            map=None,
            industrial=True,
            swap=False,
            scale_test=False,
            shifted=False,
        )
        observer = InventoryObserver(evidence_dir=out / "evidence")
        cams_thread = SurveyCameraThread(
            a, record_quad_dir=out if args.record_quad else None
        )
        cams_thread.active.set()
        cams_thread.start()
        try:
            cam_deadline = time.monotonic() + 15.0
            while cams_thread.latest_after(3) is None and time.monotonic() < cam_deadline:
                time.sleep(0.05)
            cams_thread.active.clear()
            flight = InventorySurveyFlight(
                a,
                c,
                flight_args,
                out,
                observer,
                cams_thread,
                record_quad=args.record_quad,
            )
            result = "error"
            try:
                flight.run()
                result = "landed"
            except run.Stop as exc:
                result = str(exc)
                flight.report["stop_phase"] = flight.phase
                flight.brake()
            if args.record_quad:
                # Hold settled touchdown pose briefly for a clean ending before stop.
                time.sleep(min(4.0, 1.0 / max(args.speed, 0.1)))
        finally:
            cams_thread.end.set()
            cams_thread.join(timeout=8.0)
        if cams_thread.error is not None:
            raise cams_thread.error

        if args.record_quad:
            with (out / "track.csv").open("w", encoding="utf-8", newline="") as f:
                w = csv.writer(f)
                w.writerow(
                    [
                        "time",
                        "phase",
                        "row",
                        "tier",
                        "x",
                        "y",
                        "z",
                        "vx",
                        "vy",
                        "vz",
                        "yaw",
                        "gap",
                        "age",
                    ]
                )
                w.writerows(flight.track)
            with (out / "state.csv").open("w", encoding="utf-8", newline="") as f:
                w = csv.writer(f)
                w.writerow(
                    [
                        "time",
                        "phase",
                        "row",
                        "tier",
                        "x",
                        "y",
                        "z",
                        "vx",
                        "vy",
                        "vz",
                        "qx",
                        "qy",
                        "qz",
                        "qw",
                        "confirmed_skus",
                        "observed_slots",
                    ]
                )
                w.writerows(flight.state_rows)

        flight_s = (
            float(flight.track[-1][0] - flight.track[0][0]) if flight.track else 0.0
        )
        path_m = (
            float(
                np.linalg.norm(
                    np.diff([r[4:7] for r in flight.track], axis=0), axis=1
                ).sum()
            )
            if len(flight.track) > 1
            else 0.0
        )
        passed = (
            result == "landed"
            and not flight.report["contacts"]
            and len(flight.done) == 8
            and flight.report.get("return_error_m", 1.0) < 0.12
        )
        flight_meta = {
            "status": "completed" if passed else "attention",
            "status_label": "Облёт завершён" if passed else f"Завершено: {result}",
            "result": result,
            "passed": bool(passed),
            "flight_s": round(flight_s, 2),
            "path_m": round(path_m, 2),
            "return_error_m": round(float(flight.report.get("return_error_m", 0.0)), 4),
            "minimum_gap_m": (
                round(float(flight.report["minimum_gap_m"]), 3)
                if flight.report.get("minimum_gap_m") is not None
                else None
            ),
            "contacts": len(flight.report["contacts"]),
            "aisles_completed": len(flight.done) // 4,
            "tiers_completed": len(flight.done),
            "overrides": {
                "remove_boxes": list(overrides.remove_boxes),
                "hide_qr": list(overrides.hide_qr),
                "occlude_slots": list(overrides.occlude_slots),
            },
        }
        payload = observer.build_result(
            flight_id=flight_id,
            flight_meta=flight_meta,
            source_commit=git_head_sha(),
            scenario_label=args.label,
            ground_truth=effective,
        )
        result_path = out / "inventory_result.json"
        result_path.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        flight.grid.save(out / "map.npz")

        if args.publish_to:
            pub = args.publish_to.resolve()
            pub.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(result_path, pub / "inventory_result.json")
            if (out / "evidence").exists():
                dest_ev = pub / "evidence"
                if dest_ev.exists():
                    shutil.rmtree(dest_ev)
                shutil.copytree(out / "evidence", dest_ev)

        gt_check = payload["summary"]["sensor_eval"]["ground_truth_check"]
        print(
            json.dumps(
                {
                    "out": str(out),
                    "flight": flight_meta,
                    "summary": {
                        k: v
                        for k, v in payload["summary"].items()
                        if k != "sensor_eval"
                    },
                    "ground_truth_check": {
                        k: v for k, v in gt_check.items() if k != "mismatches"
                    },
                    "mismatch_count": len(gt_check["mismatches"]),
                },
                ensure_ascii=False,
                indent=2,
            ),
            flush=True,
        )
        return 0 if passed and not gt_check["mismatches"] else 1
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                proc.kill()


if __name__ == "__main__":
    raise SystemExit(run_survey())
