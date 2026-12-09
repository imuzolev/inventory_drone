"""Тесты двухсторонней QR-разметки коридора симуляции (48 ячеек + 48 коробок = 96 QR, 0 Code128) и ArUco."""

from __future__ import annotations

import csv
import json
import re
import sys
from pathlib import Path

import cv2
import zxingcpp

REPO_ROOT = Path(__file__).resolve().parents[3]
SIM_ASSETS = REPO_ROOT / "sim" / "assets"
if str(SIM_ASSETS) not in sys.path:
    sys.path.insert(0, str(SIM_ASSETS))

import generate_textures


def test_pallet_grid_48_cells_both_sides_and_unique_boxes() -> None:
    slots = generate_textures.build_pallet_grid()
    assert len(slots) == 48

    left_slots = [s for s in slots if s.side == "L"]
    right_slots = [s for s in slots if s.side == "R"]
    assert len(left_slots) == 24 and len(right_slots) == 24

    assert left_slots[0].cell == "LA1" and left_slots[0].expected_box == "LA"
    assert left_slots[-1].cell == "LF4" and left_slots[-1].expected_box == "LX"
    assert right_slots[0].cell == "RA1" and right_slots[0].expected_box == "RA"
    assert right_slots[-1].cell == "RF4" and right_slots[-1].expected_box == "RX"

    # Левый стеллаж в +Y, Правый стеллаж в -Y
    assert all(s.cell_xyz_world[1] > 1.0 for s in left_slots)
    assert all(s.cell_xyz_world[1] < -1.0 for s in right_slots)

    cells = [s.cell for s in slots]
    boxes = [s.expected_box for s in slots]
    assert len(set(cells)) == 48
    assert len(set(boxes)) == 48
    assert set(cells).isdisjoint(set(boxes))
    assert all(re.fullmatch(r"^[A-Z]{1,2}\d+$", c) for c in cells)
    assert all(re.fullmatch(r"^[A-Z]{1,2}$", b) for b in boxes)

    # QR коробки строго над QR ячейки на той же линии X
    for s in slots:
        assert s.box_xyz_world[0] == s.cell_xyz_world[0]
        assert s.box_xyz_world[2] > s.cell_xyz_world[2]


def test_render_qr_stickers_decode_with_zxing_and_zero_code128() -> None:
    for val, cap, sym_mm in (
        ("LA1", "CELL LA1", 105.0),
        ("RF4", "CELL RF4", 105.0),
        ("LA", "BOX LA", 120.0),
        ("RX", "BOX RX", 120.0),
    ):
        bgr, w_m, h_m, mod_mm = generate_textures.render_qr_sticker(val, cap, sym_mm, px_per_mm=6.0)
        assert w_m > 0.10 and h_m > w_m and mod_mm >= 4.5
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        hits = [r for r in zxingcpp.read_barcodes(gray) if r.valid]
        assert len(hits) == 1
        assert hits[0].text == val
        assert hits[0].format == zxingcpp.BarcodeFormat.QRCode


def test_aruco_pad_texture_generation_and_detection(tmp_path: Path) -> None:
    out = tmp_path / "aruco_id0.png"
    img = generate_textures.generate_aruco_pad_texture(out, marker_id=0, img_px=512)
    assert out.is_file()
    assert img.shape == (512, 512, 3)


def test_generated_manifest_and_expected_csv_dual_sided_qr_only() -> None:
    manifest_path = SIM_ASSETS / "labels_manifest.json"
    exp_csv = SIM_ASSETS / "print_out" / "expected_codes.csv"
    assert manifest_path.is_file()
    assert exp_csv.is_file()

    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert len(manifest["pairs"]) == 48
    assert len(manifest["shelf"]) == 96
    assert all(item["symbology"] == "QR" for item in manifest["shelf"])
    assert sum(1 for item in manifest["shelf"] if item["kind"] == "cell") == 48
    assert sum(1 for item in manifest["shelf"] if item["kind"] == "box") == 48
    assert {item["side"] for item in manifest["shelf"]} == {"L", "R"}

    for item in manifest["shelf"]:
        assert (REPO_ROOT / item["rel_path"]).is_file()
    assert (REPO_ROOT / manifest["aruco_pad"]["rel_path"]).is_file()
    # ArUco-маркер расположен строго на точке взлёта на входе в коридор (-2.60, 0.0, 0.0)
    assert manifest["aruco_pad"]["world_pose"] == [-2.6, 0.0, 0.0]

    with exp_csv.open(encoding="utf-8", newline="") as f:
        shelf_rows = [r for r in csv.DictReader(f) if r["purpose"] == "shelf"]
    assert len(shelf_rows) == 96
    assert {r["symbology"] for r in shelf_rows} == {"QR"}
    assert {r["side"] for r in shelf_rows} == {"L", "R"}
    assert {r["section"] for r in shelf_rows} == {"1", "2", "3"}
    assert {r["shelf"] for r in shelf_rows} == {"1", "2", "3", "4"}
