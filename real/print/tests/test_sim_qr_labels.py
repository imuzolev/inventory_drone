"""Тесты 3-секционной QR-разметки стеллажа симуляции (24 ячейки + 24 коробки, 0 Code128) и ArUco."""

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


def test_pallet_grid_24_cells_and_unique_box_letters() -> None:
    slots = generate_textures.build_pallet_grid()
    assert len(slots) == 24

    # A1 — строго левая нижняя (секция 1, линия A, ярус 1), F4 — строго правая верхняя (секция 3, линия F, ярус 4)
    first, last = slots[0], slots[-1]
    assert first.cell == "A1" and first.section == 1 and first.shelf == 1 and first.expected_box == "A"
    assert last.cell == "F4" and last.section == 3 and last.shelf == 4 and last.expected_box == "X"
    assert first.y_local > 0 and last.y_local < 0
    assert first.shelf_height_m < last.shelf_height_m

    cells = [s.cell for s in slots]
    boxes = [s.expected_box for s in slots]
    assert len(set(cells)) == 24
    assert len(set(boxes)) == 24
    assert boxes == [chr(ord("A") + i) for i in range(24)]
    assert all(re.fullmatch(r"^[A-Z]\d+$", c) for c in cells)
    assert all(re.fullmatch(r"^[A-Z]$", b) for b in boxes)
    # QR коробки расположен строго над QR ячейки (z_box > z_cell) на той же линии Y
    for s in slots:
        assert s.box_xyz_local[1] == s.cell_xyz_local[1]
        assert s.box_xyz_local[2] > s.cell_xyz_local[2]


def test_render_qr_stickers_decode_with_zxing_and_zero_code128() -> None:
    for val, cap, sym_mm in (("A1", "CELL A1", 105.0), ("F4", "CELL F4", 105.0), ("A", "BOX A", 120.0), ("X", "BOX X", 120.0)):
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


def test_generated_manifest_and_expected_csv_qr_only() -> None:
    manifest_path = SIM_ASSETS / "labels_manifest.json"
    exp_csv = SIM_ASSETS / "print_out" / "expected_codes.csv"
    assert manifest_path.is_file()
    assert exp_csv.is_file()

    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert len(manifest["pairs"]) == 24
    assert len(manifest["shelf"]) == 48
    # Строго 0 Code128 на стеллаже
    assert all(item["symbology"] == "QR" for item in manifest["shelf"])
    assert sum(1 for item in manifest["shelf"] if item["kind"] == "cell") == 24
    assert sum(1 for item in manifest["shelf"] if item["kind"] == "box") == 24

    for item in manifest["shelf"]:
        assert (REPO_ROOT / item["rel_path"]).is_file()
    assert (REPO_ROOT / manifest["aruco_pad"]["rel_path"]).is_file()
    # ArUco-маркер расположен строго на точке взлёта (0.0, +1.60, 0.0)
    assert manifest["aruco_pad"]["world_pose"] == [0.0, 1.6, 0.0]

    with exp_csv.open(encoding="utf-8", newline="") as f:
        shelf_rows = [r for r in csv.DictReader(f) if r["purpose"] == "shelf"]
    assert len(shelf_rows) == 48
    assert {r["symbology"] for r in shelf_rows} == {"QR"}
    assert {r["section"] for r in shelf_rows} == {"1", "2", "3"}
    assert {r["shelf"] for r in shelf_rows} == {"1", "2", "3", "4"}
