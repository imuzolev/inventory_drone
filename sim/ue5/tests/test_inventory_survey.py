"""Offline unit tests for SKU catalog, 96-slot layout, depth observer, and JSON export."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import industrial as wh
import inventory_catalog as cat
import inventory_survey as srv
from aisles_scene import FLOOR


def _yaw_quat(yaw_deg: float) -> np.ndarray:
    half = math.radians(yaw_deg) / 2.0
    return np.array([0.0, 0.0, math.sin(half), math.cos(half)], dtype=float)


def test_catalog_and_96_slot_layout() -> None:
    assert len(cat.DEMO_CATALOG) == 20
    assert len(cat.ALL_SLOTS) == 96
    assert cat.SLOTS_BY_QR["C2R13"].index == "С2–Я3–07"
    assert cat.resolve_cell_qr("С2–Я3–07") == "C2R13"
    assert cat.resolve_cell_qr("S2-T3-07") == "C2R13"
    assert cat.resolve_cell_qr("C2R13") == "C2R13"

    by_rack = {r: sum(1 for s in cat.ALL_SLOTS if s.rack_id == r) for r in ("S1", "S2", "S3")}
    assert by_rack == {"S1": 24, "S2": 48, "S3": 24}

    summary = cat.layout_summary()
    assert summary["total_places"] == 96
    assert summary["full_load_qr_capacity"] == 192
    assert summary["boxes_physical"] == 84
    assert summary["empty_places"] == 12
    assert summary["total_physical_qr_labels"] == 180

    # SKU-001..SKU-018 all placed across multiple racks; SKU-019 & SKU-020 at 0.
    counts = {item["sku"]: 0 for item in cat.DEMO_CATALOG}
    racks_per_sku: dict[str, set[str]] = {item["sku"]: set() for item in cat.DEMO_CATALOG}
    for slot in cat.ALL_SLOTS:
        sku = cat.DEMO_STOCK_LAYOUT[slot.cell_qr]
        if sku is not None:
            counts[sku] += 1
            racks_per_sku[sku].add(slot.rack_id)
    assert counts["SKU-019"] == 0
    assert counts["SKU-020"] == 0
    for i in range(1, 19):
        sku = f"SKU-{i:03d}"
        assert counts[sku] >= 2
        assert len(racks_per_sku[sku]) >= 2

    # Same SKU placed in adjacent bays for single-frame duplicate testing.
    assert cat.DEMO_STOCK_LAYOUT["C1L21"] == "SKU-001"
    assert cat.DEMO_STOCK_LAYOUT["C1L31"] == "SKU-001"


def test_uniform_box_geometry_and_label_decoding(tmp_path: Path) -> None:
    eff = cat.build_effective_layout()
    parts = [line.split() for line in srv.inventory_geometry(tmp_path, eff)]
    boxes = [p for p in parts if "SM_box_04" in p[0]]
    pallets = [p for p in parts if "SM_wooden_pallet" in p[0]]
    assert len(boxes) == 84
    assert len(pallets) == 84
    # Every box has identical dimensions
    dims = {tuple(map(float, p[6:9])) for p in boxes}
    assert dims == {cat.UNIFORM_BOX_DIMS_M}

    # Check label round-trip decoding for cell and SKU labels
    for code in ("C2R13", "C1L21", "SKU-001", "SKU-018", "SKU-020"):
        dets = srv.decode_qr_instances(srv.sku_label_image(code))
        assert [d.text for d in dets] == [code]


def test_same_frame_duplicate_sku_and_deduplication() -> None:
    # Build a synthetic 1280x720 image showing TWO adjacent cells both carrying SKU-001!
    canvas = np.full((720, 1280, 3), 210, np.uint8)
    for x0, cell_code, sku_code in (
        (180, "C1L21", "SKU-001"),
        (760, "C1L31", "SKU-001"),
    ):
        cell_img = srv.sku_label_image(cell_code)
        sku_img = srv.sku_label_image(sku_code)
        cell_sm = np.ascontiguousarray(cell_img[::3, ::3])
        sku_sm = np.ascontiguousarray(sku_img[::3, ::3])
        h, w = cell_sm.shape[:2]
        canvas[500 : 500 + h, x0 : x0 + w] = cell_sm
        canvas[140 : 140 + h, x0 : x0 + w] = sku_sm

    dets = srv.decode_qr_instances(canvas)
    assert len(dets) == 4
    pairs = srv.associate_sku_instances(dets)
    assert {(c.text, s.text) for c, s in pairs} == {
        ("C1L21", "SKU-001"),
        ("C1L31", "SKU-001"),
    }


def test_camera_projection_and_all_observation_statuses() -> None:
    obs = srv.InventoryObserver(evidence_dir=None)
    blank = np.full((720, 1280, 3), 180, np.uint8)

    # Helper to place drone directly opposite a slot in its aisle
    def pose_for(slot: cat.SlotSpec) -> tuple[np.ndarray, np.ndarray, str]:
        # Fly at yaw=0 -> cam_left looks -Y (sign=-1), cam_right looks +Y (sign=+1)
        aisle_y = wh.ROWS[slot.row - 1]
        drone_pos = np.array([slot.x_m, aisle_y, FLOOR - slot.scan_height_m], dtype=float)
        cam = "cam_right" if slot.sign == 1 else "cam_left"
        return drone_pos, _yaw_quat(0.0), cam

    # 1) Confirmed SKU: box depth (~1.68 m) + repeated reads of same (cell, SKU) -> qty 1
    s_ok = cat.SLOTS_BY_QR["C1R11"]
    pos, q, cam = pose_for(s_ok)
    d_rack = abs(s_ok.front_y_m - (pos[1] + srv.SIDE_CAM_EXTRINSICS[cam][0][1]))
    depth_box = np.full((720, 1280), d_rack + 0.08, dtype=np.float32)
    # Place readable C1R11 + SKU-002 in frame
    frame_ok = blank.copy()
    c_img = srv.sku_label_image("C1R11")[::3, ::3]
    s_img = srv.sku_label_image("SKU-002")[::3, ::3]
    h, w = c_img.shape[:2]
    frame_ok[500 : 500 + h, 560 : 560 + w] = c_img
    frame_ok[140 : 140 + h, 560 : 560 + w] = s_img
    for seq in (1, 2, 3):
        obs.observe_camera_frame(seq, cam, frame_ok, depth_box, pos, q)

    # 2) Confirmed empty: free space past shelf rear (d_rack + 1.25 m), no box QR
    s_empty = cat.SLOTS_BY_QR["C1R51"]
    pos, q, cam = pose_for(s_empty)
    depth_empty = np.full((720, 1280), d_rack + 1.25, dtype=np.float32)
    obs.observe_camera_frame(4, cam, blank, depth_empty, pos, q)
    obs.observe_camera_frame(5, cam, blank, depth_empty, pos, q)

    # 3) Box present, SKU unreadable: box depth present, NO SKU QR
    s_noqr = cat.SLOTS_BY_QR["C2R22"]
    pos, q, cam = pose_for(s_noqr)
    obs.observe_camera_frame(6, cam, blank, depth_box, pos, q)
    obs.observe_camera_frame(7, cam, blank, depth_box, pos, q)

    # 4) Occluded slot: barrier closer than rack front (d_rack - 0.35 m) -> unconfirmed!
    s_occ = cat.SLOTS_BY_QR["C2L53"]
    pos, q, cam = pose_for(s_occ)
    depth_occ = np.full((720, 1280), d_rack - 0.35, dtype=np.float32)
    obs.observe_camera_frame(8, cam, blank, depth_occ, pos, q)
    obs.observe_camera_frame(9, cam, blank, depth_occ, pos, q)

    # 5) Conflict: two different SKUs assigned to same cell in one flight
    s_conf = cat.SLOTS_BY_QR["C1L41"]
    pos, q, cam = pose_for(s_conf)
    for seq, sku_code in ((10, "SKU-003"), (11, "SKU-004")):
        f_conf = blank.copy()
        f_conf[500 : 500 + h, 560 : 560 + w] = srv.sku_label_image("C1L41")[::3, ::3]
        f_conf[140 : 140 + h, 560 : 560 + w] = srv.sku_label_image(sku_code)[::3, ::3]
        obs.observe_camera_frame(seq, cam, f_conf, depth_box, pos, q)

    res = obs.build_result(
        flight_id="test_flight",
        flight_meta={"status": "completed", "passed": True},
        source_commit="test",
        scenario_label="test",
    )
    by_qr = {loc["cell_qr"]: loc for loc in res["locations"]}
    assert by_qr["C1R11"]["status"] == cat.STATUS_SKU_CONFIRMED
    assert by_qr["C1R11"]["sku"] == "SKU-002"
    assert by_qr["C1R11"]["evidence"]["sku_reads"]["SKU-002"] == 3

    assert by_qr["C1R51"]["status"] == cat.STATUS_EMPTY_CONFIRMED
    assert by_qr["C1R51"]["sku"] is None

    assert by_qr["C2R22"]["status"] == cat.STATUS_BOX_UNIDENTIFIED
    assert by_qr["C2R22"]["needs_review"] is True

    assert by_qr["C2L53"]["status"] == cat.STATUS_UNCONFIRMED
    assert by_qr["C2L53"]["needs_review"] is True

    assert by_qr["C1L41"]["status"] == cat.STATUS_SKU_CONFLICT
    assert by_qr["C1L41"]["conflict_skus"] == ["SKU-003", "SKU-004"]
    assert by_qr["C1L41"]["sku"] is None

    # Catalog totals: SKU-002 has exactly 1 box (not 3!), conflicted SKUs have 0.
    cat_by_sku = {row["sku"]: row for row in res["catalog"]}
    assert len(res["catalog"]) == 20
    assert cat_by_sku["SKU-002"]["confirmed_boxes"] == 1
    assert cat_by_sku["SKU-003"]["confirmed_boxes"] == 0
    assert cat_by_sku["SKU-004"]["confirmed_boxes"] == 0
    assert cat_by_sku["SKU-019"]["confirmed_boxes"] == 0
    assert cat_by_sku["SKU-020"]["confirmed_boxes"] == 0


def test_overrides_do_not_mutate_baseline() -> None:
    before = dict(cat.DEMO_STOCK_LAYOUT)
    ov = cat.ScenarioOverrides.from_raw(
        remove_boxes=["С2–Я1–04"],
        hide_qr=["С2–Я2–08"],
        occlude_slots=["С3–Я3–05"],
    )
    eff = cat.build_effective_layout(ov)
    assert cat.DEMO_STOCK_LAYOUT == before
    assert eff["C1L41"]["expected_status"] == cat.STATUS_EMPTY_CONFIRMED
    assert eff["C1L41"]["removed_before_flight"] is True
    assert eff["C2R22"]["expected_status"] == cat.STATUS_BOX_UNIDENTIFIED
    assert eff["C2L53"]["expected_status"] == cat.STATUS_UNCONFIRMED
    assert cat.layout_summary(eff)["boxes_physical"] == 83


def test_smooth_time_map_is_monotonic_and_realtime_at_ends() -> None:
    import render_investor_demo as rid

    sim_times = rid.build_smooth_time_map(
        t_start=10.0,
        t_end=142.0,
        target_duration_s=50.0,
        fps=30,
        takeoff_real_s=5.5,
        landing_real_s=7.5,
    )
    assert len(sim_times) == 1500
    assert sim_times[0] == 10.0
    assert 141.5 < sim_times[-1] <= 142.0
    diffs = np.diff(sim_times)
    assert np.all(diffs > 0)
    # Near takeoff and landing, speed should be ~1.0x (dt_sim / dt_out ~= 1.0)
    assert 0.95 <= float(diffs[10] * 30.0) <= 1.05
    assert 0.95 <= float(diffs[-10] * 30.0) <= 1.05
    # In the middle cruise, speed should be smoothly accelerated (> 2.0x)
    assert float(diffs[len(diffs) // 2] * 30.0) > 2.2
