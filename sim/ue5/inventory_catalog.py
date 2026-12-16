"""Warehouse 96-location schema, 20-SKU demo catalog, and baseline layout.

Geometry matches ``sim/ue5/industrial.py`` (three racks A/B/C, two 3.50 m aisles,
four tiers, six bays per face = 96 storage locations; 192 QR labels at 100% load).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any

import industrial as wh

# Exact 20-SKU demo catalog from INVENTORY_WEB_HANDOFF.md (§3).
# SKU-001..SKU-018 are stocked in the baseline warehouse; SKU-019 and SKU-020 have qty 0.
DEMO_CATALOG: tuple[dict[str, str], ...] = (
    {"sku": "SKU-001", "name": "Защитные очки"},
    {"sku": "SKU-002", "name": "Рабочие перчатки"},
    {"sku": "SKU-003", "name": "Рулетка 5 м"},
    {"sku": "SKU-004", "name": "Пузырьковый уровень"},
    {"sku": "SKU-005", "name": "Монтажный нож"},
    {"sku": "SKU-006", "name": "Изолента"},
    {"sku": "SKU-007", "name": "Кабельные стяжки"},
    {"sku": "SKU-008", "name": "Малярная лента"},
    {"sku": "SKU-009", "name": "Маркер по металлу"},
    {"sku": "SKU-010", "name": "Набор шестигранников"},
    {"sku": "SKU-011", "name": "Набор свёрл"},
    {"sku": "SKU-012", "name": "Набор бит"},
    {"sku": "SKU-013", "name": "Отрезные диски"},
    {"sku": "SKU-014", "name": "Шлифовальные круги"},
    {"sku": "SKU-015", "name": "Крепёжные уголки"},
    {"sku": "SKU-016", "name": "Анкерные болты"},
    {"sku": "SKU-017", "name": "Саморезы по дереву"},
    {"sku": "SKU-018", "name": "Шайбы М8"},
    {"sku": "SKU-019", "name": "Налобный фонарь"},
    {"sku": "SKU-020", "name": "Заклёпочник"},
)

CATALOG_BY_SKU: dict[str, str] = {item["sku"]: item["name"] for item in DEMO_CATALOG}

# Uniform cardboard box dimensions (m): width along X (bay), depth along Y, height along Z.
# Fits cleanly inside a single pallet (1.05 x 1.00 m) and below the next tier beam (clearance ~1.10 m).
UNIFORM_BOX_DIMS_M: tuple[float, float, float] = (0.76, 0.68, 0.68)
BOX_FRONT_INSET_M: float = 0.08  # Distance from rack front plane to box front face.

# Status codes shared identically by the Python pipeline and React/Babylon web dashboard.
STATUS_SKU_CONFIRMED = "sku_confirmed"
STATUS_EMPTY_CONFIRMED = "empty_confirmed"
STATUS_BOX_UNIDENTIFIED = "box_unidentified"
STATUS_UNCONFIRMED = "unconfirmed"
STATUS_SKU_CONFLICT = "sku_conflict"

STATUS_LABELS_RU: dict[str, str] = {
    STATUS_SKU_CONFIRMED: "Товар подтверждён",
    STATUS_EMPTY_CONFIRMED: "Пусто, подтверждено",
    STATUS_BOX_UNIDENTIFIED: "Коробка есть, SKU не подтверждён",
    STATUS_UNCONFIRMED: "Состояние места не подтверждено",
    STATUS_SKU_CONFLICT: "Конфликт SKU — требуется проверка",
}

# Mapping of the 4 rack faces in industrial.py to the 3 physical racks С1 (A), С2 (B), С3 (C).
# Rack С2 (B) is back-to-back: positions 01..06 face aisle 1 (1L), 07..12 face aisle 2 (2R).
# Thus C2R13 maps directly to display index С2–Я3–07.
FACE_SPECS: tuple[dict[str, Any], ...] = (
    {
        "row": 1,
        "side": "R",
        "sign": 1,
        "face_id": "1R",
        "rack_id": "S1",
        "rack_label": "С1",
        "rack_ue_name": "A",
        "pos_offset": 0,
        "aisle": 1,
    },
    {
        "row": 1,
        "side": "L",
        "sign": -1,
        "face_id": "1L",
        "rack_id": "S2",
        "rack_label": "С2",
        "rack_ue_name": "B",
        "pos_offset": 0,
        "aisle": 1,
    },
    {
        "row": 2,
        "side": "R",
        "sign": 1,
        "face_id": "2R",
        "rack_id": "S2",
        "rack_label": "С2",
        "rack_ue_name": "B",
        "pos_offset": 6,
        "aisle": 2,
    },
    {
        "row": 2,
        "side": "L",
        "sign": -1,
        "face_id": "2L",
        "rack_id": "S3",
        "rack_label": "С3",
        "rack_ue_name": "C",
        "pos_offset": 0,
        "aisle": 2,
    },
)


@dataclass(frozen=True)
class SlotSpec:
    index: str
    ascii_index: str
    cell_qr: str
    rack_id: str
    rack_label: str
    rack_ue_name: str
    face_id: str
    aisle: int
    row: int
    side: str
    sign: int
    tier: int
    col: int
    position: int
    x_m: float
    front_y_m: float
    center_y_m: float
    scan_height_m: float
    beam_z_m: float
    shelf_top_z_m: float
    box_bottom_z_m: float
    box_center_z_m: float
    box_front_y_m: float
    box_center_y_m: float

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def build_slots() -> list[SlotSpec]:
    """Return all 96 physical storage slots derived from ``industrial.py`` geometry."""
    slots: list[SlotSpec] = []
    for spec in FACE_SPECS:
        row = spec["row"]
        side = spec["side"]
        sign = spec["sign"]
        front_y = wh.ROWS[row - 1] + sign * wh.HALF
        center_y = front_y + sign * (wh.DEPTH / 2.0)
        box_front_y = front_y + sign * BOX_FRONT_INSET_M
        box_center_y = box_front_y + sign * (UNIFORM_BOX_DIMS_M[1] / 2.0)

        for tier, h in enumerate(wh.HEIGHTS, 1):
            beam_z = h - 0.27
            shelf_top_z = beam_z + 0.105
            box_bottom_z = shelf_top_z + wh.PALLET[2]
            box_center_z = box_bottom_z + UNIFORM_BOX_DIMS_M[2] / 2.0
            for col in range(1, 7):
                pos = spec["pos_offset"] + col
                x_m = wh.START + wh.BAY * (col - 1)
                cell_qr = f"C{row}{side}{col}{tier}"
                index = f"{spec['rack_label']}–Я{tier}–{pos:02d}"
                ascii_index = f"{spec['rack_id']}-T{tier}-{pos:02d}"
                slots.append(
                    SlotSpec(
                        index=index,
                        ascii_index=ascii_index,
                        cell_qr=cell_qr,
                        rack_id=spec["rack_id"],
                        rack_label=spec["rack_label"],
                        rack_ue_name=spec["rack_ue_name"],
                        face_id=spec["face_id"],
                        aisle=spec["aisle"],
                        row=row,
                        side=side,
                        sign=sign,
                        tier=tier,
                        col=col,
                        position=pos,
                        x_m=round(x_m, 4),
                        front_y_m=round(front_y, 4),
                        center_y_m=round(center_y, 4),
                        scan_height_m=round(h, 4),
                        beam_z_m=round(beam_z, 4),
                        shelf_top_z_m=round(shelf_top_z, 4),
                        box_bottom_z_m=round(box_bottom_z, 4),
                        box_center_z_m=round(box_center_z, 4),
                        box_front_y_m=round(box_front_y, 4),
                        box_center_y_m=round(box_center_y, 4),
                    )
                )
    return slots


ALL_SLOTS: tuple[SlotSpec, ...] = tuple(build_slots())
SLOTS_BY_QR: dict[str, SlotSpec] = {s.cell_qr: s for s in ALL_SLOTS}
SLOTS_BY_INDEX: dict[str, SlotSpec] = {s.index: s for s in ALL_SLOTS}
SLOTS_BY_ASCII: dict[str, SlotSpec] = {s.ascii_index: s for s in ALL_SLOTS}


def resolve_cell_qr(identifier: str) -> str:
    """Resolve a cell QR (`C2R13`), display index (`С2–Я3–07`), or ASCII (`S2-T3-07`)."""
    raw = identifier.strip()
    if raw in SLOTS_BY_QR:
        return raw
    if raw in SLOTS_BY_INDEX:
        return SLOTS_BY_INDEX[raw].cell_qr
    norm = raw.replace("-", "–").replace("—", "–").upper()
    if norm in SLOTS_BY_INDEX:
        return SLOTS_BY_INDEX[norm].cell_qr
    upper = raw.upper()
    if upper in SLOTS_BY_ASCII:
        return SLOTS_BY_ASCII[upper].cell_qr
    raise KeyError(f"Unknown storage slot identifier: {identifier!r}")


# Deterministic baseline demo stock layout:
# - 96 total storage locations across 3 racks (С1: 24, С2: 48, С3: 24)
# - 12 empty locations spread across all 3 racks and 4 tiers (None value)
# - 84 boxes across SKU-001..SKU-018 with varying quantities (1..9 per SKU)
# - Same SKU placed on different racks & tiers AND in adjacent bays visible in one frame:
#     * SKU-001 on C1L21 & C1L31 (С2–Я1–02 & С2–Я1–03, adjacent in Aisle 1 Tier 1)
#     * SKU-005 on C1R21 & C1R31 (С1–Я1–02 & С1–Я1–03, adjacent in Aisle 1 Tier 1)
#     * SKU-002 on C2R32 & C2R42 (С2–Я2–09 & С2–Я2–10, adjacent in Aisle 2 Tier 2)
#     * SKU-007 on C2L23 & C2L33 (С3–Я3–02 & С3–Я3–03, adjacent in Aisle 2 Tier 3)
# - SKU-019 and SKU-020 are intentionally absent (0 boxes).
EMPTY_BASELINE_CELLS: frozenset[str] = frozenset(
    {
        # С1 (A, 1R) - 3 empty slots
        "C1R51",  # С1–Я1–05
        "C1R22",  # С1–Я2–02
        "C1R64",  # С1–Я4–06
        # С2 face 1 (B, 1L) - 3 empty slots
        "C1L61",  # С2–Я1–06
        "C1L42",  # С2–Я2–04
        "C1L13",  # С2–Я3–01
        # С2 face 2 (B, 2R) - 3 empty slots
        "C2R21",  # С2–Я1–08
        "C2R53",  # С2–Я3–11
        "C2R34",  # С2–Я4–09
        # С3 (C, 2L) - 3 empty slots
        "C2L31",  # С3–Я1–03
        "C2L12",  # С3–Я2–01
        "C2L54",  # С3–Я4–05
    }
)


def _build_baseline_stock() -> dict[str, str | None]:
    """Build deterministic 96-slot assignment (84 stocked, 12 empty)."""
    # Target counts for SKU-001..SKU-018 summing to 84 boxes.
    target_counts: list[tuple[str, int]] = [
        ("SKU-001", 8),
        ("SKU-002", 7),
        ("SKU-003", 6),
        ("SKU-004", 5),
        ("SKU-005", 7),
        ("SKU-006", 5),
        ("SKU-007", 6),
        ("SKU-008", 4),
        ("SKU-009", 4),
        ("SKU-010", 5),
        ("SKU-011", 4),
        ("SKU-012", 4),
        ("SKU-013", 4),
        ("SKU-014", 3),
        ("SKU-015", 4),
        ("SKU-016", 3),
        ("SKU-017", 3),
        ("SKU-018", 2),
    ]
    assert sum(c for _, c in target_counts) == len(ALL_SLOTS) - len(EMPTY_BASELINE_CELLS)

    stock: dict[str, str | None] = {s.cell_qr: None for s in ALL_SLOTS}

    # Explicit anchor placements guaranteeing adjacent same-SKU pairs in one camera frame
    # AND cross-rack / cross-tier distribution for key demo items.
    pinned: dict[str, str] = {
        # Adjacent pair in Aisle 1 Tier 1 on Rack С2 + other racks/tiers
        "C1L21": "SKU-001",  # С2–Я1–02
        "C1L31": "SKU-001",  # С2–Я1–03 (adjacent in same frame!)
        "C1R42": "SKU-001",  # С1–Я2–04
        "C2R13": "SKU-001",  # С2–Я3–07 (doc example index!)
        "C2L41": "SKU-001",  # С3–Я1–04
        # Adjacent pair in Aisle 1 Tier 1 on Rack С1 + other racks/tiers
        "C1R21": "SKU-005",  # С1–Я1–02
        "C1R31": "SKU-005",  # С1–Я1–03 (adjacent in same frame!)
        "C1L53": "SKU-005",  # С2–Я3–05
        "C2L24": "SKU-005",  # С3–Я4–02
        # Adjacent pair in Aisle 2 Tier 2 on Rack С2 + other racks/tiers
        "C2R32": "SKU-002",  # С2–Я2–09
        "C2R42": "SKU-002",  # С2–Я2–10 (adjacent in same frame!)
        "C1R11": "SKU-002",  # С1–Я1–01
        "C2L62": "SKU-002",  # С3–Я2–06
        # Adjacent pair in Aisle 2 Tier 3 on Rack С3
        "C2L23": "SKU-007",  # С3–Я3–02
        "C2L33": "SKU-007",  # С3–Я3–03 (adjacent in same frame!)
        "C1L11": "SKU-007",  # С2–Я1–01
    }

    remaining_counts = dict(target_counts)
    for cell_qr, sku in pinned.items():
        assert cell_qr not in EMPTY_BASELINE_CELLS
        stock[cell_qr] = sku
        remaining_counts[sku] -= 1

    # Round-robin across remaining SKUs interleaved across racks/tiers so each SKU
    # appears across multiple racks and tiers.
    pool: list[str] = []
    while any(v > 0 for v in remaining_counts.values()):
        for sku, _ in target_counts:
            if remaining_counts[sku] > 0:
                pool.append(sku)
                remaining_counts[sku] -= 1

    # Order unassigned occupied cells cycling S1 -> S2 -> S3 across tiers so every
    # stocked SKU (even qty 2) spans at least two different racks and tiers.
    rack_order = {"S1": 0, "S2": 1, "S3": 2}
    unassigned = sorted(
        (
            s
            for s in ALL_SLOTS
            if s.cell_qr not in EMPTY_BASELINE_CELLS and stock[s.cell_qr] is None
        ),
        key=lambda s: (s.col, s.tier, rack_order[s.rack_id], s.face_id),
    )
    assert len(unassigned) == len(pool)
    for slot, sku in zip(unassigned, pool, strict=True):
        stock[slot.cell_qr] = sku

    return stock


DEMO_STOCK_LAYOUT: dict[str, str | None] = _build_baseline_stock()


@dataclass(frozen=True)
class ScenarioOverrides:
    """Non-destructive pre-flight overrides applied on top of DEMO_STOCK_LAYOUT."""

    remove_boxes: tuple[str, ...] = ()
    hide_qr: tuple[str, ...] = ()
    occlude_slots: tuple[str, ...] = ()

    @classmethod
    def from_raw(
        cls,
        remove_boxes: list[str] | tuple[str, ...] = (),
        hide_qr: list[str] | tuple[str, ...] = (),
        occlude_slots: list[str] | tuple[str, ...] = (),
    ) -> ScenarioOverrides:
        return cls(
            remove_boxes=tuple(resolve_cell_qr(x) for x in remove_boxes),
            hide_qr=tuple(resolve_cell_qr(x) for x in hide_qr),
            occlude_slots=tuple(resolve_cell_qr(x) for x in occlude_slots),
        )


def build_effective_layout(
    overrides: ScenarioOverrides | None = None,
) -> dict[str, dict[str, Any]]:
    """Return physical ground-truth state per cell_qr for scene generation & evaluation."""
    ov = overrides or ScenarioOverrides()
    removed = set(ov.remove_boxes)
    hidden = set(ov.hide_qr)
    occluded = set(ov.occlude_slots)

    effective: dict[str, dict[str, Any]] = {}
    for slot in ALL_SLOTS:
        baseline_sku = DEMO_STOCK_LAYOUT[slot.cell_qr]
        has_box = baseline_sku is not None and slot.cell_qr not in removed
        sku = baseline_sku if has_box else None
        qr_visible = has_box and slot.cell_qr not in hidden
        is_occluded = slot.cell_qr in occluded

        if is_occluded:
            expected_status = STATUS_UNCONFIRMED
        elif not has_box:
            expected_status = STATUS_EMPTY_CONFIRMED
        elif not qr_visible:
            expected_status = STATUS_BOX_UNIDENTIFIED
        else:
            expected_status = STATUS_SKU_CONFIRMED

        effective[slot.cell_qr] = {
            "index": slot.index,
            "cell_qr": slot.cell_qr,
            "baseline_sku": baseline_sku,
            "has_box": has_box,
            "sku": sku,
            "qr_visible": qr_visible,
            "occluded": is_occluded,
            "expected_status": expected_status,
            "removed_before_flight": baseline_sku is not None and slot.cell_qr in removed,
        }
    return effective


def layout_summary(effective: dict[str, dict[str, Any]] | None = None) -> dict[str, Any]:
    """Compute counts of places, boxes, empty places, and physical QR labels."""
    eff = effective or build_effective_layout()
    total_places = len(eff)
    boxes = sum(1 for v in eff.values() if v["has_box"])
    empty_places = total_places - boxes
    shelf_qrs = total_places
    box_qrs = sum(1 for v in eff.values() if v["has_box"] and v["qr_visible"])
    return {
        "total_places": total_places,
        "full_load_qr_capacity": total_places * 2,
        "boxes_physical": boxes,
        "empty_places": empty_places,
        "shelf_qr_labels": shelf_qrs,
        "box_qr_labels": box_qrs,
        "total_physical_qr_labels": shelf_qrs + box_qrs,
    }


def warehouse_geometry_schema() -> dict[str, Any]:
    """Export metric warehouse geometry so 3D web scene matches UE 5.2 1:1."""
    racks = [
        {
            "rack_id": "S1",
            "rack_label": "С1",
            "ue_name": "A",
            "double_sided": False,
            "center_x_m": round(wh.CENTER, 4),
            "center_y_m": round(wh.ROWS[0] + wh.HALF + wh.DEPTH / 2.0, 4),
            "length_x_m": round(6 * wh.BAY, 4),
            "depth_y_m": round(wh.DEPTH, 4),
            "height_z_m": 5.85,
            "faces": ["1R"],
        },
        {
            "rack_id": "S2",
            "rack_label": "С2",
            "ue_name": "B",
            "double_sided": True,
            "center_x_m": round(wh.CENTER, 4),
            "center_y_m": round(sum(wh.ROWS) / 2.0, 4),
            "length_x_m": round(6 * wh.BAY, 4),
            "depth_y_m": round(2 * wh.DEPTH + 0.12, 4),
            "height_z_m": 5.85,
            "faces": ["1L", "2R"],
        },
        {
            "rack_id": "S3",
            "rack_label": "С3",
            "ue_name": "C",
            "double_sided": False,
            "center_x_m": round(wh.CENTER, 4),
            "center_y_m": round(wh.ROWS[1] - wh.HALF - wh.DEPTH / 2.0, 4),
            "length_x_m": round(6 * wh.BAY, 4),
            "depth_y_m": round(wh.DEPTH, 4),
            "height_z_m": 5.85,
            "faces": ["2L"],
        },
    ]
    return {
        "aisles_y_m": [round(y, 4) for y in wh.ROWS],
        "aisle_width_m": round(2 * wh.HALF, 4),
        "half_aisle_m": round(wh.HALF, 4),
        "bay_width_m": round(wh.BAY, 4),
        "center_x_m": round(wh.CENTER, 4),
        "start_x_m": round(wh.START, 4),
        "end_x_m": round(wh.END, 4),
        "rack_depth_m": round(wh.DEPTH, 4),
        "tier_heights_m": [round(h, 4) for h in wh.HEIGHTS],
        "beam_heights_m": [round(h - 0.27, 4) for h in wh.HEIGHTS],
        "shelf_top_heights_m": [round(h - 0.27 + 0.105, 4) for h in wh.HEIGHTS],
        "pallet_dims_m": list(wh.PALLET),
        "box_dims_m": list(UNIFORM_BOX_DIMS_M),
        "box_front_inset_m": BOX_FRONT_INSET_M,
        "home_pad_xy_m": [round(wh.LANE, 4), round(wh.HOME, 4)],
        "racks": racks,
    }
