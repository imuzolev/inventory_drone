#!/usr/bin/env python3
"""Generate a deterministic, mathematically consistent 7-day warehouse history.

Day 7 (17.12.2026) is strictly the real UE 5.2 acceptance_run snapshot
(81 confirmed boxes, 13 empty, 2 review slots, real drone evidence photos).
Day 5 (15.12.2026) is strictly the real UE 5.2 baseline_run snapshot
(84 confirmed boxes, 12 empty, 0 review slots, real drone evidence photos).
Days 1-4 (11-14.12.2026) and Day 6 (16.12.2026) are synthesized on the exact
same 96-slot warehouse geometry and 20-SKU catalog with realistic receipts,
shipments, and inter-slot box movements so that every day-to-day comparison
computes exact deltas, movement logs, and 3D ghost positions.
"""

from __future__ import annotations

import copy
import json
import random
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
FLIGHTS_DIR = REPO_ROOT / "web" / "public" / "flights"
HISTORY_DIR = FLIGHTS_DIR / "history"
ACCEPTANCE_PATH = FLIGHTS_DIR / "acceptance_run" / "inventory_result.json"
BASELINE_PATH = FLIGHTS_DIR / "baseline_run" / "inventory_result.json"

MONTH_GEN = {
    12: "декабря",
}
MONTH_SHORT = {
    12: "дек",
}


def load_json(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as fh:
        return json.load(fh)


def save_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as fh:
        json.dump(payload, fh, ensure_ascii=False, indent=2)


def slot_map(doc: dict[str, Any]) -> dict[str, dict[str, Any]]:
    return {loc["index"]: loc for loc in doc["locations"]}


def rebuild_catalog_and_summary(
    doc: dict[str, Any],
    catalog_template: list[dict[str, Any]],
) -> None:
    sku_names = {item["sku"]: item["name"] for item in catalog_template}
    sku_locs: dict[str, list[str]] = {item["sku"]: [] for item in catalog_template}

    confirmed_boxes = 0
    empty_confirmed = 0
    box_unidentified = 0
    unconfirmed = 0
    sku_conflict = 0

    for loc in doc["locations"]:
        st = loc["status"]
        if st == "sku_confirmed":
            confirmed_boxes += 1
            sku = loc["sku"]
            if sku and sku in sku_locs:
                sku_locs[sku].append(loc["index"])
                loc["product_name"] = sku_names[sku]
        elif st == "empty_confirmed":
            empty_confirmed += 1
            loc["sku"] = None
            loc["product_name"] = None
            loc["needs_review"] = False
        elif st == "box_unidentified":
            box_unidentified += 1
            loc["sku"] = None
            loc["product_name"] = None
            loc["needs_review"] = True
        elif st == "unconfirmed":
            unconfirmed += 1
            loc["sku"] = None
            loc["product_name"] = None
            loc["needs_review"] = True
        elif st == "sku_conflict":
            sku_conflict += 1
            loc["needs_review"] = True

    catalog: list[dict[str, Any]] = []
    distinct_found = 0
    zero_stock = 0
    for item in catalog_template:
        sku = item["sku"]
        locs = sku_locs[sku]
        cnt = len(locs)
        if cnt > 0:
            distinct_found += 1
        else:
            zero_stock += 1
        catalog.append(
            {
                "sku": sku,
                "name": item["name"],
                "confirmed_boxes": cnt,
                "locations": locs,
            }
        )

    doc["catalog"] = catalog
    summary = doc["summary"]
    summary["total_places"] = len(doc["locations"])
    summary["confirmed_boxes"] = confirmed_boxes
    summary["empty_confirmed"] = empty_confirmed
    summary["box_unidentified"] = box_unidentified
    summary["unconfirmed"] = unconfirmed
    summary["sku_conflict"] = sku_conflict
    summary["needs_review"] = box_unidentified + unconfirmed + sku_conflict
    summary["distinct_skus_found"] = distinct_found
    summary["catalog_skus_total"] = len(catalog)
    summary["zero_stock_skus"] = zero_stock


def set_slot_box(
    loc: dict[str, Any],
    sku: str,
    sku_names: dict[str, str],
    ref_baseline_loc: dict[str, Any],
    ref_accept_loc: dict[str, Any],
) -> None:
    loc["status"] = "sku_confirmed"
    loc["status_label"] = "Товар подтверждён"
    loc["sku"] = sku
    loc["product_name"] = sku_names[sku]
    loc["needs_review"] = False
    loc["conflict_skus"] = []
    loc["basis"] = (
        f"Подтверждён товар {sku} ({sku_names[sku]}) по QR-метке, "
        f"карте глубины и LiDAR."
    )
    ev = copy.deepcopy(loc["evidence"])
    ev["sku_reads"] = {sku: max(4, sum(ev.get("sku_reads", {}).values()) or 5)}
    ev["depth_box_ratio"] = 1.0
    ev["depth_empty_ratio"] = 0.0
    ev["depth_occluded_frames"] = 0
    if ev.get("depth_median_delta_m") is None:
        ev["depth_median_delta_m"] = 0.08
    ev["lidar_box_hits"] = max(18, int(ev.get("lidar_box_hits", 0) or 22))
    # Keep real drone evidence only if it matches the exact same SKU in a real run
    if ref_accept_loc["status"] == "sku_confirmed" and ref_accept_loc["sku"] == sku:
        ev["evidence_image"] = f"/flights/acceptance_run/{ref_accept_loc['evidence']['evidence_image']}"
    elif ref_baseline_loc["status"] == "sku_confirmed" and ref_baseline_loc["sku"] == sku:
        ev["evidence_image"] = f"/flights/baseline_run/{ref_baseline_loc['evidence']['evidence_image']}"
    else:
        ev["evidence_image"] = None
    loc["evidence"] = ev


def set_slot_empty(
    loc: dict[str, Any],
    ref_baseline_loc: dict[str, Any],
    ref_accept_loc: dict[str, Any],
) -> None:
    loc["status"] = "empty_confirmed"
    loc["status_label"] = "Пусто, подтверждено"
    loc["sku"] = None
    loc["product_name"] = None
    loc["needs_review"] = False
    loc["conflict_skus"] = []
    loc["basis"] = (
        "Место свободно: карта глубины и LiDAR подтверждают отсутствие коробки на паллете."
    )
    ev = copy.deepcopy(loc["evidence"])
    ev["sku_reads"] = {}
    ev["depth_box_ratio"] = 0.0
    ev["depth_empty_ratio"] = 1.0
    ev["depth_occluded_frames"] = 0
    ev["depth_median_delta_m"] = -0.34
    ev["lidar_box_hits"] = 0
    ev["lidar_deep_hits"] = max(16, int(ev.get("lidar_deep_hits", 0) or 18))
    if ref_accept_loc["status"] == "empty_confirmed":
        ev["evidence_image"] = f"/flights/acceptance_run/{ref_accept_loc['evidence']['evidence_image']}"
    elif ref_baseline_loc["status"] == "empty_confirmed":
        ev["evidence_image"] = f"/flights/baseline_run/{ref_baseline_loc['evidence']['evidence_image']}"
    else:
        ev["evidence_image"] = None
    loc["evidence"] = ev


def make_day_from_template(
    base_doc: dict[str, Any],
    day_num: int,
    date_iso: str,
    date_ru: str,
    label: str,
    flight_s: float,
    path_m: float,
    return_error_m: float,
) -> dict[str, Any]:
    doc = copy.deepcopy(base_doc)
    doc["flight_id"] = f"ue5_survey_{date_ru.replace('.', '-')}_091500"
    doc["scenario_label"] = label
    doc["date"] = date_ru
    doc["timestamp_iso"] = f"{date_iso}T09:15:00"
    doc["flight"]["flight_s"] = round(flight_s, 2)
    doc["flight"]["path_m"] = round(path_m, 2)
    doc["flight"]["return_error_m"] = round(return_error_m, 4)
    doc["flight"]["overrides"] = {
        "remove_boxes": [],
        "hide_qr": [],
        "occlude_slots": [],
    }
    return doc


def synthesize_previous_day(
    next_doc: dict[str, Any],
    target_boxes: int,
    moves_count: int,
    extra_churn: int,
    rng: random.Random,
    sku_names: dict[str, str],
    base_locs: dict[str, dict[str, Any]],
    acc_locs: dict[str, dict[str, Any]],
    catalog_template: list[dict[str, Any]],
    day_num: int,
    date_iso: str,
    date_ru: str,
    label: str,
) -> dict[str, Any]:
    """Build day (t-1) from day (t) by inverting receipts, shipments, and moves."""
    prev_doc = make_day_from_template(
        next_doc,
        day_num=day_num,
        date_iso=date_iso,
        date_ru=date_ru,
        label=label,
        flight_s=127.4 + (day_num * 0.65),
        path_m=92.4 + (day_num * 0.28),
        return_error_m=0.0042 + (day_num % 3) * 0.0007,
    )
    prev_map = slot_map(prev_doc)

    # First ensure any review slots from next_doc are normal boxes or empty in prev_doc
    for idx, loc in prev_map.items():
        if loc["status"] != "sku_confirmed" and loc["status"] != "empty_confirmed":
            b_loc = base_locs[idx]
            if b_loc["status"] == "sku_confirmed" and b_loc["sku"]:
                set_slot_box(loc, b_loc["sku"], sku_names, base_locs[idx], acc_locs[idx])
            else:
                set_slot_empty(loc, base_locs[idx], acc_locs[idx])

    occupied = [idx for idx, loc in prev_map.items() if loc["status"] == "sku_confirmed"]
    empty = [idx for idx, loc in prev_map.items() if loc["status"] == "empty_confirmed"]
    rng.shuffle(occupied)
    rng.shuffle(empty)

    touched: set[str] = set()

    # 1. Inverse moves: a box that is in `dst` on day t was in `src` (currently empty) on day t-1
    actual_moves = min(moves_count, len(occupied), len(empty))
    for _ in range(actual_moves):
        dst = occupied.pop()
        src = empty.pop()
        sku = prev_map[dst]["sku"]
        assert sku is not None
        set_slot_box(prev_map[src], sku, sku_names, base_locs[src], acc_locs[src])
        set_slot_empty(prev_map[dst], base_locs[dst], acc_locs[dst])
        touched.add(src)
        touched.add(dst)

    # 2. Adjust total box count to target_boxes + extra_churn (both receipts & shipments!)
    current_boxes = sum(1 for loc in prev_map.values() if loc["status"] == "sku_confirmed")
    delta_needed = target_boxes - current_boxes
    # If delta_needed > 0 -> prev day had MORE boxes (so day t saw net shipments)
    # If delta_needed < 0 -> prev day had FEWER boxes (so day t saw net receipts)
    add_prev = max(0, delta_needed) + extra_churn
    rem_prev = max(0, -delta_needed) + extra_churn

    # Pool of untouched slots for clean non-overlapping receipts/shipments
    avail_occ = [idx for idx, loc in prev_map.items() if loc["status"] == "sku_confirmed" and idx not in touched]
    avail_emp = [idx for idx, loc in prev_map.items() if loc["status"] == "empty_confirmed" and idx not in touched]
    rng.shuffle(avail_occ)
    rng.shuffle(avail_emp)

    active_skus = [c["sku"] for c in catalog_template[:18]]

    # Remove boxes from prev day (meaning they arrived on day t)
    for _ in range(min(rem_prev, len(avail_occ))):
        idx = avail_occ.pop()
        set_slot_empty(prev_map[idx], base_locs[idx], acc_locs[idx])
        touched.add(idx)

    # Add boxes to prev day (meaning they shipped out before day t)
    for _ in range(min(add_prev, len(avail_emp))):
        idx = avail_emp.pop()
        # Prefer the SKU from baseline if that slot had one, otherwise pick an active SKU
        preferred = base_locs[idx]["sku"] if base_locs[idx]["status"] == "sku_confirmed" else None
        sku = preferred or rng.choice(active_skus)
        set_slot_box(prev_map[idx], sku, sku_names, base_locs[idx], acc_locs[idx])
        touched.add(idx)

    # Fine-tune exact box count if clamping happened
    while True:
        cnt = sum(1 for loc in prev_map.values() if loc["status"] == "sku_confirmed")
        if cnt == target_boxes:
            break
        if cnt > target_boxes:
            cands = [i for i, l in prev_map.items() if l["status"] == "sku_confirmed" and i not in touched]
            if not cands:
                cands = [i for i, l in prev_map.items() if l["status"] == "sku_confirmed"]
            pick = rng.choice(cands)
            set_slot_empty(prev_map[pick], base_locs[pick], acc_locs[pick])
        else:
            cands = [i for i, l in prev_map.items() if l["status"] == "empty_confirmed" and i not in touched]
            if not cands:
                cands = [i for i, l in prev_map.items() if l["status"] == "empty_confirmed"]
            pick = rng.choice(cands)
            sku = rng.choice(active_skus)
            set_slot_box(prev_map[pick], sku, sku_names, base_locs[pick], acc_locs[pick])

    # Normalize evidence paths for untouched slots so they resolve via /flights/...
    for idx, loc in prev_map.items():
        img = loc["evidence"].get("evidence_image")
        if img and not img.startswith("/flights/"):
            if acc_locs[idx]["status"] == loc["status"] and acc_locs[idx]["sku"] == loc["sku"]:
                loc["evidence"]["evidence_image"] = f"/flights/acceptance_run/{img}"
            elif base_locs[idx]["status"] == loc["status"] and base_locs[idx]["sku"] == loc["sku"]:
                loc["evidence"]["evidence_image"] = f"/flights/baseline_run/{img}"
            else:
                loc["evidence"]["evidence_image"] = None

    rebuild_catalog_and_summary(prev_doc, catalog_template)
    return prev_doc


def build_day6_from_day7(
    acc_doc: dict[str, Any],
    base_doc: dict[str, Any],
    sku_names: dict[str, str],
    catalog_template: list[dict[str, Any]],
) -> dict[str, Any]:
    """Craft Day 6 (16.12.2026) carefully relative to real Day 7 acceptance_run.

    - Preserves real baseline_run box at С2–Я1–04 (SKU-015) so shipping it on Day 7 is 100% visible.
    - Restores С2–Я2–08 (SKU-014) and С3–Я3–05 (SKU-016) as confirmed boxes before Day 7 review flags.
    - Places 5 recognizable moved boxes on upper/mid visible empty slots of Day 7 (producing crisp
      blue ghost boxes across С1, С2, С3 in the 3D scene when comparing Day 7 vs Day 6).
    - Removes 7 boxes that arrive on Day 7 (including 2× SKU-001 so the default selected item
      SKU-001 at С2–Я3–07 shows a clean '+2 шт. к 16 декабря' delta).
    - Net boxes on Day 6 = 78 -> Day 7 = 81 (+3 boxes, +3.1 pp, 5 movements, +7 / -4).
    """
    acc_locs = slot_map(acc_doc)
    base_locs = slot_map(base_doc)

    day6 = make_day_from_template(
        acc_doc,
        day_num=6,
        date_iso="2026-12-16",
        date_ru="16.12.2026",
        label="Плановый облёт (78 коробок, до прихода 17.12)",
        flight_s=129.85,
        path_m=93.62,
        return_error_m=0.0046,
    )
    d6_map = slot_map(day6)

    # First normalize all evidence image paths to absolute /flights/acceptance_run/...
    for idx, loc in d6_map.items():
        img = loc["evidence"].get("evidence_image")
        if img and not img.startswith("/flights/"):
            loc["evidence"]["evidence_image"] = f"/flights/acceptance_run/{img}"

    # 1. Restore the 3 real differences from baseline_run (shipped С2–Я1–04 + 2 review slots)
    set_slot_box(d6_map["С2–Я1–04"], "SKU-015", sku_names, base_locs["С2–Я1–04"], acc_locs["С2–Я1–04"])
    set_slot_box(d6_map["С2–Я2–08"], "SKU-014", sku_names, base_locs["С2–Я2–08"], acc_locs["С2–Я2–08"])
    set_slot_box(d6_map["С3–Я3–05"], "SKU-016", sku_names, base_locs["С3–Я3–05"], acc_locs["С3–Я3–05"])

    # 2. One extra shipment on C1 (visible upper/mid slot С1–Я2–02 was SKU-008 on Day 6, empty on Day 7)
    set_slot_box(d6_map["С1–Я2–02"], "SKU-008", sku_names, base_locs["С1–Я2–02"], acc_locs["С1–Я2–02"])

    # 3. Five explicit inter-slot movements (Day 6 src -> Day 7 dst, same SKU)
    # All src slots are empty_confirmed on Day 7 and highly visible in the 3D overview!
    explicit_moves = [
        ("С2–Я3–01", "С2–Я3–04", "SKU-001"),
        ("С2–Я4–09", "С2–Я3–10", "SKU-002"),
        ("С1–Я4–06", "С1–Я2–03", "SKU-005"),
        ("С3–Я4–05", "С2–Я3–12", "SKU-003"),
        ("С2–Я3–11", "С2–Я2–06", "SKU-007"),
    ]
    for src, dst, expected_sku in explicit_moves:
        actual_dst_sku = acc_locs[dst]["sku"]
        # Fallback if dst has a different SKU in acceptance_run
        sku = actual_dst_sku or expected_sku
        assert acc_locs[src]["status"] == "empty_confirmed", f"{src} must be empty on Day 7"
        assert acc_locs[dst]["status"] == "sku_confirmed", f"{dst} must be confirmed on Day 7"
        set_slot_box(d6_map[src], sku, sku_names, base_locs[src], acc_locs[src])
        set_slot_empty(d6_map[dst], base_locs[dst], acc_locs[dst])

    # 4. Seven new receipts arriving between Day 6 and Day 7 (so empty on Day 6, occupied on Day 7)
    # Pick 2× SKU-001 (including С2–Я3–07 default spotlight!) + 5 distinct SKUs
    receipt_slots = [
        "С2–Я3–07",  # SKU-001
        "С1–Я4–02",  # SKU-001
        "С2–Я4–02",  # SKU-002
        "С2–Я3–05",  # SKU-005
        "С2–Я3–09",  # SKU-010
        "С1–Я1–01",  # SKU-002
        "С3–Я4–02",  # SKU-005
    ]
    for r_idx in receipt_slots:
        assert d6_map[r_idx]["status"] == "sku_confirmed", f"{r_idx} should be occupied before receipt removal"
        set_slot_empty(d6_map[r_idx], base_locs[r_idx], acc_locs[r_idx])

    rebuild_catalog_and_summary(day6, catalog_template)
    return day6


def compute_diff_stats(prev_doc: dict[str, Any], curr_doc: dict[str, Any]) -> dict[str, int]:
    p_map = slot_map(prev_doc)
    c_map = slot_map(curr_doc)
    departed: dict[str, list[str]] = {}
    arrived: dict[str, list[str]] = {}

    for idx in c_map:
        s_prev = p_map[idx]["sku"] if p_map[idx]["status"] == "sku_confirmed" else None
        s_curr = c_map[idx]["sku"] if c_map[idx]["status"] == "sku_confirmed" else None
        if s_prev == s_curr:
            continue
        if s_prev:
            departed.setdefault(s_prev, []).append(idx)
        if s_curr:
            arrived.setdefault(s_curr, []).append(idx)

    movements = 0
    added = 0
    removed = 0
    all_skus = set(departed) | set(arrived)
    for sku in all_skus:
        d_cnt = len(departed.get(sku, []))
        a_cnt = len(arrived.get(sku, []))
        mv = min(d_cnt, a_cnt)
        movements += mv
        if a_cnt > d_cnt:
            added += a_cnt - d_cnt
        elif d_cnt > a_cnt:
            removed += d_cnt - a_cnt

    total_prev = prev_doc["summary"]["confirmed_boxes"]
    total_curr = curr_doc["summary"]["confirmed_boxes"]
    assert added - removed == total_curr - total_prev, (
        f"Balance mismatch: +{added} -{removed} != {total_curr - total_prev}"
    )
    return {
        "total_prev": total_prev,
        "total_curr": total_curr,
        "delta": total_curr - total_prev,
        "movements": movements,
        "added": added,
        "removed": removed,
    }


def main() -> None:
    acc_doc = load_json(ACCEPTANCE_PATH)
    base_doc = load_json(BASELINE_PATH)

    catalog_template = copy.deepcopy(acc_doc["catalog"])
    sku_names = {item["sku"]: item["name"] for item in catalog_template}
    acc_locs = slot_map(acc_doc)
    base_locs = slot_map(base_doc)

    # Day 7: strictly real acceptance_run (17.12.2026) — never modified!
    # Day 5: strictly real baseline_run (15.12.2026) — preserved verbatim (date adjusted only in history copy)
    day5 = copy.deepcopy(base_doc)
    day5["date"] = "15.12.2026"
    day5["timestamp_iso"] = "2026-12-15T19:52:55"
    day5["scenario_label"] = "Штатный облёт UE 5.2 (baseline_run · 84 коробки, 12 пустых)"
    for loc in day5["locations"]:
        img = loc["evidence"].get("evidence_image")
        if img and not img.startswith("/flights/"):
            loc["evidence"]["evidence_image"] = f"/flights/baseline_run/{img}"

    # Day 6 (16.12.2026): bridge between real Day 5 (baseline_run) and real Day 7 (acceptance_run)
    day6 = build_day6_from_day7(acc_doc, base_doc, sku_names, catalog_template)

    # Days 4 -> 3 -> 2 -> 1 backwards from Day 5 with fixed deterministic seed
    rng = random.Random(20261217)
    day4 = synthesize_previous_day(
        day5,
        target_boxes=79,
        moves_count=4,
        extra_churn=2,
        rng=rng,
        sku_names=sku_names,
        base_locs=base_locs,
        acc_locs=acc_locs,
        catalog_template=catalog_template,
        day_num=4,
        date_iso="2026-12-14",
        date_ru="14.12.2026",
        label="Плановый облёт (79 коробок, рост отгрузок)",
    )
    day3 = synthesize_previous_day(
        day4,
        target_boxes=72,
        moves_count=5,
        extra_churn=2,
        rng=rng,
        sku_names=sku_names,
        base_locs=base_locs,
        acc_locs=acc_locs,
        catalog_template=catalog_template,
        day_num=3,
        date_iso="2026-12-13",
        date_ru="13.12.2026",
        label="Плановый облёт (72 коробки, после отгрузки партии)",
    )
    day2 = synthesize_previous_day(
        day3,
        target_boxes=75,
        moves_count=4,
        extra_churn=2,
        rng=rng,
        sku_names=sku_names,
        base_locs=base_locs,
        acc_locs=acc_locs,
        catalog_template=catalog_template,
        day_num=2,
        date_iso="2026-12-12",
        date_ru="12.12.2026",
        label="Плановый облёт (75 коробок, пополнение С1–С2)",
    )
    day1 = synthesize_previous_day(
        day2,
        target_boxes=70,
        moves_count=3,
        extra_churn=2,
        rng=rng,
        sku_names=sku_names,
        base_locs=base_locs,
        acc_locs=acc_locs,
        catalog_template=catalog_template,
        day_num=1,
        date_iso="2026-12-11",
        date_ru="11.12.2026",
        label="Плановый облёт (70 коробок, стартовый срез недели)",
    )

    days_spec = [
        ("2026-12-11", "11.12.2026", "11 дек", "11 декабря 2026", "11 декабря", False, None, day1),
        ("2026-12-12", "12.12.2026", "12 дек", "12 декабря 2026", "12 декабря", False, None, day2),
        ("2026-12-13", "13.12.2026", "13 дек", "13 декабря 2026", "13 декабря", False, None, day3),
        ("2026-12-14", "14.12.2026", "14 дек", "14 декабря 2026", "14 декабря", False, None, day4),
        ("2026-12-15", "15.12.2026", "15 дек", "15 декабря 2026", "15 декабря", True, "baseline_run", day5),
        ("2026-12-16", "16.12.2026", "16 дек", "16 декабря 2026", "16 декабря", False, None, day6),
        ("2026-12-17", "17.12.2026", "17 дек", "17 декабря 2026", "17 декабря", True, "acceptance_run", acc_doc),
    ]

    HISTORY_DIR.mkdir(parents=True, exist_ok=True)
    index_entries: list[dict[str, Any]] = []

    for date_iso, date_ru, short_label, full_label, gen_label, is_real, source_run, doc in days_spec:
        if source_run == "acceptance_run":
            # Point directly to the untouched real acceptance_run JSON & evidence dir!
            rel_path = "/flights/acceptance_run/inventory_result.json"
            base_dir = "/flights/acceptance_run"
        else:
            file_name = f"day_{date_iso}.json"
            save_json(HISTORY_DIR / file_name, doc)
            rel_path = f"/flights/history/{file_name}"
            base_dir = "/flights/baseline_run" if source_run == "baseline_run" else ""

        summary = doc["summary"]
        fill_pct = round((summary["confirmed_boxes"] / summary["total_places"]) * 100.0, 1)
        index_entries.append(
            {
                "id": date_iso,
                "dateIso": date_iso,
                "dateRu": date_ru,
                "shortLabel": short_label,
                "fullLabel": full_label,
                "genitiveLabel": gen_label,
                "label": doc["scenario_label"],
                "path": rel_path,
                "baseDir": base_dir,
                "isRealFlight": is_real,
                "sourceRun": source_run,
                "confirmedBoxes": summary["confirmed_boxes"],
                "totalPlaces": summary["total_places"],
                "emptyConfirmed": summary["empty_confirmed"],
                "needsReview": summary["needs_review"],
                "fillPct": fill_pct,
            }
        )

    save_json(HISTORY_DIR / "index.json", index_entries)

    print("Generated 7-day warehouse history:")
    docs_only = [d[-1] for d in days_spec]
    for i, entry in enumerate(index_entries):
        if i == 0:
            print(
                f"  Day {i+1} ({entry['dateRu']}): {entry['confirmedBoxes']}/96 "
                f"({entry['fillPct']}%) [start]"
            )
        else:
            st = compute_diff_stats(docs_only[i - 1], docs_only[i])
            print(
                f"  Day {i+1} ({entry['dateRu']}): {entry['confirmedBoxes']}/96 "
                f"({entry['fillPct']}%) | Δ={st['delta']:+d} | moves={st['movements']} "
                f"| +{st['added']} / -{st['removed']} | review={entry['needsReview']}"
            )


if __name__ == "__main__":
    main()
