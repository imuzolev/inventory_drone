"""Привязка пар «паллетоместо ↔ коробка» и экспорт результатов инвентаризации в Excel (.xlsx).

Модуль используется из `make_report.py --xlsx <path>` и напрямую в тестах.
`openpyxl` импортируется лениво только при вызове `export_xlsx()`, поэтому базовый
Markdown-отчёт (`make_report.py`) остаётся без обязательных сторонних зависимостей.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Any

CELL_PATTERN = re.compile(r"^[A-Z]{1,2}\d+$", re.ASCII)
BOX_PATTERN = re.compile(r"^[A-Z]{1,2}$", re.ASCII)


def classify_qr(value: str) -> str:
    """Классифицировать QR-код стеллажа: `cell` (`A1`/`LA1`..), `box` (`A`/`LA`..) или `other`."""
    if CELL_PATTERN.fullmatch(value):
        return "cell"
    if BOX_PATTERN.fullmatch(value):
        return "box"
    return "other"


def parse_bbox_px(raw: str | None) -> tuple[float, float, float, float] | None:
    """Разобрать `bbox_px` (`x,y,w,h`) в `(cx, cy, w, h)`."""
    if not raw:
        return None
    parts = [p.strip() for p in raw.split(",")]
    if len(parts) != 4:
        return None
    try:
        x, y, w, h = (float(p) for p in parts)
    except ValueError:
        return None
    if w <= 0 or h <= 0:
        return None
    return x + w * 0.5, y + h * 0.5, w, h


def _parse_float(raw: str | None) -> float | None:
    if raw is None or raw == "" or raw == "None":
        return None
    try:
        return float(raw)
    except ValueError:
        return None


@dataclass(frozen=True)
class _Obs:
    value: str
    t_unix: float | None
    time_utc: str
    frame: str
    reads: int
    bbox: tuple[float, float, float, float] | None  # (cx, cy, w, h)
    source_id: str = ""


@dataclass(frozen=True)
class PalletMatch:
    cell: str
    expected_box: str
    observed_box: str
    section: int
    line: str
    shelf: int
    shelf_height_m: float | None
    fact_alt_m: float | None
    status: str  # "OK" | "не найдено" | "несовпадение"
    cell_found: bool
    box_found: bool
    cell_reads: int
    box_reads: int
    first_time_utc: str
    evidence_frame: str
    note: str
    side: str = ""


@dataclass(frozen=True)
class PairingSummary:
    records: tuple[PalletMatch, ...]
    total_cells: int
    found_cells: int
    total_boxes: int
    found_boxes: int
    matched_ok: int
    missing_count: int
    mismatch_count: int
    unpaired_boxes: tuple[str, ...]
    foreign_codes: tuple[tuple[str, str], ...]


def _extract_expected_pallets(expected_rows: list[dict[str, str]]) -> list[dict[str, Any]]:
    """Собрать список ожидаемых паллетомест из `expected_codes.csv`.

    Поддерживает как новую 3-секционную QR-схему (`kind=cell/box`, колонки `cell`/`expected_box`),
    так и обратную совместимость со старым `expected_codes.csv` (по `value`).
    """
    has_cell_meta = any(
        (r.get("kind") == "cell" or r.get("cell")) for r in expected_rows
    )
    if has_cell_meta:
        by_cell: dict[str, dict[str, Any]] = {}
        for r in expected_rows:
            cell = (r.get("cell") or (r["value"] if r.get("kind") == "cell" else "")).strip()
            if not cell:
                continue
            rec = by_cell.setdefault(
                cell,
                {
                    "side": (r.get("side") or "").strip(),
                    "cell": cell,
                    "expected_box": "",
                    "section": int(r.get("section") or r.get("column") or 0),
                    "line": (r.get("line") or re.sub(r"\d+$", "", cell)).strip(),
                    "shelf": int(r.get("shelf") or 0),
                    "shelf_height_m": _parse_float(r.get("shelf_height_m")),
                },
            )
            if r.get("expected_box"):
                rec["expected_box"] = r["expected_box"].strip()
            elif r.get("kind") == "box":
                rec["expected_box"] = r["value"].strip()
        return sorted(
            by_cell.values(),
            key=lambda item: (item["side"], item["section"], item["line"], item["shelf"], item["cell"]),
        )

    # Fallback: legacy expected_codes.csv без cell/box — группируем уникальные значения
    seen_vals: list[dict[str, Any]] = []
    added: set[str] = set()
    for r in expected_rows:
        val = r["value"].strip()
        if val in added:
            continue
        added.add(val)
        seen_vals.append(
            {
                "side": (r.get("side") or "").strip(),
                "cell": val,
                "expected_box": val,
                "section": int(r.get("column") or 0),
                "line": "",
                "shelf": int(r.get("shelf") or 0),
                "shelf_height_m": _parse_float(r.get("shelf_height_m")),
            }
        )
    return seen_vals


def pair_cells_and_boxes(
    scan_rows: list[Any],
    expected_rows: list[dict[str, str]],
    *,
    telemetry: Any = None,
    extra_lag_s: float = 0.0,
    interpolate_alt_fn: Any = None,
) -> PairingSummary:
    """Сопоставить распознанные QR ячеек и QR коробок по геометрии bbox и времени кадра.

    Привязка строится строго по фактическим наблюдениям из `scan_*.csv` (bbox + время),
    без подстановки `expected_box`, а затем сверяется с эталоном `expected_codes.csv`.
    """
    pallets = _extract_expected_pallets(expected_rows)
    exp_key_set = {(r["value"], r["symbology"]) for r in expected_rows}

    cell_obs: dict[str, list[_Obs]] = {}
    box_obs: dict[str, list[_Obs]] = {}
    all_seen_qr: dict[str, list[_Obs]] = {}
    foreign_set: set[tuple[str, str]] = set()

    for sr in scan_rows:
        f = sr.fields
        val = (f.get("value") or "").strip()
        sym = (f.get("symbology") or "").strip()
        if (val, sym) not in exp_key_set:
            foreign_set.add((val, sym))
        if sym != "QR":
            continue
        obs = _Obs(
            value=val,
            t_unix=_parse_float(f.get("t_unix")),
            time_utc=(f.get("time_utc") or "").strip(),
            frame=(f.get("frame") or "").strip(),
            reads=sr.reads,
            bbox=parse_bbox_px(f.get("bbox_px")),
            source_id=getattr(sr, "source_id", "") or sr.file,
        )
        all_seen_qr.setdefault(val, []).append(obs)
        kind = classify_qr(val)
        if kind == "cell":
            cell_obs.setdefault(val, []).append(obs)
        elif kind == "box":
            box_obs.setdefault(val, []).append(obs)

    # --- 1. Первичная привязка по взаимному расположению bbox в одном/соседнем кадре ---
    pair_score: dict[tuple[str, str], float] = {}
    pair_hits: dict[tuple[str, str], int] = {}

    for c_val, c_list in cell_obs.items():
        for b_val, b_list in box_obs.items():
            for co in c_list:
                for bo in b_list:
                    # Не смешиваем наблюдения из разных камер (левая + правая одновременно).
                    if co.source_id and bo.source_id and co.source_id != bo.source_id:
                        continue
                    same_frame = bool(co.frame and bo.frame and co.frame == bo.frame)
                    dt: float | None = None
                    if co.t_unix is not None and bo.t_unix is not None:
                        dt = abs(co.t_unix - bo.t_unix)
                    if not same_frame and (dt is None or dt > 0.45):
                        continue
                    if co.bbox is None or bo.bbox is None:
                        continue
                    ccx, ccy, cw, ch = co.bbox
                    bcx, bcy, bw, bh = bo.bbox
                    ref_w = max(cw, bw, 40.0)
                    ref_h = max(ch, bh, 40.0)
                    dx = abs(bcx - ccx)
                    # На стеллаже QR коробки расположен над QR ячейки -> в кадре bcy < ccy (dy > 0)
                    dy = ccy - bcy
                    if dx > max(2.2 * ref_w, 260.0):
                        continue
                    if dy < -0.5 * ref_h or dy > max(3.6 * ref_h, 520.0):
                        continue
                    time_bonus = 1.6 if (same_frame or (dt is not None and dt <= 0.03)) else 1.0
                    vert_penalty = 3.0 if dy <= 0.0 else 0.0
                    norm_dx = dx / ref_w
                    norm_dy_err = abs(dy - 2.0 * ref_h) / ref_h
                    weight = time_bonus / (1.0 + 1.6 * norm_dx + 0.55 * norm_dy_err + vert_penalty)
                    key = (c_val, b_val)
                    pair_score[key] = pair_score.get(key, 0.0) + weight
                    pair_hits[key] = pair_hits.get(key, 0) + 1

    assigned_box_for: dict[str, str] = {}
    assigned_note_for: dict[str, str] = {}
    used_boxes: set[str] = set()

    for (c_val, b_val), _score in sorted(
        pair_score.items(), key=lambda kv: (kv[1], pair_hits[kv[0]]), reverse=True
    ):
        if c_val in assigned_box_for or b_val in used_boxes:
            continue
        assigned_box_for[c_val] = b_val
        used_boxes.add(b_val)
        hits = pair_hits[(c_val, b_val)]
        assigned_note_for[c_val] = f"bbox ({hits} совм. кадр.)"

    # --- 2. Запасная привязка по близости времени, горизонтальной колонки и высоты ---
    rem_cells = [c for c in cell_obs if c not in assigned_box_for]
    rem_boxes = [b for b in box_obs if b not in used_boxes]
    fallback_candidates: list[tuple[float, str, str, float]] = []
    for c_val in rem_cells:
        for b_val in rem_boxes:
            best_score = 0.0
            best_dt = 99.0
            for co in cell_obs[c_val]:
                for bo in box_obs[b_val]:
                    if co.source_id and bo.source_id and co.source_id != bo.source_id:
                        continue
                    if co.t_unix is None or bo.t_unix is None:
                        continue
                    dt = abs(co.t_unix - bo.t_unix)
                    if dt > 3.0:
                        continue
                    dx_pen = 0.0
                    if co.bbox is not None and bo.bbox is not None:
                        dx = abs(bo.bbox[0] - co.bbox[0])
                        if dx > 340.0:
                            continue
                        dx_pen = dx / 150.0
                    alt_pen = 0.0
                    if telemetry is not None and interpolate_alt_fn is not None:
                        ac = interpolate_alt_fn(telemetry, co.t_unix - extra_lag_s)
                        ab = interpolate_alt_fn(telemetry, bo.t_unix - extra_lag_s)
                        if ac is not None and ab is not None:
                            da = abs(ac - ab)
                            if da > 0.45:
                                continue
                            alt_pen = da * 2.0
                    sc = 1.0 / (1.0 + dt + dx_pen + alt_pen)
                    if sc > best_score:
                        best_score = sc
                        best_dt = dt
            if best_score > 0.0:
                fallback_candidates.append((best_score, c_val, b_val, best_dt))

    for _sc, c_val, b_val, dt in sorted(fallback_candidates, key=lambda x: x[0], reverse=True):
        if c_val in assigned_box_for or b_val in used_boxes:
            continue
        assigned_box_for[c_val] = b_val
        used_boxes.add(b_val)
        assigned_note_for[c_val] = f"время/колонка (dt={dt:.2f}с)"

    # --- 3. Сборка итоговых записей по каждому ожидаемому паллетоместу ---
    def _summary_of(obs_list: list[_Obs] | None) -> tuple[int, str, str, float | None]:
        if not obs_list:
            return 0, "", "", None
        reads = max(o.reads for o in obs_list)
        first_time = obs_list[0].time_utc
        frame = ""
        first_t = None
        for o in obs_list:
            if not frame and o.frame:
                frame = o.frame
            if first_t is None and o.t_unix is not None:
                first_t = o.t_unix
        return reads, first_time, frame, first_t

    records: list[PalletMatch] = []
    found_cells = 0
    found_boxes = 0
    matched_ok = 0
    missing_count = 0
    mismatch_count = 0

    for pal in pallets:
        cell = pal["cell"]
        exp_box = pal["expected_box"]
        c_list = all_seen_qr.get(cell)
        c_reads, c_time, c_frame, c_t = _summary_of(c_list)
        cell_found = c_reads > 0
        if cell_found:
            found_cells += 1

        paired_box = assigned_box_for.get(cell, "")
        # Для legacy-схемы (где cell == exp_box и нет отдельных букв коробок)
        is_legacy_single = cell == exp_box and classify_qr(cell) == "other"
        if is_legacy_single:
            box_found = cell_found
            b_reads, b_time, b_frame, b_t = c_reads, c_time, c_frame, c_t
            observed_box = cell if cell_found else ""
            if cell_found:
                found_boxes += 1
                status = "OK"
                matched_ok += 1
                note = "совпадение кода"
            else:
                status = "не найдено"
                missing_count += 1
                note = "код не прочитан"
        else:
            exp_box_seen = exp_box in box_obs
            if exp_box_seen:
                found_boxes += 1

            observed_box = paired_box
            b_list = box_obs.get(observed_box) if observed_box else None
            b_reads, b_time, b_frame, b_t = _summary_of(b_list)
            box_found = bool(observed_box and b_reads > 0)

            if cell_found and box_found and observed_box == exp_box:
                status = "OK"
                matched_ok += 1
                note = assigned_note_for.get(cell, "OK")
            elif cell_found and box_found and observed_box != exp_box:
                status = "несовпадение"
                mismatch_count += 1
                note = f"ожидалась {exp_box}, найдена {observed_box}; {assigned_note_for.get(cell, '')}"
            else:
                status = "не найдено"
                missing_count += 1
                if cell_found and not box_found:
                    note = "ячейка найдена, QR коробки не привязан/не прочитан"
                elif (not cell_found) and exp_box_seen:
                    note = f"QR ячейки не прочитан (коробка {exp_box} видна без пары)"
                else:
                    note = "ячейка и коробка не прочитаны"

        first_time = c_time or b_time
        evidence = c_frame or b_frame
        ref_t = c_t if c_t is not None else b_t
        fact_alt: float | None = None
        if telemetry is not None and interpolate_alt_fn is not None and ref_t is not None:
            fact_alt = interpolate_alt_fn(telemetry, ref_t - extra_lag_s)

        records.append(
            PalletMatch(
                cell=cell,
                expected_box=exp_box,
                observed_box=observed_box,
                section=pal["section"],
                line=pal["line"],
                shelf=pal["shelf"],
                shelf_height_m=pal["shelf_height_m"],
                fact_alt_m=fact_alt,
                status=status,
                cell_found=cell_found,
                box_found=box_found,
                cell_reads=c_reads,
                box_reads=b_reads,
                first_time_utc=first_time,
                evidence_frame=evidence,
                note=note,
                side=pal.get("side", ""),
            )
        )

    unpaired_boxes = tuple(sorted(b for b in box_obs if b not in used_boxes))
    return PairingSummary(
        records=tuple(records),
        total_cells=len(pallets),
        found_cells=found_cells,
        total_boxes=len(pallets),
        found_boxes=found_boxes,
        matched_ok=matched_ok,
        missing_count=missing_count,
        mismatch_count=mismatch_count,
        unpaired_boxes=unpaired_boxes,
        foreign_codes=tuple(sorted(foreign_set)),
    )


def _pct_str(num: int, den: int) -> str:
    return "—" if den <= 0 else f"{100.0 * num / den:.1f}%"


def export_xlsx(
    xlsx_path: Path,
    pairing: PairingSummary,
    *,
    telemetry: Any = None,
    mission_meta: dict[str, Any] | None = None,
    scan_files: list[str] | None = None,
) -> Path:
    """Сформировать Excel-книгу `.xlsx` с листами `Инвентаризация` и `Сводка`."""
    import openpyxl
    from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
    from openpyxl.utils import get_column_letter

    wb = openpyxl.Workbook()

    thin = Side(style="thin", color="D0D7DE")
    border = Border(left=thin, right=thin, top=thin, bottom=thin)
    hdr_fill = PatternFill(start_color="1F4E78", end_color="1F4E78", fill_type="solid")
    hdr_font = Font(name="Calibri", size=11, bold=True, color="FFFFFF")
    sub_fill = PatternFill(start_color="D9E1F2", end_color="D9E1F2", fill_type="solid")
    sub_font = Font(name="Calibri", size=11, bold=True, color="1F2328")
    body_font = Font(name="Calibri", size=10, color="1F2328")
    bold_font = Font(name="Calibri", size=10, bold=True, color="1F2328")

    fill_ok = PatternFill(start_color="E2EFDA", end_color="E2EFDA", fill_type="solid")
    fill_miss = PatternFill(start_color="FCE4D6", end_color="FCE4D6", fill_type="solid")
    fill_bad = PatternFill(start_color="FFF2CC", end_color="FFF2CC", fill_type="solid")

    # =========================================================================
    # Лист 1: Инвентаризация
    # =========================================================================
    ws1 = wb.active
    ws1.title = "Инвентаризация"
    ws1.freeze_panes = "A2"

    has_sides = any(r.side for r in pairing.records)
    headers1 = [
        "Ячейка",
        "QR коробки",
        "Ожид. коробка",
        "Секция",
        "Ярус",
        "План. высота, м",
        "Факт. высота, м",
        "Статус",
        "Кадров (ячейка)",
        "Кадров (коробка)",
        "Первое чтение (UTC)",
        "Кадр-доказательство",
        "Примечание",
    ]
    if has_sides:
        headers1.append("Сторона")
    ws1.append(headers1)
    for col_idx in range(1, len(headers1) + 1):
        c = ws1.cell(row=1, column=col_idx)
        c.fill = hdr_fill
        c.font = hdr_font
        c.alignment = Alignment(horizontal="center", vertical="center", wrap_text=True)
        c.border = border
    ws1.row_dimensions[1].height = 24

    def _side_display(code: str) -> str:
        if code == "L":
            return "Левый (L)"
        if code == "R":
            return "Правый (R)"
        return code or "—"

    for row_idx, rec in enumerate(pairing.records, start=2):
        vals = [
            rec.cell,
            rec.observed_box or "—",
            rec.expected_box or "—",
            rec.section if rec.section else "—",
            rec.shelf if rec.shelf else "—",
            round(rec.shelf_height_m, 2) if rec.shelf_height_m is not None else "—",
            round(rec.fact_alt_m, 2) if rec.fact_alt_m is not None else "—",
            rec.status,
            rec.cell_reads,
            rec.box_reads,
            rec.first_time_utc,
            rec.evidence_frame,
            rec.note,
        ]
        if has_sides:
            vals.append(_side_display(rec.side))
        ws1.append(vals)
        for col_idx in range(1, len(headers1) + 1):
            c = ws1.cell(row=row_idx, column=col_idx)
            c.font = bold_font if col_idx in (1, 2, 8) else body_font
            c.border = border
            if col_idx in (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 14):
                c.alignment = Alignment(horizontal="center", vertical="center")
            else:
                c.alignment = Alignment(horizontal="left", vertical="center")
        st_cell = ws1.cell(row=row_idx, column=8)
        if rec.status == "OK":
            st_cell.fill = fill_ok
        elif rec.status == "несовпадение":
            st_cell.fill = fill_bad
        else:
            st_cell.fill = fill_miss

    if pairing.records:
        ws1.auto_filter.ref = f"A1:{get_column_letter(len(headers1))}{len(pairing.records) + 1}"

    widths1 = [11, 13, 15, 9, 8, 16, 16, 15, 16, 17, 27, 26, 36]
    if has_sides:
        widths1.append(13)
    for idx, w in enumerate(widths1, start=1):
        ws1.column_dimensions[get_column_letter(idx)].width = w

    # =========================================================================
    # Лист 2: Сводка
    # =========================================================================
    ws2 = wb.create_sheet(title="Сводка")
    row_cursor = 1

    def _section_title(title: str, ncols: int = 7) -> None:
        nonlocal row_cursor
        ws2.merge_cells(
            start_row=row_cursor, start_column=1, end_row=row_cursor, end_column=ncols
        )
        c = ws2.cell(row=row_cursor, column=1, value=title)
        c.fill = hdr_fill
        c.font = hdr_font
        c.alignment = Alignment(horizontal="left", vertical="center")
        ws2.row_dimensions[row_cursor].height = 22
        row_cursor += 1

    def _table_header(cols: list[str]) -> None:
        nonlocal row_cursor
        for i, h in enumerate(cols, start=1):
            c = ws2.cell(row=row_cursor, column=i, value=h)
            c.fill = sub_fill
            c.font = sub_font
            c.border = border
            c.alignment = Alignment(horizontal="center", vertical="center")
        row_cursor += 1

    def _table_row(vals: list[Any], bold: bool = False) -> None:
        nonlocal row_cursor
        for i, v in enumerate(vals, start=1):
            c = ws2.cell(row=row_cursor, column=i, value=v)
            c.font = bold_font if bold else body_font
            c.border = border
            c.alignment = Alignment(
                horizontal="left" if i == 1 else "center", vertical="center"
            )
        row_cursor += 1

    sides = sorted({r.side for r in pairing.records if r.side})
    sections = sorted({r.section for r in pairing.records if r.section})
    tiers = sorted({(r.shelf, r.shelf_height_m) for r in pairing.records if r.shelf})
    if sides and sections and tiers:
        layout_note = f"{len(sides)} стор. × {len(sections)} секц. × {len(tiers)} ярус."
    elif sections and tiers:
        layout_note = f"{len(sections)} секц. × {len(tiers)} ярус."
    else:
        layout_note = ""

    # Блок 1: Общие итоги
    _section_title("1. Общие итоги инвентаризации", ncols=4)
    _table_header(["Показатель", "Значение", "Доля / статус", "Комментарий"])
    _table_row(["Всего паллетомест (ячеек)", pairing.total_cells, "100%", layout_note])
    _table_row([
        "Распознано QR ячеек",
        f"{pairing.found_cells} / {pairing.total_cells}",
        _pct_str(pairing.found_cells, pairing.total_cells),
        "критерий ≥ 80%",
    ])
    _table_row([
        "Распознано QR коробок",
        f"{pairing.found_boxes} / {pairing.total_boxes}",
        _pct_str(pairing.found_boxes, pairing.total_boxes),
        "критерий ≥ 80%",
    ])
    _table_row([
        "Подтверждено пар «ячейка ↔ коробка» (OK)",
        f"{pairing.matched_ok} / {pairing.total_cells}",
        _pct_str(pairing.matched_ok, pairing.total_cells),
        "привязка по bbox + сверка с эталоном",
    ], bold=True)
    _table_row(["Не найдено", pairing.missing_count, "", ""])
    _table_row(["Несовпадений", pairing.mismatch_count, "", ""])
    _table_row([
        "Непривязанные QR коробок",
        len(pairing.unpaired_boxes),
        ", ".join(pairing.unpaired_boxes) if pairing.unpaired_boxes else "нет",
        "",
    ])
    _table_row([
        "Чужие коды",
        len(pairing.foreign_codes),
        ", ".join(f"{v} ({s})" for v, s in pairing.foreign_codes) if pairing.foreign_codes else "нет",
        "",
    ])
    if scan_files:
        _table_row(["Файлы сканирования", ", ".join(scan_files), "", ""])
    row_cursor += 1

    # Блок 2а: По сторонам коридора (если есть Левый / Правый стеллажи)
    if sides:
        _section_title("2. Разбивка по сторонам коридора", ncols=7)
        _table_header([
            "Сторона",
            "Ячеек (план)",
            "Ячеек (факт)",
            "Ячеек, %",
            "Коробок (факт)",
            "Пар OK",
            "Пар OK, %",
        ])
        for sd in sides:
            sub = [r for r in pairing.records if r.side == sd]
            n = len(sub)
            fc = sum(1 for r in sub if r.cell_found)
            fb = sum(1 for r in sub if r.box_found)
            ok = sum(1 for r in sub if r.status == "OK")
            _table_row([_side_display(sd), n, fc, _pct_str(fc, n), fb, ok, _pct_str(ok, n)])
        row_cursor += 1

    # Блок 2: По секциям (1–3)
    if sections:
        sec_idx_title = "3. Разбивка по секциям стеллажа" if sides else "2. Разбивка по секциям стеллажа"
        _section_title(sec_idx_title, ncols=7)
        _table_header([
            "Секция",
            "Ячеек (план)",
            "Ячеек (факт)",
            "Ячеек, %",
            "Коробок (факт)",
            "Пар OK",
            "Пар OK, %",
        ])
        for sec in sections:
            sub = [r for r in pairing.records if r.section == sec]
            n = len(sub)
            fc = sum(1 for r in sub if r.cell_found)
            fb = sum(1 for r in sub if r.box_found)
            ok = sum(1 for r in sub if r.status == "OK")
            _table_row([f"Секция {sec}", n, fc, _pct_str(fc, n), fb, ok, _pct_str(ok, n)])
        row_cursor += 1

    # Блок 3: По ярусам (1–4)
    if tiers:
        tier_idx_title = "4. Разбивка по ярусам стеллажа" if sides else "3. Разбивка по ярусам стеллажа"
        _section_title(tier_idx_title, ncols=7)
        _table_header([
            "Ярус",
            "Высота, м",
            "Ячеек (план)",
            "Ячеек (факт)",
            "Коробок (факт)",
            "Пар OK",
            "Пар OK, %",
        ])
        for sh, sh_m in tiers:
            sub = [r for r in pairing.records if r.shelf == sh]
            n = len(sub)
            fc = sum(1 for r in sub if r.cell_found)
            fb = sum(1 for r in sub if r.box_found)
            ok = sum(1 for r in sub if r.status == "OK")
            _table_row([
                f"Ярус {sh}",
                round(sh_m, 2) if sh_m is not None else "—",
                n,
                fc,
                fb,
                ok,
                _pct_str(ok, n),
            ])
        row_cursor += 1

    # Блок 4: Ключевые метрики полётного лога и посадки ArUco
    meta = mission_meta or {}
    met_idx_title = (
        "5. Метрики полётного лога и навигации" if sides else "4. Метрики полётного лога и навигации"
    )
    _section_title(met_idx_title, ncols=4)
    _table_header(["Параметр", "Значение", "Норма / критерий", "Примечание"])
    if telemetry is not None:
        dur_s = (
            round(telemetry.times[-1] - telemetry.times[0], 1)
            if len(telemetry.times) >= 2
            else None
        )
        _table_row([
            "Полётный лог",
            telemetry.path.name,
            "",
            f"строк: {telemetry.total_rows}, под Pi: {telemetry.pi_rows}",
        ])
        _table_row([
            "Режимы полёта",
            ", ".join(telemetry.modes) if telemetry.modes else "—",
            "LOITER / ALT_HOLD",
            "",
        ])
        if dur_s is not None:
            _table_row(["Длительность полётного лога, с", dur_s, "", ""])
        if telemetry.alt_min is not None and telemetry.alt_max is not None:
            _table_row([
                "Диапазон высот (баро), м",
                f"{telemetry.alt_min:.2f} .. {telemetry.alt_max:.2f}",
                "0.5 .. 2.2 м",
                "",
            ])
        if telemetry.dist_samples > 0 and telemetry.dist_min is not None:
            _table_row([
                "Дистанция TF-Luna (мин / медиана / макс), м",
                f"{telemetry.dist_min:.2f} / {telemetry.dist_median:.2f} / {telemetry.dist_max:.2f}",
                "~1.50 м (защита < 1.0 м)",
                f"строк в защите: {telemetry.dist_guard_rows}, <1.0 м: {telemetry.dist_under_1m_rows}",
            ])
        _table_row([
            "Срывы echo / потери rc_ok",
            f"{telemetry.echo_fails} / {telemetry.rc_losses}",
            "0 / 0",
            "",
        ])
        _table_row([
            "Нарушения 4-осевого перехвата RPY",
            telemetry.shelf_rpy_violations,
            "0",
            f"строк стеллажа: {telemetry.shelf_rows}",
        ])

    if "gps_denied" in meta or "gps_fix_max" in meta:
        gps_str = (
            f"ДА (GPS_TYPE={meta.get('gps_type', 0)}, gps_fix_max={meta.get('gps_fix_max', 0)})"
            if meta.get("gps_denied", True)
            else f"НЕТ (gps_fix_max={meta.get('gps_fix_max')})"
        )
        _table_row(["Режим GPS-denied", gps_str, "GPS_TYPE=0, fix=0", "MTF-01 + TF-Luna"])
    if "flight_duration_s" in meta and (telemetry is None or len(telemetry.times) < 2):
        _table_row(["Длительность миссии, с", round(float(meta["flight_duration_s"]), 1), "", ""])
    if "aruco_landing_error_m" in meta and meta["aruco_landing_error_m"] is not None:
        err_m = float(meta["aruco_landing_error_m"])
        err_ok = math.isfinite(err_m) and err_m < 0.20
        _table_row([
            "Ошибка посадки на ArUco, м",
            round(err_m, 3),
            "< 0.20 м",
            "PASS" if err_ok else "FAIL",
        ], bold=True)
    if "aruco_pad_xy" in meta and "landing_xy" in meta:
        px, py = meta["aruco_pad_xy"]
        lx, ly = meta["landing_xy"]
        _table_row([
            "Координаты посадки (факт vs ArUco)",
            f"({lx:+.2f}, {ly:+.2f}) м",
            f"({px:+.2f}, {py:+.2f}) м",
            f"ArUco ID={meta.get('aruco_id', 0)}",
        ])
    if "route_summary" in meta:
        route_norm = "коридор L+R (4 яруса + развороты 180°) + ArUco" if sides else "змейка 3 секций + ArUco"
        _table_row(["Маршрут прохода", str(meta["route_summary"]), route_norm, ""])

    widths2 = [38, 22, 22, 34, 16, 12, 13]
    for idx, w in enumerate(widths2, start=1):
        ws2.column_dimensions[get_column_letter(idx)].width = w

    xlsx_path.parent.mkdir(parents=True, exist_ok=True)
    wb.save(str(xlsx_path))
    return xlsx_path
