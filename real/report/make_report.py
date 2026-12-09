#!/usr/bin/env python3
"""Отчёт прохода (Э0.6): CSV читалки + expected_codes.csv → inventory_<stamp>.md.

Markdown с таблицами (real/BARCODE_FIELD.md, «Таблица»):
  итог прохода и критерий успеха ≥80%;
  «По типу» — QR против Code128 (их и сравниваем); «По полкам»;
  «Сверка» — каждый ожидаемый код: найден / нет, сколько кадров видели, первое чтение, кадр;
  «Не найдены», «Чужие коды» (прочитаны, но нет в списке), «Все чтения» — строки CSV.

Запуск на ноутбуке (после полёта CSV забирается с борта):
  py -3 real/report/make_report.py scan_20261012_154451.csv --expected real/print/out/expected_codes.csv
  py -3 real/report/make_report.py "scan_*.csv" --expected ... --purpose ladder   # лесенка Э0.4
Без сторонних зависимостей.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import glob
import json
import re
import sys
from dataclasses import dataclass
from pathlib import Path

# Колонки CSV читалки, без которых сверка невозможна (схема — scan_log.COLUMNS).
SCAN_REQUIRED = ("time_utc", "value", "symbology", "reads", "frame", "valid")
EXPECTED_REQUIRED = (
    "value", "symbology", "purpose", "column", "shelf", "shelf_height_m", "position", "size",
)
FLIGHT_REQUIRED = ("t_unix", "alt")
SUCCESS_SHARE = 0.80  # критерий успеха прохода, real/BARCODE_FIELD.md: «≥80% за один проход»
CONSECUTIVE_PASSES = 3  # критерий серии Э2/Э4: «3 прохода подряд ≥ 80%»
# Порог расхождения фактической высоты чтения с высотой полки (при шаге полок 0.5 м).
TIER_MISMATCH_M = 0.35
# Максимальный зазор между точками полётного лога для интерполяции высоты, с.
FLIGHT_INTERP_MAX_GAP_S = 2.0
FLIGHT_EDGE_TOL_S = 0.5
# Колонки CSV, которые показываются в «Все чтения» (остальное — в самом CSV).
READ_COLUMNS = ("time_utc", "value", "symbology", "reads", "frame", "bbox_px", "orientation_deg", "valid")

Key = tuple[str, str]  # (значение, тип)


class ReportError(ValueError):
    """Входные файлы не годятся для отчёта."""


@dataclass(frozen=True)
class ScanRow:
    file: str
    fields: dict[str, str]
    source_id: str = ""

    @property
    def key(self) -> Key:
        return self.fields["value"], self.fields["symbology"]

    @property
    def reads(self) -> int:
        try:
            return int(self.fields.get("reads") or 0)
        except ValueError:
            return 0


@dataclass(frozen=True)
class CodeResult:
    reads: int  # кадров с кодом за проход (reads в CSV накопительный → максимум)
    first_time: str
    frame: str  # кадр-доказательство первого чтения ("" — не записан)
    first_t_unix: float | None = None


@dataclass(frozen=True)
class FlightTelemetry:
    path: Path
    times: tuple[float, ...]
    alts: tuple[float, ...]
    modes: tuple[str, ...]
    alt_min: float | None
    alt_max: float | None
    echo_fails: int
    rc_losses: int
    pi_rows: int
    shelf_rows: int
    shelf_rpy_violations: int
    total_rows: int
    dist_min: float | None = None
    dist_median: float | None = None
    dist_max: float | None = None
    dist_samples: int = 0
    dist_guard_rows: int = 0
    dist_under_1m_rows: int = 0


def _parse_float(raw: str | None) -> float | None:
    if raw is None or raw == "" or raw == "None":
        return None
    try:
        return float(raw)
    except ValueError:
        return None


def load_flight_log(path: Path) -> FlightTelemetry:
    rows = _read_csv(path, FLIGHT_REQUIRED)
    samples: list[tuple[float, float]] = []
    modes: list[str] = []
    seen_modes: set[str] = set()
    echo_fails = 0
    rc_losses = 0
    pi_rows = 0
    shelf_rows = 0
    shelf_rpy_violations = 0
    dists: list[float] = []
    dist_guard_rows = 0
    dist_under_1m_rows = 0
    for r in rows:
        t = _parse_float(r.get("t_unix"))
        alt = _parse_float(r.get("alt"))
        if t is not None and alt is not None:
            samples.append((t, alt))
        mode = (r.get("rezhim") or "").strip()
        if mode and mode not in seen_modes:
            seen_modes.add(mode)
            modes.append(mode)
        if r.get("echo") in ("0", "0.0"):
            echo_fails += 1
        if r.get("rc_ok") in ("0", "0.0"):
            rc_losses += 1
        dist_m = _parse_float(r.get("dist_front_m"))
        if r.get("kto") == "pi":
            pi_rows += 1
            if dist_m is not None:
                dists.append(dist_m)
                if dist_m < 1.0:
                    dist_under_1m_rows += 1
            faza = r.get("faza") or ""
            if faza.startswith("стеллаж:"):
                shelf_rows += 1
                if faza.startswith("стеллаж: защита дистанции"):
                    dist_guard_rows += 1
                if any((_parse_float(r.get(c)) or 0.0) <= 0.0 for c in ("ovr_roll", "ovr_pitch", "ovr_yaw")):
                    shelf_rpy_violations += 1
    samples.sort(key=lambda pair: pair[0])
    times = tuple(t for t, _ in samples)
    alts = tuple(a for _, a in samples)
    dists.sort()
    return FlightTelemetry(
        path=path,
        times=times,
        alts=alts,
        modes=tuple(modes),
        alt_min=min(alts) if alts else None,
        alt_max=max(alts) if alts else None,
        echo_fails=echo_fails,
        rc_losses=rc_losses,
        pi_rows=pi_rows,
        shelf_rows=shelf_rows,
        shelf_rpy_violations=shelf_rpy_violations,
        total_rows=len(rows),
        dist_min=dists[0] if dists else None,
        dist_median=dists[len(dists) // 2] if dists else None,
        dist_max=dists[-1] if dists else None,
        dist_samples=len(dists),
        dist_guard_rows=dist_guard_rows,
        dist_under_1m_rows=dist_under_1m_rows,
    )


def interpolate_alt(tel: FlightTelemetry, t_unix: float) -> float | None:
    """Найти высоту `alt` в полётном логе в момент `t_unix` (линейная интерполяция)."""
    if not tel.times:
        return None
    idx = bisect.bisect_left(tel.times, t_unix)
    if idx == 0:
        return tel.alts[0] if abs(tel.times[0] - t_unix) <= FLIGHT_EDGE_TOL_S else None
    if idx >= len(tel.times):
        return tel.alts[-1] if abs(t_unix - tel.times[-1]) <= FLIGHT_EDGE_TOL_S else None
    t0, t1 = tel.times[idx - 1], tel.times[idx]
    a0, a1 = tel.alts[idx - 1], tel.alts[idx]
    if t1 - t0 > FLIGHT_INTERP_MAX_GAP_S:
        # Зазор слишком велик (например, потеря барометра) — берём ближайшую точку только если рядом.
        if t_unix - t0 <= FLIGHT_EDGE_TOL_S:
            return a0
        if t1 - t_unix <= FLIGHT_EDGE_TOL_S:
            return a1
        return None
    if t1 == t0:
        return a0
    frac = (t_unix - t0) / (t1 - t0)
    return a0 + frac * (a1 - a0)


def _resolve_cam_lag(scan_paths: list[Path], cam_lag_override: float | None) -> tuple[float, str]:
    """Определить дополнительную поправку `cam_lag_s` к `t_unix` в CSV и её описание.

    Если передан явный `--cam-lag-s`, применяется он. Иначе ищется `scan_*_meta.json`
    рядом с первым CSV: для `source == "camera"` читалка уже вычла `cam_lag_s` при записи
    `t_unix` (повторно не вычитаем); для остальных источников применяем `timing.cam_lag_s`.
    """
    if cam_lag_override is not None:
        if cam_lag_override < 0:
            raise ReportError("--cam-lag-s должен быть ≥ 0")
        return cam_lag_override, f"{cam_lag_override:.2f} с (задано --cam-lag-s)"
    for p in scan_paths:
        meta_path = p.with_name(f"{p.stem}_meta.json")
        if not meta_path.is_file():
            continue
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        raw_lag = meta.get("config", {}).get("timing", {}).get("cam_lag_s")
        if isinstance(raw_lag, (int, float)) and not isinstance(raw_lag, bool):
            lag = float(raw_lag)
            if meta.get("source") == "camera":
                return 0.0, f"{lag:.2f} с (из {meta_path.name}, уже учтена в scan CSV)"
            return lag, f"{lag:.2f} с (из {meta_path.name})"
    return 0.0, "0.00 с (meta.json не найден)"


def _read_csv(path: Path, required: tuple[str, ...]) -> list[dict[str, str]]:
    try:
        with path.open(encoding="utf-8", newline="") as f:
            reader = csv.DictReader(f)
            missing = [c for c in required if c not in (reader.fieldnames or [])]
            if missing:
                raise ReportError(f"{path.name}: нет колонок {missing}")
            return list(reader)
    except (OSError, UnicodeDecodeError) as e:
        raise ReportError(f"{path}: не читается ({e})") from e


def load_scans(paths: list[Path]) -> list[ScanRow]:
    return [ScanRow(p.name, rec, str(p)) for p in paths for rec in _read_csv(p, SCAN_REQUIRED)]


def load_expected(path: Path, purposes: set[str]) -> list[dict[str, str]]:
    rows = [r for r in _read_csv(path, EXPECTED_REQUIRED) if r["purpose"] in purposes]
    if not rows:
        raise ReportError(f"{path.name}: нет кодов с purpose из {sorted(purposes)}")
    keys = [(r["value"], r["symbology"]) for r in rows]
    dupes = sorted({k for k in keys if keys.count(k) > 1})
    if dupes:
        raise ReportError(f"{path.name}: коды повторяются {dupes}")
    return rows


def summarize(rows: list[ScanRow]) -> dict[Key, CodeResult]:
    """По каждому прочитанному коду: число кадров, первое чтение и его кадр."""
    out: dict[Key, CodeResult] = {}
    for row in rows:
        t_unix = _parse_float(row.fields.get("t_unix"))
        prev = out.get(row.key)
        if prev is None:
            out[row.key] = CodeResult(
                row.reads, row.fields["time_utc"], row.fields["frame"], t_unix
            )
        else:
            out[row.key] = CodeResult(
                max(prev.reads, row.reads),
                prev.first_time,
                prev.frame or row.fields["frame"],
                prev.first_t_unix if prev.first_t_unix is not None else t_unix,
            )
    return out


def _cell(value: object) -> str:
    """Текст для ячейки Markdown: «|» и переводы строк ломают таблицу."""
    return str(value).replace("\\", "\\\\").replace("|", "\\|").replace("\n", " ").strip()


def _table(
    header: list[str], rows: list[list[object]], right: frozenset[int] | set[int] = frozenset()
) -> str:
    align = ["---:" if i in right else "---" for i in range(len(header))]
    lines = ["| " + " | ".join(header) + " |", "| " + " | ".join(align) + " |"]
    lines += ["| " + " | ".join(_cell(v) for v in r) + " |" for r in rows]
    return "\n".join(lines)


def _share(found: int, expected: int) -> str:
    return "—" if expected == 0 else f"{found / expected:.0%}"


@dataclass(frozen=True)
class PassResult:
    file: str
    rows: int
    expected: int
    found: int
    passed: bool

    @property
    def share(self) -> float:
        return 0.0 if self.expected == 0 else self.found / self.expected


@dataclass(frozen=True)
class Report:
    markdown: str
    expected: int
    found: int
    by_symbology: dict[str, tuple[int, int]]
    missing: list[Key]
    foreign: list[Key]
    rows: int
    passes: tuple[PassResult, ...] = ()
    max_consecutive_passes: int = 0
    series_passed: bool = False


def _max_consecutive(passes: list[PassResult]) -> int:
    streak = 0
    best = 0
    for p in passes:
        if p.passed:
            streak += 1
            if streak > best:
                best = streak
        else:
            streak = 0
    return best


def build_report(
    scan_paths: list[Path],
    expected_path: Path,
    purposes: set[str],
    *,
    flight_log_path: Path | None = None,
    cam_lag_s: float | None = None,
) -> Report:
    per_file = [
        (p, [ScanRow(p.name, rec, str(p)) for rec in _read_csv(p, SCAN_REQUIRED)])
        for p in scan_paths
    ]
    rows = [r for _, file_rows in per_file for r in file_rows]
    expected = load_expected(expected_path, purposes)
    telemetry = load_flight_log(flight_log_path) if flight_log_path is not None else None
    extra_lag_s, lag_note = (
        _resolve_cam_lag(scan_paths, cam_lag_s) if telemetry is not None else (0.0, "")
    )
    seen = summarize(rows)
    exp_keys = [(r["value"], r["symbology"]) for r in expected]
    exp_key_set = set(exp_keys)
    found_keys = {k for k in exp_keys if k in seen}
    missing = [k for k in exp_keys if k not in seen]
    foreign = sorted(set(seen) - exp_key_set)
    share = len(found_keys) / len(exp_keys)
    verdict = "цель достигнута" if share >= SUCCESS_SHARE else "ниже цели"

    pass_results: list[PassResult] = []
    for p, file_rows in per_file:
        p_seen = summarize(file_rows)
        p_found = sum(1 for k in exp_keys if k in p_seen)
        p_share = p_found / len(exp_keys)
        pass_results.append(
            PassResult(
                file=p.name,
                rows=len(file_rows),
                expected=len(exp_keys),
                found=p_found,
                passed=p_share >= SUCCESS_SHARE,
            )
        )
    max_streak = _max_consecutive(pass_results)
    series_passed = max_streak >= CONSECUTIVE_PASSES

    syms = sorted({k[1] for k in exp_keys})
    by_sym = {
        s: (sum(k[1] == s for k in exp_keys), sum(k[1] == s for k in found_keys)) for s in syms
    }
    shelves: dict[tuple[int, str], list[Key]] = {}
    for r in expected:
        if r["shelf"]:
            shelves.setdefault((int(r["shelf"]), r["shelf_height_m"]), []).append(
                (r["value"], r["symbology"])
            )

    times = sorted(r.fields["time_utc"] for r in rows if r.fields["time_utc"])
    md: list[str] = [
        "# Инвентаризация: сверка прохода",
        "",
        f"- Файлы прохода: {', '.join(p.name for p in scan_paths)}",
        f"- Период: {times[0]} — {times[-1]}" if times else "- Период: чтений нет",
        f"- Строк чтений: {len(rows)}; сверка по: {', '.join(sorted(purposes))}",
    ]
    if telemetry is not None:
        md.append(f"- Полётный лог: {telemetry.path.name} (поправка камеры: {lag_note})")
    md += [
        "",
        f"**Найдено {len(found_keys)} из {len(exp_keys)} ({_share(len(found_keys), len(exp_keys))}) — "
        f"{verdict}** (критерий успеха ≥{SUCCESS_SHARE:.0%}, real/BARCODE_FIELD.md).",
    ]
    if telemetry is not None:
        modes_str = ", ".join(telemetry.modes) if telemetry.modes else "—"
        alt_str = (
            f"{telemetry.alt_min:.2f} .. {telemetry.alt_max:.2f} м"
            if telemetry.alt_min is not None and telemetry.alt_max is not None
            else "нет данных"
        )
        echo_str = (
            f"🔴 срывов эха: {telemetry.echo_fails}" if telemetry.echo_fails else "OK (срывов нет)"
        )
        rc_str = (
            f"🔴 потерь RC: {telemetry.rc_losses}" if telemetry.rc_losses else "OK (потерь нет)"
        )
        md += [
            "",
            "## Телеметрия прохода",
            "",
            f"- Режимы полёта: {modes_str} (строк лога: {telemetry.total_rows}, под Pi: {telemetry.pi_rows})",
            f"- Диапазон высот (баро): {alt_str}",
            f"- Поправка времени камеры (`cam_lag_s`): {lag_note}",
            f"- Эхо подмены (`echo`): {echo_str}",
            f"- Связь с пультом (`rc_ok`): {rc_str}",
        ]
        if telemetry.shelf_rows > 0:
            inv_str = (
                "OK"
                if telemetry.shelf_rpy_violations == 0
                else f"🔴 проброс стиков пилота (0) в {telemetry.shelf_rpy_violations} строках"
            )
            md.append(
                f"- Режим `--do shelf`: строк {telemetry.shelf_rows}, "
                f"полный перехват 4 осей (RPY): {inv_str}"
            )
        if telemetry.dist_samples > 0 and telemetry.dist_min is not None:
            guard_str = (
                f"⚠️ срабатывала (строк в защите: {telemetry.dist_guard_rows}, "
                f"строк < 1.0 м: {telemetry.dist_under_1m_rows})"
                if (telemetry.dist_guard_rows > 0 or telemetry.dist_under_1m_rows > 0)
                else "не срабатывала"
            )
            md.append(
                f"- Дистанция до стеллажа (TF-Luna): "
                f"мин {telemetry.dist_min:.2f} м, медиана {telemetry.dist_median:.2f} м, "
                f"макс {telemetry.dist_max:.2f} м (защита < 1.0 м: {guard_str})"
            )
    if len(pass_results) > 1:
        passed_total = sum(1 for pr in pass_results if pr.passed)
        series_verdict = "ДА" if series_passed else "НЕТ"
        pass_rows = [
            [
                idx,
                pr.file,
                pr.rows,
                pr.expected,
                pr.found,
                _share(pr.found, pr.expected),
                "да" if pr.passed else "**нет**",
            ]
            for idx, pr in enumerate(pass_results, start=1)
        ]
        md += [
            "",
            "## По проходам",
            "",
            _table(
                ["#", "Файл", "Строк", "Ожидалось", "Найдено", "Доля", f"≥{SUCCESS_SHARE:.0%}"],
                pass_rows,
                right={0, 2, 3, 4, 5},
            ),
            "",
            f"**{CONSECUTIVE_PASSES} прохода подряд ≥ {SUCCESS_SHARE:.0%}: {series_verdict}** "
            f"(успешных проходов: {passed_total} из {len(pass_results)}, "
            f"макс. серия подряд: {max_streak}).",
        ]
    md += [
        "",
        "## По типу",
        "",
        _table(
            ["Тип", "Ожидалось", "Найдено", "Доля"],
            [[s, e, f, _share(f, e)] for s, (e, f) in by_sym.items()]
            + [["**Всего**", len(exp_keys), len(found_keys), _share(len(found_keys), len(exp_keys))]],
            right={1, 2, 3},
        ),
    ]
    if shelves:
        shelf_rows = []
        for (shelf, height), keys in sorted(shelves.items()):
            f = sum(k in found_keys for k in keys)
            shelf_rows.append([shelf, height, len(keys), f, _share(f, len(keys))])
        md += ["", "## По полкам", "", _table(
            ["Полка", "Высота, м", "Ожидалось", "Найдено", "Доля"], shelf_rows, right={0, 1, 2, 3, 4}
        )]

    check_rows = []
    for r in expected:
        res = seen.get((r["value"], r["symbology"]))
        if telemetry is None:
            check_rows.append([
                r["value"], r["symbology"], r["shelf"] or "—", r["shelf_height_m"] or "—",
                r["position"] or "—", r["size"], "да" if res else "**нет**",
                res.reads if res else 0, res.first_time if res else "", res.frame if res else "",
            ])
        else:
            fact_alt: float | None = None
            if res is not None and res.first_t_unix is not None:
                fact_alt = interpolate_alt(telemetry, res.first_t_unix - extra_lag_s)
            exp_alt = _parse_float(r["shelf_height_m"])
            if fact_alt is None:
                fact_str, diff_str = "—", "—"
            elif exp_alt is None:
                fact_str, diff_str = f"{fact_alt:.2f}", "—"
            else:
                diff = fact_alt - exp_alt
                fact_str = f"{fact_alt:.2f}"
                diff_str = (
                    f"**{diff:+.2f} ⚠️**" if abs(diff) >= TIER_MISMATCH_M else f"{diff:+.2f}"
                )
            check_rows.append([
                r["value"], r["symbology"], r["shelf"] or "—", r["shelf_height_m"] or "—",
                fact_str, diff_str,
                r["position"] or "—", r["size"], "да" if res else "**нет**",
                res.reads if res else 0, res.first_time if res else "", res.frame if res else "",
            ])
    if telemetry is None:
        md += ["", "## Сверка", "", _table(
            ["Код", "Тип", "Полка", "Высота, м", "Позиция", "Размер", "Найден", "Кадров",
             "Первое чтение (UTC)", "Кадр-доказательство"],
            check_rows, right={2, 3, 4, 7},
        )]
    else:
        md += ["", "## Сверка", "", _table(
            ["Код", "Тип", "Полка", "Высота, м", "Факт. высота, м", "Δ высоты, м",
             "Позиция", "Размер", "Найден", "Кадров", "Первое чтение (UTC)", "Кадр-доказательство"],
            check_rows, right={2, 3, 4, 5, 6, 9},
        )]

    md += ["", "## Не найдены", ""]
    md += [f"- {v} {s}" for v, s in missing] or ["Все ожидаемые коды найдены."]

    md += ["", "## Чужие коды", "", "Прочитаны, но их нет в сверке (другая колонка, лесенка, мусор).", ""]
    if foreign:
        valid_of = {r.key: r.fields["valid"] for r in rows}
        md.append(_table(
            ["Код", "Тип", "valid", "Кадров"],
            [[v, s, valid_of.get((v, s), ""), seen[(v, s)].reads] for v, s in foreign],
            right={3},
        ))
    else:
        md.append("Нет.")

    md += ["", "## Все чтения", ""]
    if rows:
        md.append(_table(
            ["Файл", *READ_COLUMNS],
            [[r.file, *(r.fields.get(c, "") for c in READ_COLUMNS)] for r in rows],
            right={4},
        ))
    else:
        md.append("Чтений нет.")
    md.append("")

    return Report(
        markdown="\n".join(md),
        expected=len(exp_keys),
        found=len(found_keys),
        by_symbology=by_sym,
        missing=missing,
        foreign=foreign,
        rows=len(rows),
        passes=tuple(pass_results),
        max_consecutive_passes=max_streak,
        series_passed=series_passed,
    )


def _default_out(first_csv: Path) -> Path:
    m = re.match(r"scan_(\d{8}_\d{6}(?:_\d+)?)\.csv$", first_csv.name)
    stamp = m.group(1) if m else first_csv.stem
    return first_csv.with_name(f"inventory_{stamp}.md")


def _expand(patterns: list[str]) -> list[Path]:
    """Маски раскрываем сами: PowerShell/cmd не раскрывают scan_*.csv."""
    out: list[Path] = []
    for pat in patterns:
        hits = sorted(glob.glob(pat)) if any(ch in pat for ch in "*?[") else [pat]
        if not hits:
            raise ReportError(f"по маске {pat} файлов нет")
        out.extend(Path(h) for h in hits)
    # perf-CSV лежит рядом и тоже попадает под scan_*.csv — его не берём.
    return [p for p in out if not p.name.endswith("_perf.csv")]


def main(argv: list[str] | None = None) -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")  # кириллица в консоли Windows
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("scans", nargs="+", help="CSV прохода (можно маску scan_*.csv)")
    ap.add_argument("--expected", type=Path, required=True, help="expected_codes.csv из real/print/out")
    ap.add_argument(
        "--purpose",
        action="append",
        choices=("shelf", "ladder"),
        help="какие коды сверять (по умолчанию shelf; лесенка Э0.4 — ladder)",
    )
    ap.add_argument("--out", type=Path, help="куда писать .md (по умолчанию рядом с CSV)")
    ap.add_argument(
        "--flight-log",
        type=Path,
        help="полётный лог fpv_*.csv для привязки высот по t_unix и секции телеметрии",
    )
    ap.add_argument(
        "--cam-lag-s",
        type=float,
        help="явная поправка задержки камеры, с (вычитается из t_unix при привязке к --flight-log)",
    )
    ap.add_argument(
        "--xlsx",
        type=Path,
        help="путь для экспорта Excel-таблицы (.xlsx) с привязкой «ячейка ↔ коробка» и сводкой",
    )
    ap.add_argument(
        "--mission-meta",
        type=Path,
        help="опциональный JSON с метаданными миссии (GPS-denied, ошибка посадки ArUco и др.) для Excel",
    )
    args = ap.parse_args(argv)
    try:
        scans = _expand(args.scans)
        if not scans:
            raise ReportError("нет CSV прохода (только perf?)")
        out = args.out or _default_out(scans[0])
        if out.exists():
            raise ReportError(f"{out} уже есть — не перезаписываю")
        if args.xlsx is not None and args.xlsx.exists():
            raise ReportError(f"{args.xlsx} уже есть — не перезаписываю")
        mission_meta = None
        if args.mission_meta is not None:
            try:
                mission_meta = json.loads(args.mission_meta.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError) as e:
                raise ReportError(f"{args.mission_meta}: не читается JSON ({e})") from e
        purposes = set(args.purpose or ["shelf"])
        rep = build_report(
            scans,
            args.expected,
            purposes,
            flight_log_path=args.flight_log,
            cam_lag_s=args.cam_lag_s,
        )
        out.write_text(rep.markdown, encoding="utf-8")
        if args.xlsx is not None:
            report_dir = str(Path(__file__).resolve().parent)
            if report_dir not in sys.path:
                sys.path.insert(0, report_dir)
            import excel_export

            scan_rows = load_scans(scans)
            expected_rows = load_expected(args.expected, purposes)
            telemetry = load_flight_log(args.flight_log) if args.flight_log is not None else None
            extra_lag_s, _ = (
                _resolve_cam_lag(scans, args.cam_lag_s) if telemetry is not None else (0.0, "")
            )
            pairing = excel_export.pair_cells_and_boxes(
                scan_rows,
                expected_rows,
                telemetry=telemetry,
                extra_lag_s=extra_lag_s,
                interpolate_alt_fn=interpolate_alt,
            )
            excel_export.export_xlsx(
                args.xlsx,
                pairing,
                telemetry=telemetry,
                mission_meta=mission_meta,
                scan_files=[p.name for p in scans],
            )
    except ReportError as e:
        print(f"ошибка: {e}", file=sys.stderr)
        return 1
    share = rep.found / rep.expected
    print(f"Отчёт: {out}")
    if args.xlsx is not None:
        print(f"Excel: {args.xlsx}")
    print(f"Строк чтений: {rep.rows}. Найдено {rep.found} из {rep.expected} ({share:.0%}).")
    for sym, (exp, fnd) in rep.by_symbology.items():
        print(f"  {sym}: {fnd} из {exp} ({fnd / exp:.0%})")
    if rep.missing:
        print("Не найдены: " + ", ".join(f"{v} {s}" for v, s in rep.missing))
    if rep.foreign:
        print("Чужие коды: " + ", ".join(f"{v} {s}" for v, s in rep.foreign))
    verdict = "цель достигнута" if share >= SUCCESS_SHARE else "ниже цели"
    print(f"Критерий ≥{SUCCESS_SHARE:.0%}: {verdict}.")
    if len(rep.passes) > 1:
        series_verdict = "ДА" if rep.series_passed else "НЕТ"
        print(
            f"{CONSECUTIVE_PASSES} прохода подряд ≥ {SUCCESS_SHARE:.0%}: {series_verdict} "
            f"(макс. серия: {rep.max_consecutive_passes} из {len(rep.passes)})."
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
