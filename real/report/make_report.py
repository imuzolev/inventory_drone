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
import csv
import glob
import re
import sys
from dataclasses import dataclass
from pathlib import Path

# Колонки CSV читалки, без которых сверка невозможна (схема — scan_log.COLUMNS).
SCAN_REQUIRED = ("time_utc", "value", "symbology", "reads", "frame", "valid")
EXPECTED_REQUIRED = (
    "value", "symbology", "purpose", "column", "shelf", "shelf_height_m", "position", "size",
)
SUCCESS_SHARE = 0.80  # критерий успеха прохода, real/BARCODE_FIELD.md: «≥80% за один проход»
# Колонки CSV, которые показываются в «Все чтения» (остальное — в самом CSV).
READ_COLUMNS = ("time_utc", "value", "symbology", "reads", "frame", "bbox_px", "orientation_deg", "valid")

Key = tuple[str, str]  # (значение, тип)


class ReportError(ValueError):
    """Входные файлы не годятся для отчёта."""


@dataclass(frozen=True)
class ScanRow:
    file: str
    fields: dict[str, str]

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
    return [ScanRow(p.name, rec) for p in paths for rec in _read_csv(p, SCAN_REQUIRED)]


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
        prev = out.get(row.key)
        if prev is None:
            out[row.key] = CodeResult(row.reads, row.fields["time_utc"], row.fields["frame"])
        else:
            out[row.key] = CodeResult(
                max(prev.reads, row.reads), prev.first_time, prev.frame or row.fields["frame"]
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
class Report:
    markdown: str
    expected: int
    found: int
    by_symbology: dict[str, tuple[int, int]]
    missing: list[Key]
    foreign: list[Key]
    rows: int


def build_report(scan_paths: list[Path], expected_path: Path, purposes: set[str]) -> Report:
    rows = load_scans(scan_paths)
    expected = load_expected(expected_path, purposes)
    seen = summarize(rows)
    exp_keys = [(r["value"], r["symbology"]) for r in expected]
    found_keys = {k for k in exp_keys if k in seen}
    missing = [k for k in exp_keys if k not in seen]
    foreign = sorted(set(seen) - set(exp_keys))
    share = len(found_keys) / len(exp_keys)
    verdict = "цель достигнута" if share >= SUCCESS_SHARE else "ниже цели"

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
        "",
        f"**Найдено {len(found_keys)} из {len(exp_keys)} ({_share(len(found_keys), len(exp_keys))}) — "
        f"{verdict}** (критерий успеха ≥{SUCCESS_SHARE:.0%}, real/BARCODE_FIELD.md).",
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
        check_rows.append([
            r["value"], r["symbology"], r["shelf"] or "—", r["shelf_height_m"] or "—",
            r["position"] or "—", r["size"], "да" if res else "**нет**",
            res.reads if res else 0, res.first_time if res else "", res.frame if res else "",
        ])
    md += ["", "## Сверка", "", _table(
        ["Код", "Тип", "Полка", "Высота, м", "Позиция", "Размер", "Найден", "Кадров",
         "Первое чтение (UTC)", "Кадр-доказательство"],
        check_rows, right={2, 3, 4, 7},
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
    args = ap.parse_args(argv)
    try:
        scans = _expand(args.scans)
        if not scans:
            raise ReportError("нет CSV прохода (только perf?)")
        out = args.out or _default_out(scans[0])
        if out.exists():
            raise ReportError(f"{out} уже есть — не перезаписываю")
        rep = build_report(scans, args.expected, set(args.purpose or ["shelf"]))
        out.write_text(rep.markdown, encoding="utf-8")
    except ReportError as e:
        print(f"ошибка: {e}", file=sys.stderr)
        return 1
    share = rep.found / rep.expected
    print(f"Отчёт: {out}")
    print(f"Строк чтений: {rep.rows}. Найдено {rep.found} из {rep.expected} ({share:.0%}).")
    for sym, (exp, fnd) in rep.by_symbology.items():
        print(f"  {sym}: {fnd} из {exp} ({fnd / exp:.0%})")
    if rep.missing:
        print("Не найдены: " + ", ".join(f"{v} {s}" for v, s in rep.missing))
    if rep.foreign:
        print("Чужие коды: " + ", ".join(f"{v} {s}" for v, s in rep.foreign))
    verdict = "цель достигнута" if share >= SUCCESS_SHARE else "ниже цели"
    print(f"Критерий ≥{SUCCESS_SHARE:.0%}: {verdict}.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
