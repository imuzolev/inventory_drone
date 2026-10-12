#!/usr/bin/env python3
"""Проверка пробного прогона читалки после установки (install_onboard.sh) — на борту.

  smoke_check.py <лог-папка прогона> <expected.csv>

Код выхода 0 — прочитано ровно ожидаемое и прогон завершился штатно; 1 — нет.
Печатает мс декода 1080p (perf) — первая цифра скорости на A55 для Э0.4.
"""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path


def _one(where: Path, pattern: str) -> Path:
    found = sorted(where.glob(pattern))
    if len(found) != 1:
        raise ValueError(f"{where}/{pattern}: найдено {len(found)}, ждём 1")
    return found[0]


def _rows(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def check(log_dir: Path, expected_csv: Path) -> list[str]:
    """Список проблем; пустой — прогон хороший. Сводку печатает в stdout."""
    problems: list[str] = []
    want = {(r["value"], r["symbology"]) for r in _rows(expected_csv)}
    got = {(r["value"], r["symbology"]) for r in _rows(_one(log_dir, "scan_*[0-9].csv"))}
    if got != want:
        problems.append(f"коды: не прочитаны {sorted(want - got)}, лишние {sorted(got - want)}")
    meta = json.loads(_one(log_dir, "scan_*_meta.json").read_text(encoding="utf-8"))
    if meta.get("stop_reason") != "end_of_input":
        problems.append(f"stop_reason = {meta.get('stop_reason')!r}, ждём end_of_input")
    perf = _rows(_one(log_dir, "scan_*_perf.csv"))
    if not perf:
        problems.append("perf пустой")
    else:
        # Перцентили в perf — за каждый интервал отдельно (последняя строка — хвост в 1-2 кадра),
        # общий p50 из них не собрать: печатаем все строки.
        by_row = ", ".join(f"{r['decode_ms_p50'] or '—'}/{r['decode_ms_p95'] or '—'}" for r in perf)
        print(
            f"[smoke] кодов {len(got)}/{len(want)}, кадров {meta.get('frames_decoded')}, "
            f"декод 1080p p50/p95 по интервалам perf, мс: {by_row}"
        )
    return problems


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print(__doc__, file=sys.stderr)
        return 2
    try:
        problems = check(Path(argv[0]), Path(argv[1]))
    except (OSError, ValueError, KeyError, json.JSONDecodeError) as e:
        problems = [f"не разобрать прогон: {e!r}"]
    for p in problems:
        print(f"[smoke] ПРОБЛЕМА: {p}", file=sys.stderr)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
