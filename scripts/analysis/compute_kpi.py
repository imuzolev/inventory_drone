#!/usr/bin/env python3
"""F.2 — Анализ KPI по 10 прогонам multi_level_mission.

Читает results/run_*/scan_report.json, считает метрики, сохраняет сводку.

Использование:
    python3 scripts/analysis/compute_kpi.py
    python3 scripts/analysis/compute_kpi.py --results-dir /path/to/results
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path


def load_reports(results_dir: Path) -> list[dict]:
    reports = []
    for run_dir in sorted(results_dir.glob("run_*")):
        report_file = run_dir / "scan_report.json"
        if report_file.exists():
            with open(report_file) as f:
                data = json.load(f)
            data["_run"] = run_dir.name
            reports.append(data)
    return reports


def compute_metrics(reports: list[dict]) -> dict:
    if not reports:
        return {}

    detections = [r.get("total_detections", 0) for r in reports]
    rates = [r.get("success_rate", 0.0) for r in reports]
    distances = [r.get("total_distance_m", 0.0) for r in reports]
    times = [r.get("total_time_sec", 0.0) for r in reports]

    passes = sum(1 for r in rates if r >= 0.80)

    return {
        "runs": len(reports),
        "passes_80pct": passes,
        "go_no_go": "GO → Phase 1" if passes == len(reports) else f"NO-GO ({passes}/{len(reports)} прошли порог)",
        "success_rate_avg": sum(rates) / len(rates),
        "success_rate_min": min(rates),
        "success_rate_max": max(rates),
        "detections_avg": sum(detections) / len(detections),
        "detections_min": min(detections),
        "detections_max": max(detections),
        "distance_avg_m": sum(distances) / len(distances),
        "time_avg_sec": sum(times) / len(times),
        "reads_per_meter": (
            (sum(detections) / len(detections)) / (sum(distances) / len(distances))
            if sum(distances) > 0 else 0.0
        ),
    }


def print_table(reports: list[dict], metrics: dict) -> str:
    lines = []
    lines.append("=" * 65)
    lines.append("F.2 KPI СВОДКА — PHASE 0 MVP")
    lines.append("=" * 65)

    # Header
    lines.append(f"{'Прогон':<12} {'Детекций':>10} {'Rate':>8} {'Дист,м':>8} {'Время,с':>9}")
    lines.append("-" * 55)

    for r in reports:
        rate = r.get("success_rate", 0.0)
        ok = "✓" if rate >= 0.80 else "✗"
        lines.append(
            f"{r['_run']:<12} "
            f"{r.get('total_detections', 0):>9}/48 "
            f"{rate*100:>7.1f}% "
            f"{r.get('total_distance_m', 0):>8.1f} "
            f"{r.get('total_time_sec', 0):>8.0f}  {ok}"
        )

    lines.append("-" * 55)
    lines.append(
        f"{'СРЕДНЕЕ':<12} "
        f"{metrics['detections_avg']:>9.1f}/48 "
        f"{metrics['success_rate_avg']*100:>7.1f}% "
        f"{metrics['distance_avg_m']:>8.1f} "
        f"{metrics['time_avg_sec']:>8.0f}"
    )
    lines.append("")
    lines.append(f"success_rate:  avg={metrics['success_rate_avg']*100:.1f}%  "
                 f"min={metrics['success_rate_min']*100:.1f}%  "
                 f"max={metrics['success_rate_max']*100:.1f}%")
    lines.append(f"detections:    avg={metrics['detections_avg']:.1f}  "
                 f"min={metrics['detections_min']}  "
                 f"max={metrics['detections_max']}")
    lines.append(f"reads/meter:   {metrics['reads_per_meter']:.3f}  (цель > 0.5)")
    lines.append(f"порог ≥80%:    {metrics['passes_80pct']}/{metrics['runs']} прогонов")
    lines.append("")
    lines.append(f"Go/No-Go:      {metrics['go_no_go']}")
    lines.append("=" * 65)

    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser(description="F.2 KPI анализ")
    parser.add_argument(
        "--results-dir",
        default=str(Path(__file__).parent.parent.parent / "results"),
        help="Директория с run_* папками",
    )
    args = parser.parse_args()

    results_dir = Path(args.results_dir)
    if not results_dir.exists():
        print(f"ОШИБКА: директория не найдена: {results_dir}")
        print("Сначала запустите: bash scripts/run_f1_ten_runs.sh")
        raise SystemExit(1)

    reports = load_reports(results_dir)
    if not reports:
        print(f"ОШИБКА: scan_report.json не найдены в {results_dir}/run_*/")
        raise SystemExit(1)

    metrics = compute_metrics(reports)
    summary = print_table(reports, metrics)

    print(summary)

    # Сохранить сводку
    summary_path = results_dir / "kpi_summary.txt"
    summary_path.write_text(summary, encoding="utf-8")
    print(f"\nСводка сохранена: {summary_path}")

    # JSON для машинной обработки
    json_path = results_dir / "kpi_summary.json"
    json_path.write_text(json.dumps(metrics, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"JSON метрики:     {json_path}")


if __name__ == "__main__":
    main()
