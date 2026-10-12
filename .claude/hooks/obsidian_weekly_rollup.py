#!/usr/bin/env python3
"""Weekly rollup — Sunday 22:47. Aggregates 7 last Daily notes + git log into
a Weekly/YYYY-WNN.md file. Idempotent: re-runs append `-rerun` suffix instead
of overwriting.
"""
from __future__ import annotations

import datetime as dt
import glob
import os
import subprocess
import sys

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

# Корень репо = на два уровня выше .claude/hooks — не зависит от имени папки.
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
VAULT = os.path.join(REPO, "docs", "knowledge")
WEEKLY_DIR = os.path.join(VAULT, "Weekly")


def _week_commits() -> list[str]:
    try:
        out = subprocess.check_output(
            ["git", "-C", REPO, "log", "--since=7 days ago", "--pretty=format:%h %s"],
            stderr=subprocess.DEVNULL,
            text=True,
        )
        return [line for line in out.splitlines() if line.strip()]
    except Exception:
        return []


def _week_dailies() -> list[tuple[str, str]]:
    pattern = os.path.join(VAULT, "Daily", "*.md")
    files = sorted(glob.glob(pattern), reverse=True)[:7]
    result = []
    for f in files:
        try:
            with open(f, encoding="utf-8") as fp:
                result.append((os.path.basename(f), fp.read()))
        except Exception:
            pass
    return result


def main() -> int:
    now = dt.datetime.now()
    iso_year, iso_week, _ = now.isocalendar()
    week_id = f"{iso_year}-W{iso_week:02d}"
    os.makedirs(WEEKLY_DIR, exist_ok=True)
    path = os.path.join(WEEKLY_DIR, f"{week_id}.md")

    if os.path.isfile(path):
        path = os.path.join(WEEKLY_DIR, f"{week_id}-rerun-{now.strftime('%H%M')}.md")

    commits = _week_commits()
    dailies = _week_dailies()

    lines = [
        f"---",
        f'date: "{now.strftime("%Y-%m-%d")}"',
        f'week: "{week_id}"',
        f"tags: [weekly, auto]",
        f"---",
        "",
        f"# Weekly {week_id}",
        "",
        "## Главное за неделю",
        "- (agent: заполнить на основе Daily Что сделано)",
        "",
        "## Прогресс по UE5-миграции",
        "- (agent: проверить PLAN_UE5_MIGRATION.md, какие Task отмечены [x])",
        "",
        "## Коммиты",
    ]
    if commits:
        lines.extend(f"- `{c}`" for c in commits)
    else:
        lines.append("- (коммитов за неделю нет)")

    lines.extend(["", "## Daily-заметки за неделю"])
    for name, _ in dailies:
        lines.append(f"- [[{name.replace('.md', '')}]]")

    lines.extend([
        "",
        "## Проблемы недели",
        "- (agent: агрегировать из Daily Проблемы / Блокеры)",
        "",
        "## Решения / Инсайты",
        "- (agent: агрегировать из Daily Решения / Инсайты)",
        "",
        "## На следующую неделю",
        "-",
        "",
    ])

    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))

    print(f"weekly rollup: {path} ({len(commits)} commits, {len(dailies)} dailies)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
