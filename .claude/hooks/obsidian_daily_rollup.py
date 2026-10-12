#!/usr/bin/env python3
"""Daily rollup — called at 23:30 from CronCreate schedule.

Scans today's commits (git log --since=00:00), today's Daily note auto-log,
and writes an "## Итоги дня" summary section if not present yet. Idempotent:
safe to run multiple times per day.

Invoked by scheduled Claude agent — not by hook. This script is the canonical
aggregator; the agent runs it, inspects output, then optionally edits the
Daily note for polish.
"""
from __future__ import annotations

import datetime as dt
import os
import subprocess
import sys

# Корень репо = на два уровня выше .claude/hooks — не зависит от имени папки.
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
VAULT = os.path.join(REPO, "docs", "knowledge")


def _today_commits() -> list[str]:
    since = dt.datetime.now().strftime("%Y-%m-%d 00:00")
    try:
        out = subprocess.check_output(
            ["git", "-C", REPO, "log", f"--since={since}", "--pretty=format:%h %s"],
            stderr=subprocess.DEVNULL,
            text=True,
        )
        return [line for line in out.splitlines() if line.strip()]
    except Exception:
        return []


def _today_tags_added() -> list[str]:
    since = dt.datetime.now().strftime("%Y-%m-%d")
    try:
        out = subprocess.check_output(
            ["git", "-C", REPO, "tag", "--list", "--contains", "HEAD~20", "ue5-*"],
            stderr=subprocess.DEVNULL,
            text=True,
        )
        tags = [t.strip() for t in out.splitlines() if t.strip()]
        # only those whose creation is today — git tags don't carry dates by default;
        # we approximate by taking ue5-task* tags present and recent
        return tags
    except Exception:
        return []


def main() -> int:
    today = dt.datetime.now().strftime("%Y-%m-%d")
    daily = os.path.join(VAULT, "Daily", f"{today}.md")
    if not os.path.isfile(daily):
        print(f"no Daily/{today}.md — skipping rollup", file=sys.stderr)
        return 0

    with open(daily, encoding="utf-8") as f:
        body = f.read()

    if any(line.strip() == "## Итоги дня" for line in body.splitlines()):
        print("rollup section already present, skipping", file=sys.stderr)
        return 0

    commits = _today_commits()
    tags = _today_tags_added()

    rollup = ["\n## Итоги дня\n"]
    if commits:
        rollup.append("### Коммиты")
        rollup.extend(f"- `{c}`" for c in commits)
    else:
        rollup.append("- (коммитов за день нет)")

    if tags:
        rollup.append("\n### Теги")
        rollup.extend(f"- `{t}`" for t in tags)

    rollup.append("")
    with open(daily, "a", encoding="utf-8") as f:
        f.write("\n".join(rollup))

    print(f"rollup appended to {daily}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
