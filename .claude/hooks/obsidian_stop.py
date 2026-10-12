#!/usr/bin/env python3
"""Stop hook — appends a timestamp marker to today's Obsidian Daily note.

Runs after each Claude response. Creates today's Daily/YYYY-MM-DD.md with the
project's standard frontmatter if missing, then appends one line under
"## Auto-log". Claude itself is responsible for writing substantive content
(completed tasks, commits, blockers) via Edit/Write tools during the session.
"""
from __future__ import annotations

import datetime as dt
import json
import os
import sys

try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

# Корень репо = на два уровня выше .claude/hooks — не зависит от имени папки.
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
VAULT = os.path.join(REPO, "docs", "knowledge")
DAILY_DIR = os.path.join(VAULT, "Daily")

FRONTMATTER_TEMPLATE = """---
date: "{date}"
tags: [daily, auto]
---

# {date}

## Цель дня
- (agent: update on first meaningful turn)

## Что сделано
- (agent: update after each task/commit)

## Проблемы / Блокеры
-

## Решения / Инсайты
-

## На завтра
-

## Связанные заметки
-

## Auto-log
"""


def _read_stdin_json() -> dict:
    try:
        raw = sys.stdin.read()
        return json.loads(raw) if raw.strip() else {}
    except Exception:
        return {}


def _ensure_daily(path: str, today: str) -> None:
    if os.path.isfile(path):
        return
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(FRONTMATTER_TEMPLATE.format(date=today))


def _append_marker(path: str, ts: str, session_id: str) -> None:
    sid_short = (session_id or "?")[:8]
    line = f"- {ts} — agent turn (session {sid_short})\n"
    with open(path, "a", encoding="utf-8") as f:
        f.write(line)


def main() -> int:
    payload = _read_stdin_json()
    session_id = str(payload.get("session_id", ""))
    now = dt.datetime.now()
    today = now.strftime("%Y-%m-%d")
    ts = now.strftime("%H:%M")
    daily = os.path.join(DAILY_DIR, f"{today}.md")

    try:
        _ensure_daily(daily, today)
        _append_marker(daily, ts, session_id)
    except Exception as exc:
        # Never block Claude on a logging failure
        print(json.dumps({"suppressOutput": True}), file=sys.stdout)
        print(f"obsidian_stop: {exc}", file=sys.stderr)
        return 0

    # Silent success — no user-visible output
    print(json.dumps({"suppressOutput": True}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
