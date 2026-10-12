#!/usr/bin/env python3
"""SessionStart hook — injects recent Obsidian vault notes into Claude context.

Reads:
  - Home.md (always)
  - Latest 2 Daily/*.md (for continuity across days)
  - Latest 3 Decisions/*.md (most recent architectural decisions)

Output: JSON with hookSpecificOutput.additionalContext.
"""
from __future__ import annotations

import glob
import json
import os
import sys

# Force UTF-8 stdout on Windows (default cp1251 can't encode Cyrillic)
try:
    sys.stdout.reconfigure(encoding="utf-8")
except Exception:
    pass

# Корень репо = на два уровня выше .claude/hooks — не зависит от имени папки.
REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
VAULT = os.path.join(REPO, "docs", "knowledge")
DAILY_N = 2
DECISIONS_N = 3
MAX_CHARS = 8000  # avoid overwhelming context


def _read(path: str) -> str:
    try:
        with open(path, encoding="utf-8") as f:
            return f.read()
    except Exception as exc:
        return f"[read error: {exc}]"


def _latest(pattern: str, n: int) -> list[str]:
    files = sorted(glob.glob(pattern), reverse=True)
    return files[:n]


def _build_context() -> str:
    if not os.path.isdir(VAULT):
        return ""

    blocks: list[str] = ["# Obsidian vault (auto-injected at session start)"]

    home = os.path.join(VAULT, "Home.md")
    if os.path.isfile(home):
        blocks.append("## Home.md\n" + _read(home))

    for d in _latest(os.path.join(VAULT, "Daily", "*.md"), DAILY_N):
        blocks.append(f"## Daily/{os.path.basename(d)}\n" + _read(d))

    for dec in _latest(os.path.join(VAULT, "Decisions", "*.md"), DECISIONS_N):
        blocks.append(f"## Decisions/{os.path.basename(dec)}\n" + _read(dec))

    ctx = "\n\n---\n\n".join(blocks)
    if len(ctx) > MAX_CHARS:
        ctx = ctx[:MAX_CHARS] + f"\n\n[truncated — full vault at {VAULT}]"
    return ctx


def main() -> int:
    try:
        _ = sys.stdin.read()  # swallow hook input; we don't need it
    except Exception:
        pass

    ctx = _build_context()
    payload = {
        "hookSpecificOutput": {
            "hookEventName": "SessionStart",
            "additionalContext": ctx,
        }
    }
    print(json.dumps(payload, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
