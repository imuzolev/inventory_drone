"""Общие фикстуры: модули читалки на sys.path и листы лесенки из make_sheets.py."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

ONBOARD = Path(__file__).resolve().parents[1]
TESTS = Path(__file__).resolve().parent
for p in (ONBOARD, TESTS):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from synth import SheetCode, build_sheets  # noqa: E402


@pytest.fixture(scope="session")
def sheets(tmp_path_factory: pytest.TempPathFactory) -> dict[str, SheetCode]:
    """Коды лесенки по размеру: {'qr_120mm': SheetCode, 'c128_1.5mm': ...}."""
    out = tmp_path_factory.mktemp("sheets")
    return {c.size: c for c in build_sheets(out) if c.pdf.name == "ladder.pdf"}


@pytest.fixture(scope="session")
def reader_cfg():  # type: ignore[no-untyped-def]
    from reader_config import load_config

    return load_config(ONBOARD / "barcode_reader.yaml")
