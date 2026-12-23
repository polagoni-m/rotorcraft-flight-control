"""Shared fixtures.  Result-based tests read results/*.json written by
`python3 scripts/run_all.py` (CI runs it before pytest)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def load_result(name: str) -> dict:
    p = ROOT / "results" / name
    if not p.exists():
        pytest.fail(f"{p} missing: run `make lib && python3 scripts/run_all.py` first")
    return json.loads(p.read_text(encoding="utf-8"))


@pytest.fixture(scope="session")
def res():
    return {n: load_result(f"{n}.json") for n in
            ("headline", "margins", "handling_qualities", "sysid", "scenarios", "vehicle_check")}
