"""Compare freshly generated results/*.json with a reference copy (the
committed results) and fail on any difference.

    python3 scripts/compare_results.py <reference dir> [<new dir>]

Numbers must agree to a relative tolerance of 1e-6 (absolute 1e-9 near
zero); strings, booleans, keys and list lengths must match exactly.  Fields
that describe the tool environment rather than results (tool version
strings) are ignored.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REL, ABS = 1e-6, 1e-9
IGNORE_KEYS = {"tool"}


def diff(a, b, path: str, out: list[str]) -> None:
    if isinstance(a, dict) and isinstance(b, dict):
        ka = set(a) - IGNORE_KEYS
        kb = set(b) - IGNORE_KEYS
        for k in sorted(ka ^ kb):
            out.append(f"{path}/{k}: key only in {'reference' if k in ka else 'new'}")
        for k in sorted(ka & kb):
            diff(a[k], b[k], f"{path}/{k}", out)
    elif isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            out.append(f"{path}: length {len(a)} != {len(b)}")
            return
        for i, (x, y) in enumerate(zip(a, b)):
            diff(x, y, f"{path}[{i}]", out)
    elif isinstance(a, bool) or isinstance(b, bool) or a is None or b is None or isinstance(a, str):
        if a != b:
            out.append(f"{path}: {a!r} != {b!r}")
    elif isinstance(a, (int, float)) and isinstance(b, (int, float)):
        if not math.isclose(float(a), float(b), rel_tol=REL, abs_tol=ABS):
            out.append(f"{path}: {a!r} != {b!r}")
    elif a != b:
        out.append(f"{path}: {a!r} != {b!r}")


def main() -> int:
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    ref = Path(sys.argv[1])
    new = Path(sys.argv[2]) if len(sys.argv) > 2 else ROOT / "results"
    files = sorted(p.name for p in ref.glob("*.json"))
    if not files:
        raise SystemExit(f"no reference json files in {ref}")
    out: list[str] = []
    for name in files:
        if not (new / name).exists():
            out.append(f"{name}: missing in new results")
            continue
        a = json.loads((ref / name).read_text(encoding="utf-8"))
        b = json.loads((new / name).read_text(encoding="utf-8"))
        diff(a, b, name, out)
    for line in out[:50]:
        print("MISMATCH", line)
    print(f"compared {len(files)} result files: {len(out)} mismatches")
    return 1 if out else 0


if __name__ == "__main__":
    sys.exit(main())
