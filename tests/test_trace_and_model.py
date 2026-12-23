"""Traceability, SysML cross-check and structural-coverage gates."""
from __future__ import annotations

import json
import sys

from conftest import ROOT

sys.path.insert(0, str(ROOT / "scripts"))
import trace_matrix as tm  # noqa: E402


def test_no_untraced_requirements():
    data, errors = tm.build()
    assert errors == []
    c = data["counts"]
    assert c["sys"] == 12 and c["hlr"] == 20 and c["llr"] == 43
    assert c["llr_with_code"] == c["llr"]
    assert c["reqs_with_tests"] == c["hlr"] + c["llr"]
    assert c["tests_robustness"] > 0 and c["tests_normal"] > 0


def test_sysml_ids_match_lifecycle_documents():
    sm = tm.parse_sysml()
    sysr = tm.parse_reqs(ROOT / "docs" / "lifecycle" / "SYS_requirements.md", "SYS")
    hlr = tm.parse_reqs(ROOT / "docs" / "lifecycle" / "HLR.md", "HLR")
    assert set(sm["sys_ids"]) == set(sysr)
    assert set(sm["hlr_ids"]) <= set(hlr)
    data, _ = tm.build()
    tests = {t["id"] for t in data["tests"]}
    assert len(sm["verification_tests"]) == 12
    assert set(sm["verification_tests"]) <= tests


def test_sysml_pilot_validation_result():
    """Written by scripts/sysml_validate.py (OMG SysML v2 Pilot Implementation)."""
    p = ROOT / "results" / "sysml_validation.json"
    r = json.loads(p.read_text(encoding="utf-8"))
    assert r["parsed_and_resolved"] and r["errors"] == []
    assert r["sys_requirements_missing"] == [] and r["unknown_ids"] == []


def test_structural_coverage_complete():
    c = json.loads((ROOT / "results" / "coverage.json").read_text(encoding="utf-8"))
    t = c["totals"]
    for k in ("lines", "branches", "mcdc", "functions"):
        assert t[k]["percent"] == 100.0, (k, t[k])
    assert c["gaps"] == []
