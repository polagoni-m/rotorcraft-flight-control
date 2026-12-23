"""Bidirectional trace matrix: SYS -> HLR -> LLR -> code -> test.

Sources read:
  docs/lifecycle/SYS_requirements.md   '### SYS-nnn' headings
  docs/lifecycle/HLR.md, LLR.md        '### HLR-nnn' / '### LLR-nnn' + 'Parents:' lines
  fcs/src/*.c                          '@implements LLR-...' comments (function that follows)
  fcs/test/*.c                         '@verifies ... @kind ...' comments + test tables
  tests/test_*.py                      '# @verifies ... @kind ...' comments (def that follows)
  model/rotorcraft_fcs.sysml           requirement ids <'SYS-nnn'> and verification cases

Writes docs/trace_matrix.md and results/trace.json.
  --check   exit 1 on any untraced item: a requirement without parent/children,
            an LLR without code or test, a test or code tag naming an unknown id,
            a SYS requirement missing from (or extra in) the SysML model.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs" / "lifecycle"
REQ_RE = re.compile(r"\b((?:SYS|HLR|LLR)-\d{3})\b")


def ids_in(text: str) -> list[str]:
    return REQ_RE.findall(text)


def parse_reqs(path: Path, prefix: str) -> dict:
    reqs: dict[str, dict] = {}
    cur = None
    for line in path.read_text(encoding="utf-8").splitlines():
        m = re.match(rf"^###\s+({prefix}-\d{{3}})\s+(.*)$", line)
        if m:
            cur = m.group(1)
            reqs[cur] = {"title": m.group(2).strip(), "parents": []}
            continue
        if cur and line.startswith("Parents:"):
            reqs[cur]["parents"] = ids_in(line)
    return reqs


def parse_c_code() -> dict:
    """LLR -> list of 'file:function'."""
    impl = defaultdict(list)
    for f in sorted((ROOT / "fcs" / "src").glob("*.c")):
        lines = f.read_text(encoding="utf-8").splitlines()
        for i, line in enumerate(lines):
            if "@implements" in line:
                fn = "?"
                for nxt in lines[i + 1:i + 6]:
                    m = re.match(r"^(?:static\s+)?[\w\s\*]+?\b(\w+)\s*\(", nxt)
                    if m and not nxt.lstrip().startswith(("/*", "*")):
                        fn = m.group(1)
                        break
                for rid in ids_in(line.split("@implements", 1)[1]):
                    impl[rid].append(f"{f.name}:{fn}")
    return impl


def parse_c_tests() -> list[dict]:
    tests = []
    for f in sorted((ROOT / "fcs" / "test").glob("test_*.c")):
        text = f.read_text(encoding="utf-8")
        tags = {}
        for m in re.finditer(r"@verifies\s+([^@]*)@kind\s+(\w+)\s*\*/\s*\n\s*static\s+void\s+(\w+)\s*\(", text):
            tags[m.group(3)] = (ids_in(m.group(1)), m.group(2))
        for m in re.finditer(r'\{\s*"(T-[A-Z]+-\d+)\s+([^"]*)"\s*,\s*(\w+)\s*\}', text):
            tid, title, fn = m.groups()
            v, kind = tags.get(fn, ([], "?"))
            tests.append({"id": tid, "title": title, "file": f"fcs/test/{f.name}", "function": fn,
                          "verifies": v, "kind": kind})
    return tests


def parse_py_tests() -> list[dict]:
    tests = []
    for f in sorted((ROOT / "tests").glob("test_*.py")):
        lines = f.read_text(encoding="utf-8").splitlines()
        for i, line in enumerate(lines):
            m = re.match(r"^\s*#\s*@verifies\s+(.*?)\s*@kind\s+(\w+)", line)
            if not m:
                continue
            for nxt in lines[i + 1:i + 4]:
                d = re.match(r"^\s*def\s+(test_\w+)\s*\(", nxt)
                if d:
                    tests.append({"id": f"{f.stem}::{d.group(1)}", "title": d.group(1), "file": f"tests/{f.name}",
                                  "function": d.group(1), "verifies": ids_in(m.group(1)), "kind": m.group(2)})
                    break
    return tests


def parse_sysml(p: Path | None = None) -> dict:
    p = p or ROOT / "model" / "rotorcraft_fcs.sysml"
    if not p.exists():
        return {"present": False, "sys_ids": [], "hlr_ids": [], "verification_tests": []}
    text = p.read_text(encoding="utf-8")
    sys_ids = sorted(set(re.findall(r"<'(SYS-\d{3})'>", text)))
    hlr_ids = sorted(set(re.findall(r"<'(HLR-\d{3})'>", text)))
    vtests = sorted(set(re.findall(r"doc\s*/\*\s*test:\s*([\w:./-]+)", text)))
    return {"present": True, "sys_ids": sys_ids, "hlr_ids": hlr_ids, "verification_tests": vtests}


def build() -> tuple[dict, list[str]]:
    sysr = parse_reqs(DOCS / "SYS_requirements.md", "SYS")
    hlr = parse_reqs(DOCS / "HLR.md", "HLR")
    llr = parse_reqs(DOCS / "LLR.md", "LLR")
    impl = parse_c_code()
    tests = parse_c_tests() + parse_py_tests()
    sysml = parse_sysml()
    known = set(sysr) | set(hlr) | set(llr)
    errors: list[str] = []

    children = defaultdict(list)
    for rid, r in list(hlr.items()) + list(llr.items()):
        if not r["parents"]:
            errors.append(f"{rid}: no parent requirement")
        for p in r["parents"]:
            if p not in known:
                errors.append(f"{rid}: unknown parent {p}")
            children[p].append(rid)
        if rid.startswith("HLR") and any(not p.startswith("SYS") for p in r["parents"]):
            errors.append(f"{rid}: HLR parent must be a SYS requirement")
        if rid.startswith("LLR") and any(not p.startswith("HLR") for p in r["parents"]):
            errors.append(f"{rid}: LLR parent must be an HLR")

    verified_by = defaultdict(list)
    for t in tests:
        if not t["verifies"]:
            errors.append(f"test {t['id']}: no @verifies tag")
        if t["kind"] not in ("normal", "robustness"):
            errors.append(f"test {t['id']}: @kind must be normal or robustness")
        for rid in t["verifies"]:
            if rid not in known:
                errors.append(f"test {t['id']}: unknown requirement {rid}")
            verified_by[rid].append(t["id"])
    for rid in impl:
        if rid not in llr:
            errors.append(f"code tag names unknown LLR {rid}")

    for rid in sysr:
        if not children[rid]:
            errors.append(f"{rid}: no HLR child")
    for rid in hlr:
        if not children[rid]:
            errors.append(f"{rid}: no LLR child")
        if not verified_by[rid]:
            errors.append(f"{rid}: no verifying test")
    for rid in llr:
        if not impl.get(rid):
            errors.append(f"{rid}: no implementing code")
        if not verified_by[rid]:
            errors.append(f"{rid}: no verifying test")

    if sysml["present"]:
        miss = sorted(set(sysr) - set(sysml["sys_ids"]))
        extra = sorted(set(sysml["sys_ids"]) - set(sysr))
        if miss:
            errors.append(f"SysML model is missing system requirements {miss}")
        if extra:
            errors.append(f"SysML model has unknown requirement ids {extra}")
        test_ids = {t["id"] for t in tests}
        for vt in sysml["verification_tests"]:
            if vt not in test_ids:
                errors.append(f"SysML verification case names unknown test {vt}")
    else:
        errors.append("SysML model model/rotorcraft_fcs.sysml not found")

    data = {
        "counts": {
            "sys": len(sysr), "hlr": len(hlr), "llr": len(llr),
            "tests_total": len(tests),
            "tests_c_unit": sum(1 for t in tests if t["file"].startswith("fcs/")),
            "tests_python": sum(1 for t in tests if t["file"].startswith("tests/")),
            "tests_normal": sum(1 for t in tests if t["kind"] == "normal"),
            "tests_robustness": sum(1 for t in tests if t["kind"] == "robustness"),
            "llr_with_code": sum(1 for r in llr if impl.get(r)),
            "reqs_with_tests": sum(1 for r in list(hlr) + list(llr) if verified_by[r]),
            "sysml_requirements": len(sysml["sys_ids"]),
            "sysml_verification_cases": len(sysml["verification_tests"]),
            "untraced": len(errors),
        },
        "sys": {k: {**v, "children": children[k]} for k, v in sysr.items()},
        "hlr": {k: {**v, "children": children[k], "tests": verified_by[k]} for k, v in hlr.items()},
        "llr": {k: {**v, "code": impl.get(k, []), "tests": verified_by[k]} for k, v in llr.items()},
        "tests": tests,
        "errors": errors,
    }
    return data, errors


def write_md(d: dict) -> None:
    c = d["counts"]
    out = ["# Trace matrix", "",
           "Generated by `scripts/trace_matrix.py` from requirement tags in the documents, code and tests.",
           "Do not edit by hand.", "",
           f"{c['sys']} system requirements, {c['hlr']} high-level requirements, {c['llr']} low-level "
           f"requirements, {c['tests_total']} tests ({c['tests_c_unit']} C unit, {c['tests_python']} Python; "
           f"{c['tests_normal']} normal-range, {c['tests_robustness']} robustness). "
           f"Untraced items: {c['untraced']}.", "",
           "## System -> high-level requirements", "", "| SYS | Title | HLR |", "|---|---|---|"]
    for k, v in d["sys"].items():
        out.append(f"| {k} | {v['title']} | {', '.join(v['children'])} |")
    out += ["", "## High-level requirements", "", "| HLR | Title | Parents | LLR | Tests |", "|---|---|---|---|---|"]
    for k, v in d["hlr"].items():
        out.append(f"| {k} | {v['title']} | {', '.join(v['parents'])} | {', '.join(v['children'])} | "
                   f"{'<br>'.join(v['tests'])} |")
    out += ["", "## Low-level requirements", "", "| LLR | Title | Parents | Code | Tests |", "|---|---|---|---|---|"]
    for k, v in d["llr"].items():
        out.append(f"| {k} | {v['title']} | {', '.join(v['parents'])} | {'<br>'.join(v['code'])} | "
                   f"{'<br>'.join(v['tests'])} |")
    out += ["", "## Tests -> requirements", "", "| Test | Kind | Verifies | File |", "|---|---|---|---|"]
    for t in d["tests"]:
        out.append(f"| {t['id']} {t['title'] if t['file'].startswith('fcs/') else ''} | {t['kind']} | "
                   f"{', '.join(t['verifies'])} | {t['file']} |")
    if d["errors"]:
        out += ["", "## Untraced items", ""] + [f"- {e}" for e in d["errors"]]
    (ROOT / "docs" / "trace_matrix.md").write_text("\n".join(out) + "\n", encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="exit 1 on any untraced item")
    a = ap.parse_args()
    d, errors = build()
    write_md(d)
    (ROOT / "results").mkdir(exist_ok=True)
    (ROOT / "results" / "trace.json").write_text(json.dumps(d, indent=2) + "\n", encoding="utf-8")
    c = d["counts"]
    print(f"trace: {c['sys']} SYS, {c['hlr']} HLR, {c['llr']} LLR, {c['tests_total']} tests, "
          f"untraced {c['untraced']}")
    for e in errors:
        print("  UNTRACED:", e)
    return 1 if (a.check and errors) else 0


if __name__ == "__main__":
    sys.exit(main())
