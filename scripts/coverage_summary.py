"""Summarise llvm-cov (clang >= 18, -fcoverage-mcdc) output into results/coverage.json.

usage: coverage_summary.py <export.json> <show.txt> <out.json>

Lists every uncovered line, branch outcome and MC/DC condition so each gap
can be explained in docs/lifecycle/coverage_analysis.md.
"""
import json
import re
import subprocess
import sys
from pathlib import Path


def main():
    exp, show, out = sys.argv[1], sys.argv[2], sys.argv[3]
    d = json.load(open(exp))["data"][0]
    tot = d["totals"]
    files = {}
    for f in d["files"]:
        name = Path(f["filename"]).name
        s = f["summary"]
        files[name] = {k: {"covered": s[k]["covered"], "count": s[k]["count"], "percent": round(s[k]["percent"], 2)}
                       for k in ("lines", "branches", "regions", "functions", "mcdc")}
    gaps = []
    cur = None
    for line in open(show, encoding="utf-8", errors="replace"):
        m = re.match(r"^(\S+\.c):$", line.strip())
        if m:
            cur = Path(m.group(1)).name
            continue
        b = re.search(r"Branch \((\d+):(\d+)\): \[True: ([^,]+), False: ([^\]]+)\]", line)
        if b and (b.group(3).strip() == "0" or b.group(4).strip() == "0"):
            gaps.append({"file": cur, "line": int(b.group(1)), "kind": "branch",
                         "true": b.group(3).strip(), "false": b.group(4).strip()})
        u = re.search(r"Condition C(\d+) --> \((\d+):(\d+)\).*not covered", line)
        if u:
            gaps.append({"file": cur, "line": int(u.group(2)), "kind": "mcdc_condition"})
        z = re.match(r"^\s*(\d+)\|\s+0\|", line)
        if z:
            gaps.append({"file": cur, "line": int(z.group(1)), "kind": "line"})
    try:
        ver = subprocess.run(["clang-18", "--version"], capture_output=True, text=True).stdout.splitlines()[0]
    except (OSError, IndexError):
        ver = "clang-18"
    result = {
        "tool": ver + " (-fprofile-instr-generate -fcoverage-mapping -fcoverage-mcdc), llvm-cov-18",
        "test_driver": "fcs/test (requirements-based unit tests)",
        "totals": {k: {"covered": tot[k]["covered"], "count": tot[k]["count"], "percent": round(tot[k]["percent"], 2)}
                   for k in ("lines", "branches", "regions", "functions", "mcdc")},
        "files": files,
        "gaps": gaps,
    }
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=2)
        fh.write("\n")
    t = result["totals"]
    print(f"statement(lines) {t['lines']['percent']}%  branch {t['branches']['percent']}%  "
          f"MC/DC {t['mcdc']['percent']}% ({t['mcdc']['covered']}/{t['mcdc']['count']} conditions)  gaps {len(gaps)}")


if __name__ == "__main__":
    main()
