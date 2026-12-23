"""Validate model/rotorcraft_fcs.sysml with the OMG SysML v2 Pilot
Implementation (open source, EPL-2.0) and cross-check its requirement ids
against the lifecycle documents.

The pilot's command-line REPL (org.omg.sysml.interactive.SysMLInteractive,
in jupyter-sysml-kernel-<ver>-all.jar) parses and resolves one input line
at a time.  This script sends the whole model as one line (line comments
removed), collects the REPL output until the next prompt, and stops the JVM (the REPL loops on end-of-input, so stdin is kept
open and the process is terminated explicitly).

    python3 scripts/sysml_validate.py --pilot <dir containing the jar and sysml.library>

Exit 0 when the pilot reports no ERROR and every SYS requirement is in the
model; writes results/sysml_validation.json.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import queue
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "model" / "rotorcraft_fcs.sysml"


def find_pilot(d: str) -> tuple[str, str]:
    jars = sorted(glob.glob(os.path.join(d, "**", "jupyter-sysml-kernel-*-all.jar"), recursive=True))
    libs = sorted(glob.glob(os.path.join(d, "**", "sysml.library"), recursive=True))
    if not jars or not libs:
        raise SystemExit(f"SysML pilot jar / sysml.library not found under {d}")
    return jars[-1], libs[-1]


def run_pilot(jar: str, lib: str, text: str, timeout: float) -> str:
    # the REPL reads one line per cell: drop // comments and join the model
    # into a single line (block comments /* */ are kept, they hold the docs)
    lines = [re.sub(r"//.*$", "", ln).strip() for ln in text.splitlines()]
    cell = " ".join(ln for ln in lines if ln) + "\n"
    proc = subprocess.Popen(["java", "-Xss8m", "-cp", jar, "org.omg.sysml.interactive.SysMLInteractive",
                             lib.rstrip("/") + "/"],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, bufsize=1)
    q: queue.Queue = queue.Queue()

    def reader():
        assert proc.stdout is not None
        buf = ""
        while True:
            ch = proc.stdout.read(1)
            if not ch:
                if buf:
                    q.put(buf)
                q.put(None)
                return
            buf += ch
            if ch == "\n" or re.search(r"\d+> $", buf):
                q.put(buf)
                buf = ""

    threading.Thread(target=reader, daemon=True).start()
    out: list[str] = []
    prompts = 0
    sent = False
    t_end = time.time() + timeout
    try:
        while time.time() < t_end:
            try:
                line = q.get(timeout=1.0)
            except queue.Empty:
                continue
            if line is None:
                break
            if "NoSuchElementException" in line:
                break
            if not line.startswith("Reading "):
                out.append(line)
            if re.search(r"\d+> $", line):
                prompts += 1
                if not sent:
                    assert proc.stdin is not None
                    proc.stdin.write(cell)
                    proc.stdin.flush()
                    sent = True
                elif prompts >= 2:
                    break
        else:
            out.append("TIMEOUT waiting for the SysML pilot\n")
    finally:
        proc.kill()
        proc.wait()
    return "".join(out)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pilot", default=os.environ.get("SYSML_PILOT", ""),
                    help="directory with jupyter-sysml-kernel-*-all.jar and sysml.library")
    ap.add_argument("--model", default=str(MODEL))
    ap.add_argument("--timeout", type=float, default=600.0)
    a = ap.parse_args()
    if not a.pilot:
        raise SystemExit("give --pilot or set SYSML_PILOT")
    jar, lib = find_pilot(a.pilot)
    text = Path(a.model).read_text(encoding="utf-8")
    t0 = time.time()
    log = run_pilot(jar, lib, text, a.timeout)
    errors = [ln.strip() for ln in log.splitlines() if "ERROR" in ln]
    warnings = [ln.strip() for ln in log.splitlines() if "WARNING" in ln]
    parsed = "TIMEOUT" not in log and bool(re.search(r"Package RotorcraftFCS", log))

    sys.path.insert(0, str(ROOT / "scripts"))
    import trace_matrix as tr  # noqa: E402
    sysr = tr.parse_reqs(ROOT / "docs" / "lifecycle" / "SYS_requirements.md", "SYS")
    hlr = tr.parse_reqs(ROOT / "docs" / "lifecycle" / "HLR.md", "HLR")
    sm = tr.parse_sysml(Path(a.model))
    missing = sorted(set(sysr) - set(sm["sys_ids"]))
    unknown = sorted((set(sm["sys_ids"]) - set(sysr)) | (set(sm["hlr_ids"]) - set(hlr)))

    res = {
        "tool": f"OMG SysML v2 Pilot Implementation ({Path(jar).name})",
        "model": str(Path(a.model).relative_to(ROOT)) if Path(a.model).is_relative_to(ROOT) else a.model,
        "parsed_and_resolved": parsed,
        "errors": errors,
        "warnings": warnings,
        "sys_requirements_in_model": len(sm["sys_ids"]),
        "sys_requirements_missing": missing,
        "unknown_ids": unknown,
        "verification_cases": len(sm["verification_tests"]),
        "seconds": round(time.time() - t0, 1),
    }
    if Path(a.model).resolve() == MODEL.resolve():
        (ROOT / "results").mkdir(exist_ok=True)
        (ROOT / "results" / "sysml_validation.json").write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    print(log.strip()[-3000:])
    print(json.dumps({k: v for k, v in res.items() if k not in ("errors", "warnings")}, indent=1))
    for e in errors:
        print("  ", e)
    ok = parsed and not errors and not missing and not unknown
    print("SYSML VALIDATION", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
