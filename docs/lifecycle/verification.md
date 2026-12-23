# Software verification cases and procedures

## Levels

| Level | Where | Drives | Verifies | Count |
|---|---|---|---|---|
| Unit (requirements-based) | `fcs/test/*.c`, `make test` | internal functions and `fcs_step()` | LLR-001..043 | 47 tests, 248 checks |
| Software-in-the-loop | `tests/test_hlr_system.py` | `build/libfcs.so` via ctypes, open loop and short closed-loop runs | HLRs | see trace matrix |
| FCS lab (closed loop) | `tests/test_hlr_results.py` on `results/*.json` from `scripts/run_all.py` | the compiled FCS against the nonlinear 6-DOF model with actuators, rotor delay, sensor noise/bias/delay, turbulence and fault injection | HLRs and system requirements | see trace matrix |
| Analysis | `rfc/analysis.py`, `rfc/sysid.py` | linear model of the full loop; sweep identification on the nonlinear simulation | HLR-018, HLR-019 | margins, bandwidth, phase delay |

`docs/trace_matrix.md` lists every test with the requirements it verifies
and whether it is a normal-range or robustness case.

## Normal-range and robustness cases

Normal-range: nominal sensor data, commanded maneuvers within the control
travel, all modes at both flight conditions, gain schedule at the ends and in
the middle of its range.

Robustness (tagged `@kind robustness`):

* lane hardover, drift, freeze, invalid flag and NaN/Inf on each sensor group;
* monitor thresholds at the boundary (difference exactly equal to the
  threshold is not a miscompare, the next float above it is), triplex and duplex;
* second failure (downmode) and duplex miscompare (auto-disengage);
* loss of navigation (downmode HOVER -> ACAH);
* BIT failure and power-up with failed lanes;
* undefined engage state, mode and axis enumerations;
* non-finite pilot inputs;
* saturated actuators with integrators (anti-windup);
* event counters at saturation (255, 0xFFFF);
* unavailable mode requests (airspeed out of range, sensors missing).

## Procedures

```
make lib test          # build and run the unit tests
make coverage          # clang-18 MC/DC run of the same unit tests
python3 scripts/run_all.py
python3 scripts/trace_matrix.py --check
python3 scripts/sysml_validate.py --pilot <pilot dir>
python3 -m pytest -q
```

CI (`.github/workflows/ci.yml`) runs the same sequence on `ubuntu-24.04`
and fails on any failing test, uncovered requirement, untraced tag, SysML
error, or a README headline number that differs from the results.

## Pass criteria

Unit tests: every `CHECK` holds.  HLR tests: the thresholds in each test,
taken from the system requirements.  Coverage: 100 % statement, branch and
MC/DC, or a written justification for each gap in `coverage_analysis.md`.
