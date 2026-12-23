# Structural coverage analysis

## Method

* Tool: clang 18 source-based coverage, `-fprofile-instr-generate
  -fcoverage-mapping -fcoverage-mcdc`, reports by `llvm-cov-18`
  (`make coverage`).  gcc 13 has no MC/DC option, so the coverage build uses
  clang 18; the delivered library is built with gcc and the same sources.
* Test driver: only the requirements-based unit tests in `fcs/test`
  (no coverage-only tests: every test carries an `@verifies` tag to an LLR).
* Output: `results/coverage.json` (totals, per file, list of every
  uncovered line, branch outcome and MC/DC condition) and
  `build/cov/show.txt` (annotated listing).

## Result

| Metric | Covered / total | % |
|---|---|---|
| Statements (lines) | 745 / 745 | 100 |
| Branches (decision outcomes) | 328 / 328 | 100 |
| MC/DC conditions | 45 / 45 | 100 |
| Regions | 619 / 619 | 100 |
| Functions | 39 / 39 | 100 |

The numbers in this table are checked against `results/coverage.json` by
`tests/test_readme_numbers.py`.

## Gaps and how they were closed

The first coverage run left these items uncovered; each was resolved by a
requirements-based test or by a design change, never by a test written only
to execute code:

| Item | Resolution |
|---|---|
| saturation of lane event counters at 255 (`sat_inc`) | LLR-007 states the saturation; T-VOT-09 holds a lane invalid for 300 frames |
| BIT frame counter at 0xFFFF | LLR-014 states the saturation; T-ENG-02 keeps the FCS in BIT for 65 600 frames |
| engage request with no available mode | T-ENG-03 requests engagement with all AHRS lanes invalid in STANDBY |
| axis staying in CAPTURE while moving | T-AX-02 and T-AX-03 release the stick while the speed is above the capture threshold |
| heave integrator direction for a positive Zd | the sign is now computed arithmetically (`-zd / fabsf(zd)`), removing a branch that could not be reached with the published derivatives (Zd < 0 at both conditions) |

## How MC/DC is measured here

clang's MC/DC reports, for every decision with 2 to 6 conditions, whether
each condition was shown to independently affect the decision outcome
(unique-cause or masking pairs from the executed test vectors).  Decisions
with one condition are covered by branch coverage.  The 45 conditions are
the conditions of all multi-condition decisions in `fcs/src`.

## Limits

* Coverage is measured on the host (x86-64) object code built by clang; no
  analysis of the object code produced for a target processor and no
  source-to-object traceability analysis are performed.
* The coverage tool itself is used as-is (no tool qualification).
