# Reviews checklist

Self-review records (one person; no independent reviewer - see PSAC section 7).
Each item lists the evidence used.  The question sets follow the topics of
the DO-178C verification objective tables A-3 to A-5; the wording is this
project's.

## A. High-level requirements (ref. Table A-3)

| # | Question | Result | Evidence |
|---|---|---|---|
| A1 | Every HLR traces to at least one system requirement? | Yes | `trace_matrix.md`, CI trace gate |
| A2 | Every system requirement is covered by HLRs? | Yes | trace gate |
| A3 | HLRs are unambiguous, verifiable, with units on numeric values? | Yes | HLR.md review |
| A4 | HLRs are consistent with each other (no conflicting priorities)? | Yes - pilot priority (HLR-004) over all hold functions | HLR.md |
| A5 | Algorithms are accurate (control law against the linear model)? | Yes | margins and bandwidth analyses, sweep identification |
| A6 | HLRs are compatible with the target computer? | Partly - PC target only | PSAC section 7 |

## B. Low-level requirements and architecture (ref. Table A-4)

| # | Question | Result | Evidence |
|---|---|---|---|
| B1 | Every LLR traces to an HLR? | Yes | trace gate |
| B2 | Derived LLRs identified? | Yes - LLR-007 counter saturation, LLR-014 BIT duration and counter saturation, LLR-035 integrator clamp, undefined-enumeration handling in LLR-018/020/027 | SDD section 7 |
| B3 | Data and control flow consistent (one writer per state variable)? | Yes | SDD section 1, `fcs.c` sequence |
| B4 | Architecture free of recursion and dynamic memory? | Yes | `test_no_dynamic_memory_or_recursion_in_sources` |
| B5 | Partitioning | Not applicable (single function) | - |

## C. Source code (ref. Table A-5)

| # | Question | Result | Evidence |
|---|---|---|---|
| C1 | Code implements the LLRs and only the LLRs? | Yes - every function with logic carries `@implements` | trace gate, code review |
| C2 | Coding standard (PSAC section 4) followed? | Yes, by review and compiler options | `Makefile` WARN flags, review of each file |
| C3 | Every `switch` has a `default`; every enumeration input checked? | Yes | `fcs_modes.c`, T-AX-05 |
| C4 | No floating-point equality tests on computed values? | Yes - comparisons use thresholds | code review |
| C5 | Divisions protected? | Yes - divisors are generated constants (Ld, Zd, schedule span) never zero; `-zd / fabsf(zd)` with Zd from the published data | `fcs_gains.h`, review |
| C6 | Non-finite inputs handled? | Yes - sensors (voter) and pilot inputs (LLR-043) | T-VOT-10, T-LAW-12, SIL robustness tests |
| C7 | Outputs bounded? | Yes | LLR-040, `test_deterministic_and_bounded` |
| C8 | Code traceable to LLRs and LLRs to code? | Yes | `trace_matrix.md` |

## D. Verification results (ref. Tables A-6, A-7)

| # | Question | Result | Evidence |
|---|---|---|---|
| D1 | Test cases cover every requirement with normal-range cases? | Yes | trace matrix (kind column) |
| D2 | Robustness cases exist for every input class? | Yes | `verification.md` list |
| D3 | Test results reviewed and failures explained? | Yes | `problem_reports.md` |
| D4 | Structural coverage complete or gaps justified? | 100 % statement / branch / MC/DC | `coverage_analysis.md` |
| D5 | Coverage achieved by requirements-based tests only? | Yes | `coverage_analysis.md` |
| D6 | Headline numbers in the README equal the generated results? | Yes, by test | `tests/test_readme_numbers.py` |
