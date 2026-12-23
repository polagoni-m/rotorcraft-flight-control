# rotorcraft-flight-control

Helicopter flight control system for a UH-1H simulation model built from
public NASA data: model-following ACAH control laws with hover, velocity,
altitude and heading hold, a three-layer mode-logic state machine and
triplex sensor redundancy management, written in C99 behind a fixed-step
`fcs_step()` interface. It comes with DO-178C-style process artifacts
(requirements, design, bidirectional traceability, requirements-based tests,
MC/DC structural coverage), a SysML v2 system model checked with the OMG
pilot implementation, a closed-loop FCS simulation lab with fault injection
and Dryden turbulence, and frequency-sweep system identification.

![Roll-gyro hardover on AHRS lane 1, voted out and isolated in 0.07 s; the aircraft holds hover](results/demo_sensor_failure.gif)

## Headline results

All numbers below are computed by `scripts/run_all.py` and `make coverage`,
stored in `results/*.json`, and checked against this README by
`tests/test_readme_numbers.py`. The stability and handling-qualities metrics
are computed on the simulation model; they are not an approval finding.

**Stability margins** (loop broken at each actuator input, all other loops
closed; actuators, 65 ms equivalent rotor/compute/hold delay, sensor delays
and gyro filters included)

| | Value |
|---|---|
| Minimum phase margin, ACAH / HOVER / VEL, hover and 60 kt | 50.1 deg |
| Minimum gain margin, same set | 9.0 dB |
| Roll, hover ACAH (analytic) | crossover 3.33 rad/s, PM 52.5 deg, GM 10.9 dB |
| Roll, hover ACAH (identified from a sweep of the nonlinear simulation) | crossover 3.30 rad/s, PM 53.2 deg |
| Pitch, hover ACAH (identified) | PM 50.9 deg |
| Analytic vs identified broken-loop response, 0.5-15 rad/s | RMS error 1.1 dB, 3.9 deg |

**Handling-qualities metrics in the manner of ADS-33E-PRF** (ACAH, attitude to stick)

| | Hover | 60 kt |
|---|---|---|
| Roll attitude bandwidth, conservative (lesser of gain and phase bandwidth) | 4.23 rad/s | 4.17 rad/s |
| Roll attitude phase bandwidth (the ADS-33E definition for attitude command) | 4.74 rad/s | 4.77 rad/s |
| Pitch attitude bandwidth, conservative | 4.05 rad/s | 4.08 rad/s |
| Pitch attitude phase bandwidth | 4.26 rad/s | 4.30 rad/s |
| Roll / pitch phase delay | 0.107 s / 0.108 s | 0.107 s / 0.108 s |
| Roll bandwidth / phase delay from sweep identification | 4.37 rad/s / 0.103 s | |
| Roll disturbance-rejection bandwidth | 2.14 rad/s | |

Gyro filtering: the 2/rev (10.8 Hz) notch plus the 20 Hz low-pass attenuate
rotor vibration on the rate gyros by 21.1 dB (the notch alone by 20.0 dB)
and together cost 4.1 deg of roll phase margin.

**Redundancy management and failure transients** (FCS lab, hover hold;
attitude change relative to the same run without the fault)

| Event | Result |
|---|---|
| Six single-lane faults (hardover, drift, freeze, NaN on AHRS; altitude hardover on air data) | mode retained in all six; largest roll transient 0.12 deg |
| Roll-gyro hardover | lane isolated after 0.07 s |
| Second AHRS lane lost | downmode HOVER -> SAS, roll transient 0.74 deg |
| Duplex miscompare (bad lane cannot be identified) | automatic disengage after 1.18 s, roll transient 2.14 deg |
| Engagement and mode changes (SAS -> ACAH -> HOVER) | attitude change in the first 0.5 s at most 0.08 deg; actuator command continuous in the switch frame |

**Hover hold in moderate turbulence** (Dryden, W20 = 30 kt, 5 m/s steady
wind, 30 m height, 80 s): position error RMS 0.84 m, maximum 1.87 m; height
error maximum 0.59 m.

**Software verification**

| | Value |
|---|---|
| Requirements | 12 system, 20 high-level, 43 low-level |
| Tests | 77 requirements-based tests (47 C unit tests with 248 checks, 30 Python SIL / FCS-lab tests), 55 normal-range and 22 robustness |
| Structural coverage (clang 18, requirements-based tests only) | MC/DC 45/45 conditions, statements 745/745, branches 328/328 |
| Traceability | SYS -> HLR -> LLR -> code -> test, generated; 0 untraced items (CI gate) |
| SysML v2 model | parsed and resolved by the OMG SysML v2 Pilot Implementation 0.64.0 with 0 errors |

**Vehicle model checks**: linearised poles match the denominators published
in NASA CR-3144 to within 0.0033 1/s at both flight conditions; a
momentum / blade-element estimate of the hover collective lands within
0.98 deg of the published trim.

## What it is

```
 pilot stick/pedal ──┐
                     v
 triplex AHRS ──> ┌──────────────── fcs_step() 100 Hz, C99 ───────────────┐
 triplex air data>│ voting + FDI -> notch/LPF -> schedule -> engage/mode/axis│──> 4 servos ──> rotor delay ──> UH-1H 6-DOF
 navigation ────> │ state machine -> SAS | model-following ACAH + outer loops│     (30 rad/s,     (50 ms)     (NASA CR-3144
                  │ -> fader -> limits                                       │      rate limits)               derivatives)
                  └──────────────────────────────────────────────────────────┘
        ^                                                                                                    │
        └──── sensor models: noise, bias, delay, 2/rev vibration, fault injection, Dryden turbulence <────────┘
```

* **Vehicle** (`rfc/vehicle.py`, `data/uh1h_cr3144.json`): nonlinear 6-DOF
  rigid-body equations (gravity, gyroscopic and Coriolis terms, Euler
  kinematics) with the published stability and control derivatives of the
  UH-1H at hover (case 122) and 60 kt (case 126), bare airframe.
* **Control laws** (`fcs/src/fcs_law.c`, gains from `rfc/design.py`):
  SAS rate damping; explicit model following for pitch, roll and heading
  (second-order command model, inverse of the on-axis rate response,
  proportional-integral attitude and rate feedback); vertical-rate command
  with altitude hold; hover position hold with translational rate command;
  velocity hold; gain scheduling on airspeed; anti-windup; 1 s transient fader.
* **Mode logic** (`fcs/src/fcs_modes.c`): layer 1 engage (OFF, BIT,
  STANDBY, ENGAGED, DISENGAGED), layer 2 control mode (SAS, ACAH, HOVER,
  VEL with automatic downmode), layer 3 axis state (HOLD, OVERRIDE, CAPTURE).
  Pilot disengage acts in the same frame; out-of-detent inputs override
  every hold.
* **Redundancy management** (`fcs/src/fcs_voter.c`): mid-value select on 3
  lanes, average on 2, persistence-based isolation of miscomparing or
  invalid lanes, duplex miscompare detection, heading voting across +/-180 deg.
* **FCS lab** (`rfc/sim.py`, `rfc/scenarios.py`): the compiled C library
  runs through ctypes against the nonlinear model at 500 Hz integration /
  100 Hz FCS frame, with servo dynamics and rate limits, a 50 ms rotor
  delay, sensor noise, bias, delay and 2/rev vibration, Dryden turbulence
  and scripted maneuvers and faults.
* **System identification** (`rfc/sysid.py`): logarithmic chirps, Welch
  auto/cross spectra with a composite of 10/20/40 s windows, coherence
  weighting, compared with the analytic frequency responses (a CIFER-style
  frequency-domain workflow implemented with numpy/scipy).
* **Process artifacts** (`docs/lifecycle/`): plan, system requirements,
  HLRs, LLRs, design description, verification cases, coverage analysis,
  problem reports, review checklists and the generated trace matrix
  (`docs/trace_matrix.md`).
* **SysML v2 model** (`model/rotorcraft_fcs.sysml`): requirements with the
  same ids, parts and ports (triplex sensors, FCC, servos), the engage / mode
  / axis / lane-monitor state machines, and verification cases naming the
  tests that verify each system requirement.

## How to run

Requirements: gcc, Python 3.10+ with `pip install -r requirements.txt`;
for coverage clang 18 and llvm 18; for SysML validation Java 21 and the
[SysML v2 Pilot Implementation](https://github.com/Systems-Modeling/SysML-v2-Pilot-Implementation)
Jupyter kernel zip.

```
make lib test                        # build libfcs.so, run 47 C unit tests
make coverage                        # MC/DC, statement and branch coverage -> results/coverage.json
python3 scripts/run_all.py           # design, analyses, sweeps, FCS-lab maneuvers, plots, GIF (~4 min)
python3 scripts/trace_matrix.py --check
python3 scripts/sysml_validate.py --pilot <unzipped pilot kernel dir>
python3 -m pytest -q
```

CI (`.github/workflows/ci.yml`, ubuntu-24.04) runs the full sequence.

## Design decisions

* **Published derivatives instead of a blade-element rotor model.** NASA
  CR-3144 gives a consistent, checkable set (derivatives plus factored
  transfer-function denominators), so the model can be validated against the
  source pole by pole. Rotor dynamics the derivative model does not carry are
  represented by a 50 ms equivalent delay, which is where they matter for the
  control-law margins.
* **Explicit model following.** The command model sets the attitude response
  the pilot sees (bandwidth, damping) independently of the feedback, which
  is tuned only for disturbance rejection and margins; the inverse uses the
  same on-axis derivatives that the schedule interpolates between hover and
  60 kt.
* **One bandwidth parameter per loop, chosen by margins.** `rfc/design.py`
  searches each loop's bandwidth for the largest value that keeps 50 deg /
  8 dB at the actuator break point at both flight conditions (the
  requirement is 45 deg / 6 dB), then exports the gains to a generated C
  header so the C code never computes gains.
* **Mid-value select with persistence.** Mid-value select hides a single
  bad lane in the first frame; the 80 ms persistence keeps noise and lane
  timing differences from isolating good lanes. With two lanes left a
  miscompare cannot be attributed, so the group is failed and the mode logic
  degrades.
* **Fader on every engaged transition except pilot disengage.** The
  actuator command is continuous at every engagement and mode change; the
  pilot always gets direct control in the same frame.
* **Coverage with clang 18.** gcc 13 has no MC/DC measurement; clang's
  source-based MC/DC runs on the same sources and the same requirements-based
  tests.

More in `docs/DESIGN_NOTES.md` (equations, sources of every number, limits).

## Next steps

* Command prefilter on the outer-loop attitude and vertical-rate commands
  (open problem report PR-11), with the analytic loops updated to match.
* More UH-1H flight conditions from the same NASA report for a denser gain
  schedule and an accelerating-transition test through the schedule.
* Run `fcs/` on a Cortex-M target in an emulator (Renode or QEMU) and measure
  the execution time per frame.

## Data source and licences

Vehicle data: Heffley, R. K., Jewell, W. F., Lehman, J. M., and Van Winkle,
R. A., *A Compilation and Analysis of Helicopter Handling Qualities Data,
Volume One: Data Compilation*, NASA CR-3144, 1979
([NTRS 19800002851](https://ntrs.nasa.gov/citations/19800002851)), a NASA
report available for public use; the derivatives were transcribed by hand
into `data/uh1h_cr3144.json` with page references. ADS-33E-PRF,
MIL-HDBK-1797 (Dryden model) and DO-178C are cited as references only; no
text from them is reproduced. SysML v2 Pilot Implementation: EPL-2.0,
downloaded at CI time, not redistributed. Code: MIT licence.

## Scope and limitations

* Everything runs in simulation on a PC. There is no aircraft, no target
  flight computer, no in-the-loop rig and no flight test.
* The lifecycle documents follow the structure of DO-178C objectives as a
  DO-178C-style process on a simulated system. It is not an approval
  finding and no authority was involved. Development, verification and review were
  done by one person, without independence.
* Vehicle parameters are NASA CR-3144 derivatives for two flight conditions;
  between them the model and the gains are interpolated. The linear
  derivative aerodynamics do not represent large-amplitude or
  rotor-state behaviour beyond the equivalent delay.
* Margins, bandwidth, phase delay and disturbance rejection are computed on
  the model (and confirmed by identification on the same simulation); they
  are not handling-qualities ratings.
* Open problem report PR-11: in HOVER the navigation and vertical-speed noise
  passes to the actuator commands (frame-to-frame RMS change about 0.4 cm);
  a command prefilter is the proposed change (`docs/lifecycle/problem_reports.md`).
