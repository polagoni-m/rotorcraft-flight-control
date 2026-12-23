# Software design description (SDD)

## 1. Architecture

```
            fcs_in_t (sensors x3, nav, pilot)                     fcs_out_t
                 |                                                    ^
                 v                                                    |
  +------------------------------------------------------------------------+
  | fcs_step()  - one 10 ms frame, all state in caller-owned fcs_t           |
  |                                                                          |
  |  1 vote_all          fcs_voter.c   triplex AHRS (6 signals) + air data   |
  |                                    mid-value / average / single, lane   |
  |                                    monitors, isolation latches          |
  |  2 sanitize pilot    fcs.c         non-finite -> 0                       |
  |  3 gyro filters      fcs_filters.c 2/rev notch + 20 Hz low-pass (p,q,r)   |
  |  4 schedule          fcs_law.c     fraction on voted airspeed            |
  |  5 engage logic      fcs_modes.c   layer 1  OFF/BIT/STANDBY/ENGAGED/DIS  |
  |  6 mode logic        fcs_modes.c   layer 2  SAS/ACAH/HOVER/VEL, downmode |
  |  7 capture refs      fcs_law.c     on engagement or mode change          |
  |  8 axis logic        fcs_modes.c   layer 3  HOLD/OVERRIDE/CAPTURE        |
  |  9 control laws      fcs_law.c     SAS | model following + outer loops   |
  | 10 fader             fcs_law.c     1 s linear fade of the output step    |
  | 11 limits            fcs_law.c     half travel per channel, SAT warning  |
  | 12 status            fcs.c         warnings, lane masks, axis states     |
  +------------------------------------------------------------------------+
```

Units at the interface: rad, rad/s, m, m/s; pilot and actuator commands in
cm of cockpit control travel from trim (the units of the NASA CR-3144
control derivatives).  Channel order C (collective), B (longitudinal
cyclic), A (lateral cyclic), P (pedal).

## 2. Data

* `fcs_t` is a plain struct (size reported by `fcs_sizeof_state()` so the
  Python harness can allocate it); there are no static or global mutable
  variables.
* Gains are `static const float[2]` tables {hover, 60 kt} generated into
  `fcs/include/fcs_gains.h` by `rfc/design.py`; the C code does not compute
  gains.

## 3. Hierarchical mode logic

Layer 1 (engage) - transitions taken at most once per frame:

| From | Condition | To |
|---|---|---|
| OFF | first frame | BIT |
| BIT | 50 frames, BIT pass, >= 2 AHRS and >= 2 air-data lanes | STANDBY |
| BIT | 50 frames, otherwise | BIT + BIT_FAIL warning |
| STANDBY | engage request, no disengage request, a mode available | ENGAGED |
| ENGAGED | disengage request (pilot) | DISENGAGED (same frame, no fade) |
| ENGAGED | no mode available | DISENGAGED + AUTO_DISENGAGE |
| DISENGAGED | reset request | STANDBY |

Layer 2 (mode, only in ENGAGED): pilot selection on a change of the request,
if the mode's entry conditions hold; automatic fallback HOVER/VEL -> ACAH ->
SAS when the stay conditions fail (hysteresis 20/25 kt for HOVER and 40/35 kt
for VEL).

Layer 3 (axis): yaw OVERRIDE while the pedal is out of the 1 cm detent;
heave, longitudinal and lateral run HOLD -> OVERRIDE -> CAPTURE -> HOLD in
HOVER (capture ends below 0.3 m/s); VEL uses HOLD/OVERRIDE on the cyclic
axes and the heave capture.

Pilot priority: the disengage request is evaluated before any law output,
and out-of-detent inputs change the axis state in the same frame they occur.

## 4. Redundancy management

For each group (AHRS: p, q, r, phi, theta, psi; air data: ias, alt, hdot):

* a lane is used if valid, not isolated, finite and the group has not failed;
* vote: 3 lanes -> mid value; 2 -> average; 1 -> that lane; 0 -> hold last and
  latch group failed;
* miscompare monitor (3 lanes): |lane - vote| above threshold on any signal
  for 8 consecutive frames (80 ms) isolates the lane (latched);
* invalid / non-finite for 8 frames isolates the lane;
* duplex (2 lanes): difference above threshold for 8 frames fails the group
  (the bad lane cannot be identified), which removes ACAH and leads to
  SAS (one AHRS lane is not used once the group is failed) or disengagement;
* heading is voted after unwrapping about the first used lane.

Thresholds: rates 0.06 rad/s, attitudes 0.05 rad, airspeed 3 m/s, altitude
6 m, vertical speed 1.5 m/s - above the sum of the modelled noise, bias and
lane-to-lane delay differences, below the hardovers to be detected.

## 5. Control laws

Inner loop, per attitude axis (explicit model following):

    command model     a_m'' = wm^2 (a_c - a_m) - 2 zm wm a_m'
    inverse plant     u = (a_m'' - Lr a_m' + Ka e_a + I + Kr e_r) / Ld
    errors            e_a = a_m - a,  e_r = a_m' - rate_filtered,  I' = KI e_a

Lr and Ld are the on-axis rate damping and control derivatives of the
published model (L'p, L'dA; M_q, M_dB; N'r, N'dP), scheduled with airspeed.
SAS: u = stick - K rate / Ld.  Heave: vertical-rate command with altitude
hold, u_C = (Zw hdot_c - Khd e - I) / Zd.  Hover hold: position -> velocity
-> attitude command (theta_c = -(Kv e_x + I)/g, phi_c = (Kv e_y + I)/g) in the
heading frame; velocity hold uses the velocity loop alone.

Derivation of the gains: `rfc/design.py` (see docs/DESIGN_NOTES.md).

## 6. Timing and resources

One call per 10 ms frame; no loops with data-dependent bounds (all loops
over the fixed lane, signal or channel counts); no recursion (checked by a
test that walks the call graph); no dynamic memory (checked by a test).
Worst-case execution time is not measured on a target processor (PC
simulation only).

## 7. Derived requirements

The design adds requirements that do not trace to a system function and
exist because of design choices: the BIT duration (LLR-014), the
persistence counter saturation (LLR-007), the integrator magnitude clamp
(LLR-035) and the treatment of undefined enumerations (LLR-018, LLR-020,
LLR-027).  They are kept under their nearest HLR parent and are marked in
the review checklist for a safety review that would decide on them in a real
program.
