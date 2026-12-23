# Design notes

## 1. Pipeline

```
data/uh1h_cr3144.json ──> rfc/vehicle.py (6-DOF model, trim, linearisation) ──> vehicle checks
        │                                                                       (poles vs published, trim)
        v
rfc/loops.py (linear loop model: plant + servos + delays + sensors + filters + laws)
        │
        ├──> rfc/design.py (bandwidth search per loop) ──> fcs/include/fcs_gains.h, results/design_gains.json
        ├──> rfc/analysis.py (margins, bandwidth / phase delay, DRB, filter cost, closed-loop poles)
        │
fcs/src/*.c ──> build/libfcs.so ──> rfc/sim.py (FCS lab, ctypes, nonlinear model)
                      │                   ├──> rfc/scenarios.py maneuvers, faults, turbulence
                      │                   └──> rfc/sysid.py sweeps -> FRF, coherence -> compare with analysis
                      └──> fcs/test (unit tests) ──> clang-18 MC/DC ──> results/coverage.json
docs/lifecycle + code tags + tests + model/*.sysml ──> scripts/trace_matrix.py ──> docs/trace_matrix.md
```

## 2. Vehicle model

State x = [u v w p q r phi theta psi x_N y_E z_D], body axes, NED.

Force and moment equations (per unit mass / inertia, perturbation derivatives
from the published tables, trim force F0 balancing gravity at trim):

    u' = r v - q w + X(Δx, Δδ) + F0x - g sinθ
    v' = p w - r u + Y(Δx, Δδ) + F0y + g cosθ sinφ
    w' = q u - p v + Z(Δx, Δδ) + F0z + g cosθ cosφ
    F0 = [g sinθ0, -g cosθ0 sinφ0, -g cosθ0 cosφ0]

Rotational: the published L', N' are inertia-coupled ("primed") derivatives,
so p', r' are the derivative terms plus the gyroscopic terms resolved
through the inverse inertia tensor (Ixz = 1695 kg m²).  Euler kinematics and
the body-to-NED rotation complete the model.

Check: the 9-state (no position, no heading) Jacobian matches the textbook
small-perturbation matrix built directly from the derivatives to 7.6e-10,
and its poles match the published denominators (max 0.0033 1/s).  Hover:
(0)(0.467)(0.944)[ζ -0.371, ω 0.462][ζ -0.152, ω 0.551][ζ 0.796, ω 0.631] -
two unstable oscillatory modes, the usual hover instability of a helicopter
without stabiliser bar.

Hover trim cross-check (momentum + blade element, assumed a = 5.73/rad,
κ = 1.15, Cd0 = 0.010): C_T = W/(ρ A V_tip²) = 0.00280, λ = κ sqrt(C_T/2) =
0.043, θ0.75 = 6 C_T/(σ a) + 1.5 λ = 7.3 deg, root collective θ0.75 - 0.75 θtw
= 15.5 deg vs published 14.5 deg (difference 0.98 deg, about what tip loss and
fuselage download account for).

## 3. Actuators, delays, sensors (`rfc/params.py`)

| Item | Value | Source |
|---|---|---|
| Servo | 2nd order, 30 rad/s, ζ 0.7, rate limit 1 full travel/s, position limits ± half travel | assumed, typical hydraulic servo |
| Rotor equivalent delay | 50 ms | assumed; represents flap/inflow lag absent from the derivative model |
| Compute + zero-order hold | 10 ms + 5 ms | 100 Hz frame, one-frame transport |
| Analysis delay model | 2nd-order Padé of 65 ms | |
| Gyros | noise 0.002 rad/s, bias ±0.004 rad/s per lane, 2/rev vibration 0.02 rad/s at 10.8 Hz, 10 ms delay | assumed tactical-grade |
| Attitude | noise 0.0015 rad, bias ±0.004 rad | assumed |
| Air data | 20 ms delay; vertical speed noise 0.05 m/s | assumed |
| Navigation | velocity noise 0.03 m/s, position 0.10 m, 50 ms delay | assumed |
| Main rotor 2/rev | 2 x 324 rpm = 10.8 Hz | CR-3144 rotor speed |

## 4. Control laws

Attitude axis (roll, pitch, heading), explicit model following:

    a_m'' = wm² (a_c - a_m) - 2 zm wm a_m'                 command model
    u     = (a_m'' - Lr a_m' + Ka e_a + I + Kr e_r) / Ld    inverse + feedback
    e_a = a_m - a,  e_r = a_m' - p_filtered,  I' = KI e_a

If the bare axis were exactly a' ' = Lr a' + Ld u, the closed loop error
dynamics would be e'' + Kr e' + Ka e + KI ∫e = 0; the gains are placed from
one bandwidth parameter wc:

    Kr = wc,   wa = wc / (2·0.8),   Ka = wa²,   KI = Ka wa / 6

Command models: roll (3.5 rad/s, 0.8), pitch (3.0, 0.8), heading (2.0, 0.9).
Stick gain 1.5 deg/cm; pedal 3 deg/s per cm.

Heave: hdot_c = clamp(Kh (h_ref - h), ±3 m/s); u_C = (Zw hdot_c - Khd e - I)/Zd,
e = hdot_c - hdot; Khd = wh, KI = wh²/6, Kh = wh/4.

Hover / velocity: v_c = Kx (p_ref - p) (hover), θ_c = -(Kv e_x + I_x)/g,
φ_c = (Kv e_y + I_y)/g in the heading frame; Kv = wv, KI = wv²/6, Kx = wv/3.

SAS: u = stick - K·rate/Ld with Kp = 2.0, Kq = 1.5, Kr = 1.5 (1/s added damping).

Designed bandwidths (`results/design_gains.json`): roll 3.0, pitch 2.75,
yaw 3.0, heave 2.5, velocity 0.55 rad/s - the largest values on the search
grid that keep PM ≥ 50 deg and GM ≥ 8 dB at both flight conditions.

## 5. Filters

Notch: Tustin with prewarp at w0 = 2π·10.8, (s² + 2·0.05 w0 s + w0²)/(s² +
2·0.5 w0 s + w0²); low-pass: first order at 20 Hz.  Cost at the roll
crossover (3.33 rad/s): -4.1 deg phase, which is the 4.1 deg PM difference
with and without filters; the notch plus low-pass attenuate the 2/rev
vibration by 21.1 dB (notch alone 20.0 dB).

## 6. Analyses

* Margins: L(jw) = -u_fcs/e at the actuator input with every other loop
  closed.  PM = minimum over all gain crossovers; GM measured above the
  highest crossover.  Table: `results/margins.json`.
* Bandwidth / phase delay, in the manner of ADS-33E-PRF: phase bandwidth
  ω_BW,phase = ω at phase -135 deg (the ADS-33E definition for
  attitude-command types; roll at hover 4.74 rad/s); gain bandwidth
  ω_BW,gain = ω where the gain is 6 dB above the gain at ω180.  The headline
  "conservative" bandwidth is min(ω_BW,phase, ω_BW,gain) (roll at hover
  4.23 rad/s); both are reported.  τp = -(φ(2ω180) + 180)/(57.3 · 2ω180).
* Disturbance rejection: sensitivity from an output attitude disturbance;
  DRB = frequency where |S| = -3 dB, DRP = peak of |S|.
* SAS loops: at hover the bare airframe has unstable oscillatory modes
  that rate damping alone reduces (+0.17 to +0.11 1/s) but does not remove,
  so the SAS broken loop has low-frequency crossovers with negative phase;
  SYS-005 covers ACAH/HOVER/VEL, and the SAS margins at the rate crossover
  (PM 86.7 deg, GM 15.2 dB) are reported separately.

## 7. Sweep identification

Chirp: logarithmic 0.3 → 20 rad/s with 3 s cosine tapers over 90 s, injected at the
actuator command (broken-loop identification, L = -u_fcs/u_total) or on the
stick (closed-loop attitude response).  Spectra by Welch with Hann windows
of 10, 20 and 40 s, 80 % overlap; at each frequency the window with the
highest coherence γ² = |Gxy|²/(Gxx Gyy) is kept.  Points with γ² > 0.6
(0.8 for margins) between 0.5 and 15 rad/s are compared with the analytic
model.  Pitch sweeps use 0.5 cm because 1.2 cm drives the longitudinal
servo into its rate limit above 6 rad/s.

Hand check of one margin: the analytic roll broken loop crosses 0 dB at
3.33 rad/s with 52.5 deg PM; the identified loop crosses at 3.30 rad/s with
53.2 deg - 1 % and 0.7 deg apart.

## 8. Turbulence

Dryden low-altitude form (MIL-HDBK-1797): σw = 0.1 W20, σu = σv = σw /
(0.177 + 0.000823 h)^0.4, Lw = h, Lu = Lv = h/(0.177 + 0.000823 h)^1.2 (h in
ft), forming filters driven by white noise of spectral density π so the
outputs have variance σ² (checked by `test_dryden_intensity_matches_specification`).
At 30 m with W20 = 30 kt: σw = 1.54 m/s, σu = 2.65 m/s, Lu = 152 m.  With 5 m/s
advection the longitudinal correlation time is 30 s, so an 80 s run shows a
lower sample RMS (1.5 m/s) than σu.

## 9. Sources of the headline numbers

| Number | Produced by | File |
|---|---|---|
| margins, filter cost | `rfc/analysis.py` margin_table, filter_cost | `results/margins.json`, `handling_qualities.json` |
| bandwidth, phase delay, DRB | `rfc/analysis.py` hq_metrics | `results/handling_qualities.json` |
| identified margins, bandwidth, fit errors | `scripts/run_all.py` step 5 | `results/sysid.json` |
| failure, gust, transition, hold results | `rfc/scenarios.py` metrics | `results/scenarios.json` |
| coverage | `make coverage`, `scripts/coverage_summary.py` | `results/coverage.json` |
| trace counts | `scripts/trace_matrix.py` | `results/trace.json` |
| SysML validation | `scripts/sysml_validate.py` | `results/sysml_validation.json` |
| summary | `scripts/run_all.py` | `results/headline.json` |

## 10. Limits

Linear derivative aerodynamics around two trim points with linear
interpolation; no rotor states, no ground effect, no engine/governor, no
structural modes; the servo is a linear 2nd-order model with rate and
position limits; sensors are noise, bias and delay models without scale-factor or misalignment errors; the FCS runs on
a PC, so timing is the simulated frame, not a measured execution time.
