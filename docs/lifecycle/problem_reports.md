# Problem-report log

Problems found during development and verification, with cause and
resolution.  Status: Closed (fixed and re-verified) or Open (known, accepted
for this study, with the proposed change).

| PR | Found by | Description | Cause | Resolution | Status |
|---|---|---|---|---|---|
| PR-01 | unit test T-VOT-05 | AHRS lane monitor counters reset each frame; a hardover was never isolated | AHRS voted in two calls (rates, attitudes) on one monitor, so the second call cleared the first call's miscompare | one 6-signal vote group for the AHRS (LLR-006) | Closed |
| PR-02 | unit tests T-LAW-10/11 | direct-mode output was not equal to the stick after power-up | the fader started on the OFF -> BIT transition | fader only on transitions into, within or out of ENGAGED, never on pilot disengage (LLR-041) | Closed |
| PR-03 | build | gain header did not compile with `-Wpedantic` | literals such as `3f` and a const 2-D array parameter | literal formatter in `rfc/design.py`; voter takes `const float *lanes` | Closed |
| PR-04 | unit tests T-AX-02/03 | expected reference after release did not match | test assumed the reference freezes at release; the LLR states it follows the measurement during CAPTURE | test corrected to the LLR | Closed |
| PR-05 | sweep identification vs analysis | identified broken-loop crossover 23 rad/s vs 3.3 rad/s analytic | margin routine picked the last 0 dB crossing (noise at low coherence) | margins use all crossovers (minimum PM) and the identified loop is used only where coherence > 0.8 and w <= 15 rad/s; match is now 3.30 vs 3.33 rad/s | Closed |
| PR-06 | sweep identification | identified pitch closed-loop phase lagged above 6 rad/s | 1.2 cm sweep drove the longitudinal servo into its rate limit | pitch sweep amplitude 0.5 cm; the rate limit is a real nonlinearity and is reported in DESIGN_NOTES | Closed |
| PR-07 | margin analysis | SAS loops show negative phase margin at a low-frequency crossover at hover | SAS (rate feedback only) does not stabilise the unstable hover phugoid-type oscillation of the bare airframe (+0.17 1/s, reduced to +0.11 1/s) | SYS-005 scoped to ACAH/HOVER/VEL; SAS margins at the rate crossover reported separately; SAS is a degraded backup mode in this design | Closed (by requirement scope) |
| PR-08 | FCS-lab | single-failure transients included the pilot's own inputs | metric measured from the pre-fault attitude | measured as the difference to a no-fault run with the same seed and pilot | Closed |
| PR-09 | model test `test_dryden_intensity_matches_specification` | turbulence intensities were sqrt(pi) too low (1.55 vs 2.65 m/s) | white-noise input scaled for unit spectral density instead of the pi of the forming-filter convention | noise scaled by sqrt(pi/dt); FCS-lab results regenerated | Closed |
| PR-10 | coverage | heave integrator direction branch unreachable with the published data | `if (zd > 0)` with Zd < 0 at both conditions | direction computed as `-zd / fabsf(zd)` | Closed |
| PR-11 | FCS-lab review of actuator traces | in HOVER, frame-to-frame actuator command changes reach a few tenths of a cm on the longitudinal cyclic and collective | navigation position/velocity and vertical-speed noise pass through the outer-loop gains into the attitude command, and the model-following law feeds the command-model acceleration directly to the actuator | accepted for this study (no effect on the requirement results; servo bandwidth 30 rad/s filters it); proposed change: first-order prefilter on the outer-loop attitude and vertical-rate commands, with the analytic loops updated to match | Open |
| PR-12 | review | the fixed 1 s fader also fades a pilot-selected mode change that the pilot may want immediately | design choice | accepted; the pilot's direct path (disengage) is never faded | Open |
