# Software low-level requirements (LLR)

Derived from HLR.md.  Each LLR is implemented in fcs/src (tag
`@implements LLR-xxx`) and verified by unit tests in fcs/test (tag
`@verifies LLR-xxx`).  Thresholds and gains come from the generated header
fcs/include/fcs_gains.h.

## Redundancy management (fcs_voter.c)

### LLR-001 Lane usability
Parents: HLR-005, HLR-006
A lane shall be used in a frame only if its validity flag is set, it is not
isolated, the group has not failed, and every signal of the lane is finite
with magnitude below 1e6.

### LLR-002 Three-lane vote
Parents: HLR-005
With three lanes in use the voted value shall be the mid value (median).

### LLR-003 Two-lane vote
Parents: HLR-005
With two lanes in use the voted value shall be their average.

### LLR-004 One-lane vote
Parents: HLR-005
With one lane in use the voted value shall be that lane's value.

### LLR-005 No usable lane
Parents: HLR-005, HLR-003
With no lane in use the voted value shall hold its last value and the group
shall be latched failed.

### LLR-006 Miscompare isolation
Parents: HLR-006, HLR-020
With three lanes in use, a lane differing from the voted value by more than
its threshold (rates 0.06 rad/s, attitudes 0.05 rad, airspeed 3 m/s,
altitude 6 m, vertical speed 1.5 m/s) on any signal for 8 consecutive frames
shall be isolated (latched); a frame without miscompare resets the count.

### LLR-007 Invalid-lane isolation
Parents: HLR-006
A lane that is invalid or non-finite for 8 consecutive frames shall be
isolated (latched).  Event counters shall saturate at 255.

### LLR-008 Duplex miscompare
Parents: HLR-006, HLR-003
With two lanes in use, a difference above the threshold for 8 consecutive
frames shall latch the group failed.

### LLR-009 Angle voting
Parents: HLR-005
Heading lanes shall be unwrapped about the first lane in use before voting
and the voted heading wrapped to [-pi, pi).

## Sensor filters (fcs_filters.c)

### LLR-010 Notch filter
Parents: HLR-014
The rate-gyro notch shall be the Tustin transform, prewarped at the notch
frequency, of (s^2 + 2*0.05*w s + w^2)/(s^2 + 2*0.5*w s + w^2) with
w = 2*pi*10.8 rad/s, with unity DC gain.

### LLR-011 Low-pass filter
Parents: HLR-014
The rate-gyro low-pass filter shall be the prewarped Tustin transform of a
first-order 20 Hz low-pass with unity DC gain.

### LLR-012 Filter reset
Parents: HLR-014
A filter reset to value x shall output x for a constant input x.

## Engage logic (fcs_modes.c)

### LLR-013 Power-up
Parents: HLR-001
From OFF the FCS shall enter BIT in the first frame.

### LLR-014 Built-in test
Parents: HLR-001
After 50 frames in BIT the FCS shall enter STANDBY if the BIT-pass input is
set and at least two AHRS and two air-data lanes are in use; otherwise it
shall stay in BIT and set the BIT_FAIL warning.  The BIT frame counter shall
saturate.

### LLR-015 Engagement
Parents: HLR-001
In STANDBY, an engage request without a disengage request shall engage the
FCS if a mode is available.

### LLR-016 Pilot disengage
Parents: HLR-001, HLR-004
In ENGAGED, a disengage request shall set DISENGAGED and DIRECT mode in the
same frame.

### LLR-017 Automatic disengage
Parents: HLR-003
When no mode is available while engaged the FCS shall disengage and set the
AUTO_DISENGAGE and DOWNMODE warnings.

### LLR-018 Reset
Parents: HLR-001
In DISENGAGED, a reset request without a disengage request shall return the
FCS to STANDBY.  An undefined engage state shall be treated as DISENGAGED.

### LLR-019 Direct mode output
Parents: HLR-001, HLR-004
In every state other than ENGAGED the actuator command shall equal the
pilot input (after limiting).

## Mode logic (fcs_modes.c)

### LLR-020 Mode availability
Parents: HLR-002, HLR-003
SAS requires >= 1 AHRS lane; ACAH >= 2 AHRS lanes; HOVER requires ACAH,
>= 2 air-data lanes, valid navigation and airspeed below 10.3 m/s to enter
(12.9 m/s to stay); VEL requires the same sensors and airspeed above
20.6 m/s to enter (18.0 m/s to stay).  Undefined modes are unavailable.

### LLR-021 Mode at engagement
Parents: HLR-002
At engagement the requested mode shall be used if available, otherwise
ACAH, otherwise SAS.

### LLR-022 Pilot mode change
Parents: HLR-002
While engaged, a mode change shall occur only in a frame where the mode
request differs from the previous request and the requested mode is
available for entry.

### LLR-023 Downmode
Parents: HLR-003
When the current mode is not available (stay limits) the FCS shall select
ACAH if available and the current mode is above ACAH, else SAS if
available, and set the DOWNMODE warning.

### LLR-024 Reference capture
Parents: HLR-016, HLR-008
On engagement and on every mode change the attitude references and command
models shall be set to the voted attitudes, integrators to zero, the
altitude reference to the voted altitude and the velocity and position
references to the current navigation values.

## Axis logic (fcs_modes.c, fcs_law.c)

### LLR-025 Yaw axis
Parents: HLR-009, HLR-004
In ACAH, HOVER and VEL, pedal out of detent shall integrate the heading
command at 3 deg/s per cm; in detent the heading command shall be held.

### LLR-026 Heave axis
Parents: HLR-010, HLR-004
In HOVER and VEL, collective out of detent shall command vertical rate
(0.5 m/s per cm) with the altitude reference following; on return to detent
the axis shall command zero vertical rate (CAPTURE) until |hdot| < 0.3 m/s,
then hold the captured altitude.

### LLR-027 Hover translational axes
Parents: HLR-011, HLR-004
In HOVER, cyclic out of detent shall command ground speed (0.4 m/s per cm)
in the heading frame with the position reference following; on return to
detent the axis shall command zero speed until |v| < 0.3 m/s, then hold the
captured position.  An undefined axis state shall be treated as HOLD.

### LLR-028 Velocity-hold axes
Parents: HLR-012, HLR-004
In VEL, cyclic out of detent shall add the ACAH attitude command, freeze the
velocity loop and let the velocity reference follow; in detent the velocity
loop shall hold the reference.

### LLR-029 Axis reset
Parents: HLR-016
All axis states shall be HOLD after engagement or a mode change.

## Control law (fcs_law.c)

### LLR-030 Schedule fraction
Parents: HLR-013
The schedule fraction shall be clamp((ias - 7.7)/(23.1 - 7.7), 0, 1) when at
least one air-data lane is in use, and keep its previous value otherwise.

### LLR-031 Gain interpolation
Parents: HLR-013
Each gain shall be g_hover + f (g_60kt - g_hover).

### LLR-032 Gyro filtering
Parents: HLR-014
Every frame the voted p, q, r shall pass through the notch then the
low-pass filter, in all modes.

### LLR-033 SAS law
Parents: HLR-007
In SAS: u_B = stick_B - Kq q_f / M_dB, u_A = stick_A - Kp p_f / L_dA,
u_P = stick_P - Kr r_f / N_dP, u_C = stick_C.

### LLR-034 Attitude axis law
Parents: HLR-008, HLR-009, HLR-018, HLR-019
Per axis: a_c = reference + stick gain (1.5 deg/cm) x stick (+ outer-loop
command); command model a_m'' = wm^2 (a_c - a_m) - 2 zm wm a_m' integrated
with semi-implicit Euler; u = (a_m'' - Lr a_m' + Ka e_a + I + Kr e_r)/Ld,
e_a = a_m - a_meas, e_r = a_m' - rate_f, I += KI e_a dt.

### LLR-035 Anti-windup
Parents: HLR-015
An integrator shall not integrate in a frame where the previous output of its
channel is at a limit and the integrand would drive the output further into
that limit; integrator magnitude shall be clamped to 20.

### LLR-036 Altitude-hold law
Parents: HLR-010
hdot_c = clamp(Kh (h_ref - h), -3, 3) in HOLD; u_C = (Zw hdot_c - Khd e - I)/Zd
with e = hdot_c - hdot and I += KI e dt.

### LLR-037 Hover-hold law
Parents: HLR-011
v_c = clamp(Kx (p_ref - p), -3, 3) per heading-frame axis in HOLD;
theta_ol = -(Kv e_x + I_x)/g, phi_ol = (Kv e_y + I_y)/g, each limited to
+/-0.26 rad, with velocity integrators limited to +/-2.

### LLR-038 Velocity-hold law
Parents: HLR-012
In VEL HOLD the same velocity loop shall act on the captured velocity
reference without a position term.

### LLR-039 Heading error wrap
Parents: HLR-009
Heading command-model and feedback errors shall be wrapped to [-pi, pi).

### LLR-040 Output limits
Parents: HLR-015
Commands shall be limited to +/-13.6 cm (collective), +/-16.5 cm (cyclic),
+/-8.25 cm (pedal); any limited channel sets the SATURATION warning.

### LLR-041 Transient fader
Parents: HLR-016
On a transition into, within or out of ENGAGED, except a pilot disengage,
the output difference (previous output - new output) shall be added to the
output and decay linearly to zero over 100 frames; the direct-mode states
shall not fade.

### LLR-042 Executive
Parents: HLR-017
fcs_step shall, in order: vote, filter, schedule, run engage, mode and axis
logic, compute the law, apply the fader and limits, and write outputs and
status; all state shall be in the caller's fcs_t and fcs_init shall clear it.

### LLR-043 Pilot input sanitising
Parents: HLR-017
A non-finite pilot input shall be replaced by zero before use.
