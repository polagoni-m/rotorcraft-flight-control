# System requirements (FCS level)

Scope: the flight control system (FCS) of a simulated single-main-rotor
helicopter (UH-1H stability-derivative model, NASA CR-3144) at the hover
(case 122) and 60 kt (case 126) flight conditions.  These are project
requirements, set for this simulation study.  Numeric targets marked
"project target" are engineering choices for this design, not values taken
from a standard.

Each requirement is decomposed into software high-level requirements
(HLR.md).  Verification method: T = test (simulation or unit test),
A = analysis (linear model).

### SYS-001 Stability augmentation
The FCS shall add rate damping in pitch, roll and yaw when engaged in SAS mode.
Verification: T

### SYS-002 Attitude command / attitude hold
The FCS shall provide attitude command / attitude hold in pitch and roll and
heading hold in yaw at hover and at 60 kt, with gains scheduled on airspeed.
Verification: T, A

### SYS-003 Hover hold
At low speed the FCS shall hold position and altitude, with a translational
rate command (TRC) response to cyclic and a vertical-rate command response to
collective while the pilot is out of detent.
Verification: T

### SYS-004 Velocity hold
In forward flight the FCS shall hold ground velocity and altitude.
Verification: T

### SYS-005 Stability margins
With the loop broken at each actuator input (all other loops closed), the
gain margin shall be at least 6 dB and the phase margin at least 45 deg in
the ACAH, HOVER and VEL modes at both flight conditions, including actuator
dynamics, the equivalent rotor delay, sensor delays and sensor filters.
(SAS is a rate-damping backup mode; its rate-loop margins are reported but
it does not remove the low-frequency hover instability, see DESIGN_NOTES.)
Verification: A, T (sweep identification)

### SYS-006 Handling-qualities targets (project target)
In ACAH, the pitch and roll attitude bandwidth computed in the manner of
ADS-33E-PRF shall be at least 2.0 rad/s with phase delay at most 0.15 s at
hover and at 60 kt.
Verification: A, T (sweep identification)

### SYS-007 Single sensor failure tolerance
Any single failure of one lane of the triplex AHRS or air-data sensors
(hardover, drift, freeze, invalid, non-finite) shall not cause loss of the
engaged mode, and the resulting attitude transient shall not exceed 1.0 deg
(project target).
Verification: T

### SYS-008 Second failure handling
A second failure in the AHRS group shall lead to a safe downmode, or to an
automatic disengagement with a warning when the failed lane cannot be
identified, within 1.5 s of the fault exceeding the monitor threshold
(project target).
Verification: T

### SYS-009 Pilot priority
A pilot disengage command shall give the pilot direct control in the same
frame, and pilot inputs out of detent shall always override the hold
functions.
Verification: T

### SYS-010 Mode transitions
Engagement and pilot-selected mode changes shall not produce an attitude
transient larger than 1.0 deg (project target), excluding the response the
newly engaged mode commands.
Verification: T

### SYS-011 Gust disturbance in hover
In hover hold with moderate Dryden turbulence (W20 = 30 kt) and a 5 m/s
steady wind at 30 m, the horizontal position error shall stay within 3 m and
the height error within 2 m (project targets).
Verification: T

### SYS-012 Deterministic software
The FCS software shall execute at a fixed 100 Hz frame with no dynamic
memory, no recursion and deterministic outputs, and shall bound its actuator
commands to the control travel.
Verification: T, review
