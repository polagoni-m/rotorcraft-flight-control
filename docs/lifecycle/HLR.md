# Software high-level requirements (HLR)

Derived from SYS_requirements.md.  Each HLR lists its parent system
requirement(s).  HLRs are verified by closed-loop simulation tests
(tests/test_hlr_*.py) or by analysis of the linear model
(tests/test_hlr_analysis.py); each test names the HLRs it verifies.

### HLR-001 Engage and disengage logic
Parents: SYS-009, SYS-012
The FCS shall run a power-up built-in test, wait in STANDBY until the pilot
requests engagement, engage only when a control mode is available, and
disengage in the frame a pilot disengage request is received.  A
disengagement is latched until a pilot reset.

### HLR-002 Mode selection
Parents: SYS-002, SYS-003, SYS-004, SYS-010
The FCS shall provide the modes SAS, ACAH, HOVER (hover hold) and VEL
(velocity hold), each with entry conditions on sensor health and airspeed,
and shall change mode only when the pilot changes the mode request and the
requested mode is available.

### HLR-003 Automatic downmode
Parents: SYS-008
When the engaged mode loses its sensor or airspeed conditions the FCS shall
fall back HOVER/VEL -> ACAH -> SAS, and disengage with a warning when no mode
remains available.

### HLR-004 Pilot override
Parents: SYS-009, SYS-003
Pilot inputs out of a 1 cm detent shall override the hold functions axis by
axis (rate command in yaw, vertical-rate command in heave, translational
rate command in hover hold, attitude command in velocity hold), and the hold
shall re-capture when the pilot returns to detent.

### HLR-005 Triplex sensor voting
Parents: SYS-007
The FCS shall vote triplex AHRS (rates, attitudes) and air-data (airspeed,
altitude, vertical speed) lanes with a mid-value select when three lanes are
in use, an average with two and the remaining lane with one.

### HLR-006 Fault detection and isolation
Parents: SYS-007, SYS-008
The FCS shall isolate a lane whose value miscompares with the voted value,
or which reports invalid or non-finite data, for a persistence time, and
shall declare the group failed when two remaining lanes miscompare.

### HLR-007 SAS law
Parents: SYS-001
In SAS mode the FCS shall add pitch, roll and yaw rate damping to the
pilot's direct inputs.

### HLR-008 ACAH law
Parents: SYS-002
In ACAH the FCS shall command pitch and roll attitude proportional to stick
displacement through a command model and hold the attitude reference when
the stick is centred, using model following with an inverse of the on-axis
rate response and proportional-integral attitude feedback.

### HLR-009 Heading hold and yaw rate command
Parents: SYS-002
The FCS shall hold heading when the pedals are in detent and command yaw
rate proportional to pedal displacement otherwise.

### HLR-010 Altitude hold
Parents: SYS-003, SYS-004
In HOVER and VEL the FCS shall hold barometric altitude with a vertical-rate
limit of 3 m/s.

### HLR-011 Hover hold and translational rate command
Parents: SYS-003, SYS-011
In HOVER the FCS shall hold ground position through attitude commands and
provide translational rate command from cyclic displacement.

### HLR-012 Velocity hold
Parents: SYS-004
In VEL the FCS shall hold the ground velocity captured at entry or at the end
of a pilot override.

### HLR-013 Gain scheduling
Parents: SYS-002
The FCS shall schedule its gains and inverse-model derivatives linearly on
voted airspeed between the hover set (below 15 kt) and the 60 kt set (above
45 kt), and hold the schedule when no air-data lane is available.

### HLR-014 Sensor filtering
Parents: SYS-005, SYS-002
The FCS shall attenuate 2/rev main-rotor vibration (10.8 Hz) on the rate-gyro
signals by at least 15 dB with a notch filter and a low-pass filter.

### HLR-015 Command limiting and anti-windup
Parents: SYS-012
The FCS shall limit each actuator command to half of the cockpit control
travel and stop integrator wind-up while a channel is saturated.

### HLR-016 Transient-free transitions
Parents: SYS-010
On engagement and on any mode change the FCS shall capture its references
from the current state and fade the output difference to zero over 1 s.

### HLR-017 Fixed-step execution and robustness
Parents: SYS-012
The FCS shall execute through a single fixed-step function with all state in
a caller-owned object, without dynamic memory, give identical outputs for
identical inputs, and treat non-finite pilot inputs as zero.

### HLR-018 Stability margins
Parents: SYS-005
The control-law gains shall give at least 6 dB gain margin and 45 deg phase
margin at each actuator loop break in ACAH, HOVER and VEL at both flight
conditions (verified by analysis and by sweep identification).

### HLR-019 Attitude bandwidth and phase delay
Parents: SYS-006
The ACAH command model and gains shall give pitch and roll attitude
bandwidth of at least 2.0 rad/s and phase delay of at most 0.15 s at both
flight conditions (verified by analysis and by sweep identification).

### HLR-020 Failure transients
Parents: SYS-007, SYS-008
A single AHRS or air-data lane failure shall produce an attitude transient of
at most 1.0 deg with the mode retained; an unresolvable second AHRS failure
shall lead to automatic disengagement within 1.5 s of the fault.
