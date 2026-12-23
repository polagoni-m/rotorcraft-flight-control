// SysML v2 textual model of the rotorcraft flight control system (FCS).
// Requirement ids <'SYS-nnn'> / <'HLR-nnn'> match docs/lifecycle; verification
// cases name the test that carries them ("test: <id>"), cross-checked by
// scripts/trace.py and scripts/sysml_validate.py.
package RotorcraftFCS {
    private import ScalarValues::*;

    // ------------------------------------------------------------ signals
    package Signals {
        attribute def BitPass;
        attribute def BitFail;
        attribute def EngageRequest;
        attribute def DisengageRequest;
        attribute def ResetRequest;
        attribute def SelectSAS;
        attribute def SelectACAH;
        attribute def SelectHover;
        attribute def SelectVel;
        attribute def ModeUnavailable;
        attribute def NoModeAvailable;
        attribute def OutOfDetent;
        attribute def InDetent;
        attribute def SpeedCaptured;
        attribute def MiscomparePersistent;
        attribute def InvalidPersistent;
        attribute def DuplexMiscompare;
    }

    // ------------------------------------------------------------ interfaces
    package Interfaces {
        port def AhrsPort {
            out attribute p : Real;
            out attribute q : Real;
            out attribute r : Real;
            out attribute phi : Real;
            out attribute theta : Real;
            out attribute psi : Real;
            out attribute valid : Boolean;
        }
        port def AirDataPort {
            out attribute ias : Real;
            out attribute alt : Real;
            out attribute hdot : Real;
            out attribute valid : Boolean;
        }
        port def NavPort {
            out attribute velN : Real;
            out attribute velE : Real;
            out attribute posN : Real;
            out attribute posE : Real;
            out attribute valid : Boolean;
        }
        port def PilotPort {
            out attribute collective : Real;
            out attribute longCyclic : Real;
            out attribute latCyclic : Real;
            out attribute pedal : Real;
            out attribute engageReq : Boolean;
            out attribute disengageReq : Boolean;
            out attribute resetReq : Boolean;
            out attribute modeReq : Integer;
        }
        port def ActuatorCmdPort {
            out attribute command : Real;
        }
        port def StatusPort {
            out attribute engageState : Integer;
            out attribute mode : Integer;
            out attribute warnings : Integer;
        }
    }

    // ------------------------------------------------------------ structure
    package Structure {
        private import Interfaces::*;

        part def AttitudeHeadingReferenceUnit {
            doc /* One lane of the triplex AHRS: rate gyros and attitude. */
            port out_data : AhrsPort;
        }
        part def AirDataComputer {
            doc /* One lane of the triplex air data: airspeed, baro altitude, vertical speed. */
            port out_data : AirDataPort;
        }
        part def NavigationUnit {
            doc /* Ground velocity and position (single source). */
            port out_data : NavPort;
        }
        part def PilotControls {
            port out_cmd : PilotPort;
        }
        part def RedundancyManager {
            doc /* Mid-value voting, lane monitors, isolation latches (fcs_voter.c). */
        }
        part def SensorFilters {
            doc /* 2/rev notch and 20 Hz low-pass on the voted rates (fcs_filters.c). */
            attribute notchHz : Real = 10.8;
            attribute lowPassHz : Real = 20.0;
        }
        part def ModeLogic {
            doc /* Engage, mode and axis layers (fcs_modes.c). */
            exhibit state modeLogic : Behaviour::FcsModeLogic;
        }
        part def ControlLaws {
            doc /* SAS, ACAH model following, heave, hover and velocity loops (fcs_law.c). */
        }
        part def FlightControlComputer {
            doc /* Runs fcs_step() at 100 Hz. */
            attribute frameRateHz : Real = 100.0;
            port in_ahrs1 : ~AhrsPort;
            port in_ahrs2 : ~AhrsPort;
            port in_ahrs3 : ~AhrsPort;
            port in_adc1 : ~AirDataPort;
            port in_adc2 : ~AirDataPort;
            port in_adc3 : ~AirDataPort;
            port in_nav : ~NavPort;
            port in_pilot : ~PilotPort;
            port out_collective : ActuatorCmdPort;
            port out_longitudinal : ActuatorCmdPort;
            port out_lateral : ActuatorCmdPort;
            port out_pedal : ActuatorCmdPort;
            port out_status : StatusPort;
            part voter : RedundancyManager;
            part filters : SensorFilters;
            part modes : ModeLogic;
            part laws : ControlLaws;
        }
        part def Actuator {
            doc /* Servo: 30 rad/s, damping 0.7, rate and position limits. */
            attribute bandwidthRadS : Real = 30.0;
            port in_cmd : ~ActuatorCmdPort;
        }
        part def MainRotor {
            doc /* Represented by the equivalent rotor delay of 50 ms. */
            attribute delayS : Real = 0.05;
        }
        part def Airframe {
            doc /* UH-1H 6-DOF model, NASA CR-3144 cases 122 (hover) and 126 (60 kt). */
            attribute massKg : Real = 3629.0;
            part rotor : MainRotor;
        }

        part def FlightControlSystem {
            part ahrs1 : AttitudeHeadingReferenceUnit;
            part ahrs2 : AttitudeHeadingReferenceUnit;
            part ahrs3 : AttitudeHeadingReferenceUnit;
            part adc1 : AirDataComputer;
            part adc2 : AirDataComputer;
            part adc3 : AirDataComputer;
            part nav : NavigationUnit;
            part pilot : PilotControls;
            part fcc : FlightControlComputer;
            part collectiveServo : Actuator;
            part longitudinalServo : Actuator;
            part lateralServo : Actuator;
            part pedalServo : Actuator;

            connect ahrs1.out_data to fcc.in_ahrs1;
            connect ahrs2.out_data to fcc.in_ahrs2;
            connect ahrs3.out_data to fcc.in_ahrs3;
            connect adc1.out_data to fcc.in_adc1;
            connect adc2.out_data to fcc.in_adc2;
            connect adc3.out_data to fcc.in_adc3;
            connect nav.out_data to fcc.in_nav;
            connect pilot.out_cmd to fcc.in_pilot;
            connect fcc.out_collective to collectiveServo.in_cmd;
            connect fcc.out_longitudinal to longitudinalServo.in_cmd;
            connect fcc.out_lateral to lateralServo.in_cmd;
            connect fcc.out_pedal to pedalServo.in_cmd;
        }

        part def Rotorcraft {
            part airframe : Airframe;
            part fcs : FlightControlSystem;
        }

        part rotorcraft : Rotorcraft;
    }

    // ------------------------------------------------------------ behaviour
    package Behaviour {
        private import Signals::*;

        // Layer 1 (engage) with layer 2 (control mode) nested in ENGAGED.
        state def EngageLogic {
            entry; then off;

            state off;
            state bit;
            state standby;
            state engaged {
                entry; then acah;

                state sas;
                state acah;
                state hover;
                state vel;

                transition sas_to_acah first sas accept SelectACAH then acah;
                transition acah_to_sas first acah accept SelectSAS then sas;
                transition acah_to_hover first acah accept SelectHover then hover;
                transition acah_to_vel first acah accept SelectVel then vel;
                transition hover_to_acah first hover accept SelectACAH then acah;
                transition vel_to_acah first vel accept SelectACAH then acah;
                // automatic downmode (HLR-003)
                transition hover_downmode first hover accept ModeUnavailable then acah;
                transition vel_downmode first vel accept ModeUnavailable then acah;
                transition acah_downmode first acah accept ModeUnavailable then sas;
            }
            state disengaged;

            transition power_up first off then bit;
            transition bit_pass first bit accept BitPass then standby;
            transition engage first standby accept EngageRequest then engaged;
            transition pilot_disengage first engaged accept DisengageRequest then disengaged;
            transition auto_disengage first engaged accept NoModeAvailable then disengaged;
            transition reset first disengaged accept ResetRequest then standby;
        }

        // Layer 3: one instance per held axis (heave, longitudinal, lateral).
        state def AxisLogic {
            entry; then hold;

            state hold;
            state override;
            state capture;

            transition pilot_override first hold accept OutOfDetent then override;
            transition pilot_release first override accept InDetent then capture;
            transition recapture_override first capture accept OutOfDetent then override;
            transition captured first capture accept SpeedCaptured then hold;
        }

        // Lane monitor: one per sensor lane.
        state def LaneMonitor {
            entry; then inUse;

            state inUse;
            state isolated;
            state groupFailed;

            transition isolate_miscompare first inUse accept MiscomparePersistent then isolated;
            transition isolate_invalid first inUse accept InvalidPersistent then isolated;
            transition duplex_fail first inUse accept DuplexMiscompare then groupFailed;
        }

        state def FcsModeLogic parallel {
            state engageLayer : EngageLogic;
            state heaveAxis : AxisLogic;
            state longitudinalAxis : AxisLogic;
            state lateralAxis : AxisLogic;
        }
    }

    // ------------------------------------------------------------ requirements
    package Requirements {
        private import Structure::*;

        requirement def <'SYS-001'> StabilityAugmentation {
            subject fcs : FlightControlSystem;
            doc /* The FCS shall add rate damping in pitch, roll and yaw when engaged in SAS mode. */
        }
        requirement def <'SYS-002'> AttitudeCommandAttitudeHold {
            subject fcs : FlightControlSystem;
            doc /* The FCS shall provide ACAH in pitch and roll and heading hold in yaw at
                 * hover and at 60 kt, with gains scheduled on airspeed. */
        }
        requirement def <'SYS-003'> HoverHold {
            subject fcs : FlightControlSystem;
            doc /* At low speed the FCS shall hold position and altitude, with TRC to cyclic
                 * and vertical-rate command to collective while out of detent. */
        }
        requirement def <'SYS-004'> VelocityHold {
            subject fcs : FlightControlSystem;
            doc /* In forward flight the FCS shall hold ground velocity and altitude. */
        }
        requirement def <'SYS-005'> StabilityMargins {
            subject fcs : FlightControlSystem;
            doc /* Loop broken at each actuator input: GM >= 6 dB, PM >= 45 deg in ACAH,
                 * HOVER and VEL at both flight conditions. */
            attribute gainMarginDb : Real;
            attribute phaseMarginDeg : Real;
            require constraint { gainMarginDb >= 6.0 and phaseMarginDeg >= 45.0 }
        }
        requirement def <'SYS-006'> HandlingQualitiesTargets {
            subject fcs : FlightControlSystem;
            doc /* ACAH pitch and roll attitude bandwidth >= 2.0 rad/s and phase delay
                 * <= 0.15 s at hover and 60 kt (project target, computed on the model). */
            attribute bandwidthRadS : Real;
            attribute phaseDelayS : Real;
            require constraint { bandwidthRadS >= 2.0 and phaseDelayS <= 0.15 }
        }
        requirement def <'SYS-007'> SingleFailureTolerance {
            subject fcs : FlightControlSystem;
            doc /* A single AHRS or air-data lane failure shall not cause loss of the engaged
                 * mode; attitude transient <= 1.0 deg. */
            attribute attitudeTransientDeg : Real;
            require constraint { attitudeTransientDeg <= 1.0 }
        }
        requirement def <'SYS-008'> SecondFailureHandling {
            subject fcs : FlightControlSystem;
            doc /* A second AHRS failure shall lead to a downmode, or to an automatic
                 * disengagement with a warning, within 1.5 s. */
            attribute reactionTimeS : Real;
            require constraint { reactionTimeS <= 1.5 }
        }
        requirement def <'SYS-009'> PilotPriority {
            subject fcs : FlightControlSystem;
            doc /* Pilot disengage gives direct control in the same frame; pilot inputs out of
                 * detent override the hold functions. */
        }
        requirement def <'SYS-010'> ModeTransitions {
            subject fcs : FlightControlSystem;
            doc /* Engagement and mode changes shall not produce an attitude transient
                 * larger than 1.0 deg. */
        }
        requirement def <'SYS-011'> GustDisturbanceInHover {
            subject fcs : FlightControlSystem;
            doc /* Hover hold in moderate Dryden turbulence: position error <= 3 m, height
                 * error <= 2 m. */
            attribute positionErrorM : Real;
            attribute heightErrorM : Real;
            require constraint { positionErrorM <= 3.0 and heightErrorM <= 2.0 }
        }
        requirement def <'SYS-012'> DeterministicSoftware {
            subject fcs : FlightControlSystem;
            doc /* Fixed 100 Hz frame, no dynamic memory, no recursion, deterministic outputs,
                 * bounded actuator commands. */
        }

        requirement fcsSpecification {
            subject fcs : FlightControlSystem;
            requirement sys001 : StabilityAugmentation;
            requirement sys002 : AttitudeCommandAttitudeHold;
            requirement sys003 : HoverHold;
            requirement sys004 : VelocityHold;
            requirement sys005 : StabilityMargins;
            requirement sys006 : HandlingQualitiesTargets;
            requirement sys007 : SingleFailureTolerance;
            requirement sys008 : SecondFailureHandling;
            requirement sys009 : PilotPriority;
            requirement sys010 : ModeTransitions;
            requirement sys011 : GustDisturbanceInHover;
            requirement sys012 : DeterministicSoftware;
        }

        // Software high-level requirements, derived from the system requirements.
        requirement <'HLR-001'> engageDisengage { doc /* Engage and disengage logic. */ }
        requirement <'HLR-003'> automaticDownmode { doc /* Automatic downmode. */ }
        requirement <'HLR-005'> triplexVoting { doc /* Triplex sensor voting. */ }
        requirement <'HLR-006'> faultDetectionIsolation { doc /* Fault detection and isolation. */ }
        requirement <'HLR-018'> stabilityMarginsHlr { doc /* Stability margins of the control law. */ }
        requirement <'HLR-019'> bandwidthPhaseDelayHlr { doc /* Attitude bandwidth and phase delay. */ }

        dependency derive_HLR001 from engageDisengage to fcsSpecification::sys009;
        dependency derive_HLR003 from automaticDownmode to fcsSpecification::sys008;
        dependency derive_HLR005 from triplexVoting to fcsSpecification::sys007;
        dependency derive_HLR006 from faultDetectionIsolation to fcsSpecification::sys007;
        dependency derive_HLR018 from stabilityMarginsHlr to fcsSpecification::sys005;
        dependency derive_HLR019 from bandwidthPhaseDelayHlr to fcsSpecification::sys006;
    }

    // ------------------------------------------------------------ verification
    package Verification {
        private import Structure::*;
        private import Requirements::*;

        verification def <'VC-001'> SasDampingTest {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys001; }
            doc /* test: test_hlr_system::test_sas_adds_rate_damping */
        }
        verification def <'VC-002'> AcahHoldTest {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys002; }
            doc /* test: test_hlr_system::test_acah_attitude_command_and_hold */
        }
        verification def <'VC-003'> HoverHoldTest {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys003; }
            doc /* test: test_hlr_results::test_trc_sidestep_and_capture */
        }
        verification def <'VC-004'> VelocityHoldTest {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys004; }
            doc /* test: test_hlr_results::test_velocity_hold_60kt */
        }
        verification def <'VC-005'> MarginAnalysis {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys005; }
            doc /* test: test_hlr_results::test_stability_margins */
        }
        verification def <'VC-006'> BandwidthAnalysis {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys006; }
            doc /* test: test_hlr_results::test_bandwidth_phase_delay */
        }
        verification def <'VC-007'> SingleFailureTest {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys007; }
            doc /* test: test_hlr_results::test_single_failure_transients */
        }
        verification def <'VC-008'> SecondFailureTest {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys008; }
            doc /* test: test_hlr_results::test_second_failure_and_duplex */
        }
        verification def <'VC-009'> PilotPriorityTest {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys009; }
            doc /* test: test_hlr_system::test_pilot_disengage_same_frame */
        }
        verification def <'VC-010'> TransitionTest {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys010; }
            doc /* test: test_hlr_results::test_mode_transition_transients */
        }
        verification def <'VC-011'> GustTest {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys011; }
            doc /* test: test_hlr_results::test_hover_hold_in_gusts */
        }
        verification def <'VC-012'> DeterminismTest {
            subject fcs : FlightControlSystem;
            objective { verify fcsSpecification.sys012; }
            doc /* test: test_hlr_system::test_deterministic_and_bounded */
        }
    }
}
