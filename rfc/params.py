"""Single place for every assumed (non-NASA) model parameter.

Values marked ASSUMED are engineering choices for this simulation, not data
from the source report.  DESIGN_NOTES.md lists each with its rationale.
"""
import numpy as np

FCS_DT = 0.01                 # FCS frame (s), 100 Hz
SIM_DT = 0.002                # plant integration step (s), 500 Hz (RK4)

# --- actuators (ASSUMED) -------------------------------------------------
ACT_WN = 30.0                 # rad/s, second-order servo natural frequency
ACT_ZETA = 0.7
ACT_RATE_FRAC = 1.0           # rate limit as fraction of full travel per second
ROTOR_DELAY = 0.05            # s, equivalent delay for rotor flap/inflow lag not
                              # present in the quasi-static 6-DOF derivatives
FCS_TRANSPORT = 0.01          # s, one-frame computation delay
ZOH_DELAY = FCS_DT / 2        # s, zero-order-hold equivalent delay

# --- sensors (ASSUMED) -----------------------------------------------------
GYRO_NOISE = 0.002            # rad/s 1-sigma per sample
GYRO_BIAS_MAX = 0.004         # rad/s per-lane constant bias (uniform +/-)
ATT_NOISE = 0.0015            # rad 1-sigma
ATT_BIAS_MAX = 0.004          # rad
AHRS_DELAY = 0.01             # s
ROTOR_RPM = 324.0             # from NASA CR-3144 Table V-1
N_BLADES = 2
VIB_FREQ_HZ = N_BLADES * ROTOR_RPM / 60.0   # 2/rev = 10.8 Hz
VIB_AMP = 0.02                # rad/s, 2/rev vibration seen by rate gyros (ASSUMED)
BARO_NOISE = 0.15             # m
HDOT_NOISE = 0.05             # m/s
IAS_NOISE = 0.3               # m/s
NAV_VEL_NOISE = 0.03          # m/s
NAV_POS_NOISE = 0.10          # m
NAV_DELAY = 0.05              # s
ADC_DELAY = 0.02              # s

# --- sensor filters (design) ----------------------------------------------
NOTCH_HZ = VIB_FREQ_HZ
NOTCH_ZETA_NUM = 0.05
NOTCH_ZETA_DEN = 0.5
GYRO_LPF_HZ = 20.0

# --- redundancy management (design) ---------------------------------------
RATE_MISCOMPARE = 0.06        # rad/s
ATT_MISCOMPARE = 0.05         # rad
IAS_MISCOMPARE = 3.0          # m/s
ALT_MISCOMPARE = 6.0          # m
HDOT_MISCOMPARE = 1.5         # m/s
PERSIST_FRAMES = 8            # consecutive frames before a lane is isolated

# --- pilot interface ------------------------------------------------------
DETENT_CM = 1.0               # stick out-of-detent threshold
STICK_ATT_GAIN = np.radians(1.5)     # rad per cm (ACAH: 16.5 cm -> 24.75 deg)
PEDAL_RATE_GAIN = np.radians(3.0)    # rad/s per cm (8.25 cm -> 24.75 deg/s)
COLL_HDOT_GAIN = 0.5          # m/s per cm in altitude-hold override
STICK_TRC_GAIN = 0.4          # m/s per cm in hover hold (TRC)

# --- turbulence ------------------------------------------------------------
W20_MODERATE_KT = 30.0
