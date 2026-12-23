"""rfc: rotorcraft flight control analysis and simulation package.

Modules
-------
vehicle     UH-1H stability-derivative model (NASA CR-3144), linear and
            nonlinear rigid-body forms.
lti         Small state-space toolkit: interconnection, frequency response,
            Pade delays, margins.
plant       Actuator, delay and sensor-filter models used by analysis and sim.
design      Control-law gain design, writes fcs/include/fcs_gains.h.
analysis    Loop-break margins, bandwidth / phase delay, disturbance rejection.
turbulence  Dryden turbulence (MIL-HDBK-1797 low-altitude form).
sensors     Triplex sensor lanes with noise, bias, delay and fault injection.
fcs_ctypes  ctypes binding to the C flight control software (libfcs.so).
sim         Closed-loop simulation harness ("FCS lab").
sysid       Chirp sweeps and FFT frequency-response identification.
"""
