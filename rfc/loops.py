"""Linear (continuous-time) model of the closed loop: vehicle + actuators +
delays + sensor filters + control law.  It mirrors the C implementation in
fcs/src/fcs_law.c term by term (the C code is the discrete version).

The control law is an explicit model-following structure:

    command model   a_m'' = wm^2 (a_c - a_m) - 2 zm wm a_m'
    inverse         u = ( a_m'' - Lr a_m' + Ka e_a + I + Kr e_r ) / Ld
                    e_a = a_m - a_meas,  e_r = a_m' - rate_f,  I' = KI e_a

where Lr and Ld are the on-axis rate damping and control power derivatives
of the current flight condition (gain-scheduled by airspeed in the C code).
"""
from __future__ import annotations

import numpy as np

from . import params as P
from .lti import SS, connect, pade, tf, gain
from .vehicle import Helicopter, TrimCase, G0

CH = ["C", "B", "A", "P"]          # collective, longitudinal, lateral, pedal


def plant_block(case: TrimCase) -> SS:
    heli = Helicopter(case)
    A, B, Bg = heli.linearize()
    Bu = np.hstack([B, Bg])
    n = 12
    rows = {}
    e = np.eye(n)
    rows["p"] = (e[3], np.zeros(7)); rows["q"] = (e[4], np.zeros(7)); rows["r"] = (e[5], np.zeros(7))
    rows["phi"] = (e[6], np.zeros(7)); rows["theta"] = (e[7], np.zeros(7)); rows["psi"] = (e[8], np.zeros(7))
    rows["xn"] = (e[9], np.zeros(7)); rows["ye"] = (e[10], np.zeros(7))
    rows["h"] = (-e[11], np.zeros(7))
    rows["hdot"] = (-A[11], -Bu[11])
    rows["vx"] = (A[9], Bu[9]); rows["vy"] = (A[10], Bu[10])
    rows["u"] = (e[0], np.zeros(7)); rows["v"] = (e[1], np.zeros(7)); rows["w"] = (e[2], np.zeros(7))
    outs = list(rows)
    C = np.array([rows[o][0] for o in outs])
    D = np.array([rows[o][1] for o in outs])
    return SS(A, Bu, C, D, ["delta_C", "delta_B", "delta_A", "delta_P", "ug", "vg", "wg"], outs)


def actuator_blocks(transport: float | None = None) -> list[SS]:
    tau = (P.ROTOR_DELAY + P.FCS_TRANSPORT + P.ZOH_DELAY) if transport is None else transport
    blocks = []
    for ch in CH:
        blocks.append(pade(tau, f"act_in_{ch}", f"act_dly_{ch}", order=2))
        wn, z = P.ACT_WN, P.ACT_ZETA
        blocks.append(tf([wn * wn], [1, 2 * z * wn, wn * wn], f"act_dly_{ch}", f"delta_{ch}"))
    return blocks


def notch_tf(hz=P.NOTCH_HZ, zn=P.NOTCH_ZETA_NUM, zd=P.NOTCH_ZETA_DEN):
    w = 2 * np.pi * hz
    return [1, 2 * zn * w, w * w], [1, 2 * zd * w, w * w]


def lpf_tf(hz=P.GYRO_LPF_HZ):
    w = 2 * np.pi * hz
    return [w], [1, w]


def sensor_blocks(dist: tuple = (), filters: bool = True) -> tuple[list[SS], dict]:
    """Sensor delays and gyro filters.  Signals listed in `dist` get an additive
    output disturbance input '<sig>_d' (for disturbance-rejection analysis)."""
    blocks = []
    sums = {}
    for s in ["p", "q", "r"]:
        src = s
        if s in dist:
            sums[f"{s}_tot"] = [s, f"{s}_d"]; src = f"{s}_tot"
        blocks.append(pade(P.AHRS_DELAY, src, f"{s}_dl", order=1))
        if filters:
            n, d = notch_tf()
            blocks.append(tf(n, d, f"{s}_dl", f"{s}_nf"))
            n, d = lpf_tf()
            blocks.append(tf(n, d, f"{s}_nf", f"{s}_f"))
        else:
            blocks.append(gain(1.0, f"{s}_dl", f"{s}_f"))
    for s in ["phi", "theta", "psi"]:
        src = s
        if s in dist:
            sums[f"{s}_tot"] = [s, f"{s}_d"]; src = f"{s}_tot"
        blocks.append(pade(P.AHRS_DELAY, src, f"{s}_m", order=1))
    for s in ["h", "hdot"]:
        blocks.append(pade(P.ADC_DELAY, s, f"{s}_m", order=1))
    for s in ["vx", "vy", "xn", "ye"]:
        blocks.append(pade(P.NAV_DELAY, s, f"{s}_m", order=1))
    return blocks, sums


def attitude_law(g: dict, cmd: str, meas: str, rate: str, out: str) -> SS:
    wm, zm = g["wm"], g["zm"]
    Ka, Kr, KI, Lr, Ld = g["Ka"], g["Kr"], g["KI"], g["Lr"], g["Ld"]
    A = [[0, 1, 0], [-wm * wm, -2 * zm * wm, 0], [KI, 0, 0]]
    B = [[0, 0, 0], [wm * wm, 0, 0], [0, -KI, 0]]
    C = np.array([[-wm * wm + Ka, -2 * zm * wm - Lr + Kr, 1.0]]) / Ld
    D = np.array([[wm * wm, -Ka, -Kr]]) / Ld
    return SS(A, B, C, D, [cmd, meas, rate], [out])


def sas_law(Kd: float, Ld: float, pilot: str, rate: str, out: str) -> SS:
    return SS(np.zeros((0, 0)), np.zeros((0, 2)), np.zeros((1, 0)), [[1.0, -Kd / Ld]], [pilot, rate], [out])


def heave_law(g: dict, href: str, hm: str, hdm: str, out: str) -> SS:
    """Altitude hold: hdot_c = Kh (h_ref - h);  u = (Zw hdot_c - Khd e - I)/Zd."""
    Kh, Khd, KI, Zw, Zd = g["Kh"], g["Khd"], g["KI"], g["Zw"], g["Zd"]
    # hdot_c = Kh*href - Kh*hm ; e = hdot_c - hdm ; I' = KI e
    A = [[0.0]]
    B = [[KI * Kh, -KI * Kh, -KI]]
    C = [[-1.0 / Zd]]
    D = [[(Zw * Kh - Khd * Kh) / Zd, (-Zw * Kh + Khd * Kh) / Zd, Khd / Zd]]
    return SS(A, B, C, D, [href, hm, hdm], [out])


def velocity_law(g: dict, axis: str, pos: str | None, vel: str, vref: str, out: str) -> SS:
    """Hover/velocity hold outer loop (accel units / g -> attitude command).

    longitudinal: theta_c = -(Kv e_v + I)/g ;  lateral: phi_c = +(Kv e_v + I)/g
    e_v = v_c - v,  v_c = vref + Kx (0 - pos)   (pos term only in hover hold)
    """
    Kx, Kv, KI = g["Kx"], g["Kv"], g["KI"]
    sgn = -1.0 if axis == "x" else 1.0
    if pos is None:
        ins = [vref, vel]
        A = [[0.0]]; B = [[KI, -KI]]
        C = [[sgn / G0]]; D = [[sgn * Kv / G0, -sgn * Kv / G0]]
    else:
        ins = [vref, pos, vel]
        A = [[0.0]]; B = [[KI, -KI * Kx, -KI]]
        C = [[sgn / G0]]; D = [[sgn * Kv / G0, -sgn * Kv * Kx / G0, -sgn * Kv / G0]]
    return SS(A, B, C, D, ins, [out])


def build(case: TrimCase, gains: dict, mode: str = "ACAH", break_ch: str | None = None,
          inputs: list[str] | None = None, outputs: list[str] | None = None,
          dist: tuple = (), filters: bool = True, transport: float | None = None,
          inject_ch: str | None = None) -> SS:
    """Assemble the linear closed loop.

    mode: 'SAS', 'ACAH' (roll/pitch ACAH + heading hold, collective direct),
          'HOVER' (ACAH + altitude hold + position/velocity hold),
          'VEL'   (ACAH + altitude hold + velocity hold).
    break_ch: actuator channel opened for broken-loop analysis; its actuator
          input becomes the external input 'e_<ch>' and the loop return is
          the output 'u_fcs_<ch>'.
    inject_ch: closed loop with an excitation 'e_<ch>' summed into that
          actuator command (as in a flight-test sweep).
    """
    g = gains
    blocks = [plant_block(case)] + actuator_blocks(transport)
    sb, sums = sensor_blocks(dist, filters)
    blocks += sb
    ext = ["stick_C", "stick_B", "stick_A", "stick_P", "ug", "vg", "wg",
           "phi_ref", "theta_ref", "psi_ref", "h_ref", "vx_ref", "vy_ref"]
    for s in dist:
        ext.append(f"{s}_d")
    if mode == "SAS":
        blocks.append(sas_law(g["sas"]["Kp"], g["roll"]["Ld"], "stick_A", "p_f", "u_fcs_A"))
        blocks.append(sas_law(g["sas"]["Kq"], g["pitch"]["Ld"], "stick_B", "q_f", "u_fcs_B"))
        blocks.append(sas_law(g["sas"]["Kr"], g["yaw"]["Ld"], "stick_P", "r_f", "u_fcs_P"))
        blocks.append(gain(1.0, "stick_C", "u_fcs_C"))
    else:
        # pilot attitude commands (ACAH): stick -> attitude increment
        sums["phi_c"] = ["phi_ref", "phi_stk"]
        sums["theta_c"] = ["theta_ref", "theta_stk"]
        blocks.append(gain(P.STICK_ATT_GAIN, "stick_A", "phi_stk"))
        blocks.append(gain(-P.STICK_ATT_GAIN, "stick_B", "theta_stk"))
        if mode in ("HOVER", "VEL"):
            pos_x = "xn_m" if mode == "HOVER" else None
            pos_y = "ye_m" if mode == "HOVER" else None
            blocks.append(velocity_law(g["vel"], "x", pos_x, "vx_m", "vx_ref", "theta_ol"))
            blocks.append(velocity_law(g["vel"], "y", pos_y, "vy_m", "vy_ref", "phi_ol"))
            sums["phi_c"].append("phi_ol")
            sums["theta_c"].append("theta_ol")
            blocks.append(heave_law(g["heave"], "h_ref", "h_m", "hdot_m", "u_hh_C"))
            sums["u_fcs_C"] = ["u_hh_C", "stick_C"]
        else:
            blocks.append(gain(1.0, "stick_C", "u_fcs_C"))
        blocks.append(attitude_law(g["roll"], "phi_c", "phi_m", "p_f", "u_fcs_A"))
        blocks.append(attitude_law(g["pitch"], "theta_c", "theta_m", "q_f", "u_fcs_B"))
        sums["psi_c"] = ["psi_ref"]
        blocks.append(attitude_law(g["yaw"], "psi_c", "psi_m", "r_f", "u_fcs_P"))
    for ch in CH:
        if ch == break_ch:
            ext.append(f"e_{ch}")
            sums[f"act_in_{ch}"] = [f"e_{ch}"]
        elif ch == inject_ch:
            ext.append(f"e_{ch}")
            sums[f"act_in_{ch}"] = [f"u_fcs_{ch}", f"e_{ch}"]
        else:
            sums[f"act_in_{ch}"] = [f"u_fcs_{ch}"]
    if inputs is None:
        inputs = ext
    outputs = outputs or ["phi", "theta", "psi", "h"]
    # connect() needs every referenced external signal declared
    sysall = connect(blocks, ext, outputs, sums)
    keep = [ext.index(i) for i in inputs]
    return SS(sysall.A, sysall.B[:, keep], sysall.C, sysall.D[:, keep], list(inputs), outputs)


def broken_loop(case, gains, mode, ch, w, **kw) -> np.ndarray:
    """L(jw) at actuator input channel `ch` (all other loops closed).
    Negative-feedback convention: L = -u_fcs / e."""
    s = build(case, gains, mode, break_ch=ch, inputs=[f"e_{ch}"], outputs=[f"u_fcs_{ch}"], **kw)
    return -s.freqresp(w, f"e_{ch}", f"u_fcs_{ch}")
