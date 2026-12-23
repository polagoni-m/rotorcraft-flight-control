"""Closed-loop simulation harness ("FCS lab").

Plant (500 Hz RK4) <- actuators (rate/position limited, rotor delay)
                   <- C FCS (100 Hz, via ctypes) <- triplex sensors (noise,
                      bias, delay, 2/rev vibration, fault injection)
                   <- scripted pilot and Dryden turbulence.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from . import params as P
from .fcs_ctypes import FCS, MODE_ID
from .turbulence import Dryden
from .vehicle import Helicopter, load_case

H0 = 30.0  # m, initial altitude above ground for scenarios


@dataclass
class Fault:
    """One injected sensor fault.

    group  'ahrs' | 'adc' | 'nav'
    lane   0..2 (ignored for nav)
    signal index within the group (ahrs: 0 p 1 q 2 r 3 phi 4 theta 5 psi;
           adc: 0 ias 1 alt 2 hdot), or None for all signals
    kind   'hardover' (add value), 'drift' (add value * (t - t0)),
           'freeze', 'nan', 'invalid'
    """
    t0: float
    group: str
    kind: str
    lane: int = 0
    signal: int | None = None
    value: float = 0.0
    frozen: dict = field(default_factory=dict)


@dataclass
class PilotCmd:
    stick: tuple = (0.0, 0.0, 0.0, 0.0)  # cm: C, B, A, P
    engage: bool = False
    disengage: bool = False
    reset: bool = False
    mode: str = "ACAH"


@dataclass
class Scenario:
    name: str
    case: str
    duration: float
    pilot: Callable[[float], PilotCmd]
    faults: list = field(default_factory=list)
    w20_kt: float = 0.0           # Dryden turbulence intensity (0 = off)
    wind_mps: float = 0.0         # steady wind from the north (m/s)
    seed: int = 1
    injection: Callable[[float], np.ndarray] | None = None   # added to act cmd (cm)
    start_engaged: bool = False


class SensorSuite:
    def __init__(self, rng: np.random.Generator):
        self.rng = rng
        self.gb = rng.uniform(-P.GYRO_BIAS_MAX, P.GYRO_BIAS_MAX, (3, 3))
        self.ab = rng.uniform(-P.ATT_BIAS_MAX, P.ATT_BIAS_MAX, (3, 3))
        self.vib_phase = rng.uniform(0, 2 * np.pi, 3)
        self.vib_dir = np.array([1.0, 0.6, 0.3])

    def ahrs(self, t, rates, att):
        vib = P.VIB_AMP * self.vib_dir * np.sin(2 * np.pi * P.VIB_FREQ_HZ * t + self.vib_phase)
        g = rates[None, :] + vib[None, :] + self.gb + self.rng.normal(0, P.GYRO_NOISE, (3, 3))
        a = att[None, :] + self.ab + self.rng.normal(0, P.ATT_NOISE, (3, 3))
        return np.hstack([g, a])          # (3 lanes, 6)

    def adc(self, ias, alt, hdot):
        n = np.column_stack([self.rng.normal(0, P.IAS_NOISE, 3), self.rng.normal(0, P.BARO_NOISE, 3),
                             self.rng.normal(0, P.HDOT_NOISE, 3)])
        return np.array([ias, alt, hdot])[None, :] + n

    def nav(self, vel, pos):
        return (vel + self.rng.normal(0, P.NAV_VEL_NOISE, 2), pos + self.rng.normal(0, P.NAV_POS_NOISE, 2))


class DelayLine:
    def __init__(self, n: int, init):
        self.buf = deque([np.array(init, dtype=float)] * (n + 1), maxlen=n + 1)

    def push(self, x):
        self.buf.append(np.array(x, dtype=float))
        return self.buf[0]


def apply_faults(faults, group, t, vals, valid):
    for f in faults:
        if f.group != group or t < f.t0:
            continue
        sig = range(vals.shape[1]) if f.signal is None else [f.signal]
        for j in sig:
            if f.kind == "hardover":
                vals[f.lane, j] += f.value
            elif f.kind == "drift":
                vals[f.lane, j] += f.value * (t - f.t0)
            elif f.kind == "freeze":
                key = (f.lane, j)
                if key not in f.frozen:
                    f.frozen[key] = vals[f.lane, j]
                vals[f.lane, j] = f.frozen[key]
            elif f.kind == "nan":
                vals[f.lane, j] = np.nan
            elif f.kind == "invalid":
                valid[f.lane] = 0
    return vals, valid


def run(sc: Scenario, fcs: FCS | None = None) -> dict:
    case = load_case(sc.case)
    heli = Helicopter(case)
    rng = np.random.default_rng(sc.seed)
    sens = SensorSuite(rng)
    fcs = fcs or FCS()
    dt = P.SIM_DT
    nsub = int(round(P.FCS_DT / dt))
    nsteps = int(round(sc.duration / dt))
    x = case.x0.copy()
    x[11] = -H0
    lim = case.travel_cm / 2.0
    rate_lim = P.ACT_RATE_FRAC * case.travel_cm
    act_pos = np.zeros(4)
    act_vel = np.zeros(4)
    rotor_dl = DelayLine(int(round(P.ROTOR_DELAY / dt)), np.zeros(4))
    ahrs_dl = DelayLine(int(round(P.AHRS_DELAY / dt)), np.zeros(6))
    adc_dl = DelayLine(int(round(P.ADC_DELAY / dt)), np.zeros(3))
    nav_dl = DelayLine(int(round(P.NAV_DELAY / dt)), np.zeros(4))
    turb = Dryden(H0, sc.w20_kt, max(sc.wind_mps, case.vt0, 1.0), dt, seed=sc.seed + 100) if sc.w20_kt > 0 else None
    cmd_applied = np.zeros(4)      # command from previous frame (1-frame transport)
    cmd_next = np.zeros(4)
    nf = nsteps // nsub
    log = {k: [] for k in ["t", "x", "delta", "cmd", "fcs_u", "inj", "gust", "mode", "eng", "warn",
                           "ahrs_lanes", "adc_lanes", "voted_att", "voted_rate", "att_cmd", "axis", "stick", "ahrs_raw"]}

    def truth_meas(xs, gust):
        u, v, w, p, q, r, phi, th, psi = xs[:9]
        air = np.array([u, v, w]) - gust
        ias = float(np.linalg.norm(air))
        der = heli.f(xs, act_pos, gust)
        return (np.array([p, q, r, phi, th, psi]),
                np.array([ias, -xs[11], -der[11]]),
                np.array([der[9], der[10], xs[9], xs[10]]))

    gust = np.zeros(3)
    wind_body = np.zeros(3)
    for k in range(nsteps):
        t = k * dt
        g_turb = turb.step() if turb is not None else np.zeros(3)
        # steady wind from the north + turbulence, NED -> body (yaw only)
        psi = x[8]
        wind_ned = np.array([-sc.wind_mps, 0.0, 0.0])
        c, s = np.cos(psi), np.sin(psi)
        wind_body = np.array([c * wind_ned[0] + s * wind_ned[1], -s * wind_ned[0] + c * wind_ned[1], wind_ned[2]])
        gust = wind_body + g_turb
        ahrs_true, adc_true, nav_true = truth_meas(x, gust)
        a_s = ahrs_dl.push(ahrs_true)
        d_s = adc_dl.push(adc_true)
        n_s = nav_dl.push(nav_true)
        if k % nsub == 0:
            # ---- FCS frame
            cmd_applied = cmd_next.copy()
            pc = sc.pilot(t)
            vals = sens.ahrs(t, a_s[:3], a_s[3:])
            valid = np.ones(3, dtype=int)
            vals, valid = apply_faults(sc.faults, "ahrs", t, vals, valid)
            adc = sens.adc(*d_s)
            avalid = np.ones(3, dtype=int)
            adc, avalid = apply_faults(sc.faults, "adc", t, adc, avalid)
            nvel, npos = sens.nav(n_s[:2], n_s[2:])
            nav_ok = 1
            for f in sc.faults:
                if f.group == "nav" and t >= f.t0:
                    nav_ok = 0
            fi = fcs.inp
            for ln in range(3):
                for j in range(3):
                    fi.gyro[ln][j] = vals[ln, j]
                    fi.att[ln][j] = vals[ln, j + 3]
                fi.ahrs_valid[ln] = int(valid[ln])
                fi.ias[ln], fi.alt[ln], fi.hdot[ln] = adc[ln]
                fi.adc_valid[ln] = int(avalid[ln])
            fi.vel_n, fi.vel_e = nvel
            fi.pos_n, fi.pos_e = npos
            fi.nav_valid = nav_ok
            for j in range(4):
                fi.stick[j] = pc.stick[j]
            fi.engage_req = int(pc.engage)
            fi.disengage_req = int(pc.disengage)
            fi.reset_req = int(pc.reset)
            fi.bit_ok = 1
            fi.mode_req = MODE_ID[pc.mode]
            out = fcs.step()
            u_fcs = np.array(out.act_cmd[:])
            inj = sc.injection(t) if sc.injection is not None else np.zeros(4)
            cmd_next = u_fcs + inj
            log["t"].append(t); log["x"].append(x.copy()); log["delta"].append(act_pos.copy())
            log["cmd"].append(cmd_next.copy()); log["fcs_u"].append(u_fcs); log["inj"].append(inj)
            log["gust"].append(gust.copy()); log["mode"].append(out.mode); log["eng"].append(out.eng_state)
            log["warn"].append(out.warn); log["ahrs_lanes"].append(out.ahrs_lanes)
            log["adc_lanes"].append(out.adc_lanes)
            log["voted_att"].append(np.array(out.voted_att[:])); log["voted_rate"].append(np.array(out.voted_rate[:]))
            log["att_cmd"].append(np.array(out.att_cmd[:])); log["axis"].append(np.array(out.axis_state[:]))
            log["stick"].append(np.array(pc.stick, dtype=float))
            log["ahrs_raw"].append(vals.copy())
        # ---- actuators: rotor delay then rate/position-limited 2nd-order servo
        dcmd = rotor_dl.push(cmd_applied)
        wn, z = P.ACT_WN, P.ACT_ZETA
        acc = wn * wn * (dcmd - act_pos) - 2 * z * wn * act_vel
        act_vel = act_vel + acc * dt
        act_vel = np.clip(act_vel, -rate_lim, rate_lim)
        act_pos = np.clip(act_pos + act_vel * dt, -lim, lim)
        # ---- plant RK4
        k1 = heli.f(x, act_pos, gust)
        k2 = heli.f(x + 0.5 * dt * k1, act_pos, gust)
        k3 = heli.f(x + 0.5 * dt * k2, act_pos, gust)
        k4 = heli.f(x + dt * k3, act_pos, gust)
        x = x + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)
    out = {k: np.array(v) for k, v in log.items()}
    out["x0"] = case.x0
    out["name"] = sc.name
    out["case"] = sc.case
    return out


def engaged_pilot(mode: str, extra: Callable[[float], tuple] | None = None, t_engage: float = 0.6,
                  t_mode: float | None = None, first_mode: str | None = None):
    """Standard pilot: BIT completes at 0.5 s, engage at t_engage in
    `first_mode` (default `mode`), switch to `mode` at t_mode if given."""
    def f(t):
        stick = extra(t) if extra is not None else (0.0, 0.0, 0.0, 0.0)
        m = first_mode or mode
        if t_mode is not None and t >= t_mode:
            m = mode
        return PilotCmd(stick=stick, engage=t >= t_engage, mode=m)
    return f
