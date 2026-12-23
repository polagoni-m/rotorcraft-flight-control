"""Scripted test maneuvers for the FCS lab and the metrics taken from them."""
from __future__ import annotations

import numpy as np

from .sim import Fault, PilotCmd, Scenario, engaged_pilot, run
from .sysid import log_chirp

DEG = 180.0 / np.pi
FRAME = 0.01


def _pulse(t, t0, t1, v):
    return v if t0 <= t < t1 else 0.0


# ---------------------------------------------------------------- scenarios
def acah_doublets(case="hover") -> Scenario:
    def stick(t):
        lat = _pulse(t, 3.0, 4.5, 3.0) + _pulse(t, 4.5, 6.0, -3.0)
        lon = _pulse(t, 10.0, 11.5, 3.0) + _pulse(t, 11.5, 13.0, -3.0)
        ped = _pulse(t, 17.0, 20.0, 2.0)
        return (0.0, lon, lat, ped)
    return Scenario(f"acah_doublets_{case}", case, 30.0, engaged_pilot("ACAH", stick))


def hover_gust(mode="HOVER", seed=7) -> Scenario:
    return Scenario(f"gust_{mode.lower()}", "hover", 90.0, engaged_pilot(mode), w20_kt=30.0,
                    wind_mps=5.0, seed=seed)


def single_failure(kind: str) -> Scenario:
    spec = {
        "none": None,
        "gyro_p_hardover": Fault(10.0, "ahrs", "hardover", lane=0, signal=0, value=0.35),
        "att_theta_hardover": Fault(10.0, "ahrs", "hardover", lane=1, signal=4, value=0.10),
        "att_phi_drift": Fault(10.0, "ahrs", "drift", lane=2, signal=3, value=0.01),
        "gyro_q_freeze": Fault(10.0, "ahrs", "freeze", lane=0, signal=1),
        "gyro_r_nan": Fault(10.0, "ahrs", "nan", lane=1, signal=2),
        "alt_hardover": Fault(10.0, "adc", "hardover", lane=2, signal=1, value=20.0),
    }[kind]

    def stick(t):
        # translational-rate inputs after the fault so frozen lanes see motion
        lon = _pulse(t, 12.0, 15.0, 2.0)
        lat = _pulse(t, 16.0, 19.0, 2.0)
        return (0.0, lon, lat, _pulse(t, 20.0, 22.0, 1.5))
    faults = [] if kind == "none" else [spec]
    return Scenario(f"fail_{kind}", "hover", 25.0, engaged_pilot("HOVER", stick), faults=faults, seed=3)


def second_failure_downmode() -> Scenario:
    faults = [Fault(10.0, "ahrs", "hardover", lane=0, signal=0, value=0.35),
              Fault(20.0, "ahrs", "invalid", lane=1)]
    return Scenario("second_failure_downmode", "hover", 30.0, engaged_pilot("HOVER"), faults=faults, seed=4)


def duplex_miscompare() -> Scenario:
    faults = [Fault(10.0, "ahrs", "hardover", lane=0, signal=0, value=0.35),
              Fault(20.0, "ahrs", "drift", lane=1, signal=3, value=0.05)]
    return Scenario("duplex_miscompare", "hover", 26.0, engaged_pilot("ACAH"), faults=faults, seed=5)


def nav_loss() -> Scenario:
    return Scenario("nav_loss", "hover", 30.0, engaged_pilot("HOVER"),
                    faults=[Fault(15.0, "nav", "invalid")], w20_kt=15.0, wind_mps=3.0, seed=6)


def mode_transitions() -> Scenario:
    def pilot(t):
        mode = "SAS"
        if t >= 5.0:
            mode = "ACAH"
        if t >= 10.0:
            mode = "HOVER"
        stick = (_pulse(t, 30.0, 33.0, 2.0), 0.0, _pulse(t, 15.0, 20.0, 4.0), _pulse(t, 40.0, 43.0, 2.0))
        return PilotCmd(stick=stick, engage=1.0 <= t < 50.0, disengage=50.0 <= t < 50.5, reset=52.0 <= t < 52.5,
                        mode=mode)
    return Scenario("mode_transitions", "hover", 55.0, pilot, seed=8)


def vel_hold_fwd60() -> Scenario:
    def stick(t):
        return (0.0, _pulse(t, 30.0, 34.0, -2.0), 0.0, 0.0)
    return Scenario("vel_hold_fwd60", "fwd60", 70.0, engaged_pilot("VEL", stick), w20_kt=30.0, seed=9)


def demo_failure() -> Scenario:
    """README animation: hover-hold sidestep with a roll-gyro hardover."""
    def stick(t):
        return (0.0, 0.0, _pulse(t, 3.0, 8.0, 5.0), 0.0)
    faults = [Fault(5.0, "ahrs", "hardover", lane=0, signal=0, value=0.35)]
    return Scenario("demo_failure", "hover", 18.0, engaged_pilot("HOVER", stick), faults=faults,
                    w20_kt=15.0, wind_mps=2.0, seed=11)


# ------------------------------------------------------------------- sweeps
SWEEP_T = 90.0


def sweep(kind: str, case="hover") -> Scenario:
    w0, w1 = 0.3, 20.0
    if kind in ("broken_A", "broken_B"):
        ch = {"broken_A": 2, "broken_B": 1}[kind]
        amp = 0.8

        def inj(t):
            e = np.zeros(4)
            e[ch] = amp * log_chirp(np.array([t]), w0, w1, SWEEP_T)[0]
            return e
        return Scenario(f"sweep_{kind}_{case}", case, SWEEP_T + 6.0, engaged_pilot("ACAH"), injection=inj, seed=21)
    ch = {"stick_A": 2, "stick_B": 1}[kind]
    # pitch control power is about a third of roll control power, so the
    # inverse asks for larger deflections: 0.5 cm keeps the pitch sweep below
    # the actuator rate limit up to 20 rad/s (1.2 cm does not)
    amp = {"stick_A": 1.2, "stick_B": 0.5}[kind]

    def stick(t):
        s = [0.0, 0.0, 0.0, 0.0]
        s[ch] = amp * log_chirp(np.array([t]), w0, w1, SWEEP_T)[0]
        return tuple(s)
    return Scenario(f"sweep_{kind}_{case}", case, SWEEP_T + 6.0, engaged_pilot("ACAH", stick), seed=22)


# ------------------------------------------------------------------ metrics
def _idx(L, t):
    return int(np.searchsorted(L["t"], t))


def deviation(L, B, t_fail, window=15.0) -> dict:
    """Peak difference between a faulted run L and the same run without the
    fault B (same seed, same pilot): the transient caused by the fault."""
    i1, i2 = _idx(L, t_fail), _idx(L, t_fail + window)
    out = {}
    for name, j in [("phi", 6), ("theta", 7), ("psi", 8), ("p", 3), ("q", 4), ("r", 5)]:
        out[f"peak_d{name}_deg"] = float(np.abs(L["x"][i1:i2, j] - B["x"][i1:i2, j]).max() * DEG)
    d = np.hypot(L["x"][i1:i2, 9] - B["x"][i1:i2, 9], L["x"][i1:i2, 10] - B["x"][i1:i2, 10])
    out["peak_dpos_m"] = float(d.max())
    out["peak_dalt_m"] = float(np.abs(L["x"][i1:i2, 11] - B["x"][i1:i2, 11]).max())
    return out


def transient(L, t_fail, window=5.0, pre=2.0) -> dict:
    """Peak attitude / rate deviation after t_fail relative to the mean of the
    `pre` seconds before it."""
    i0, i1, i2 = _idx(L, t_fail - pre), _idx(L, t_fail), _idx(L, t_fail + window)
    x = L["x"]
    out = {}
    for name, j in [("phi", 6), ("theta", 7), ("psi", 8), ("p", 3), ("q", 4), ("r", 5)]:
        ref = x[i0:i1, j].mean()
        out[f"peak_d{name}_deg"] = float(np.abs(x[i1:i2, j] - ref).max() * DEG)
    return out


def isolation_time(L, t_fail, lanes_before) -> float | None:
    i1 = _idx(L, t_fail)
    lanes = L["ahrs_lanes"]
    after = np.where(lanes[i1:] < lanes_before)[0]
    return float(after[0] * FRAME) if len(after) else None


def run_failure_table() -> dict:
    rows = {}
    B = run(single_failure("none"))
    for kind in ["gyro_p_hardover", "att_theta_hardover", "att_phi_drift", "gyro_q_freeze",
                 "gyro_r_nan", "alt_hardover"]:
        L = run(single_failure(kind))
        grp = "adc_lanes" if kind == "alt_hardover" else "ahrs_lanes"
        i1 = _idx(L, 10.0)
        after = np.where(L[grp][i1:] < 3)[0]
        r = deviation(L, B, 10.0)
        r["excluded_after_s"] = float(after[0] * FRAME) if len(after) else None
        r["lanes_end"] = int(L[grp][-1])
        r["mode_end"] = int(L["mode"][-1])
        r["mode_retained"] = bool(np.all(L["mode"][i1:] == 3))
        rows[kind] = r
    return rows


def second_failure_metrics(L) -> dict:
    i = _idx(L, 20.0)
    modes = L["mode"][i:]
    ch = np.where(modes != 3)[0]
    r = transient(L, 20.0, window=3.0)
    r["downmode_after_s"] = float(ch[0] * FRAME) if len(ch) else None
    r["mode_end"] = int(L["mode"][-1])
    r["first_isolation_s"] = isolation_time(L, 10.0, 3)
    return r


def duplex_metrics(L) -> dict:
    i = _idx(L, 20.0)
    eng = L["eng"][i:]
    d = np.where(eng == 4)[0]
    r = transient(L, 20.0, window=3.0)
    r["disengage_after_s"] = float(d[0] * FRAME) if len(d) else None
    # voted-attitude error at disengagement (half the lane drift until detection)
    r["auto_disengage"] = bool(len(d))
    return r


def gust_metrics(L, t_settle=10.0) -> dict:
    i = _idx(L, t_settle)
    x = L["x"][i:]
    dx = x[:, 9] - L["x"][0, 9]
    dy = x[:, 10] - L["x"][0, 10]
    rad = np.hypot(dx, dy)
    dh = -(x[:, 11] - L["x"][0, 11])
    return {
        "pos_err_rms_m": float(np.sqrt(np.mean(rad ** 2))),
        "pos_err_max_m": float(rad.max()),
        "alt_err_rms_m": float(np.sqrt(np.mean(dh ** 2))),
        "alt_err_max_m": float(np.abs(dh).max()),
        "phi_rms_deg": float(np.std(x[:, 6]) * DEG),
        "theta_rms_deg": float(np.std(x[:, 7]) * DEG),
        "gust_rms_mps": [float(v) for v in np.std(L["gust"][i:], axis=0)],
    }


def transitions_metrics(L) -> dict:
    out = {}
    u = L["fcs_u"]
    for name, t in [("engage_SAS", 1.0), ("SAS_to_ACAH", 5.0), ("ACAH_to_HOVER", 10.0)]:
        r = transient(L, t + 0.01, window=1.5, pre=0.5)
        r05 = transient(L, t + 0.01, window=0.5, pre=0.5)
        # switching transient: actuator-command step in the frame where the
        # FCS state changes (the fader makes the output continuous there),
        # and the RMS frame-to-frame command change in the 2 s after it
        i0 = _idx(L, t - 0.05)
        chg = np.where((L["mode"][i0 + 1:] != L["mode"][i0:-1]) | (L["eng"][i0 + 1:] != L["eng"][i0:-1]))[0]
        k = i0 + 1 + int(chg[0])
        step = float(np.abs(u[k] - u[k - 1]).max())
        act = np.abs(np.diff(u[k:_idx(L, t + 2.0)], axis=0)).max(axis=1)
        out[name] = {"peak_dphi_deg": r["peak_dphi_deg"], "peak_dtheta_deg": r["peak_dtheta_deg"],
                     "peak_datt_first_0p5s_deg": max(r05["peak_dphi_deg"], r05["peak_dtheta_deg"]),
                     "switch_time_s": float(L["t"][k]),
                     "cmd_step_at_switch_cm": step,
                     "cmd_frame_change_rms_after_cm": float(np.sqrt(np.mean(act ** 2)))}
    # pilot disengage: output equals stick in the same frame
    i = _idx(L, 50.0)
    out["disengage_frame_eng"] = int(L["eng"][i])
    out["disengage_cmd_equals_stick"] = bool(np.allclose(L["fcs_u"][i], L["stick"][i], atol=1e-6))
    # TRC sidestep capture: lateral position change after release
    x = L["x"]
    i_rel = _idx(L, 20.0)
    i_end = _idx(L, 30.0)
    ye = x[:, 10]
    out["trc_sidestep_m"] = float(ye[i_end] - ye[_idx(L, 15.0)])
    lat_state = L["axis"][:, 2]
    cap = np.where(lat_state[i_rel:] == 0)[0]
    if len(cap):
        ic = i_rel + cap[0]
        out["trc_capture_time_s"] = float(cap[0] * FRAME)
        out["trc_drift_after_capture_m"] = float(np.abs(ye[ic:i_end] - ye[ic]).max())
    h = -x[:, 11]
    out["alt_change_override_m"] = float(h[_idx(L, 39.0)] - h[_idx(L, 30.0)])
    out["alt_capture_drift_m"] = float(np.abs(h[_idx(L, 35.0):_idx(L, 40.0)] - h[_idx(L, 39.9)]).max())
    psi = np.unwrap(x[:, 8])
    out["heading_change_deg"] = float((psi[_idx(L, 49.0)] - psi[_idx(L, 40.0)]) * DEG)
    out["heading_drift_after_release_deg"] = float(np.abs(psi[_idx(L, 44.0):_idx(L, 49.9)] - psi[_idx(L, 49.9)]).max() * DEG)
    out["reset_to_standby"] = int(L["eng"][-1])
    return out


def vel_metrics(L) -> dict:
    x = L["x"]
    vn = []
    from .vehicle import euler_dcm
    for row in x:
        vn.append((euler_dcm(row[6], row[7], row[8]) @ row[:3])[0])
    vn = np.array(vn)
    a, b = _idx(L, 10.0), _idx(L, 30.0)
    c, d = _idx(L, 50.0), _idx(L, 70.0)
    return {
        "speed_err_rms_before_mps": float(np.std(vn[a:b])),
        "speed_change_after_override_mps": float(vn[c:d].mean() - vn[a:b].mean()),
        "speed_std_after_mps": float(np.std(vn[c:d])),
    }
