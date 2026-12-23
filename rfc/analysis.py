"""Linear analyses on the analytic closed-loop model (rfc.loops).

All numbers here are computed on the model; they are design-analysis
results, not approval findings.
"""
from __future__ import annotations

import numpy as np

from . import params as P
from .lti import SS, connect, logspace, margins, unwrap_deg
from .loops import build, broken_loop, notch_tf, lpf_tf, CH
from .vehicle import (Helicopter, G0, factor_roots, heffley_9state, load_case, load_data,
                      published_poles)

W = logspace(0.05, 100.0, 1200)
CH_NAME = {"C": "collective", "B": "longitudinal", "A": "lateral", "P": "pedal"}
MODES = {"hover": ["SAS", "ACAH", "HOVER"], "fwd60": ["SAS", "ACAH", "VEL"]}


# ---------------------------------------------------------------------------
def vehicle_check() -> dict:
    """Eigenvalues of the linearised model vs the published denominators, and
    a momentum/blade-element hover trim cross-check."""
    out = {}
    for key in ["hover", "fwd60"]:
        c = load_case(key)
        A, _, _ = Helicopter(c).linearize()
        idx = [0, 2, 4, 7, 1, 3, 6, 5, 8]
        A9 = A[np.ix_(idx, idx)]
        ev = np.linalg.eigvals(A9)
        pub = published_poles(c)
        # match each published pole to the nearest computed pole
        err = []
        used = set()
        for pp in pub:
            j = min((k for k in range(len(ev)) if k not in used), key=lambda k: abs(ev[k] - pp))
            used.add(j)
            err.append(abs(ev[j] - pp))
        reals, quads = factor_roots(ev)
        out[key] = {
            "case": c.label,
            "computed_real_roots": [round(r, 4) for r in reals],
            "computed_quadratics_zeta_omega": [[round(z, 4), round(w, 4)] for z, w in quads],
            "published": c.published_denominator["text"],
            "max_pole_error": float(max(err)),
            "max_abs_diff_vs_textbook_A": float(np.abs(A9 - heffley_9state(c)).max()),
        }
    out["hover_trim_check"] = hover_trim_check()
    return out


def hover_trim_check() -> dict:
    """Momentum + blade-element estimate of hover collective, compared with
    the published trim main-rotor collective (case 122)."""
    d = load_data()
    v = d["vehicle"]
    rho = 1.225
    W_N = v["mass_kg"] * G0
    R = v["rotor_radius_m"]
    A = np.pi * R * R
    omega = v["rotor_rpm"] * 2 * np.pi / 60.0
    vtip = omega * R
    sigma = v["rotor_blades"] * v["rotor_chord_m"] / (np.pi * R)
    a = 5.73                    # NACA 0012 lift-curve slope, 1/rad (assumed)
    kappa = 1.15                # induced power factor (assumed)
    cd0 = 0.010                 # profile drag coefficient (assumed)
    CT = W_N / (rho * A * vtip ** 2)
    lam = kappa * np.sqrt(CT / 2.0)
    theta75 = 6 * CT / (sigma * a) + 1.5 * lam
    twist = np.radians(v["rotor_twist_deg"])
    theta_root = theta75 - 0.75 * twist
    vi = np.sqrt(W_N / (2 * rho * A))
    P_i = kappa * W_N * vi
    P_0 = rho * A * vtip ** 3 * sigma * cd0 / 8.0
    pub_root = d["cases"]["hover"]["trim"]["THETA_MR_deg"]
    return {
        "thrust_coefficient_CT": float(CT),
        "solidity": float(sigma),
        "inflow_ratio": float(lam),
        "induced_velocity_mps": float(vi),
        "theta_075_est_deg": float(np.degrees(theta75)),
        "theta_root_est_deg": float(np.degrees(theta_root)),
        "theta_root_published_deg": pub_root,
        "collective_diff_deg": float(np.degrees(theta_root) - pub_root),
        "hover_power_est_kW": float((P_i + P_0) / 1e3),
        "assumptions": "uniform inflow, a=5.73/rad, kappa=1.15, Cd0=0.010, no tip loss or fuselage download",
    }


# ---------------------------------------------------------------------------
def margin_table(gains: dict) -> dict:
    rows = []
    for key, modes in MODES.items():
        c = load_case(key)
        for mode in modes:
            for ch in CH:
                if mode in ("SAS", "ACAH") and ch == "C":
                    continue            # collective is direct in these modes
                m = margins(W, broken_loop(c, gains[key], mode, ch, W))
                rows.append({"case": key, "mode": mode, "channel": CH_NAME[ch], **m})
    att = [r for r in rows if r["mode"] != "SAS"]
    pm = min(r["pm_deg"] for r in att)
    gm = min(r["gm_db"] for r in att if r["gm_db"] is not None)
    sas = [r for r in rows if r["mode"] == "SAS"]
    return {"rows": rows, "min_pm_deg": pm, "min_gm_db": gm,
            "scope": "min_pm_deg / min_gm_db cover the attitude modes ACAH, HOVER, VEL (SYS-005)",
            "sas_min_pm_at_rate_crossover_deg": min(r["pm_at_highest_deg"] for r in sas),
            "sas_min_gm_db": min(r["gm_db"] for r in sas if r["gm_db"] is not None)}


def filter_cost(gains: dict) -> dict:
    """Phase cost of the 2/rev notch + low-pass at each loop crossover, and
    the margin change when the filters are removed."""
    nn, nd = notch_tf()
    ln, ld = lpf_tf()
    out = {}

    def filt_phase(w):
        s = 1j * w
        h = np.polyval(nn, s) / np.polyval(nd, s) * np.polyval(ln, s) / np.polyval(ld, s)
        return float(np.degrees(np.angle(h))), float(20 * np.log10(abs(h)))

    for key in ["hover"]:
        c = load_case(key)
        for ch in ["A", "B", "P"]:
            with_f = margins(W, broken_loop(c, gains[key], "ACAH", ch, W))
            no_f = margins(W, broken_loop(c, gains[key], "ACAH", ch, W, filters=False))
            ph, _ = filt_phase(with_f["wc"])
            out[f"{key}_{CH_NAME[ch]}"] = {
                "wc": with_f["wc"], "filter_phase_at_wc_deg": ph,
                "pm_with_filters_deg": with_f["pm_deg"], "pm_without_filters_deg": no_f["pm_deg"],
                "gm_with_filters_db": with_f["gm_db"], "gm_without_filters_db": no_f["gm_db"],
            }
    w2rev = 2 * np.pi * P.VIB_FREQ_HZ
    _, mag2 = filt_phase(w2rev)
    notch_only = float(20 * np.log10(abs(np.polyval(nn, 1j * w2rev) / np.polyval(nd, 1j * w2rev))))
    # attenuation reported as a positive number of dB
    out["filter_attenuation_2rev_db"] = -mag2          # notch + 20 Hz low-pass
    out["notch_only_attenuation_2rev_db"] = -notch_only
    out["vib_freq_hz"] = P.VIB_FREQ_HZ
    return out


# ---------------------------------------------------------------------------
def bandwidth_phase_delay(w: np.ndarray, H: np.ndarray) -> dict:
    """ADS-33E-PRF-style bandwidth and phase delay from an attitude response.

    w180: phase = -180 deg; wBW_phase: phase = -135 deg; wBW_gain: gain is
    6 dB above the gain at w180; tau_p = -(phase(2 w180) + 180) / (57.3 * 2 w180).

    Note: for attitude-command response types ADS-33E-PRF defines the
    bandwidth as the phase bandwidth (wBW_phase).  `wBW` reported here is the
    lesser of the gain and phase bandwidths, a conservative choice (it is the
    rule ADS-33E applies to rate-response types); both values are returned
    and reported."""
    ph = unwrap_deg(H)
    ph = ph - 360.0 * np.round(ph[0] / 360.0)
    mag = 20 * np.log10(np.abs(H))
    lw = np.log(w)

    def cross(y, level):
        idx = np.where((y[:-1] > level) & (y[1:] <= level))[0]
        if not len(idx):
            return None
        i = idx[0]
        f = (level - y[i]) / (y[i + 1] - y[i])
        return float(np.exp(lw[i] + f * (lw[i + 1] - lw[i])))

    w180 = cross(ph, -180.0)
    w135 = cross(ph, -135.0)
    res = {"w180": w180, "wBW_phase": w135, "wBW_gain": None, "wBW": None, "tau_p": None}
    if w180 is None:
        return res
    g180 = np.interp(np.log(w180), lw, mag)
    wg = None
    # gain bandwidth: highest frequency below w180 where gain >= g180 + 6 dB
    below = np.where((w < w180) & (mag >= g180 + 6.0))[0]
    if len(below):
        i = below[-1]
        if i + 1 < len(w):
            f = (g180 + 6.0 - mag[i]) / (mag[i + 1] - mag[i])
            wg = float(np.exp(lw[i] + f * (lw[i + 1] - lw[i])))
    res["wBW_gain"] = wg
    cands = [v for v in (w135, wg) if v is not None]
    res["wBW"] = min(cands) if cands else None
    w2 = 2 * w180
    if w2 <= w[-1]:
        ph2 = float(np.interp(np.log(w2), lw, ph))
        res["tau_p"] = -(ph2 + 180.0) / (57.3 * w2)
    return res


def hq_metrics(gains: dict) -> dict:
    out = {}
    for key in ["hover", "fwd60"]:
        c = load_case(key)
        for ax, stick, att in [("roll", "stick_A", "phi"), ("pitch", "stick_B", "theta")]:
            s = build(c, gains[key], "ACAH", inputs=[stick], outputs=[att])
            H = s.freqresp(W, stick, att)
            if ax == "pitch":
                H = -H              # forward stick commands nose down
            out[f"{key}_{ax}"] = bandwidth_phase_delay(W, H)
            out[f"{key}_{ax}"].update(drb(c, gains[key], att))
    return out


def drb(case, g, att: str) -> dict:
    """Disturbance rejection bandwidth (|S| = -3 dB) and peak (max |S|) for an
    output disturbance on the attitude (and its rate) in ACAH."""
    rate = {"phi": "p", "theta": "q"}[att]
    blocks_sys = build(case, g, "ACAH", dist=(att, rate), inputs=[f"{att}_d", f"{rate}_d"],
                       outputs=[f"{att}_tot"])
    # d_att = 1000/(s+1000) w, d_rate = 1000 s/(s+1000) w
    gen = SS([[-1000.0]], [[1000.0]], [[1.0], [-1000.0]], [[0.0], [1000.0]], ["w"], [f"{att}_d", f"{rate}_d"])
    tot = connect([gen, blocks_sys], ["w"], [f"{att}_tot"])
    S = tot.freqresp(W, "w", f"{att}_tot")
    mag = 20 * np.log10(np.abs(S))
    idx = np.where((mag[:-1] < -3.0) & (mag[1:] >= -3.0))[0]
    drb_w = None
    if len(idx):
        i = idx[0]
        f = (-3.0 - mag[i]) / (mag[i + 1] - mag[i])
        drb_w = float(np.exp(np.log(W[i]) + f * (np.log(W[i + 1]) - np.log(W[i]))))
    return {"DRB": drb_w, "DRP_db": float(mag.max())}


def closed_loop_poles(gains: dict) -> dict:
    out = {}
    for key, modes in MODES.items():
        c = load_case(key)
        for mode in modes:
            s = build(c, gains[key], mode, outputs=["phi"])
            ev = s.poles()
            nz = ev[np.abs(ev) > 1e-6]
            out[f"{key}_{mode}"] = {"max_real_part": float(ev.real.max()),
                                    "max_real_part_excluding_free_integrators": float(nz.real.max()),
                                    "n_states": int(len(ev))}
    return out
