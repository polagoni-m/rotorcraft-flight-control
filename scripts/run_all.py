"""Full pipeline: gain design -> linear analyses -> sweep identification ->
scripted FCS-lab maneuvers -> plots, animation and results/*.json.

Run from the repository root after `make lib`:
    python3 scripts/run_all.py            (about 3-4 minutes)
"""
from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from rfc import analysis, design, scenarios as S  # noqa: E402
from rfc import params as P  # noqa: E402
from rfc.lti import margins, unwrap_deg  # noqa: E402
from rfc.loops import build, broken_loop, plant_block  # noqa: E402
from rfc.sim import run  # noqa: E402
from rfc.sysid import frf, compare  # noqa: E402
from rfc.vehicle import load_case, published_poles, Helicopter  # noqa: E402

RES = ROOT / "results"
PLOTS = RES / "plots"
DEG = 180 / np.pi


def dump(name, obj):
    with open(RES / name, "w", encoding="utf-8") as f:
        json.dump(obj, f, indent=2, default=lambda o: o.item() if hasattr(o, "item") else str(o))
        f.write("\n")


def r(x, n=2):
    return None if x is None else round(float(x), n)


# ------------------------------------------------------------------ plots
def plot_eigs(vc):
    fig, axs = plt.subplots(1, 2, figsize=(10, 4))
    for ax, key in zip(axs, ["hover", "fwd60"]):
        c = load_case(key)
        A, _, _ = Helicopter(c).linearize()
        idx = [0, 2, 4, 7, 1, 3, 6, 5, 8]
        ev = np.linalg.eigvals(A[np.ix_(idx, idx)])
        pub = published_poles(c)
        ax.plot(pub.real, pub.imag, "o", mfc="none", ms=11, label="NASA CR-3144 denominator")
        ax.plot(ev.real, ev.imag, "x", ms=8, label="this model (linearised)")
        ax.axvline(0, color="k", lw=0.5)
        ax.set_title(f"{c.label.split(',')[0]} ({'hover' if key == 'hover' else '60 kt'}), bare airframe")
        ax.set_xlabel("real (1/s)"); ax.set_ylabel("imag (rad/s)"); ax.grid(alpha=0.3)
    axs[0].legend(fontsize=8)
    fig.tight_layout(); fig.savefig(PLOTS / "eigenvalues_vs_published.png", dpi=110); plt.close(fig)


def bode_compare(fname, title, w_an, H_an, idres, extra=None):
    fig, axs = plt.subplots(3, 1, figsize=(7, 8), sharex=True)
    axs[0].semilogx(w_an, 20 * np.log10(np.abs(H_an)), label="analytic model")
    m = idres["coh"] > 0.6
    axs[0].semilogx(idres["w"][m], 20 * np.log10(np.abs(idres["H"][m])), ".", ms=4, label="sweep identification")
    ph_an = unwrap_deg(H_an)
    axs[1].semilogx(w_an, ph_an)
    ph_id = np.degrees(np.angle(idres["H"][m] * np.exp(-1j * np.radians(np.interp(idres["w"][m], w_an, ph_an)))))
    axs[1].semilogx(idres["w"][m], np.interp(idres["w"][m], w_an, ph_an) + ph_id, ".", ms=4)
    axs[2].semilogx(idres["w"], idres["coh"], ".", ms=4, color="C2")
    axs[2].axhline(0.6, color="k", lw=0.5, ls="--")
    if extra:
        extra(axs)
    axs[0].set_ylabel("magnitude (dB)"); axs[1].set_ylabel("phase (deg)"); axs[2].set_ylabel("coherence")
    axs[2].set_xlabel("frequency (rad/s)"); axs[0].set_title(title); axs[0].legend(fontsize=8)
    for a in axs:
        a.grid(alpha=0.3, which="both")
    fig.tight_layout(); fig.savefig(PLOTS / fname, dpi=110); plt.close(fig)


def plot_traces(L, fname, title, marks=(), extra_lanes=None):
    t = L["t"]; x = L["x"]
    fig, axs = plt.subplots(4, 1, figsize=(8, 9), sharex=True)
    axs[0].plot(t, x[:, 6] * DEG, label="phi"); axs[0].plot(t, x[:, 7] * DEG, label="theta")
    axs[0].set_ylabel("attitude (deg)"); axs[0].legend(fontsize=8)
    axs[1].plot(t, x[:, 3] * DEG, label="p true")
    if extra_lanes is not None:
        axs[1].plot(t, L["voted_rate"][:, 0] * DEG, lw=0.8, label="p voted (FCS)")
    axs[1].set_ylabel("roll rate (deg/s)"); axs[1].legend(fontsize=8)
    axs[2].plot(t, x[:, 9] - x[0, 9], label="north"); axs[2].plot(t, x[:, 10] - x[0, 10], label="east")
    axs[2].plot(t, -(x[:, 11] - x[0, 11]), label="height")
    axs[2].set_ylabel("position change (m)"); axs[2].legend(fontsize=8)
    axs[3].step(t, L["mode"], where="post", label="mode (1 SAS 2 ACAH 3 HOVER 4 VEL)")
    axs[3].step(t, L["ahrs_lanes"], where="post", label="AHRS lanes in use")
    axs[3].step(t, L["eng"], where="post", label="engage state (3 engaged)", lw=0.8)
    axs[3].legend(fontsize=7); axs[3].set_xlabel("time (s)")
    for a in axs:
        a.grid(alpha=0.3)
        for m in marks:
            a.axvline(m, color="r", lw=0.8, ls="--")
    axs[0].set_title(title)
    fig.tight_layout(); fig.savefig(PLOTS / fname, dpi=110); plt.close(fig)


def plot_gust(Lh, La, fname):
    fig, ax = plt.subplots(figsize=(5.5, 5.5))
    for L, lab in [(La, "ACAH only (no position hold)"), (Lh, "HOVER hold")]:
        i = np.searchsorted(L["t"], 10.0)
        ax.plot(L["x"][i:, 10] - L["x"][0, 10], L["x"][i:, 9] - L["x"][0, 9], lw=0.8, label=lab)
    ax.set_xlabel("east (m)"); ax.set_ylabel("north (m)"); ax.axis("equal"); ax.grid(alpha=0.3)
    ax.set_title("Hover in moderate Dryden turbulence + 5 m/s wind, 80 s")
    ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(PLOTS / fname, dpi=110); plt.close(fig)


def plot_filter():
    from rfc.loops import notch_tf, lpf_tf
    w = np.logspace(-1, 3, 800)
    s = 1j * w
    nn, nd = notch_tf(); ln, ld = lpf_tf()
    H = np.polyval(nn, s) / np.polyval(nd, s) * np.polyval(ln, s) / np.polyval(ld, s)
    fig, axs = plt.subplots(2, 1, figsize=(7, 5), sharex=True)
    axs[0].semilogx(w, 20 * np.log10(np.abs(H))); axs[0].set_ylabel("dB")
    axs[1].semilogx(w, np.degrees(np.angle(H))); axs[1].set_ylabel("deg")
    for a in axs:
        a.axvline(2 * np.pi * P.VIB_FREQ_HZ, color="r", ls="--", lw=0.8)
        a.axvline(3.0, color="g", ls="--", lw=0.8)
        a.grid(alpha=0.3, which="both")
    axs[0].set_title("Rate-gyro filter: 2/rev notch (10.8 Hz) + 20 Hz low-pass; green: ~loop crossover")
    axs[1].set_xlabel("rad/s")
    fig.tight_layout(); fig.savefig(PLOTS / "gyro_filter.png", dpi=110); plt.close(fig)


def make_gif(L, path):
    from matplotlib.animation import FuncAnimation, PillowWriter
    t = L["t"]; x = L["x"]
    step = 5                                  # 20 fps from 100 Hz log
    idx = np.arange(0, len(t), step)
    fig = plt.figure(figsize=(8, 4.2))
    axh = fig.add_axes([0.03, 0.12, 0.42, 0.78])
    axr = fig.add_axes([0.55, 0.58, 0.42, 0.34])
    axp = fig.add_axes([0.55, 0.12, 0.42, 0.34])
    body = np.array([[-1.6, -0.5], [1.6, -0.5], [1.2, 0.6], [-1.2, 0.6], [-1.6, -0.5]])
    skid = np.array([[-1.8, -1.1], [1.8, -1.1]])
    rotor = np.array([[-7.3, 1.0], [7.3, 1.0]])
    mast = np.array([[0, 0.6], [0, 1.0]])
    axh.set_xlim(-12, 16); axh.set_ylim(-6, 8); axh.set_aspect("equal"); axh.axis("off")
    axh.axhline(-5.5, color="0.6", lw=2)
    lines = [axh.plot([], [], color="k", lw=2)[0] for _ in range(4)]
    txt = axh.text(-11.5, 7.0, "", fontsize=9, family="monospace", va="top")
    axr.plot(t, x[:, 3] * DEG, color="0.3", lw=1, label="true p")
    axr.plot(t, L["lane0_p"] * DEG, color="r", lw=0.6, label="lane 1 p (fails)")
    axr.plot(t, L["voted_rate"][:, 0] * DEG, color="C0", lw=1, label="voted p")
    axr.set_ylim(-15, 30); axr.set_ylabel("roll rate deg/s", fontsize=8); axr.legend(fontsize=6, loc="upper right")
    axp.plot(t, x[:, 10] - x[0, 10], color="C1"); axp.set_ylabel("east (m)", fontsize=8); axp.set_xlabel("time (s)", fontsize=8)
    for a in (axr, axp):
        a.tick_params(labelsize=7); a.grid(alpha=0.3)
    cur = [axr.axvline(0, color="k", lw=0.6), axp.axvline(0, color="k", lw=0.6)]
    modes = {1: "SAS", 2: "ACAH", 3: "HOVER HOLD", 4: "VEL HOLD", 0: "DIRECT"}

    def draw(k):
        i = idx[k]
        phi = x[i, 6]; y = x[i, 10] - x[0, 10]; h = -(x[i, 11] - x[0, 11])
        c, s = np.cos(phi), np.sin(phi)
        R = np.array([[c, -s], [s, c]])
        for ln, shp in zip(lines, [body, skid, rotor, mast]):
            p = shp @ R.T
            ln.set_data(p[:, 0] + y, p[:, 1] + h)
        st = L["axis"][i]
        txt.set_text(f"t = {t[i]:5.2f} s   rear view\nmode: {modes[int(L['mode'][i])]}\n"
                     f"AHRS lanes in use: {int(L['ahrs_lanes'][i])}\n"
                     f"lateral axis: {['HOLD', 'OVERRIDE', 'CAPTURE'][int(st[2])]}\n"
                     f"roll {phi * DEG:5.1f} deg")
        for cl in cur:
            cl.set_xdata([t[i], t[i]])
        return lines + [txt] + cur

    anim = FuncAnimation(fig, draw, frames=len(idx), blit=False)
    anim.save(path, writer=PillowWriter(fps=20))
    plt.close(fig)


# ------------------------------------------------------------------ main
def main():
    t0 = time.time()
    RES.mkdir(exist_ok=True); PLOTS.mkdir(exist_ok=True)
    print("[1/7] gain design"); gains = design.design(); design.write_outputs(gains)
    print("[2/7] vehicle checks"); vc = analysis.vehicle_check(); dump("vehicle_check.json", vc); plot_eigs(vc)
    print("[3/7] loop-break margins"); mt = analysis.margin_table(gains); dump("margins.json", mt)
    print("[4/7] handling-qualities metrics")
    hq = analysis.hq_metrics(gains)
    fc = analysis.filter_cost(gains)
    clp = analysis.closed_loop_poles(gains)
    dump("handling_qualities.json", {"metrics": hq, "filter_cost": fc, "closed_loop_poles": clp,
                                     "note": "computed on the linear model; not an approval finding"})
    plot_filter()

    print("[5/7] sweep identification")
    c = load_case("hover")
    g = gains["hover"]
    w_an = np.logspace(np.log10(0.3), np.log10(25), 400)
    sid = {}
    for ax, ch, att, rate in [("roll", "A", "phi", "p"), ("pitch", "B", "theta", "q")]:
        Lb = run(S.sweep(f"broken_{ch}"))
        u_tot = Lb["cmd"][:, "CBAP".index(ch)]
        u_fcs = Lb["fcs_u"][:, "CBAP".index(ch)]
        idr = frf(u_tot, u_fcs, P.FCS_DT)
        idr["H"] = -idr["H"]                        # L = -u_fcs / u_total
        L_an = broken_loop(c, g, "ACAH", ch, w_an)
        m_an = margins(w_an, L_an)
        cm = compare(idr["w"], idr["H"], idr["coh"], broken_loop(c, g, "ACAH", ch, idr["w"]))
        good = (idr["coh"] > 0.8) & np.isfinite(idr["H"]) & (idr["w"] <= 15.0)
        m_id = margins(idr["w"][good], idr["H"][good])
        bode_compare(f"broken_loop_{ax}_hover.png", f"Broken loop at {ax} actuator input, hover ACAH",
                     w_an, L_an, idr)
        # bare-airframe on-axis response from the same sweep
        dl = Lb["delta"][:, "CBAP".index(ch)]
        rt = Lb["x"][:, {"p": 3, "q": 4}[rate]]
        idb = frf(dl, rt, P.FCS_DT)
        cl = build(c, g, "ACAH", inject_ch=ch, inputs=[f"e_{ch}"], outputs=[rate, f"delta_{ch}"])
        Hcond_id_w = cl.freqresp(idb["w"], f"e_{ch}", rate) / cl.freqresp(idb["w"], f"e_{ch}", f"delta_{ch}")
        Hcond = cl.freqresp(w_an, f"e_{ch}", rate) / cl.freqresp(w_an, f"e_{ch}", f"delta_{ch}")
        cb = compare(idb["w"], idb["H"], idb["coh"], Hcond_id_w)
        bode_compare(f"bare_airframe_{rate}_d{ch}_hover.png",
                     f"Airframe {rate}/delta_{ch} from the closed-loop sweep, hover", w_an, Hcond, idb)
        # closed-loop attitude response (bandwidth / phase delay)
        Lc = run(S.sweep(f"stick_{ch}"))
        st = Lc["stick"][:, "CBAP".index(ch)]
        at = Lc["x"][:, {"phi": 6, "theta": 7}[att]]
        idc = frf(st, at, P.FCS_DT)
        if ax == "pitch":
            idc["H"] = -idc["H"]
        good = (idc["coh"] > 0.6) & np.isfinite(idc["H"])
        bw_id = analysis.bandwidth_phase_delay(idc["w"][good], idc["H"][good])
        s_an = build(c, g, "ACAH", inputs=[f"stick_{ch}"], outputs=[att])
        Hc = s_an.freqresp(w_an, f"stick_{ch}", att) * (-1 if ax == "pitch" else 1)
        cc = compare(idc["w"], idc["H"], idc["coh"], np.interp(idc["w"], w_an, Hc.real) + 1j * np.interp(idc["w"], w_an, Hc.imag))
        bode_compare(f"closed_loop_{att}_stick_hover.png", f"{att}/stick, hover ACAH (bandwidth / phase delay)", w_an, Hc, idc)
        sid[ax] = {
            "broken_loop": {"analytic": m_an, "identified": m_id, "fit": cm},
            "bare_airframe": {"fit": cb},
            "closed_loop": {"analytic": analysis.bandwidth_phase_delay(analysis.W, build(
                c, g, "ACAH", inputs=[f"stick_{ch}"], outputs=[att]).freqresp(analysis.W, f"stick_{ch}", att) * (-1 if ax == "pitch" else 1)),
                "identified": bw_id, "fit": cc},
        }
    dump("sysid.json", sid)

    print("[6/7] FCS-lab maneuvers")
    sc = {}
    L = run(S.acah_doublets("hover"))
    plot_traces(L, "acah_doublets_hover.png", "ACAH doublets and pedal step, hover", marks=(3, 10, 17))
    i = np.searchsorted(L["t"], 4.5)
    sc["acah_doublet_hover"] = {"phi_at_end_of_first_pulse_deg": float((L["x"][i - 1, 6] - L["x"][0, 6]) * DEG),
                                "phi_command_deg": float(3.0 * P.STICK_ATT_GAIN * DEG)}
    Lh = run(S.hover_gust("HOVER")); La = run(S.hover_gust("ACAH"))
    sc["gust_hover_hold"] = S.gust_metrics(Lh); sc["gust_acah_only"] = S.gust_metrics(La)
    plot_gust(Lh, La, "hover_gust_ground_track.png")
    sc["single_failures"] = S.run_failure_table()
    s2 = S.second_failure_downmode()
    L2 = run(s2)
    s2b = S.second_failure_downmode(); s2b.faults = s2b.faults[:1]
    B2 = run(s2b)
    sc["second_failure_downmode"] = {**S.second_failure_metrics(L2), **S.deviation(L2, B2, 20.0, window=5.0)}
    plot_traces(L2, "second_failure_downmode.png", "AHRS lane 1 roll-gyro hardover (10 s), lane 2 invalid (20 s)",
                marks=(10, 20), extra_lanes=True)
    s3 = S.duplex_miscompare(); L3 = run(s3)
    s3b = S.duplex_miscompare(); s3b.faults = s3b.faults[:1]; B3 = run(s3b)
    sc["duplex_miscompare"] = {**S.duplex_metrics(L3), **S.deviation(L3, B3, 20.0, window=3.0)}
    plot_traces(L3, "duplex_miscompare.png", "Second AHRS fault as slow roll-attitude drift: duplex miscompare",
                marks=(10, 20))
    Ln = run(S.nav_loss())
    sb = S.nav_loss(); sb.faults = []; Bn = run(sb)
    i15 = np.searchsorted(Ln["t"], 15.0)
    sc["nav_loss"] = {"modes_after": sorted(set(int(m) for m in Ln["mode"][i15:])),
                      **S.deviation(Ln, Bn, 15.0, window=3.0)}
    Lt = run(S.mode_transitions())
    sc["mode_transitions"] = S.transitions_metrics(Lt)
    plot_traces(Lt, "mode_transitions.png", "Engage SAS -> ACAH -> HOVER, TRC sidestep, climb, turn, disengage",
                marks=(1, 5, 10, 15, 20, 30, 33, 40, 43, 50, 52))
    Lv = run(S.vel_hold_fwd60())
    sc["vel_hold_fwd60"] = S.vel_metrics(Lv)
    plot_traces(Lv, "vel_hold_fwd60.png", "60 kt velocity hold in moderate turbulence, aft-stick override 30-34 s",
                marks=(30, 34))
    dump("scenarios.json", sc)

    print("[7/7] animation")
    sd = S.demo_failure()
    Ld = run(sd)
    Ld["lane0_p"] = Ld["ahrs_raw"][:, 0, 0]        # lane 1 roll rate as received by the FCS
    make_gif(Ld, RES / "demo_sensor_failure.gif")
    sd_b = S.demo_failure(); sd_b.faults = []; Bd = run(sd_b)
    sc_demo = S.deviation(Ld, Bd, 5.0, window=13.0)

    # ------------------------------------------------------------- headline
    rows = mt["rows"]
    hl = {
        "eig_max_pole_error": max(vc["hover"]["max_pole_error"], vc["fwd60"]["max_pole_error"]),
        "trim_collective_diff_deg": vc["hover_trim_check"]["collective_diff_deg"],
        "min_pm_deg": mt["min_pm_deg"], "min_gm_db": mt["min_gm_db"],
        "roll_wc_hover": next(x["wc"] for x in rows if x["case"] == "hover" and x["mode"] == "ACAH" and x["channel"] == "lateral"),
        "roll_pm_hover": next(x["pm_deg"] for x in rows if x["case"] == "hover" and x["mode"] == "ACAH" and x["channel"] == "lateral"),
        "roll_gm_hover": next(x["gm_db"] for x in rows if x["case"] == "hover" and x["mode"] == "ACAH" and x["channel"] == "lateral"),
        "roll_bw_hover": hq["hover_roll"]["wBW"], "roll_taup_hover": hq["hover_roll"]["tau_p"],
        "pitch_bw_hover": hq["hover_pitch"]["wBW"], "pitch_taup_hover": hq["hover_pitch"]["tau_p"],
        "roll_bw_phase_hover": hq["hover_roll"]["wBW_phase"], "pitch_bw_phase_hover": hq["hover_pitch"]["wBW_phase"],
        "roll_bw_phase_fwd60": hq["fwd60_roll"]["wBW_phase"], "pitch_bw_phase_fwd60": hq["fwd60_pitch"]["wBW_phase"],
        "roll_bw_fwd60": hq["fwd60_roll"]["wBW"], "roll_taup_fwd60": hq["fwd60_roll"]["tau_p"],
        "pitch_bw_fwd60": hq["fwd60_pitch"]["wBW"], "pitch_taup_fwd60": hq["fwd60_pitch"]["tau_p"],
        "roll_drb_hover": hq["hover_roll"]["DRB"], "roll_drp_hover": hq["hover_roll"]["DRP_db"],
        "notch_phase_cost_roll_deg": fc["hover_lateral"]["filter_phase_at_wc_deg"],
        "notch_pm_cost_roll_deg": fc["hover_lateral"]["pm_without_filters_deg"] - fc["hover_lateral"]["pm_with_filters_deg"],
        "filter_attenuation_2rev_db": fc["filter_attenuation_2rev_db"],
        "notch_only_attenuation_2rev_db": fc["notch_only_attenuation_2rev_db"],
        "id_roll_wc": sid["roll"]["broken_loop"]["identified"]["wc"],
        "id_roll_pm": sid["roll"]["broken_loop"]["identified"]["pm_deg"],
        "id_roll_mag_err_db": sid["roll"]["broken_loop"]["fit"]["rms_mag_err_db"],
        "id_roll_phase_err_deg": sid["roll"]["broken_loop"]["fit"]["rms_phase_err_deg"],
        "id_pitch_pm": sid["pitch"]["broken_loop"]["identified"]["pm_deg"],
        "id_roll_bw": sid["roll"]["closed_loop"]["identified"]["wBW"],
        "id_roll_taup": sid["roll"]["closed_loop"]["identified"]["tau_p"],
        "fail_single_max_dphi_deg": max(v["peak_dphi_deg"] for v in sc["single_failures"].values()),
        "fail_single_max_dtheta_deg": max(v["peak_dtheta_deg"] for v in sc["single_failures"].values()),
        "fail_hardover_isolation_s": sc["single_failures"]["gyro_p_hardover"]["excluded_after_s"],
        "fail_second_dphi_deg": sc["second_failure_downmode"]["peak_dphi_deg"],
        "fail_duplex_disengage_s": sc["duplex_miscompare"]["disengage_after_s"],
        "fail_duplex_dphi_deg": sc["duplex_miscompare"]["peak_dphi_deg"],
        "gust_pos_rms_m": sc["gust_hover_hold"]["pos_err_rms_m"],
        "gust_pos_max_m": sc["gust_hover_hold"]["pos_err_max_m"],
        "gust_alt_max_m": sc["gust_hover_hold"]["alt_err_max_m"],
        "gust_acah_pos_max_m": sc["gust_acah_only"]["pos_err_max_m"],
        "demo_dphi_deg": sc_demo["peak_dphi_deg"],
        "transition_max_datt_0p5s_deg": max(sc["mode_transitions"][k]["peak_datt_first_0p5s_deg"]
                                            for k in ("engage_SAS", "SAS_to_ACAH", "ACAH_to_HOVER")),
        "transition_max_cmd_step_cm": max(sc["mode_transitions"][k]["cmd_step_at_switch_cm"]
                                          for k in ("engage_SAS", "SAS_to_ACAH", "ACAH_to_HOVER")),
        "id_pitch_bw": sid["pitch"]["closed_loop"]["identified"]["wBW"],
        "id_pitch_taup": sid["pitch"]["closed_loop"]["identified"]["tau_p"],
    }
    dump("headline.json", hl)
    print(f"done in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
