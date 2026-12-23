"""Control-law gain design.

Each loop has one bandwidth parameter.  For the attitude axes the rate-loop
crossover is set by Kr (the inverse removes the bare-airframe damping), the
attitude loop is placed at wa = Kr / (2 * 0.8) and the integrator at wa / 6.
A grid search picks, per axis, the largest bandwidth whose broken-loop margins
at the actuator input meet the design targets at both flight conditions with
the other loops closed.  The result is written to results/design_gains.json
and to the generated C header fcs/include/fcs_gains.h.
"""
from __future__ import annotations

import copy
import json
from pathlib import Path

import numpy as np

from . import params as P
from .lti import logspace, margins
from .loops import broken_loop
from .vehicle import load_case, ROOT

CASES = ["hover", "fwd60"]
PM_TARGET = 50.0     # deg, design target (requirement SYS-005 is 45 deg)
GM_TARGET = 8.0      # dB,  design target (requirement SYS-005 is 6 dB)
W = logspace(0.05, 100.0, 900)

CMD_MODEL = {"roll": (3.5, 0.8), "pitch": (3.0, 0.8), "yaw": (2.0, 0.9)}


def axis_from_bw(wc: float, wm: float, zm: float, Lr: float, Ld: float) -> dict:
    za = 0.8
    wa = wc / (2 * za)
    Ka = wa * wa
    return {"wm": wm, "zm": zm, "Kr": wc, "Ka": Ka, "KI": Ka * wa / 6.0, "Lr": Lr, "Ld": Ld, "wc_design": wc}


def heave_from_bw(wh: float, Zw: float, Zd: float) -> dict:
    return {"Khd": wh, "KI": wh * wh / 6.0, "Kh": wh / 4.0, "Zw": Zw, "Zd": Zd, "wc_design": wh}


def vel_from_bw(wv: float) -> dict:
    return {"Kv": wv, "KI": wv * wv / 6.0, "Kx": wv / 3.0, "wc_design": wv}


def initial_gains(case) -> dict:
    d = case.derivative
    g = {
        "roll": axis_from_bw(3.0, *CMD_MODEL["roll"], d("Lp"), d("L_dA")),
        "pitch": axis_from_bw(2.5, *CMD_MODEL["pitch"], d("Mq"), d("M_dB")),
        "yaw": axis_from_bw(2.0, *CMD_MODEL["yaw"], d("Nr"), d("N_dP")),
        "heave": heave_from_bw(1.0, d("Zw"), d("Z_dC")),
        "vel": vel_from_bw(0.5),
        "sas": {"Kp": 2.0, "Kq": 1.5, "Kr": 1.5},
    }
    return g


def loop_margins(case, g, mode, ch):
    return margins(W, broken_loop(case, g, mode, ch, W))


def ok(m):
    return (m["pm_deg"] is not None and m["pm_deg"] >= PM_TARGET and
            (m["gm_db"] is None or m["gm_db"] >= GM_TARGET))


def design(verbose: bool = False) -> dict:
    cases = {k: load_case(k) for k in CASES}
    gains = {k: initial_gains(c) for k, c in cases.items()}
    axes = [("roll", "A", np.arange(2.0, 8.01, 0.25)),
            ("pitch", "B", np.arange(1.5, 7.01, 0.25)),
            ("yaw", "P", np.arange(1.0, 6.01, 0.25))]
    for _ in range(2):
        for ax, ch, grid in axes:
            best = grid[0]
            for wc in grid:
                good = True
                for k, c in cases.items():
                    g = copy.deepcopy(gains[k])
                    wm, zm = CMD_MODEL[ax]
                    g[ax] = axis_from_bw(wc, wm, zm, g[ax]["Lr"], g[ax]["Ld"])
                    if not ok(loop_margins(c, g, "ACAH", ch)):
                        good = False
                        break
                if good:
                    best = wc
            for k in cases:
                wm, zm = CMD_MODEL[ax]
                gains[k][ax] = axis_from_bw(best, wm, zm, gains[k][ax]["Lr"], gains[k][ax]["Ld"])
            if verbose:
                print(ax, "wc =", best)
    # heave (altitude hold) and outer velocity loop
    hold_mode = {"hover": "HOVER", "fwd60": "VEL"}
    for wh in np.arange(2.5, 0.49, -0.1):
        if all(ok(loop_margins(c, _with(gains[k], "heave", heave_from_bw(wh, gains[k]["heave"]["Zw"], gains[k]["heave"]["Zd"])),
                               hold_mode[k], "C")) for k, c in cases.items()):
            break
    for k in cases:
        gains[k]["heave"] = heave_from_bw(wh, gains[k]["heave"]["Zw"], gains[k]["heave"]["Zd"])
    if verbose:
        print("heave wc =", wh)
    for wv in np.arange(1.5, 0.19, -0.05):
        good = True
        for k, c in cases.items():
            g = _with(gains[k], "vel", vel_from_bw(wv))
            for ch in "CBAP":
                if not ok(loop_margins(c, g, hold_mode[k], ch)):
                    good = False
                    break
            if not good:
                break
        if good:
            break
    for k in cases:
        gains[k]["vel"] = vel_from_bw(wv)
    if verbose:
        print("vel wv =", wv)
    return gains


def _with(g, key, val):
    h = copy.deepcopy(g)
    h[key] = val
    return h


# ---------------------------------------------------------------------------
HEADER_FIELDS = [
    ("roll", ["wm", "zm", "Kr", "Ka", "KI", "Lr", "Ld"]),
    ("pitch", ["wm", "zm", "Kr", "Ka", "KI", "Lr", "Ld"]),
    ("yaw", ["wm", "zm", "Kr", "Ka", "KI", "Lr", "Ld"]),
    ("heave", ["Khd", "KI", "Kh", "Zw", "Zd"]),
    ("vel", ["Kv", "KI", "Kx"]),
    ("sas", ["Kp", "Kq", "Kr"]),
]


def cf(v: float) -> str:
    """C float literal."""
    t = f"{v:.7g}"
    if "." not in t and "e" not in t:
        t += ".0"
    return t + "f"


def write_outputs(gains: dict, root: Path = ROOT) -> None:
    (root / "results").mkdir(exist_ok=True)
    with open(root / "results" / "design_gains.json", "w", encoding="utf-8") as f:
        json.dump(gains, f, indent=2, sort_keys=True)
    lines = [
        "/* fcs_gains.h - GENERATED by rfc/design.py (python -m rfc.design). Do not edit. */",
        "/* Two gain sets: index 0 = hover (NASA CR-3144 case 122), 1 = 60 kt (case 126). */",
        "#ifndef FCS_GAINS_H",
        "#define FCS_GAINS_H",
        "",
        "#define FCS_SCHED_IAS_LO_MPS (7.7f)   /* 15 kt: below this, hover set */",
        "#define FCS_SCHED_IAS_HI_MPS (23.1f)  /* 45 kt: above this, 60 kt set */",
        "",
    ]
    for grp, fields in HEADER_FIELDS:
        for fld in fields:
            v0 = gains["hover"][grp][fld]
            v1 = gains["fwd60"][grp][fld]
            name = f"FCS_G_{grp.upper()}_{fld.upper()}"
            lines.append(f"#define {name} {{ {cf(v0)}, {cf(v1)} }}")
    lines += [
        "",
        f"#define FCS_NOTCH_HZ ({cf(P.NOTCH_HZ)})",
        f"#define FCS_NOTCH_ZETA_NUM ({cf(P.NOTCH_ZETA_NUM)})",
        f"#define FCS_NOTCH_ZETA_DEN ({cf(P.NOTCH_ZETA_DEN)})",
        f"#define FCS_GYRO_LPF_HZ ({cf(P.GYRO_LPF_HZ)})",
        f"#define FCS_RATE_MISCOMPARE ({cf(P.RATE_MISCOMPARE)})",
        f"#define FCS_ATT_MISCOMPARE ({cf(P.ATT_MISCOMPARE)})",
        f"#define FCS_IAS_MISCOMPARE ({cf(P.IAS_MISCOMPARE)})",
        f"#define FCS_ALT_MISCOMPARE ({cf(P.ALT_MISCOMPARE)})",
        f"#define FCS_HDOT_MISCOMPARE ({cf(P.HDOT_MISCOMPARE)})",
        f"#define FCS_PERSIST_FRAMES ({P.PERSIST_FRAMES}u)",
        f"#define FCS_DETENT_CM ({cf(P.DETENT_CM)})",
        f"#define FCS_STICK_ATT_GAIN ({cf(P.STICK_ATT_GAIN)})",
        f"#define FCS_PEDAL_RATE_GAIN ({cf(P.PEDAL_RATE_GAIN)})",
        f"#define FCS_COLL_HDOT_GAIN ({cf(P.COLL_HDOT_GAIN)})",
        f"#define FCS_STICK_TRC_GAIN ({cf(P.STICK_TRC_GAIN)})",
        "",
        "#endif /* FCS_GAINS_H */",
        "",
    ]
    (root / "fcs" / "include").mkdir(parents=True, exist_ok=True)
    with open(root / "fcs" / "include" / "fcs_gains.h", "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))


def main():
    g = design(verbose=True)
    write_outputs(g)
    print("wrote results/design_gains.json and fcs/include/fcs_gains.h")


if __name__ == "__main__":
    main()
