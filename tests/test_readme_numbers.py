"""Every headline number in README.md is produced by code: this test formats
each value from results/*.json the way the README prints it and checks that
the README contains it (a value may differ by at most one unit in the last
printed digit, to absorb last-bit differences between numerical libraries)."""
from __future__ import annotations

import json
import re

import pytest

from conftest import ROOT

H = "headline"


def _get(name, path):
    d = json.loads((ROOT / "results" / f"{name}.json").read_text(encoding="utf-8"))
    for k in path:
        d = d[k]
    return d


# (results file, key path, decimals, unit text that follows the number in the README)
NUMBERS = [
    (H, ["min_pm_deg"], 1, " deg"),
    (H, ["min_gm_db"], 1, " dB"),
    (H, ["roll_wc_hover"], 2, " rad/s"),
    (H, ["roll_pm_hover"], 1, " deg"),
    (H, ["roll_gm_hover"], 1, " dB"),
    (H, ["id_roll_wc"], 2, " rad/s"),
    (H, ["id_roll_pm"], 1, " deg"),
    (H, ["id_pitch_pm"], 1, " deg"),
    (H, ["id_roll_mag_err_db"], 1, " dB"),
    (H, ["id_roll_phase_err_deg"], 1, " deg"),
    (H, ["roll_bw_hover"], 2, " rad/s"),
    (H, ["pitch_bw_hover"], 2, " rad/s"),
    (H, ["roll_bw_fwd60"], 2, " rad/s"),
    (H, ["pitch_bw_fwd60"], 2, " rad/s"),
    (H, ["roll_bw_phase_hover"], 2, " rad/s"),
    (H, ["pitch_bw_phase_hover"], 2, " rad/s"),
    (H, ["roll_bw_phase_fwd60"], 2, " rad/s"),
    (H, ["pitch_bw_phase_fwd60"], 2, " rad/s"),
    (H, ["roll_taup_hover"], 3, " s"),
    (H, ["pitch_taup_hover"], 3, " s"),
    (H, ["id_roll_bw"], 2, " rad/s"),
    (H, ["id_roll_taup"], 3, " s"),
    (H, ["roll_drb_hover"], 2, " rad/s"),
    (H, ["filter_attenuation_2rev_db"], 1, " dB"),
    (H, ["notch_only_attenuation_2rev_db"], 1, " dB"),
    (H, ["notch_pm_cost_roll_deg"], 1, " deg"),
    (H, ["fail_single_max_dphi_deg"], 2, " deg"),
    (H, ["fail_hardover_isolation_s"], 2, " s"),
    (H, ["fail_second_dphi_deg"], 2, " deg"),
    (H, ["fail_duplex_disengage_s"], 2, " s"),
    (H, ["fail_duplex_dphi_deg"], 2, " deg"),
    (H, ["gust_pos_rms_m"], 2, " m"),
    (H, ["gust_pos_max_m"], 2, " m"),
    (H, ["gust_alt_max_m"], 2, " m"),
    (H, ["transition_max_datt_0p5s_deg"], 2, " deg"),
    (H, ["eig_max_pole_error"], 4, " 1/s"),
    (H, ["trim_collective_diff_deg"], 2, " deg"),
    ("coverage", ["totals", "mcdc", "covered"], 0, "/"),
    ("coverage", ["totals", "lines", "covered"], 0, "/"),
    ("coverage", ["totals", "branches", "covered"], 0, "/"),
    ("trace", ["counts", "tests_total"], 0, " requirements-based tests"),
    ("trace", ["counts", "llr"], 0, " low-level"),
    ("trace", ["counts", "hlr"], 0, " high-level"),
]


@pytest.fixture(scope="module")
def readme():
    return (ROOT / "README.md").read_text(encoding="utf-8")


@pytest.mark.parametrize("name,path,dec,unit", NUMBERS, ids=lambda x: str(x))
def test_readme_number_matches_results(readme, name, path, dec, unit):
    v = float(_get(name, path))
    step = 10.0 ** (-dec)
    found = [float(m) for m in re.findall(r"(-?\d+(?:\.\d+)?)" + re.escape(unit), readme)]
    want = round(v, dec)
    assert any(abs(f - want) <= step * 1.01 and len(_dec(f_s)) == dec
               for f, f_s in zip(found, re.findall(r"(-?\d+(?:\.\d+)?)" + re.escape(unit), readme))), \
        f"{name}:{'.'.join(path)} = {want:.{dec}f}{unit} not in README"


def _dec(s: str) -> str:
    return s.split(".")[1] if "." in s else ""
