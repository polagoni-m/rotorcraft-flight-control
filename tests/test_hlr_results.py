"""High-level requirement tests on the FCS-lab maneuvers and the linear
analyses (results/*.json from scripts/run_all.py).

The maneuvers run the compiled C FCS in closed loop with the nonlinear 6-DOF
model, actuators, rotor delay, sensor noise/bias/delay and Dryden turbulence.
Thresholds are the system-requirement targets (docs/lifecycle/SYS_requirements.md).
"""
from __future__ import annotations

import pytest


# @verifies HLR-018 @kind normal
def test_stability_margins(res):
    rows = [r for r in res["margins"]["rows"] if r["mode"] in ("ACAH", "HOVER", "VEL")]
    assert {r["case"] for r in rows} == {"hover", "fwd60"}
    assert {r["mode"] for r in rows} == {"ACAH", "HOVER", "VEL"}
    for r in rows:
        assert r["gm_db"] >= 6.0, r
        assert r["pm_deg"] >= 45.0, r
    # analytic margin confirmed by the broken-loop sweep identification
    for ax in ("roll", "pitch"):
        bl = res["sysid"][ax]["broken_loop"]
        assert bl["identified"]["pm_deg"] >= 45.0
        assert abs(bl["identified"]["pm_deg"] - bl["analytic"]["pm_deg"]) < 3.0
        assert abs(bl["identified"]["wc"] / bl["analytic"]["wc"] - 1.0) < 0.05


# @verifies HLR-019 @kind normal
def test_bandwidth_phase_delay(res):
    hq = res["handling_qualities"]["metrics"]
    for key in ("hover_roll", "hover_pitch", "fwd60_roll", "fwd60_pitch"):
        assert hq[key]["wBW"] >= 2.0, key
        assert hq[key]["tau_p"] <= 0.15, key
    for ax in ("roll", "pitch"):
        cl = res["sysid"][ax]["closed_loop"]
        assert cl["identified"]["wBW"] >= 2.0 and cl["identified"]["tau_p"] <= 0.15
        assert abs(cl["identified"]["wBW"] / cl["analytic"]["wBW"] - 1.0) < 0.10


# @verifies HLR-014, HLR-018 @kind normal
def test_filter_attenuation_and_phase_cost(res):
    fc = res["handling_qualities"]["filter_cost"]
    assert fc["filter_attenuation_2rev_db"] >= 15.0
    for k, v in fc.items():
        if isinstance(v, dict):
            assert v["pm_with_filters_deg"] >= 45.0, k


# @verifies HLR-020, HLR-005, HLR-006 @kind robustness
def test_single_failure_transients(res):
    sf = res["scenarios"]["single_failures"]
    assert len(sf) == 6
    for kind, r in sf.items():
        assert r["mode_retained"], kind
        assert r["lanes_end"] == 2, kind
        assert r["excluded_after_s"] is not None, kind
        assert max(r["peak_dphi_deg"], r["peak_dtheta_deg"]) <= 1.0, kind


# @verifies HLR-020, HLR-003, HLR-006 @kind robustness
def test_second_failure_and_duplex(res):
    s2 = res["scenarios"]["second_failure_downmode"]
    assert s2["mode_end"] == 1                       # SAS
    assert s2["downmode_after_s"] <= 1.5
    du = res["scenarios"]["duplex_miscompare"]
    assert du["auto_disengage"] and du["disengage_after_s"] <= 1.5


# @verifies HLR-003 @kind robustness
def test_nav_loss_downmode(res):
    assert res["scenarios"]["nav_loss"]["modes_after"] == [2]   # ACAH only


# @verifies HLR-016 @kind normal
def test_mode_transition_transients(res):
    mt = res["scenarios"]["mode_transitions"]
    for k in ("engage_SAS", "SAS_to_ACAH", "ACAH_to_HOVER"):
        assert mt[k]["peak_datt_first_0p5s_deg"] <= 1.0, k
        # the fader keeps the actuator command continuous in the switch frame
        assert mt[k]["cmd_step_at_switch_cm"] <= 1e-3, k
    for k in ("engage_SAS", "SAS_to_ACAH"):
        assert max(mt[k]["peak_dphi_deg"], mt[k]["peak_dtheta_deg"]) <= 1.0, k


# @verifies HLR-004, HLR-011 @kind normal
def test_trc_sidestep_and_capture(res):
    mt = res["scenarios"]["mode_transitions"]
    assert mt["trc_sidestep_m"] > 5.0               # 4 cm x 0.4 m/s/cm for 5 s
    assert mt["trc_capture_time_s"] <= 5.0
    assert mt["trc_drift_after_capture_m"] <= 1.0


# @verifies HLR-010, HLR-004 @kind normal
def test_altitude_hold_and_climb(res):
    mt = res["scenarios"]["mode_transitions"]
    assert mt["alt_change_override_m"] == pytest.approx(3.0, abs=0.5)   # 2 cm x 0.5 m/s/cm x 3 s
    assert mt["alt_capture_drift_m"] <= 0.5


# @verifies HLR-009 @kind normal
def test_heading_turn_and_hold(res):
    mt = res["scenarios"]["mode_transitions"]
    assert mt["heading_change_deg"] == pytest.approx(18.0, abs=1.5)    # 2 cm x 3 deg/s/cm x 3 s
    assert mt["heading_drift_after_release_deg"] <= 1.0


# @verifies HLR-012 @kind normal
def test_velocity_hold_60kt(res):
    v = res["scenarios"]["vel_hold_fwd60"]
    assert v["speed_err_rms_before_mps"] <= 0.5
    assert v["speed_std_after_mps"] <= 0.5
    assert v["speed_change_after_override_mps"] < -0.5   # aft stick slowed, new speed held


# @verifies HLR-011 @kind normal
def test_hover_hold_in_gusts(res):
    g = res["scenarios"]["gust_hover_hold"]
    assert g["pos_err_max_m"] <= 3.0
    assert g["alt_err_max_m"] <= 2.0
    assert min(g["gust_rms_mps"]) > 0.5               # turbulence was present


# @verifies HLR-008 @kind normal
def test_acah_doublet_response(res):
    d = res["scenarios"]["acah_doublet_hover"]
    assert d["phi_at_end_of_first_pulse_deg"] == pytest.approx(d["phi_command_deg"], rel=0.1)


# @verifies HLR-013 @kind normal
def test_scheduled_gains_at_both_conditions(res):
    g = res["handling_qualities"]["closed_loop_poles"]
    for case in ("hover", "fwd60"):
        for mode in ("ACAH", "HOVER", "VEL"):
            key = f"{case}_{mode}"
            if key in g:
                assert g[key]["max_real_part_excluding_free_integrators"] < 0.01, key
