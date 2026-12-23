"""High-level requirement tests on the compiled FCS (build/libfcs.so).

Software-in-the-loop: the C library is driven frame by frame through ctypes,
open loop (synthetic sensor data) or closed loop against the 6-DOF model.
Each test names the HLRs it verifies (read by scripts/trace.py).
"""
from __future__ import annotations

import re

import numpy as np
import pytest

from conftest import ROOT
from rfc.fcs_ctypes import FCS, MODE_ID, FcsIn, FcsOut, load
from rfc.sim import PilotCmd, Scenario, engaged_pilot, run

ENGAGED, STANDBY, DISENGAGED, BIT = 3, 2, 4, 1
W_DOWNMODE, W_BIT_FAIL, W_AUTO_DIS, W_SAT, W_AHRS_ISO = 0x20, 0x40, 0x80, 0x100, 0x01


@pytest.fixture(scope="module")
def lib():
    return load()


def nominal(f: FCS, mode="ACAH", ias=1.0):
    i = f.inp
    for k in range(3):
        for j in range(3):
            i.gyro[k][j] = 0.0
            i.att[k][j] = 0.0
        i.att[k][1] = 0.07
        i.ahrs_valid[k] = 1
        i.ias[k] = ias
        i.alt[k] = 30.0
        i.hdot[k] = 0.0
        i.adc_valid[k] = 1
    i.nav_valid = 1
    i.bit_ok = 1
    i.mode_req = MODE_ID[mode]
    for c in range(4):
        i.stick[c] = 0.0
    i.engage_req = i.disengage_req = i.reset_req = 0


def frames(f: FCS, n: int) -> FcsOut:
    o = None
    for _ in range(n):
        o = f.step()
    return o


def engage(f: FCS, mode="ACAH", ias=1.0) -> FcsOut:
    nominal(f, mode, ias)
    frames(f, 55)
    f.inp.engage_req = 1
    return frames(f, 1)


# @verifies HLR-001 @kind normal
def test_engage_disengage_cycle(lib):
    f = FCS(lib)
    nominal(f)
    o = frames(f, 1)
    assert o.eng_state == BIT
    o = frames(f, 55)
    assert o.eng_state == STANDBY
    f.inp.engage_req = 1
    o = frames(f, 1)
    assert o.eng_state == ENGAGED and o.mode == MODE_ID["ACAH"]
    f.inp.engage_req = 0
    f.inp.disengage_req = 1
    o = frames(f, 1)
    assert o.eng_state == DISENGAGED
    f.inp.disengage_req = 0
    f.inp.engage_req = 1
    o = frames(f, 5)
    assert o.eng_state == DISENGAGED, "disengagement is latched until reset"
    f.inp.engage_req = 0
    f.inp.reset_req = 1
    o = frames(f, 1)
    assert o.eng_state == STANDBY


# @verifies HLR-001 @kind robustness
def test_bit_failure_blocks_engagement(lib):
    f = FCS(lib)
    nominal(f)
    f.inp.bit_ok = 0
    f.inp.engage_req = 1
    o = frames(f, 200)
    assert o.eng_state == BIT and (o.warn & W_BIT_FAIL)
    # two AHRS lanes invalid at power-up also fails BIT
    g = FCS(lib)
    nominal(g)
    g.inp.ahrs_valid[0] = g.inp.ahrs_valid[1] = 0
    o = frames(g, 200)
    assert o.eng_state == BIT and (o.warn & W_BIT_FAIL)


# @verifies HLR-002 @kind normal
def test_mode_selection_by_request_edge(lib):
    f = FCS(lib)
    o = engage(f, "SAS")
    assert o.mode == MODE_ID["SAS"]
    f.inp.mode_req = MODE_ID["HOVER"]
    o = frames(f, 1)
    assert o.mode == MODE_ID["HOVER"]
    f.inp.mode_req = MODE_ID["ACAH"]
    o = frames(f, 1)
    assert o.mode == MODE_ID["ACAH"]


# @verifies HLR-002 @kind robustness
def test_unavailable_mode_is_refused(lib):
    f = FCS(lib)
    o = engage(f, "ACAH", ias=1.0)
    f.inp.mode_req = MODE_ID["VEL"]          # VEL needs > 40 kt
    o = frames(f, 3)
    assert o.mode == MODE_ID["ACAH"]
    g = FCS(lib)
    o = engage(g, "ACAH", ias=30.0)
    g.inp.mode_req = MODE_ID["HOVER"]        # HOVER needs < 20 kt
    o = frames(g, 3)
    assert o.mode == MODE_ID["ACAH"]
    g.inp.mode_req = 9                       # undefined mode id
    o = frames(g, 3)
    assert o.mode == MODE_ID["ACAH"] and o.eng_state == ENGAGED


# @verifies HLR-003 @kind normal
def test_downmode_chain(lib):
    f = FCS(lib)
    o = engage(f, "HOVER")
    assert o.mode == MODE_ID["HOVER"]
    f.inp.nav_valid = 0
    o = frames(f, 1)
    assert o.mode == MODE_ID["ACAH"] and (o.warn & W_DOWNMODE)
    f.inp.ahrs_valid[0] = 0
    f.inp.ahrs_valid[1] = 0
    o = frames(f, 1)
    assert o.mode == MODE_ID["SAS"]
    f.inp.ahrs_valid[2] = 0
    o = frames(f, 1)
    assert o.eng_state == DISENGAGED and (o.warn & W_AUTO_DIS)


# @verifies HLR-004, HLR-009 @kind normal
def test_pilot_override_of_heading_hold(lib):
    f = FCS(lib)
    engage(f, "ACAH")
    o = frames(f, 50)
    psi0 = o.att_cmd[2]
    f.inp.stick[3] = 2.0                     # pedal out of detent: 6 deg/s
    o = frames(f, 100)
    assert o.axis_state[3] == 1
    assert np.degrees(o.att_cmd[2] - psi0) == pytest.approx(6.0, abs=0.2)
    f.inp.stick[3] = 0.5                     # inside detent: hold
    o1 = frames(f, 1)
    o2 = frames(f, 100)
    assert o2.axis_state[3] == 0 and o2.att_cmd[2] == pytest.approx(o1.att_cmd[2], abs=1e-6)


# @verifies HLR-004, HLR-001, HLR-016 @kind normal
def test_pilot_disengage_same_frame(lib):
    f = FCS(lib)
    engage(f, "HOVER")
    f.inp.gyro[0][0] = f.inp.gyro[1][0] = f.inp.gyro[2][0] = 0.1
    frames(f, 30)
    stick = [1.0, -2.0, 3.0, -1.5]
    for c in range(4):
        f.inp.stick[c] = stick[c]
    f.inp.disengage_req = 1
    o = frames(f, 1)
    assert o.eng_state == DISENGAGED
    assert list(o.act_cmd) == pytest.approx(stick, abs=1e-6), "no fade on pilot disengage"


# @verifies HLR-005, HLR-006 @kind robustness
def test_lane_hardover_is_voted_out_and_isolated(lib):
    f = FCS(lib)
    engage(f, "ACAH")
    frames(f, 10)
    f.inp.gyro[1][0] = 0.5                   # lane 2 roll-gyro hardover
    o = frames(f, 1)
    assert o.voted_rate[0] == pytest.approx(0.0, abs=1e-6), "mid-value select ignores one bad lane"
    o = frames(f, 8)
    assert o.ahrs_lanes == 2 and (o.warn & W_AHRS_ISO) and o.mode == MODE_ID["ACAH"]
    f.inp.gyro[1][0] = 0.0                   # isolation is latched
    o = frames(f, 20)
    assert o.ahrs_lanes == 2


# @verifies HLR-005, HLR-006 @kind robustness
def test_non_finite_lane_and_heading_wrap(lib):
    f = FCS(lib)
    engage(f, "ACAH")
    f.inp.att[0][2] = np.pi - 0.01
    f.inp.att[1][2] = -np.pi + 0.01
    f.inp.att[2][2] = np.pi - 0.02
    o = frames(f, 1)
    assert abs(abs(o.voted_att[2]) - (np.pi - 0.01)) < 0.011, "heading vote across +/-pi"
    f.inp.gyro[2][1] = float("nan")
    o = frames(f, 9)
    assert np.isfinite(o.voted_rate[1]) and o.ahrs_lanes == 2
    assert all(np.isfinite(list(o.act_cmd)))


# @verifies HLR-007 @kind normal
def test_sas_adds_rate_damping(lib):
    """Closed loop, hover: roll-rate decay after a lateral pulse with SAS
    engaged against the same pulse with the FCS in standby (direct)."""
    def pulse(t):
        return (0.0, 0.0, 2.0 if 1.0 <= t < 1.5 else 0.0, 0.0)

    def pilot_sas(t):
        return PilotCmd(stick=pulse(t), engage=t >= 0.6, mode="SAS")

    def pilot_direct(t):
        return PilotCmd(stick=pulse(t), engage=False, mode="SAS")

    Ls = run(Scenario("sas", "hover", 3.5, pilot_sas, seed=1))
    Ld = run(Scenario("direct", "hover", 3.5, pilot_direct, seed=1))
    i = np.searchsorted(Ls["t"], 1.5)
    j = np.searchsorted(Ls["t"], 3.5) - 1
    assert int(Ls["mode"][i]) == MODE_ID["SAS"] and int(Ld["eng"][i]) == STANDBY
    peak_s = np.abs(Ls["x"][i:j, 3]).max()
    peak_d = np.abs(Ld["x"][i:j, 3]).max()
    assert peak_s < peak_d
    # roll rate remaining 1 s after the pulse, relative to its peak
    k = np.searchsorted(Ls["t"], 2.5)
    decay_s = abs(Ls["x"][k, 3]) / peak_s
    decay_d = abs(Ld["x"][k, 3]) / peak_d
    assert decay_s < 0.5 * decay_d
    # rate feedback opposes the rate (open loop)
    f = FCS(lib)
    engage(f, "SAS")
    for k in range(3):
        f.inp.gyro[k][0] = 0.2
    o = frames(f, 20)
    assert o.act_cmd[2] < -0.1


# @verifies HLR-008 @kind normal
def test_acah_attitude_command_and_hold(lib):
    """Closed loop, hover: 2 cm lateral stick commands 3 deg bank; after
    release the attitude returns to the held reference."""
    def stick(t):
        return (0.0, 0.0, 2.0 if 1.0 <= t < 4.0 else 0.0, 0.0)
    L = run(Scenario("acah", "hover", 8.0, engaged_pilot("ACAH", stick), seed=2))
    phi = np.degrees(L["x"][:, 6] - L["x"][0, 6])
    i3 = np.searchsorted(L["t"], 3.9)
    i8 = len(L["t"]) - 1
    assert phi[i3] == pytest.approx(3.0, abs=0.4)
    assert abs(phi[i8]) < 0.5


# @verifies HLR-013 @kind normal
def test_gain_schedule_follows_airspeed(lib):
    f = FCS(lib)
    for ias, s in [(1.0, 0.0), (15.4, 0.5), (40.0, 1.0)]:
        nominal(f, ias=ias)
        o = frames(f, 1)
        assert o.sched == pytest.approx(s, abs=0.01)
    f.inp.adc_valid[0] = f.inp.adc_valid[1] = f.inp.adc_valid[2] = 0
    o = frames(f, 20)
    assert o.sched == pytest.approx(1.0, abs=1e-6), "schedule held without air data"


# @verifies HLR-014 @kind normal
def test_rotor_vibration_attenuated_on_gyros(lib):
    """10.8 Hz (2/rev) and 0.5 Hz roll-rate signals through the SAS: ratio
    of command amplitudes shows the notch + low-pass attenuation."""
    def amp(hz):
        f = FCS(lib)
        engage(f, "SAS")
        out = []
        for n in range(400):
            v = 0.05 * np.sin(2 * np.pi * hz * n * 0.01)
            for k in range(3):
                f.inp.gyro[k][0] = v
            out.append(f.step().act_cmd[2])
        return np.ptp(out[200:]) / 2
    ratio_db = 20 * np.log10(amp(10.8) / amp(0.5))
    assert ratio_db < -15.0


# @verifies HLR-015 @kind robustness
def test_commands_bounded_and_integrators_do_not_wind_up(lib):
    f = FCS(lib)
    engage(f, "ACAH")
    for k in range(3):
        f.inp.att[k][0] = 0.6                # large sustained roll error
    o = frames(f, 500)
    assert abs(o.act_cmd[2]) == pytest.approx(16.5, abs=1e-4) and (o.warn & W_SAT)
    for k in range(3):
        f.inp.att[k][0] = 0.0
    frames(f, 1)
    o = frames(f, 40)
    # recovers from the limit within 0.4 s once the error is removed
    assert abs(o.act_cmd[2]) < 16.5


# @verifies HLR-017 @kind robustness
def test_deterministic_and_bounded(lib):
    rng = np.random.default_rng(0)
    a, b = FCS(lib), FCS(lib)
    nominal(a)
    nominal(b)
    outs = []
    for n in range(600):
        g = rng.normal(0, 0.05, (3, 3))
        st = rng.normal(0, 3, 4)
        for f in (a, b):
            for k in range(3):
                for j in range(3):
                    f.inp.gyro[k][j] = g[k][j]
            for c in range(4):
                f.inp.stick[c] = st[c]
            f.inp.engage_req = 1 if n > 60 else 0
            if n == 300:
                f.inp.stick[1] = float("inf")
                f.inp.stick[2] = float("nan")
        oa, ob = a.step(), b.step()
        assert bytes(oa) == bytes(ob)
        outs.append(list(oa.act_cmd))
    u = np.array(outs)
    assert np.all(np.isfinite(u))
    assert np.all(np.abs(u) <= np.array([13.6, 16.5, 16.5, 8.25]) + 1e-5)


# @verifies HLR-017 @kind normal
def test_no_dynamic_memory_or_recursion_in_sources():
    calls = {}
    for p in sorted((ROOT / "fcs" / "src").glob("*.c")):
        text = re.sub(r"/\*.*?\*/", "", p.read_text(encoding="utf-8"), flags=re.S)
        assert not re.search(r"\b(malloc|calloc|realloc|free|alloca)\s*\(", text), p.name
        for m in re.finditer(r"^[\w\s\*]*?\b(\w+)\s*\([^;{]*\)\s*\{(.*?)^\}", text, flags=re.S | re.M):
            calls[m.group(1)] = set(re.findall(r"\b(\w+)\s*\(", m.group(2)))
    # no direct or indirect recursion in the call graph
    assert len(calls) > 20
    for start in calls:
        stack, seen = list(calls[start]), set()
        while stack:
            c = stack.pop()
            assert c != start, f"recursion through {start}"
            if c in calls and c not in seen:
                seen.add(c)
                stack.extend(calls[c])


def test_ctypes_layout_matches_c(lib):
    import ctypes as ct
    assert lib.fcs_sizeof_in() == ct.sizeof(FcsIn)
    assert lib.fcs_sizeof_out() == ct.sizeof(FcsOut)
