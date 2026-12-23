"""Checks of the vehicle model, the turbulence model and the identification
tools (model validation; not FCS requirements)."""
from __future__ import annotations

import numpy as np
import pytest

from rfc.lti import margins
from rfc.sysid import frf, log_chirp
from rfc.turbulence import Dryden, dryden_params
from rfc.vehicle import Helicopter, load_case, published_poles


@pytest.mark.parametrize("key", ["hover", "fwd60"])
def test_trim_is_an_equilibrium(key):
    c = load_case(key)
    h = Helicopter(c)
    xd = h.f(c.x0, np.zeros(4))
    assert np.abs(xd[:9]).max() < 1e-9


@pytest.mark.parametrize("key", ["hover", "fwd60"])
def test_linearised_poles_match_published_denominator(key):
    c = load_case(key)
    A, _, _ = Helicopter(c).linearize()
    idx = [0, 2, 4, 7, 1, 3, 6, 5, 8]
    ev = np.linalg.eigvals(A[np.ix_(idx, idx)])
    for p in published_poles(c):
        assert np.min(np.abs(ev - p)) < 0.01


@pytest.mark.parametrize("key", ["hover", "fwd60"])
def test_pole_sum_by_hand(key):
    """Hand check: the sum of the poles equals the trace of A, which for this
    model is the sum of the diagonal derivatives Xu + Zw + Mq + Yv + L'p + N'r
    (the kinematic rows have zero diagonal entries)."""
    c = load_case(key)
    A, _, _ = Helicopter(c).linearize()
    hand = sum(c.derivative(n) for n in ("Xu", "Zw", "Mq", "Yv", "Lp", "Nr"))
    assert np.linalg.eigvals(A).sum().real == pytest.approx(hand, abs=1e-4)


def test_dryden_intensity_matches_specification():
    h, w20 = 30.0, 30.0
    p = dryden_params(h, w20)
    assert p["sigma_w"] == pytest.approx(0.1 * w20 * 0.514444)
    d = Dryden(h, w20, V=20.0, dt=0.01, seed=11)
    g = np.array([d.step() for _ in range(400_000)])
    sig = g.std(axis=0)
    for k, key in enumerate(("sigma_u", "sigma_v", "sigma_w")):
        assert sig[k] == pytest.approx(p[key], rel=0.12)


def test_sweep_identifies_known_system():
    """FRF estimate of a known second-order system from a chirp."""
    dt = 0.01
    t = np.arange(0, 100, dt)
    x = log_chirp(t, 0.3, 25.0, 90.0)
    wn, z = 4.0, 0.4
    from scipy.signal import lsim
    _, y, _ = lsim(([wn * wn], [1, 2 * z * wn, wn * wn]), x, t)
    r = frf(x, y, dt)
    w = r["w"]
    H = wn * wn / ((1j * w) ** 2 + 2 * z * wn * 1j * w + wn * wn)
    m = (r["coh"] > 0.9) & (w > 0.5) & (w < 15)
    assert m.sum() > 50
    assert np.abs(20 * np.log10(np.abs(r["H"][m] / H[m]))).max() < 1.0
    assert np.degrees(np.abs(np.angle(r["H"][m] / H[m]))).max() < 5.0


def test_margins_of_known_loop():
    """L = K/(s (s+1)) with K = 1: wc = 0.786 rad/s, PM = 51.8 deg, no
    phase crossover (GM infinite)."""
    w = np.logspace(-2, 2, 4000)
    L = 1.0 / (1j * w * (1j * w + 1))
    m = margins(w, L)
    assert m["wc"] == pytest.approx(0.786, abs=0.003)
    assert m["pm_deg"] == pytest.approx(51.8, abs=0.2)
