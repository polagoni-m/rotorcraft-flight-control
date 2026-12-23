"""Dryden turbulence, low-altitude form of MIL-HDBK-1797 / MIL-F-8785C.

Below 1000 ft:
    sigma_w = 0.1 W20,  sigma_u = sigma_v = sigma_w / (0.177 + 0.000823 h)^0.4
    L_w = h,            L_u = L_v = h / (0.177 + 0.000823 h)^1.2      (h in ft)
Forming filters driven by unit-intensity white noise:
    H_u(s) = sigma_u sqrt(2 L_u / (pi V)) / (1 + (L_u/V) s)
    H_v(s) = sigma_v sqrt(L_v / (pi V)) (1 + sqrt(3) (L_v/V) s) / (1 + (L_v/V) s)^2
    H_w(s) = sigma_w sqrt(L_w / (pi V)) (1 + sqrt(3) (L_w/V) s) / (1 + (L_w/V) s)^2
V is the mean wind / airspeed that advects the frozen turbulence field.
Only the translational components are modelled (no rotary gusts).
"""
from __future__ import annotations

import numpy as np
from scipy.signal import cont2discrete

FT = 0.3048
KT = 0.514444


def dryden_params(h_m: float, w20_kt: float) -> dict:
    h = max(h_m / FT, 10.0)
    sw = 0.1 * w20_kt * KT
    su = sw / (0.177 + 0.000823 * h) ** 0.4
    lw = h * FT
    lu = h / (0.177 + 0.000823 * h) ** 1.2 * FT
    return {"sigma_u": su, "sigma_v": su, "sigma_w": sw, "L_u": lu, "L_v": lu, "L_w": lw}


class Dryden:
    def __init__(self, h_m: float, w20_kt: float, V: float, dt: float, seed: int = 0):
        p = dryden_params(h_m, w20_kt)
        self.p = p
        V = max(V, 1.0)
        self.dt = dt
        self.rng = np.random.default_rng(seed)
        self.sys = []
        # u: first order
        tu = p["L_u"] / V
        ku = p["sigma_u"] * np.sqrt(2 * p["L_u"] / (np.pi * V))
        self.sys.append(self._disc([ku], [tu, 1.0]))
        for key in ("v", "w"):
            L, s = p[f"L_{key}"], p[f"sigma_{key}"]
            t = L / V
            k = s * np.sqrt(L / (np.pi * V))
            self.sys.append(self._disc([k * np.sqrt(3) * t, k], [t * t, 2 * t, 1.0]))
        self.x = [np.zeros(s[0].shape[0]) for s in self.sys]

    def _disc(self, num, den):
        from scipy.signal import tf2ss
        A, B, C, D = tf2ss(num, den)
        Ad, Bd, Cd, Dd, _ = cont2discrete((A, B, C, D), self.dt, method="zoh")
        return Ad, Bd[:, 0], Cd[0], float(Dd[0, 0])

    def step(self) -> np.ndarray:
        """Return [u_g, v_g, w_g] (m/s) for this step."""
        out = np.zeros(3)
        for i, (Ad, Bd, Cd, Dd) in enumerate(self.sys):
            # band-limited white noise with power spectral density pi (rad/s
            # convention of the forming filters above), so that the output
            # variance is sigma^2: var = (1/pi) * integral_0^inf |H|^2 dw * pi
            n = self.rng.standard_normal() * np.sqrt(np.pi / self.dt)
            out[i] = Cd @ self.x[i] + Dd * n
            self.x[i] = Ad @ self.x[i] + Bd * n
        return out
