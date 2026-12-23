"""UH-1H flight dynamics from NASA CR-3144 stability and control derivatives.

The aerodynamic forces and moments are the published quasi-static derivatives
(body-fixed FRL axes, stabilizer bar off) applied to perturbations about a
trim point.  The rigid-body equations (gravity, Coriolis terms, gyroscopic
coupling, Euler kinematics, navigation) are kept nonlinear.  Linearising this
model at the trim point reproduces the 9-state small-perturbation model of the
report; tests/test_vehicle.py checks the eigenvalues against the published
transfer-function denominators.

State vector (12):  u v w p q r phi theta psi xn ye zd
    u, v, w   body velocity (m/s, inertial)      p, q, r  body rates (rad/s)
    phi, theta, psi  Euler angles (rad)           xn, ye, zd  NED position (m)
Control vector (4): dC dB dA dP  cockpit-equivalent control perturbation from
    trim (cm): collective, longitudinal cyclic, lateral cyclic, pedal.
Gust vector (3):    ug vg wg  body-axis air-mass velocity (m/s).
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

G0 = 9.80665
ROOT = Path(__file__).resolve().parents[1]
DATA_FILE = ROOT / "data" / "uh1h_cr3144.json"

STATE_NAMES = ["u", "v", "w", "p", "q", "r", "phi", "theta", "psi", "xn", "ye", "zd"]
CONTROL_NAMES = ["dC", "dB", "dA", "dP"]
GUST_NAMES = ["ug", "vg", "wg"]


def load_data(path: Path = DATA_FILE) -> dict:
    with open(path, encoding="utf-8") as f:
        return json.load(f)


@dataclass
class TrimCase:
    """One published flight condition."""

    key: str
    label: str
    S: np.ndarray        # 6x6 stability derivatives, rows X Z M Y L' N', cols U W Q V P R
    Bc: np.ndarray       # 6x4 control derivatives, cols DC DB DA DP
    U0: float
    V0: float
    W0: float
    theta0: float
    phi0: float
    vt0: float
    inertia: np.ndarray  # 3x3 inertia tensor (kg m^2)
    mass: float
    published_denominator: dict
    travel_cm: np.ndarray

    @property
    def x0(self) -> np.ndarray:
        x = np.zeros(12)
        x[0], x[1], x[2] = self.U0, self.V0, self.W0
        x[6], x[7] = self.phi0, self.theta0
        return x

    # ------------------------------------------------------------------
    def derivative(self, name: str) -> float:
        """Look up one derivative by name, e.g. 'Lp', 'Mq', 'L_dA', 'N_dP'."""
        rows = {"X": 0, "Z": 1, "M": 2, "Y": 3, "L": 4, "N": 5}
        cols = {"u": 0, "w": 1, "q": 2, "v": 3, "p": 4, "r": 5}
        ctl = {"dC": 0, "dB": 1, "dA": 2, "dP": 3}
        if "_" in name:
            r, c = name.split("_")
            return float(self.Bc[rows[r], ctl[c]])
        return float(self.S[rows[name[0]], cols[name[1:]]])


def load_case(key: str, data: dict | None = None) -> TrimCase:
    d = data or load_data()
    c = d["cases"][key]
    v = d["vehicle"]
    t = c["trim"]
    ixz = v["Ixz_kgm2"]
    inertia = np.array([[v["Ixx_kgm2"], 0.0, -ixz],
                        [0.0, v["Iyy_kgm2"], 0.0],
                        [-ixz, 0.0, v["Izz_kgm2"]]])
    tr = v["control_full_travel_cm"]
    return TrimCase(
        key=key, label=c["label"],
        S=np.array(c["stability"], dtype=float),
        Bc=np.array(c["control"], dtype=float),
        U0=t["U0_mps"], V0=t["V0_mps"], W0=t["W0_mps"],
        theta0=np.radians(t["THETA_deg"]), phi0=np.radians(t["PHI_deg"]),
        vt0=t["VT0_mps"], inertia=inertia, mass=v["mass_kg"],
        published_denominator=c["published_denominator"],
        travel_cm=np.array([tr["DC"], tr["DB"], tr["DA"], tr["DP"]], dtype=float),
    )


def euler_dcm(phi: float, theta: float, psi: float) -> np.ndarray:
    """Body-to-NED direction cosine matrix (3-2-1 Euler sequence)."""
    cf, sf = np.cos(phi), np.sin(phi)
    ct, st = np.cos(theta), np.sin(theta)
    cp, sp = np.cos(psi), np.sin(psi)
    return np.array([
        [ct * cp, sf * st * cp - cf * sp, cf * st * cp + sf * sp],
        [ct * sp, sf * st * sp + cf * cp, cf * st * sp - sf * cp],
        [-st, sf * ct, cf * ct],
    ])


class Helicopter:
    """Nonlinear rigid body with derivative-based aerodynamics about one trim."""

    def __init__(self, case: TrimCase):
        self.c = case
        self.Iinv = np.linalg.inv(case.inertia)
        # trim force balance (per unit mass): accelerations are zero at x0, u=0
        th, ph = case.theta0, case.phi0
        self.F0 = np.array([G0 * np.sin(th),                 # X/m
                            -G0 * np.cos(th) * np.cos(ph),   # Z/m
                            -G0 * np.cos(th) * np.sin(ph)])  # Y/m

    def aero(self, x: np.ndarray, d: np.ndarray, gust: np.ndarray) -> np.ndarray:
        """Return [X/m, Z/m, Mdot, Y/m, Lp', Np'] perturbation part."""
        c = self.c
        du = x[0] - c.U0 - gust[0]
        dv = x[1] - c.V0 - gust[1]
        dw = x[2] - c.W0 - gust[2]
        pert = np.array([du, dw, x[4], dv, x[3], x[5]])
        return c.S @ pert + c.Bc @ d

    def f(self, x: np.ndarray, d: np.ndarray, gust: np.ndarray | None = None) -> np.ndarray:
        if gust is None:
            gust = np.zeros(3)
        u, v, w, p, q, r, phi, th, psi = x[:9]
        a = self.aero(x, d, gust)
        Xm = self.F0[0] + a[0]
        Zm = self.F0[1] + a[1]
        Ym = self.F0[2] + a[3]
        cth, sth = np.cos(th), np.sin(th)
        cph, sph = np.cos(phi), np.sin(phi)
        udot = Xm - (q * w - r * v) - G0 * sth
        vdot = Ym - (r * u - p * w) + G0 * cth * sph
        wdot = Zm - (p * v - q * u) + G0 * cth * cph
        om = np.array([p, q, r])
        gyro = -self.Iinv @ np.cross(om, self.c.inertia @ om)
        pdot = a[4] + gyro[0]
        qdot = a[2] + gyro[1]
        rdot = a[5] + gyro[2]
        phidot = p + (q * sph + r * cph) * np.tan(th)
        thdot = q * cph - r * sph
        psidot = (q * sph + r * cph) / cth
        ned = euler_dcm(phi, th, psi) @ np.array([u, v, w])
        return np.array([udot, vdot, wdot, pdot, qdot, rdot,
                         phidot, thdot, psidot, ned[0], ned[1], ned[2]])

    def linearize(self, eps: float = 1e-6):
        """Central-difference Jacobians at trim: A (12x12), B (4), Bg (3)."""
        x0 = self.c.x0
        d0 = np.zeros(4)
        g0 = np.zeros(3)
        A = np.zeros((12, 12))
        B = np.zeros((12, 4))
        Bg = np.zeros((12, 3))
        for i in range(12):
            e = np.zeros(12)
            e[i] = eps
            A[:, i] = (self.f(x0 + e, d0, g0) - self.f(x0 - e, d0, g0)) / (2 * eps)
        for i in range(4):
            e = np.zeros(4)
            e[i] = eps
            B[:, i] = (self.f(x0, d0 + e, g0) - self.f(x0, d0 - e, g0)) / (2 * eps)
        for i in range(3):
            e = np.zeros(3)
            e[i] = eps
            Bg[:, i] = (self.f(x0, d0, g0 + e) - self.f(x0, d0, g0 - e)) / (2 * eps)
        return A, B, Bg


def heffley_9state(case: TrimCase) -> np.ndarray:
    """Textbook 9-state A matrix (u w q theta v p phi r psi) built directly from
    the derivative table plus kinematic/gravity terms.  Used as an independent
    check of Helicopter.linearize()."""
    th0, ph0 = case.theta0, case.phi0
    X, Z, M, Y, L, N = case.S
    A = np.zeros((9, 9))

    def put(row, i):
        A[i, 0], A[i, 1], A[i, 2] = row[0], row[1], row[2]
        A[i, 4], A[i, 5], A[i, 7] = row[3], row[4], row[5]

    put(X, 0); put(Z, 1); put(M, 2); put(Y, 4); put(L, 5); put(N, 7)
    U0, V0, W0 = case.U0, case.V0, case.W0
    A[0, 2] += -W0; A[0, 7] += V0
    A[1, 2] += U0;  A[1, 5] += -V0
    A[4, 5] += W0;  A[4, 7] += -U0
    A[0, 3] += -G0 * np.cos(th0)
    A[1, 3] += -G0 * np.sin(th0) * np.cos(ph0)
    A[1, 6] += -G0 * np.cos(th0) * np.sin(ph0)
    A[4, 3] += -G0 * np.sin(th0) * np.sin(ph0)
    A[4, 6] += G0 * np.cos(th0) * np.cos(ph0)
    A[3, 2] = np.cos(ph0); A[3, 7] = -np.sin(ph0)
    A[6, 5] = 1.0
    A[6, 2] = np.tan(th0) * np.sin(ph0); A[6, 7] = np.tan(th0) * np.cos(ph0)
    A[8, 2] = np.sin(ph0) / np.cos(th0); A[8, 7] = np.cos(ph0) / np.cos(th0)
    return A


def factor_roots(eigs: np.ndarray, tol: float = 1e-7):
    """Split eigenvalues into first-order (1/T) and second-order (zeta, omega)
    factors in the notation of NASA CR-3144: (a) means s+a; [zeta; omega]."""
    reals, quads = [], []
    for lam in eigs:
        if abs(lam.imag) < tol:
            reals.append(float(-lam.real))
        elif lam.imag > 0:
            w = abs(lam)
            quads.append((float(-lam.real / w), float(w)))
    return sorted(reals), sorted(quads, key=lambda z: z[1])


def published_poles(case: TrimCase) -> np.ndarray:
    pd = case.published_denominator
    poles = [-a for a in pd["real_roots_inv_s"]]
    for z, w in pd["quadratics_zeta_omega"]:
        poles.extend(np.roots([1.0, 2 * z * w, w * w]))
    return np.array(poles, dtype=complex)
