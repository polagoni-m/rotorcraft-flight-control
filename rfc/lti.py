"""Minimal continuous-time state-space toolkit (numpy only).

Blocks carry named inputs and outputs.  `connect` builds the interconnection
by name, so the same block library is reused for closed-loop, broken-loop and
disturbance analyses.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class SS:
    A: np.ndarray
    B: np.ndarray
    C: np.ndarray
    D: np.ndarray
    inputs: list = field(default_factory=list)
    outputs: list = field(default_factory=list)

    def __post_init__(self):
        self.A = np.atleast_2d(np.asarray(self.A, dtype=float))
        n = self.A.shape[0] if self.A.size else 0
        self.B = np.asarray(self.B, dtype=float).reshape(n, len(self.inputs))
        self.C = np.asarray(self.C, dtype=float).reshape(len(self.outputs), n)
        self.D = np.asarray(self.D, dtype=float).reshape(len(self.outputs), len(self.inputs))
        if n == 0:
            self.A = np.zeros((0, 0))

    @property
    def n(self) -> int:
        return self.A.shape[0]

    def freqresp(self, w: np.ndarray, inp: str, out: str) -> np.ndarray:
        i = self.inputs.index(inp)
        o = self.outputs.index(out)
        b = self.B[:, i]
        c = self.C[o, :]
        d = self.D[o, i]
        res = np.empty(len(w), dtype=complex)
        eye = np.eye(self.n)
        for k, wk in enumerate(w):
            if self.n:
                x = np.linalg.solve(1j * wk * eye - self.A, b)
                res[k] = c @ x + d
            else:
                res[k] = d
        return res

    def poles(self) -> np.ndarray:
        return np.linalg.eigvals(self.A) if self.n else np.array([])


def gain(k: float, inp: str, out: str) -> SS:
    return SS(np.zeros((0, 0)), np.zeros((0, 1)), np.zeros((1, 0)), [[k]], [inp], [out])


def tf(num, den, inp: str, out: str) -> SS:
    """SISO transfer function (proper) to controllable canonical form."""
    num = np.atleast_1d(np.asarray(num, dtype=float))
    den = np.atleast_1d(np.asarray(den, dtype=float))
    num = num / den[0]
    den = den / den[0]
    n = len(den) - 1
    if n == 0:
        return gain(float(num[-1]), inp, out)
    num = np.concatenate([np.zeros(n + 1 - len(num)), num])
    d = num[0]
    nr = num[1:] - d * den[1:]
    A = np.zeros((n, n))
    A[0, :] = -den[1:]
    if n > 1:
        A[1:, :-1] = np.eye(n - 1)
    B = np.zeros((n, 1)); B[0, 0] = 1.0
    C = nr.reshape(1, n)
    return SS(A, B, C, [[d]], [inp], [out])


def pade(T: float, inp: str, out: str, order: int = 2) -> SS:
    """Pade approximation of a pure delay exp(-sT)."""
    if T <= 0:
        return gain(1.0, inp, out)
    if order == 1:
        return tf([-T / 2, 1], [T / 2, 1], inp, out)
    return tf([T * T / 12, -T / 2, 1], [T * T / 12, T / 2, 1], inp, out)


def connect(blocks: list[SS], ext_inputs: list[str], outputs: list[str],
            sums: dict[str, list[str]] | None = None) -> SS:
    """Interconnect blocks by signal name.

    Every block input is either an external input, another block's output of
    the same name, or a summing junction defined in `sums`:
        sums = {"u_act": ["u_fcs", "e_inj"]}  ->  u_act = u_fcs + e_inj
    A leading '-' on a summand subtracts it.
    `outputs` may name any block output, block input or sum.
    """
    sums = sums or {}
    nx = sum(b.n for b in blocks)
    yname = [o for b in blocks for o in b.outputs]
    uname = [i for b in blocks for i in b.inputs]
    ny, nu, ne = len(yname), len(uname), len(ext_inputs)
    A = np.zeros((nx, nx)); B = np.zeros((nx, nu)); C = np.zeros((ny, nx)); D = np.zeros((ny, nu))
    r = c = q = 0
    for b in blocks:
        A[r:r + b.n, r:r + b.n] = b.A
        B[r:r + b.n, c:c + len(b.inputs)] = b.B
        C[q:q + len(b.outputs), r:r + b.n] = b.C
        D[q:q + len(b.outputs), c:c + len(b.inputs)] = b.D
        r += b.n; c += len(b.inputs); q += len(b.outputs)

    def signal_row(name: str):
        """Return (Ey_row, Ee_row) expressing a signal in terms of y and e."""
        ey = np.zeros(ny); ee = np.zeros(ne)
        sgn = 1.0
        if name.startswith("-"):
            sgn, name = -1.0, name[1:]
        if name in sums:
            for s in sums[name]:
                a, b = signal_row(s)
                ey += sgn * a; ee += sgn * b
        elif name in yname:
            ey[yname.index(name)] = sgn
        elif name in ext_inputs:
            ee[ext_inputs.index(name)] = sgn
        else:
            raise KeyError(f"unconnected signal '{name}'")
        return ey, ee

    Ey = np.zeros((nu, ny)); Ee = np.zeros((nu, ne))
    for k, nm in enumerate(uname):
        Ey[k], Ee[k] = signal_row(nm)
    H = np.linalg.inv(np.eye(ny) - D @ Ey)
    Cy = H @ C                 # y = Cy x + Dy e
    Dy = H @ D @ Ee
    Ac = A + B @ Ey @ Cy
    Bc = B @ (Ey @ Dy + Ee)
    Co = np.zeros((len(outputs), nx)); Do = np.zeros((len(outputs), ne))
    for k, nm in enumerate(outputs):
        ey, ee = signal_row(nm) if (nm in sums or nm in yname or nm in ext_inputs
                                    or nm.startswith("-")) else _input_row(nm, uname, Ey, Ee)
        Co[k] = ey @ Cy
        Do[k] = ey @ Dy + ee
    return SS(Ac, Bc, Co, Do, list(ext_inputs), list(outputs))


def _input_row(name, uname, Ey, Ee):
    k = uname.index(name)
    return Ey[k], Ee[k]


# ----------------------------------------------------------------------------
def unwrap_deg(h: np.ndarray) -> np.ndarray:
    return np.degrees(np.unwrap(np.angle(h)))


def margins(w: np.ndarray, L: np.ndarray) -> dict:
    """Gain/phase margins of a broken-loop response L(jw) (negative feedback).

    Phase margin: evaluated at every gain crossover (|L| = 1); the smallest
    one is reported with its frequency `wc` (`n_crossovers` counts them).
    Gain margin: the smallest upper gain margin at the -180 deg (mod 360)
    phase crossovers above the highest gain crossover."""
    mag = np.abs(L)
    ph = unwrap_deg(L)
    ldb = 20 * np.log10(mag)
    lw = np.log(w)
    out = {"wc": None, "pm_deg": None, "w180": None, "gm_db": None, "n_crossovers": 0,
           "wc_highest": None, "pm_at_highest_deg": None}
    cross = []
    for i in np.where(np.sign(ldb[:-1]) != np.sign(ldb[1:]))[0]:
        f = (0.0 - ldb[i]) / (ldb[i + 1] - ldb[i])
        wc = float(np.exp(lw[i] + f * (lw[i + 1] - lw[i])))
        phc = ph[i] + f * (ph[i + 1] - ph[i])
        pm = float(((phc + 180.0) + 180.0) % 360.0 - 180.0)
        cross.append((pm, wc))
    if cross:
        pm, wc = min(cross)
        out.update(wc=wc, pm_deg=pm, n_crossovers=len(cross))
        pmh, wch = max(cross, key=lambda c: c[1])
        out.update(wc_highest=wch, pm_at_highest_deg=pmh)
    w_hi = max((c[1] for c in cross), default=0.0)
    gms = []
    for k in range(len(w) - 1):
        a, b = ph[k] + 180.0, ph[k + 1] + 180.0
        na, nb = np.floor(a / 360.0), np.floor(b / 360.0)
        if na != nb:
            target = max(na, nb) * 360.0
            f = (target - a) / (b - a)
            w180 = float(np.exp(lw[k] + f * (lw[k + 1] - lw[k])))
            m = ldb[k] + f * (ldb[k + 1] - ldb[k])
            if w180 > w_hi:
                gms.append((float(-m), w180))
    if gms:
        out["gm_db"], out["w180"] = min(gms)
    return out


def logspace(w0: float, w1: float, n: int = 600) -> np.ndarray:
    return np.logspace(np.log10(w0), np.log10(w1), n)
