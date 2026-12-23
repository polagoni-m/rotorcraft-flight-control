"""Frequency-sweep system identification (chirp + FFT spectral estimates).

The workflow follows the frequency-domain approach common in rotorcraft
flight control: a logarithmic sweep excites the loop, auto- and
cross-spectra are averaged over overlapping windows (several window lengths),
and the frequency response H = Gxy / Gxx is kept where the coherence
gamma^2 = |Gxy|^2 / (Gxx Gyy) is high.  For every frequency the window length
with the highest coherence is selected (a composite of window sizes).
"""
from __future__ import annotations

import numpy as np
from scipy.signal import csd, welch


def log_chirp(t: np.ndarray, w0: float, w1: float, T: float, t0: float = 2.0,
              taper: float = 3.0) -> np.ndarray:
    """Unit-amplitude logarithmic sweep from w0 to w1 rad/s over T seconds,
    starting at t0, with cosine tapers of `taper` seconds at both ends."""
    tau = np.clip(t - t0, 0.0, T)
    k = np.log(w1 / w0) / T
    phase = w0 * (np.exp(k * tau) - 1.0) / k
    y = np.sin(phase)
    env = np.ones_like(t)
    env[t < t0] = 0.0
    env[t > t0 + T] = 0.0
    a = (t >= t0) & (t < t0 + taper)
    env[a] = 0.5 * (1 - np.cos(np.pi * (t[a] - t0) / taper))
    b = (t > t0 + T - taper) & (t <= t0 + T)
    env[b] = 0.5 * (1 - np.cos(np.pi * (t0 + T - t[b]) / taper))
    return y * env


def frf(x: np.ndarray, y: np.ndarray, dt: float, windows_s=(10.0, 20.0, 40.0)) -> dict:
    """Composite-window H1 estimate with coherence."""
    fs = 1.0 / dt
    wgrid = np.logspace(np.log10(0.3), np.log10(25.0), 160)
    best_H = np.full(len(wgrid), np.nan, dtype=complex)
    best_c = np.zeros(len(wgrid))
    for Tw in windows_s:
        n = int(Tw * fs)
        f, gxx = welch(x, fs=fs, nperseg=n, noverlap=int(0.8 * n), window="hann", detrend="constant")
        _, gyy = welch(y, fs=fs, nperseg=n, noverlap=int(0.8 * n), window="hann", detrend="constant")
        _, gxy = csd(x, y, fs=fs, nperseg=n, noverlap=int(0.8 * n), window="hann", detrend="constant")
        w = 2 * np.pi * f
        H = gxy / np.where(gxx > 0, gxx, np.nan)
        coh = np.abs(gxy) ** 2 / np.where(gxx * gyy > 0, gxx * gyy, np.nan)
        # interpolate onto the common grid (magnitude/phase separately)
        ok = (w > 0) & np.isfinite(coh)
        lw = np.log(w[ok])
        mag = np.interp(np.log(wgrid), lw, np.log(np.abs(H[ok]) + 1e-30))
        ph = np.interp(np.log(wgrid), lw, np.unwrap(np.angle(H[ok])))
        c = np.interp(np.log(wgrid), lw, coh[ok])
        lowest = 2 * np.pi * 2.0 / Tw        # at least two periods per window
        sel = (c > best_c) & (wgrid >= lowest)
        best_H[sel] = np.exp(mag[sel] + 1j * ph[sel])
        best_c[sel] = c[sel]
    return {"w": wgrid, "H": best_H, "coh": best_c}


def compare(w: np.ndarray, H_id: np.ndarray, coh: np.ndarray, H_an: np.ndarray,
            coh_min: float = 0.6, band=(0.5, 15.0)) -> dict:
    m = (coh >= coh_min) & (w >= band[0]) & (w <= band[1]) & np.isfinite(H_id)
    if not m.any():
        return {"n_points": 0}
    dmag = 20 * np.log10(np.abs(H_id[m]) / np.abs(H_an[m]))
    dph = np.degrees(np.angle(H_id[m] / H_an[m]))
    return {
        "n_points": int(m.sum()),
        "band_rad_s": [float(w[m].min()), float(w[m].max())],
        "rms_mag_err_db": float(np.sqrt(np.mean(dmag ** 2))),
        "rms_phase_err_deg": float(np.sqrt(np.mean(dph ** 2))),
        "max_mag_err_db": float(np.abs(dmag).max()),
        "max_phase_err_deg": float(np.abs(dph).max()),
        "mean_coherence": float(coh[m].mean()),
    }
