"""Statistics for correlated samples. A receiver at 5 Hz gives 9000 rows in 30 minutes, but far fewer independent
measurements: every interval here uses the correlation time, not the number of rows."""
from __future__ import annotations

import math

import numpy as np


def correlation_time(x: np.ndarray, dt: float) -> float:
    """Integrated autocorrelation time [s], >= dt (Sokal's window: stop at the first lag >= 5 tau)."""
    n = len(x)
    if n < 8:
        return dt
    y = np.asarray(x, float) - np.mean(x)
    f = np.fft.rfft(y, 2 * n)
    acf = np.fft.irfft(f * np.conj(f))[:n]
    if acf[0] <= 0:
        return dt
    rho = acf / acf[0]
    tau = 1.0
    for lag in range(1, n // 2):
        tau += 2 * rho[lag]
        if lag >= 5 * tau:
            break
    return max(tau, 1.0) * dt


def effective_n(x, dt: float, tau: float | None = None) -> float:
    tau = tau or correlation_time(x, dt)
    return max(1.0, len(x) * dt / tau)


def t95(df: float) -> float:
    """Two-sided 95 % Student quantile (Cornish-Fisher expansion, within 1 % for df >= 3)."""
    if df < 1.5:
        return 12.7
    if df < 2.5:
        return 4.30
    z = 1.959964
    return z + (z**3 + z) / (4 * df) + (5 * z**5 + 16 * z**3 + 3 * z) / (96 * df**2) \
        + (3 * z**7 + 19 * z**5 + 17 * z**3 - 15 * z) / (384 * df**3)


def mean_ci(x, dt: float) -> tuple[float, float]:
    """(mean, half width of its 95 % interval)."""
    x = np.asarray(x, float)
    if len(x) < 2:
        return float(x.mean()), float("nan")
    n = effective_n(x, dt)
    return float(x.mean()), float(t95(n - 1) * x.std(ddof=1) / math.sqrt(n))


def block_bootstrap(columns: np.ndarray, stat, block: int, b: int = 500, seed: int = 1):
    """95 % interval of ``stat(columns)`` (rows are samples in time order), moving blocks of ``block`` rows."""
    n = len(columns)
    block = int(min(max(block, 1), n))
    rng = np.random.default_rng(seed)
    k = -(-n // block)
    values = []
    for _ in range(b):
        starts = rng.integers(0, n - block + 1, k)
        idx = (starts[:, None] + np.arange(block)).ravel()[:n]
        values.append(stat(columns[idx]))
    return np.percentile(np.array(values), [2.5, 97.5], axis=0)


def averaging_curve(x, dt: float) -> list[dict]:
    """Against the averaging time T: the dispersion of the means over T, and the Allan deviation."""
    x = np.asarray(x, float)
    n = len(x)
    out = []
    if n < 16:
        return out
    for m in np.unique(np.logspace(0, math.log10(n // 8), 25).astype(int)):
        means = x[: n // m * m].reshape(-1, m).mean(axis=1)
        out.append({"T_s": float(m * dt), "std_of_mean_m": float(means.std(ddof=1)),
                    "allan_m": float(math.sqrt(0.5 * np.mean(np.diff(means) ** 2))), "blocks": int(len(means))})
    return out


def drift_and_period(x, t) -> dict:
    """Linear drift [m/h] and the strongest periodicity of what is left."""
    x, t = np.asarray(x, float), np.asarray(t, float)
    if len(x) < 32 or t[-1] <= t[0]:
        return {"drift_m_per_h": None, "period_s": None, "period_share": None}
    slope, offset = np.polyfit(t - t[0], x, 1)
    res = x - (slope * (t - t[0]) + offset)
    grid = np.linspace(t[0], t[-1], len(t))
    power = np.abs(np.fft.rfft(np.interp(grid, t, res))) ** 2
    freq = np.fft.rfftfreq(len(grid), grid[1] - grid[0])
    power[0] = 0
    k = int(np.argmax(power))
    share = float(power[k] / power.sum()) if power.sum() > 0 else 0.0
    return {"drift_m_per_h": float(slope * 3600), "period_s": float(1 / freq[k]) if k else None, "period_share": share}


def _binom_cdf(k: int, n: int, p: float) -> float:
    return sum(math.comb(n, i) * p**i * (1 - p) ** (n - i) for i in range(k + 1))


def clopper_pearson(k: int, n: int, alpha: float = 0.05) -> tuple[float, float]:
    """Exact 95 % interval of a rate: 0 out of 10 does not mean 0 %."""
    if n == 0:
        return 0.0, 1.0

    def solve(f):                       # f decreasing in p
        lo, hi = 0.0, 1.0
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if f(mid) > 0 else (lo, mid)
        return (lo + hi) / 2

    low = 0.0 if k == 0 else solve(lambda p: _binom_cdf(k - 1, n, p) - (1 - alpha / 2))
    high = 1.0 if k == n else solve(lambda p: _binom_cdf(k, n, p) - alpha / 2)
    return low, high
