"""The water through the gate of an open-sea site (``--preset gate30``): a time-varying, reversible flow that leaves
the opening as a jet and spreads out to the site's open sides, in pure numpy.

**What is modelled.** The gate (``physics.site_geometry.gate``) passes a volume flow ``Q(t) = U(t) A``, with ``U`` the
mean velocity in the opening and ``A = opening x h`` the area left under the leaf. ``U > 0`` is water coming *out* of
the gate towards -y, the side the vehicle starts on; ``U < 0`` the other way. Whatever goes through comes from, and
goes back to, the site's three open sides on each side of the wall: mass is conserved.

**How (kinematic, not CFD).** Two layers of approximation, each one simple and checkable:

1. *Plan view, depth averaged.* On each side of the wall the depth-averaged velocity is the gradient of a potential
   flow in the rectangle between the wall and the open sides: no flux through the wall except across the opening,
   where the normal velocity is ``U h / D`` (``D`` the water depth), and ``phi = 0`` on the three open sides, so the
   flow leaves (or enters) through all of them, more through the nearer parts. The rectangle has a closed-form
   solution as a sine series in x (``_plan_field``); it is divergence-free, so what crosses the opening is exactly
   what crosses the open sides. The outflow side is a source, the inflow side the matching sink; ``U(t)`` scales both,
   and its sign swaps them.
2. *Vertical, a spreading jet layer.* The transport of each water column is carried in a bottom layer of thickness
   ``delta = h + spread * r`` (``r`` the distance from the opening), capped at the depth: in the opening the water
   moves at ``U`` over the opening's height, far away the profile is uniform. Column-wise the transport is the
   plan field's, so the mass balance of 1 still holds. No vertical velocity and no entrainment or recirculation:
   a turbulent jet's lateral spreading is here the potential flow's, wider and smoother than a real jet's.

In the throat (inside the wall's thickness) the water moves at ``U`` between the sill and the leaf, and not at all
in the concrete.

**The time law** ``U(t)``: ``speed_mps + amplitude_mps sin(2 pi t / period_s)`` plus gusts (the
``vehicles.common.current._Spectrum`` construction), or a ``table`` of ``[t, U]`` repeating; a smoothstep from still
water over ``ramp_s`` at the start; changed while running with ``set_law`` (blended over a ramp, like
``current.Ramped``), which the control channel exposes as ``set_gate``.

**For the vehicle** (``vehicles.common.dynamics.Vehicle``): ``velocity_accel_ned(t, p_ned, v_ned)`` gives the water
velocity at the vehicle and its rate along the vehicle's path, ``dU/dt F(p) + J(p) v`` (``J`` the spatial gradient,
by finite differences, refreshed every few centimetres of motion or tens of milliseconds). It adds to the uniform
``current``. **For the scene** (``sim.site_scene``): ``field_enu(points, u)`` moves the drifting particles with the same
field, at the ``U`` the physics process publishes.

Frames: the pool's ENU (``physics.site_geometry``), converted only through ``vehicles.common.frames``.
"""
from __future__ import annotations

import math
import threading
from dataclasses import dataclass

import numpy as np

from . import frames
from .current import _smoothstep, _Spectrum

# numpy >= 2 calls it trapezoid; linus's host python (the HIL physics) and Isaac's have numpy 1.26, with trapz
trapezoid = getattr(np, "trapezoid", None) or np.trapz


class GateFlowError(ValueError):
    pass


# ------------------------------------------------------------------------------------------------ U(t)

@dataclass(frozen=True)
class GateLaw:
    """``U(t)`` [m/s] through the opening, positive out of the gate (towards -y)."""
    speed_mps: float = 0.0
    amplitude_mps: float = 0.0
    period_s: float = 120.0
    gust_sigma_mps: float = 0.0
    gust_time_s: float = 15.0
    table: tuple = ()                   # ((t_s, U), ...), increasing times, repeating after the last
    seed: int = 0

    def __post_init__(self):
        if self.period_s <= 0.0 or self.gust_time_s <= 0.0:
            raise GateFlowError("period_s and gust.time_s must be > 0")
        if self.gust_sigma_mps < 0.0:
            raise GateFlowError("gust.sigma_mps must be >= 0")
        if self.table:
            tab = np.asarray(self.table, float)
            if tab.ndim != 2 or tab.shape[1] != 2 or len(tab) < 2 or np.any(np.diff(tab[:, 0]) <= 0.0):
                raise GateFlowError("table needs >= 2 [t_s, speed_mps] rows with increasing times")
        object.__setattr__(self, "_gust", _Spectrum(self.gust_sigma_mps, self.gust_time_s, self.seed, 7)
                           if self.gust_sigma_mps > 0.0 else None)

    def at(self, t: float) -> tuple[float, float]:
        """(U, dU/dt)."""
        t = float(t)
        if self.table:
            tab = np.asarray(self.table, float)
            tt = tab[0, 0] + (t - tab[0, 0]) % (tab[-1, 0] - tab[0, 0])
            u = float(np.interp(tt, tab[:, 0], tab[:, 1]))
            i = int(np.clip(np.searchsorted(tab[:, 0], tt) - 1, 0, len(tab) - 2))
            du = float((tab[i + 1, 1] - tab[i, 1]) / (tab[i + 1, 0] - tab[i, 0]))
        else:
            w = 2 * math.pi / self.period_s
            u = self.speed_mps + self.amplitude_mps * math.sin(w * t)
            du = self.amplitude_mps * w * math.cos(w * t)
        if self._gust is not None:
            u, du = u + self._gust.at(t), du + self._gust.rate(t)
        return u, du

    def describe(self) -> dict:
        return {"speed_mps": self.speed_mps, "amplitude_mps": self.amplitude_mps, "period_s": self.period_s,
                "gust": {"sigma_mps": self.gust_sigma_mps, "time_s": self.gust_time_s},
                "table": [list(r) for r in self.table]}


STILL_LAW = GateLaw()


@dataclass(frozen=True)
class RampedLaw:
    """From ``old`` to ``new`` over ``ramp_s`` from ``t0`` (smoothstep, so U and dU/dt stay continuous)."""
    old: object
    new: GateLaw
    t0: float
    ramp_s: float

    def at(self, t: float) -> tuple[float, float]:
        if self.ramp_s <= 0.0 or t >= self.t0 + self.ramp_s:
            return self.new.at(t)
        s, ds = _smoothstep((float(t) - self.t0) / self.ramp_s)
        (u0, d0), (u1, d1) = self.old.at(t), self.new.at(t)
        return (1 - s) * u0 + s * u1, (1 - s) * d0 + s * d1 + ds / self.ramp_s * (u1 - u0)

    def describe(self) -> dict:
        return dict(self.new.describe(), ramp={"t0": self.t0, "ramp_s": self.ramp_s})


def law_from_dict(d: dict, seed: int = 0) -> GateLaw:
    known = {"speed_mps", "amplitude_mps", "period_s", "gust", "table"}
    unknown = set(d) - known
    if unknown:
        raise GateFlowError(f"unknown gate flow keys: {sorted(unknown)} (known: {sorted(known)})")
    gust = d.get("gust") or {}
    if set(gust) - {"sigma_mps", "time_s"}:
        raise GateFlowError(f"unknown gate flow gust keys: {sorted(set(gust) - {'sigma_mps', 'time_s'})}")
    return GateLaw(float(d.get("speed_mps", 0.0)), float(d.get("amplitude_mps", 0.0)), float(d.get("period_s", 120.0)),
                   float(gust.get("sigma_mps", 0.0)), float(gust.get("time_s", 15.0)),
                   tuple(tuple(float(x) for x in r) for r in (d.get("table") or ())), int(seed))


# ------------------------------------------------------------------------------------------------ the plan field

def _plan_field(L: float, depth_y: float, xc: float, half: float, cell: float, modes: int, taper: float):
    """The depth-averaged unit field on one side of the wall: velocity (along x, away from the wall) on a grid
    x = i cell, eta = j cell (eta the distance from the wall), for a unit normal velocity across the opening
    ``|x - xc| < half`` and phi = 0 on x = 0, x = L and eta = depth_y.

    phi = sum_n A_n sin(k x) sinh(k (Ly - eta)), k = n pi / L; with the opening's profile q(x) = sum q_n sin(k x),
    the velocities are u_x = -sum q_n cos(k x) S_n(eta), u_eta = sum q_n sin(k x) C_n(eta), S and C the ratios
    sinh(k (Ly - eta)) / cosh(k Ly) and cosh(k (Ly - eta)) / cosh(k Ly), written with decaying exponentials."""
    xs = np.linspace(0.0, L, int(round(L / cell)) + 1)
    es = np.linspace(0.0, depth_y, max(2, int(round(depth_y / cell)) + 1))
    xf = np.linspace(0.0, L, 4000)                                       # q_n by quadrature of a softened top hat
    q = 0.5 * (np.tanh((xf - (xc - half)) / taper) - np.tanh((xf - (xc + half)) / taper))
    n = np.arange(1, modes + 1)
    k = n * math.pi / L
    qn = (2.0 / L) * trapezoid(q[None, :] * np.sin(k[:, None] * xf[None, :]), xf, axis=1)
    e = es[None, :]
    kk = k[:, None]
    den = 1.0 + np.exp(-2 * kk * depth_y)
    S = np.exp(-kk * e) * (1.0 - np.exp(-2 * kk * (depth_y - e))) / den        # (modes, ne)
    C = np.exp(-kk * e) * (1.0 + np.exp(-2 * kk * (depth_y - e))) / den
    cx, sx = np.cos(k[:, None] * xs[None, :]), np.sin(k[:, None] * xs[None, :])  # (modes, nx)
    ux = -np.einsum("n,ne,nx->ex", qn, S, cx)
    ue = np.einsum("n,ne,nx->ex", qn, C, sx)
    return xs, es, ux, ue


def _bilinear(grid, x0, dx, y0, dy, x, y):
    ny, nx = grid.shape
    fx = np.clip((x - x0) / dx, 0.0, nx - 1.000001)
    fy = np.clip((y - y0) / dy, 0.0, ny - 1.000001)
    i, j = fx.astype(int), fy.astype(int)
    tx, ty = fx - i, fy - j
    return ((grid[j, i] * (1 - tx) + grid[j, i + 1] * tx) * (1 - ty)
            + (grid[j + 1, i] * (1 - tx) + grid[j + 1, i + 1] * tx) * ty)


class GateFlow:
    """The flow of the module docstring. ``geom`` is ``physics.site_geometry.gate(cfg)``; ``seabed`` a callable
    ``height(x, y)`` (the jet layer starts on it); ``law`` the initial ``U(t)``, blended in from still water over
    ``ramp_s``."""

    def __init__(self, geom: dict, size, water_level: float, seabed, law: GateLaw, ramp_s: float = 0.0,
                 spread: float = 0.2, modes: int = 160, cell: float = 0.25):
        self.g = dict(geom)
        self.L, self.W = float(size[0]), float(size[1])
        self.wl = float(water_level)
        self.seabed = seabed
        self.spread = float(spread)
        g = self.g
        self.h = max(0.0, min(g["leaf_z0"], g["sill"] + g["opening_height"]) - g["sill"])    # under the leaf
        self.area = g["opening"] * self.h
        self.depth = self.wl - float(np.median(np.asarray(seabed(np.array([g["xc"]]), np.array([g["y"]])))))
        half = g["opening"] / 2
        self.cell = float(cell)
        self.front = _plan_field(self.L, g["y_front"], g["xc"], half, cell, modes, 0.25)
        self.back = _plan_field(self.L, self.W - g["y_back"], g["xc"], half, cell, modes, 0.25)
        self._lock = threading.Lock()
        self._law = RampedLaw(STILL_LAW, law, 0.0, float(ramp_s)) if ramp_s > 0 else law
        self._pending = None
        self._jac = None                    # (t, p, J): the cached spatial gradient

    # ---- U(t)
    def set_law(self, law: GateLaw, ramp_s: float = 0.0) -> None:
        """Replace ``U(t)``, blended over ``ramp_s`` simulated seconds from the next call that sees the time.
        Thread-safe (the control channel's thread)."""
        with self._lock:
            self._pending = (law, float(ramp_s))

    def gate_speed(self, t: float) -> tuple[float, float]:
        """(U, dU/dt) at ``t``."""
        if self._pending is not None:
            with self._lock:
                (law, ramp), self._pending = self._pending, None
            self._law = RampedLaw(self._law, law, float(t), ramp) if ramp > 0 else law
        return self._law.at(t)

    def describe(self) -> dict:
        return {"law": self._law.describe(), "opening_area_m2": self.area, "under_leaf_m": self.h,
                "depth_m": self.depth, "spread": self.spread}

    # ---- the field
    def field_enu(self, points, u: float) -> np.ndarray:
        """Water velocity [m/s, ENU] at ``points`` (N, 3) for an opening velocity ``u``; zero where there is no
        water (the concrete, under the seabed) or no flow."""
        p = np.atleast_2d(np.asarray(points, float))
        x, y, z = p[:, 0], p[:, 1], p[:, 2]
        g = self.g
        out = np.zeros_like(p)
        if u == 0.0 or self.h <= 0.0:
            return out
        half = g["opening"] / 2
        zb = np.asarray(self.seabed(x, y), float)
        ubar = u * self.h / self.depth                                  # depth-averaged at the opening
        for side, sign in (("front", 1.0), ("back", -1.0)):
            if side == "front":
                m = y <= g["y_front"]
                eta = g["y_front"] - y
            else:
                m = y >= g["y_back"]
                eta = y - g["y_back"]
            if not np.any(m):
                continue
            xs, es, ux, ue = self.front if side == "front" else self.back
            dx, de = xs[1] - xs[0], es[1] - es[0]
            fx = _bilinear(ux, 0.0, dx, 0.0, de, x[m], eta[m])
            fe = _bilinear(ue, 0.0, dx, 0.0, de, x[m], eta[m])
            r = np.hypot(np.clip(np.abs(x[m] - g["xc"]) - half, 0.0, None), eta[m])
            base = zb[m] + (g["sill"] - zb[m]) * np.exp(-r / 2.0)      # at the opening the layer sits on the sill
            vert = self._layer(z[m] - base, np.minimum(self.depth, self.h + self.spread * r))
            out[m, 0] = sign * ubar * fx * vert                         # the source spreads, the sink gathers
            out[m, 1] = -ubar * fe * vert                               # +u: towards -y on both sides
        throat = (y > g["y_front"]) & (y < g["y_back"]) & (np.abs(x - g["xc"]) < half)
        if np.any(throat):
            hz = z[throat] - g["sill"]                                  # between the sill and the leaf: U
            out[throat, 1] = -u * self._layer(hz, np.full(hz.shape, self.h)) * self.h / self.depth
        return out

    def _layer(self, zrel, delta):
        """The vertical profile: ``depth / delta`` in a bottom layer of thickness ``delta``, a smooth top edge,
        zero above; its integral over the column is ``depth`` (the plan field's transport)."""
        w = 0.15 * delta
        s = np.clip((zrel - (delta - w)) / (2 * w), 0.0, 1.0)
        fall = 1.0 - s * s * (3 - 2 * s)
        return np.where(zrel >= 0.0, fall * self.depth / delta, 0.0)

    def velocity_enu(self, t: float, p) -> np.ndarray:
        u, _ = self.gate_speed(t)
        return self.field_enu(np.asarray(p, float)[None, :], u)[0]

    def _jacobian(self, t: float, p: np.ndarray, u: float) -> np.ndarray:
        """d v / d p [1/s] for the unit opening velocity, by central differences; reused while the vehicle stays
        within 5 cm and 50 ms of where it was computed."""
        c = self._jac
        if c is not None and abs(t - c[0]) < 0.05 and np.linalg.norm(p - c[1]) < 0.05:
            return c[2]
        e = 0.05
        pts = np.repeat(p[None, :], 6, 0)
        for k in range(3):
            pts[2 * k, k] += e
            pts[2 * k + 1, k] -= e
        v = self.field_enu(pts, 1.0)
        J = np.stack([(v[2 * k] - v[2 * k + 1]) / (2 * e) for k in range(3)], 1)
        self._jac = (t, p.copy(), J)
        return J

    def velocity_accel_ned(self, t: float, p_ned, v_ned) -> tuple[np.ndarray, np.ndarray]:
        """(water velocity, its rate along the vehicle's path) in earth NED at the vehicle ``p_ned`` moving at
        ``v_ned`` over the ground."""
        p = frames.position_ned_to_tank(p_ned, self.wl)
        u, du = self.gate_speed(t)
        unit = self.field_enu(p[None, :], 1.0)[0]
        v = u * unit
        a = du * unit + u * (self._jacobian(t, p, u) @ frames.vec_enu_ned(v_ned))
        return frames.vec_enu_ned(v), frames.vec_enu_ned(a)


def from_config(cfg: dict) -> GateFlow | None:
    """``site.flow`` of the config as a ``GateFlow`` (None without a site, or with ``site.flow.enabled`` false)."""
    site = cfg.get("site")
    if not isinstance(site, dict) or not (site.get("flow") or {}).get("enabled"):
        return None
    from physics import site_geometry
    from uw.config import get
    f = dict(site["flow"])
    law = law_from_dict({k: f[k] for k in ("speed_mps", "amplitude_mps", "period_s", "gust", "table") if k in f},
                        seed=int(cfg.get("seed", 0)))
    bed = site_geometry.seabed(cfg)
    return GateFlow(site_geometry.gate(cfg), get(cfg, "pool.size"), float(get(cfg, "pool.water_level")), bed.height,
                    law, ramp_s=float(f.get("ramp_s", 0.0)), spread=float(f.get("spread", 0.2)),
                    modes=int(f.get("modes", 160)))
