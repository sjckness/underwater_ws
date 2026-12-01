"""An open-sea site for the pool app (``--preset gate30``) in plain numpy: the seabed and every solid on it.

The config's ``site`` section (sim/config/pool/presets/size/gate30.yaml) replaces the tiled basin: an uneven, dirty
seabed (a heightfield) and, across the site, a concrete wall with a vertical-lift gate -- an opening of
``site.gate.opening_m`` between two steel U guides of ``site.gate.guide_thickness_m``, a barred leaf running in them,
a gantry with the hoist above -- plus rocks, broken concrete and junk.

Like ``physics.pool_geometry`` (which calls in here when the config has a ``site``) this is the one description of the
scene: ``sim/site_scene.py`` draws ``solids(cfg)`` and ``seabed(cfg)``, and the DVL's beams
(``pool_geometry.PoolBottom``) are cast at the same objects. No pxr, no Isaac, deterministic for ``seed``.

Frame: the pool's ENU, origin at a corner of the site, z up; z = 0 is the soft bound's floor, below the lowest point
of the seabed. The wall runs along x through the whole site at y = ``site.gate.y_m``; the guides and the leaf are on
its y < y_m face, the side the vehicle starts on.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass

import numpy as np

from uw.config import get

from .pool_geometry import Box, Cylinder, Sphere

WALL_FOOT_M = 0.6           # the wall, the sill and the guides go this far below z = 0: no gap under them anywhere
_CACHE: dict = {}


def enabled(cfg: dict) -> bool:
    return isinstance(cfg.get("site"), dict)


# ----------------------------------------------------------------------------------------------- the seabed

@dataclass(frozen=True)
class Seabed:
    """Heights ``z[j, i]`` at x = i * cell, y = j * cell over the footprint L x W, bilinear in between."""
    cell: float
    z: np.ndarray
    size: tuple                     # (L, W)

    def height(self, x, y):
        x = np.clip(np.asarray(x, float), 0.0, self.size[0]) / self.cell
        y = np.clip(np.asarray(y, float), 0.0, self.size[1]) / self.cell
        ny, nx = self.z.shape
        i = np.minimum(np.floor(x).astype(int), nx - 2)
        j = np.minimum(np.floor(y).astype(int), ny - 2)
        tx, ty = x - i, y - j
        z = self.z
        return ((z[j, i] * (1 - tx) + z[j, i + 1] * tx) * (1 - ty)
                + (z[j + 1, i] * (1 - tx) + z[j + 1, i + 1] * tx) * ty)

    def normal(self, x: float, y: float) -> np.ndarray:
        e = 0.5 * self.cell
        dzdx = (self.height(x + e, y) - self.height(x - e, y)) / (2 * e)
        dzdy = (self.height(x, y + e) - self.height(x, y - e)) / (2 * e)
        n = np.array([-float(dzdx), -float(dzdy), 1.0])
        return n / np.linalg.norm(n)

    def ray(self, o, d, t_max: float = 50.0):
        """First hit of a ray (unit ``d``) on the seabed from above, inside the footprint: (t, normal) or
        (inf, None). Sampled every half cell, then refined by secant steps inside the bracketing interval."""
        o = np.asarray(o, float)
        d = np.asarray(d, float)
        L, W = self.size
        if not (0.0 <= o[0] <= L and 0.0 <= o[1] <= W):
            return math.inf, None
        t_end = float(t_max)
        for k, lim in ((0, L), (1, W)):                         # leaving the footprint ends the search
            if abs(d[k]) > 1e-12:
                t_end = min(t_end, ((lim if d[k] > 0 else 0.0) - o[k]) / d[k])
        step = 0.5 * self.cell
        ts = np.arange(0.0, t_end + step, step)
        ts[-1] = min(ts[-1], t_end)
        p = o[None, :] + ts[:, None] * d[None, :]
        g = p[:, 2] - self.height(p[:, 0], p[:, 1])
        if g[0] <= 0.0:
            return math.inf, None                               # starting under the bed
        below = np.flatnonzero(g <= 0.0)
        if below.size == 0:
            return math.inf, None
        k = int(below[0])
        t0, t1, g0, g1 = float(ts[k - 1]), float(ts[k]), float(g[k - 1]), float(g[k])
        for _ in range(4):
            t = t0 + (t1 - t0) * g0 / (g0 - g1)
            q = o + t * d
            gt = float(q[2] - self.height(q[0], q[1]))
            if abs(gt) < 1e-5:
                break
            if gt > 0:
                t0, g0 = t, gt
            else:
                t1, g1 = t, gt
        q = o + t * d
        return t, self.normal(q[0], q[1])


def _value_noise(rng, X, Y, wavelength: float, extent) -> np.ndarray:
    """Smooth value noise of unit variance (roughly) on a lattice ``wavelength`` apart, sampled at X, Y."""
    nx = int(math.ceil(extent[0] / wavelength)) + 2
    ny = int(math.ceil(extent[1] / wavelength)) + 2
    g = rng.standard_normal((ny, nx))
    fx, fy = X / wavelength, Y / wavelength
    i, j = np.floor(fx).astype(int), np.floor(fy).astype(int)
    tx, ty = fx - i, fy - j
    tx, ty = tx * tx * (3 - 2 * tx), ty * ty * (3 - 2 * ty)
    return ((g[j, i] * (1 - tx) + g[j, i + 1] * tx) * (1 - ty)
            + (g[j + 1, i] * (1 - tx) + g[j + 1, i + 1] * tx) * ty)


def fbm(rng, X, Y, wavelength: float, octaves: int, extent) -> np.ndarray:
    out = np.zeros_like(X, dtype=float)
    amp, norm = 1.0, 0.0
    for k in range(octaves):
        out += amp * _value_noise(rng, X, Y, wavelength / 2 ** k, extent)
        norm += amp * amp
        amp *= 0.5
    return out / math.sqrt(norm)


def _key(cfg: dict) -> str:
    return json.dumps([get(cfg, "seed"), get(cfg, "pool.size"), cfg["site"]], sort_keys=True, default=str)


def seabed(cfg: dict) -> Seabed:
    """The seabed of ``site.seabed``: a mean level, a long swell, fBm lumps and holes, a few drag scars, the scour
    hole either side of the opening and silt heaped against the wall. Cached per config."""
    key = ("seabed", _key(cfg))
    if key in _CACHE:
        return _CACHE[key]
    L, W, _ = (float(v) for v in get(cfg, "pool.size"))
    sb = cfg["site"]["seabed"]
    g = gate(cfg)
    cell = float(sb["cell_m"])
    nx, ny = int(round(L / cell)) + 1, int(round(W / cell)) + 1
    X, Y = np.meshgrid(np.linspace(0.0, L, nx), np.linspace(0.0, W, ny))
    rng = np.random.default_rng([int(get(cfg, "seed")), 3001])
    ext = (L, W)
    z = np.full_like(X, float(sb["base_m"]))
    z += float(sb["swell_m"]) * _value_noise(rng, X, Y, float(sb["swell_wavelength_m"]), ext)
    z += float(sb["relief_m"]) * fbm(rng, X, Y, 4.0, 5, ext)
    for _ in range(4):                                          # drag scars (anchors, chains): straight grooves
        p = rng.uniform((0.0, 0.0), (L, W))
        a = rng.uniform(0, math.pi)
        dist = np.abs((X - p[0]) * math.sin(a) - (Y - p[1]) * math.cos(a))
        along = (X - p[0]) * math.cos(a) + (Y - p[1]) * math.sin(a)
        length = rng.uniform(4.0, 12.0)
        fade = np.clip(1.0 - np.abs(along) / length, 0.0, 1.0)
        z -= rng.uniform(0.08, 0.18) * np.exp(-(dist / 0.25) ** 2) * fade
        z += 0.05 * np.exp(-((dist - 0.45) / 0.2) ** 2) * fade    # the pushed-up lips
    xc, yg = g["xc"], g["y"]
    z -= float(sb["scour_m"]) * np.exp(-((X - xc) / (0.55 * g["opening"])) ** 2 - ((Y - yg) / 4.5) ** 2)
    off = np.clip(np.abs(X - xc) - g["opening"] / 2 - 1.0, 0.0, None)
    away = 1.0 - np.exp(-(off / 2.0) ** 2)
    to_face = np.minimum(np.abs(Y - g["y_front"]), np.abs(Y - g["y_back"]))
    z += float(sb["silt_bank_m"]) * away * np.exp(-(to_face / 1.6) ** 2)
    z = np.maximum(z, 0.05)
    out = Seabed(cell, z, (L, W))
    _CACHE[key] = out
    return out


# ------------------------------------------------------------------------------------------------ the gate

def gate(cfg: dict) -> dict:
    """The gate's numbers in site coordinates: the opening's edges, the wall's faces, the sill, the guides' slot,
    the leaf as it stands (``site.gate.open``)."""
    gc = cfg["site"]["gate"]
    xc, y = float(gc["x_m"]), float(gc["y_m"])
    W_o, H_o = float(gc["opening_m"]), float(gc["opening_height_m"])
    t = float(gc["wall_thickness_m"])
    gt, gap, depth = float(gc["guide_thickness_m"]), float(gc["guide_gap_m"]), float(gc["guide_depth_m"])
    sill = float(cfg["site"]["seabed"]["base_m"]) + 0.25        # stands proud of the scoured bed in front
    y_front = y - t / 2
    slot = (y_front - gt - gap, y_front - gt)                   # the slot between the two flanges, along y
    opening = max(0.0, min(1.0, float(gc["open"])))
    clearance = 0.03
    leaf_w = W_o + 2 * (depth - clearance)
    leaf_h = H_o + 0.4                                          # overlaps the lintel when closed
    leaf_z0 = sill + opening * H_o
    # with the gantry the guides go on above the wall, high enough to hold the leaf fully lifted
    guide_top = sill + (max(float(gc["wall_height_m"]) + 1.0, H_o + leaf_h + 0.8) if gc["gantry"]
                        else float(gc["wall_height_m"]))
    return {"xc": xc, "y": y, "opening": W_o, "opening_height": H_o, "thickness": t, "y_front": y_front,
            "y_back": y + t / 2, "sill": sill, "top": sill + float(gc["wall_height_m"]), "guide_t": gt,
            "slot": slot, "guide_depth": depth, "guide_top": guide_top, "leaf_w": leaf_w, "leaf_h": leaf_h,
            "leaf_z0": leaf_z0, "leaf_t": float(gc["leaf_thickness_m"]), "open": opening,
            "x_left": xc - W_o / 2, "x_right": xc + W_o / 2}


def _box(name, lo, hi, role, yaw=0.0) -> Box:
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return Box(name, tuple(((lo + hi) / 2).tolist()), tuple((hi - lo).tolist()), role, yaw)


def gate_solids(cfg: dict) -> list:
    L, W, _ = (float(v) for v in get(cfg, "pool.size"))
    gc = cfg["site"]["gate"]
    g = gate(cfg)
    xl, xr, yf, yb = g["x_left"], g["x_right"], g["y_front"], g["y_back"]
    foot = -WALL_FOOT_M
    out = [
        _box("site/wall/left", (0.0, yf, foot), (xl, yb, g["top"]), "wall"),
        _box("site/wall/right", (xr, yf, foot), (L, yb, g["top"]), "wall"),
        _box("site/wall/lintel", (xl, yf, g["sill"] + g["opening_height"]), (xr, yb, g["top"]), "wall"),
        _box("site/wall/sill", (xl, yf, foot), (xr, yb, g["sill"]), "wall"),
    ]
    gt, d = g["guide_t"], g["guide_depth"]
    s0, s1 = g["slot"]
    z0, z1 = g["sill"] - 0.3, g["guide_top"]
    for side, sign, edge in (("left", -1.0, xl), ("right", 1.0, xr)):
        # a U open towards the opening: the web outside, two flanges from the web to the opening's edge
        x_in, x_web = edge, edge + sign * d                     # flange tips at the opening's edge
        x_out = x_web + sign * gt
        lo_x, hi_x = min(x_in, x_web), max(x_in, x_web)        # flanges abut the web (no coplanar overlap)
        out.append(_box(f"site/guide_{side}/web", (min(x_web, x_out), s0 - gt, z0), (max(x_web, x_out), s1 + gt, z1),
                        "guide"))
        out.append(_box(f"site/guide_{side}/flange_front", (lo_x, s0 - gt, z0), (hi_x, s0, z1), "guide"))
        out.append(_box(f"site/guide_{side}/flange_back", (lo_x, s1, z0), (hi_x, s1 + gt, z1), "guide"))
    yc_slot = (s0 + s1) / 2
    if gc["gantry"]:
        xo_l, xo_r = xl - d - gt, xr + d + gt
        out.append(_box("site/gantry/beam", (xo_l - 0.2, s0 - gt - 0.1, z1), (xo_r + 0.2, s1 + gt + 0.1, z1 + 0.6),
                        "guide"))
        out.append(_box("site/gantry/hoist", (g["xc"] - 0.9, s0 - gt - 0.3, z1 + 0.6),
                        (g["xc"] + 0.9, s1 + gt + 0.3, z1 + 1.5), "guide"))
        leaf_top = g["leaf_z0"] + g["leaf_h"]
        for k, fx in enumerate((-0.25, 0.25)):                 # the hoist's two wire ropes down to the leaf's top
            length = z1 - leaf_top
            if length > 0.05:
                out.append(Cylinder(f"site/gantry/rope_{k}", (g["xc"] + fx * g["leaf_w"], yc_slot,
                                                               leaf_top + length / 2), 0.025, length, "Z", "gate"))
    out.extend(leaf_solids(cfg, g))
    return out


def leaf_solids(cfg: dict, g: dict) -> list:
    """The leaf: a perimeter frame, horizontal stiffeners and vertical bars (a grating: the water goes through)."""
    gc = cfg["site"]["gate"]
    fr = float(gc["leaf_frame_m"])
    lw, lh, lt = g["leaf_w"], g["leaf_h"], g["leaf_t"]
    x0, x1 = g["xc"] - lw / 2, g["xc"] + lw / 2
    s0, s1 = g["slot"]
    yc = (s0 + s1) / 2
    y0, y1 = yc - lt / 2, yc + lt / 2
    z0 = g["leaf_z0"]
    z1 = z0 + lh
    out = [
        _box("site/leaf/frame_bottom", (x0, y0, z0), (x1, y1, z0 + fr), "gate"),
        _box("site/leaf/frame_top", (x0, y0, z1 - fr), (x1, y1, z1), "gate"),
        _box("site/leaf/frame_left", (x0, y0, z0 + fr), (x0 + fr, y1, z1 - fr), "gate"),
        _box("site/leaf/frame_right", (x1 - fr, y0, z0 + fr), (x1, y1, z1 - fr), "gate"),
    ]
    pitch = float(gc["stiffener_pitch_m"])
    n_st = max(0, int(math.floor((lh - 2 * fr) / pitch - 1e-9)))
    span = (lh - 2 * fr) / (n_st + 1)
    for k in range(n_st):
        zc = z0 + fr + (k + 1) * span
        out.append(_box(f"site/leaf/stiffener_{k}", (x0 + fr, y0, zc - 0.1), (x1 - fr, y1, zc + 0.1), "gate"))
    bx, by = (float(v) for v in gc["bar_size_m"])
    bp = float(gc["bar_pitch_m"])
    inner = lw - 2 * fr
    n_bar = max(0, int(math.floor(inner / bp)) - 1)
    first = g["xc"] - (n_bar - 1) * bp / 2
    for k in range(n_bar):
        xb = first + k * bp
        out.append(_box(f"site/leaf/bar_{k:02d}", (xb - bx / 2, yc - by / 2, z0 + fr),
                        (xb + bx / 2, yc + by / 2, z1 - fr), "gate"))
    return out


# --------------------------------------------------------------------------------------- what lies around

def _free(x: float, y: float, g: dict, keep_corridor: bool, margin: float = 0.6) -> bool:
    """Off the wall, its guides and (``keep_corridor``) the passage through the opening."""
    if g["y_front"] - margin < y < g["y_back"] + margin:        # the wall
        return False
    reach = g["opening"] / 2 + g["guide_depth"] + g["guide_t"] + margin
    if abs(x - g["xc"]) < reach and g["slot"][0] - g["guide_t"] - margin < y < g["y_front"]:
        return False                                            # the guides and the leaf in front of it
    if keep_corridor and abs(x - g["xc"]) < g["opening"] / 2 + 0.3 and abs(y - g["y"]) < 6.0:
        return False
    return True


def scatter_solids(cfg: dict) -> list:
    """Rocks (spheres, partly buried), broken concrete (boxes, most at the foot of the wall) and junk: tyres, pipe
    lengths, planks, cans, rebar. Pipes and bars lie along x or y (the DVL's cylinders are axis-aligned)."""
    L, W, _ = (float(v) for v in get(cfg, "pool.size"))
    site = cfg["site"]
    g = gate(cfg)
    bed = seabed(cfg)
    rng = np.random.default_rng([int(get(cfg, "seed")), 3002])
    out: list = []

    def spot(near_wall: float = 0.0, corridor: bool = True, tries: int = 200):
        for _ in range(tries):
            if near_wall and rng.random() < near_wall:          # within 3 m of either face
                x = rng.uniform(0.5, L - 0.5)
                y = g["y_front"] - 0.9 - rng.exponential(1.2) if rng.random() < 0.6 else g["y_back"] + 0.6 + \
                    rng.exponential(1.2)
            else:
                x, y = rng.uniform(0.5, L - 0.5), rng.uniform(0.5, W - 0.5)
            if 0.3 < y < W - 0.3 and _free(x, y, g, corridor):
                return x, y
        return None

    r0, r1 = (float(v) for v in site["rocks"]["radius_m"])
    centres = [rng.uniform((2.0, 2.0), (L - 2.0, W - 2.0)) for _ in range(5)]
    for i in range(int(site["rocks"]["count"])):
        for _ in range(100):
            if rng.random() < 0.6:                              # clustered, the rest anywhere
                c = centres[rng.integers(len(centres))]
                x, y = c + rng.normal(0.0, 1.8, 2)
            else:
                x, y = rng.uniform(0.5, L - 0.5), rng.uniform(0.5, W - 0.5)
            if 0.5 < x < L - 0.5 and 0.5 < y < W - 0.5 and _free(x, y, g, True):
                break
        r = r0 + (r1 - r0) * rng.beta(1.3, 3.0)
        z = float(bed.height(x, y)) + r * rng.uniform(-0.45, 0.25)
        out.append(Sphere(f"site/rocks/rock_{i:02d}", (float(x), float(y), z), float(r), "rock"))

    s0, s1 = (float(v) for v in site["rubble"]["size_m"])
    for i in range(int(site["rubble"]["count"])):
        p = spot(near_wall=0.75)
        if p is None:
            continue
        sx = rng.uniform(s0, s1)
        size = (sx, sx * rng.uniform(0.4, 0.9), sx * rng.uniform(0.25, 0.6))
        z = float(bed.height(*p)) + size[2] * 0.3              # sunk by a fifth
        out.append(Box(f"site/rubble/block_{i:02d}", (p[0], p[1], z), size, "rubble", float(rng.uniform(0, 180))))

    deb = site["debris"]
    for i in range(int(deb["tires"])):
        p = spot()
        if p:
            out.append(Cylinder(f"site/debris/tire_{i}", (p[0], p[1], float(bed.height(*p)) + 0.06), 0.36, 0.24, "Z",
                                "tire"))
    for i in range(int(deb["pipes"])):
        p = spot(near_wall=0.3)
        if p:
            r, ln = rng.uniform(0.08, 0.25), rng.uniform(1.5, 4.0)
            out.append(Cylinder(f"site/debris/pipe_{i}", (p[0], p[1], float(bed.height(*p)) + 0.7 * r), float(r),
                                float(ln), "X" if rng.random() < 0.5 else "Y", "pipe"))
    for i in range(int(deb["planks"])):
        p = spot()
        if p:
            size = (rng.uniform(1.2, 3.2), rng.uniform(0.12, 0.25), rng.uniform(0.03, 0.06))
            out.append(Box(f"site/debris/plank_{i}", (p[0], p[1], float(bed.height(*p)) + size[2] * 0.3), size,
                           "plank", float(rng.uniform(0, 180))))
    for i in range(int(deb["cans"])):
        p = spot(corridor=False)
        if p:
            out.append(Cylinder(f"site/debris/can_{i:02d}", (p[0], p[1], float(bed.height(*p)) + 0.03), 0.033, 0.115,
                                "X" if rng.random() < 0.5 else "Y", "can"))
    for i in range(int(deb["rebar"])):
        p = spot(near_wall=0.8)
        if p:
            ln = rng.uniform(0.8, 3.0)
            out.append(Cylinder(f"site/debris/rebar_{i:02d}", (p[0], p[1], float(bed.height(*p)) + 0.03), 0.012,
                                float(ln), "X" if rng.random() < 0.5 else "Y", "rebar"))
    return out


def solids(cfg: dict) -> list:
    """Everything standing on the seabed: the wall and the gate, then what lies around. Cached per config."""
    key = ("solids", _key(cfg))
    if key not in _CACHE:
        _CACHE[key] = gate_solids(cfg) + scatter_solids(cfg)
    return list(_CACHE[key])
