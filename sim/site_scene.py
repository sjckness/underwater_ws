"""The open-sea site's USD stage (``--preset gate30``): the seabed, the wall with its gate, rocks, rubble, junk,
algae, and particles drifting in turbid water.

Called by ``sim.pool_scene.build`` instead of the tiled tank when the config has a ``site`` section. Geometry comes
from ``physics.site_geometry`` (the solids and the seabed the DVL's beams also hit); what is only visual lives here:
the procedural textures, the rock meshes, the algae, the marine snow and the floating debris. The water itself (colour,
attenuation, turbidity) is the pool's post-process, ``sim.camera_uw``, unchanged.

Needs pxr and numpy only, like ``sim.pool_scene``. ``build`` returns a ``SiteFx`` whose ``step(stage, t, focus)``
moves the particles and sways the algae; ``sim.pool`` calls it once a frame before rendering.
"""
from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdLux, Vt

from physics import pool_geometry, site_geometry
from physics.site_geometry import _value_noise, fbm
from uw.config import get

from . import pool_scene as ps
from .sinks import write_png
from .usd_scene import _bind, _look_at, _material, _matrix

FX = f"{ps.WORLD}/site_fx"                 # the instancers: algae, snow, debris
CONCRETE_UV_M = (16.0, 16.0)               # the wall texture: 16 m along the wall, z = 0..16 m up it
RUST_UV_M = 2.0


# ------------------------------------------------------------------------------------------------ textures

def _px_coords(n: int, extent_x: float, extent_y: float):
    """Pixel centres in metres; row 0 is the top of the image (t = 1 in USD's st)."""
    x = (np.arange(n) + 0.5) / n * extent_x
    y = (1.0 - (np.arange(n) + 0.5) / n) * extent_y
    return np.meshgrid(x, y)


def _smooth(a, lo, hi):
    t = np.clip((a - lo) / (hi - lo), 0.0, 1.0)
    return t * t * (3 - 2 * t)


def _mix(a, b, t):
    return a + (np.asarray(b, float) - a) * t[..., None]


def _to_u8(linear: np.ndarray) -> np.ndarray:
    return np.clip(np.round(ps._srgb(linear) * 255.0), 0, 255).astype(np.uint8)


def seabed_texture(cfg: dict, bed: site_geometry.Seabed, px: int) -> np.ndarray:
    """The seabed's albedo over the whole site: silt with mud patches, rippled sand, gravel and shell bits, darker fine
    sediment in the hollows and a dirty band of sludge along the wall."""
    L, W = bed.size
    X, Y = _px_coords(px, L, W)
    rng = np.random.default_rng([int(get(cfg, "seed")), 3101])
    ext = (L, W)
    silt = np.array([0.20, 0.175, 0.125])
    img = np.broadcast_to(silt, X.shape + (3,)).copy()
    img *= (1.0 + 0.18 * fbm(rng, X, Y, 2.0, 5, ext))[..., None]
    sand_t = _smooth(fbm(rng, X, Y, 6.0, 3, ext), 0.2, 0.9)
    warp = 0.6 * _value_noise(rng, X, Y, 1.5, ext)
    ripple = 0.5 + 0.5 * np.sin(2 * math.pi * (X * 0.8 + Y * 0.6) / 0.11 + warp * 6)
    sand = np.array([0.33, 0.29, 0.21]) * (0.88 + 0.12 * ripple)[..., None]
    img = img * (1 - sand_t[..., None]) + sand * sand_t[..., None]
    mud_t = _smooth(fbm(rng, X, Y, 3.0, 4, ext), 0.35, 0.8)
    img = _mix(img, (0.055, 0.055, 0.035), 0.85 * mud_t)
    h = bed.height(X, Y)
    rel = h - float(np.median(bed.z))
    img *= np.clip(1.0 + 0.25 * rel, 0.75, 1.15)[..., None]           # fine dark sediment in the hollows
    g = site_geometry.gate(cfg)
    near = np.minimum(np.abs(Y - g["y_front"]), np.abs(Y - g["y_back"]))
    img = _mix(img, (0.045, 0.04, 0.03), 0.7 * np.exp(-(near / 1.2) ** 2))
    film = _smooth(_value_noise(rng, X, Y, 1.2, ext), 0.6, 1.4)       # a green film of algae here and there
    img = _mix(img, (0.08, 0.11, 0.04), 0.5 * film)
    speck = rng.random(X.shape)
    img[speck > 0.996] = (0.45, 0.42, 0.36)                            # shell bits
    img[speck < 0.006] = (0.06, 0.055, 0.05)                           # gravel
    return _to_u8(img)


def concrete_texture(cfg: dict, px: int = 1024) -> np.ndarray:
    """Old sea-wall concrete over 16 x 16 m (u along the wall, v = z / 16): formwork joints, tie holes, leaching
    streaks, and fouling that thickens towards the seabed."""
    U, V = _px_coords(px, *CONCRETE_UV_M)              # V is the height z
    rng = np.random.default_rng([int(get(cfg, "seed")), 3102])
    ext = CONCRETE_UV_M
    img = np.broadcast_to(np.array([0.26, 0.255, 0.235]), U.shape + (3,)).copy()
    img *= (1.0 + 0.15 * fbm(rng, U, V, 1.5, 5, ext))[..., None]
    joint = np.abs(((V + 0.6) % 1.2) - 0.6) < 0.012                   # a pour every 1.2 m
    img[joint] *= 0.55
    ux, vz = (U % 1.0) - 0.5, ((V + 0.6) % 1.2) - 0.6                 # tie-rod holes
    img[(ux ** 2 + (vz - 0.3) ** 2) < 0.02 ** 2] *= 0.3
    streak = _value_noise(rng, U * 4.0, V * 0.15, 1.0, (ext[0] * 4, ext[1] * 0.15))
    img *= (1.0 + 0.12 * streak)[..., None]
    low = np.clip(1.0 - V / 14.0, 0.0, 1.0)                          # more growth near the bottom, some all the way up
    cover = _smooth(fbm(rng, U, V, 1.2, 4, ext) + 1.8 * low + 0.1, 0.0, 0.8)
    green = _mix(np.broadcast_to(np.array([0.045, 0.07, 0.025]), U.shape + (3,)).copy(), (0.10, 0.075, 0.03),
                 _smooth(_value_noise(rng, U, V, 0.7, ext), -0.5, 0.8))
    img = img * (1 - cover[..., None]) + green * cover[..., None]
    slime = _value_noise(rng, U * 5.0, V * 0.25, 1.0, (ext[0] * 5, ext[1] * 0.25))    # dark run-off streaks
    img *= np.clip(1.0 - 0.35 * _smooth(slime, 0.3, 1.2), 0.5, 1.0)[..., None]
    mus = _smooth(fbm(rng, U, V, 0.5, 3, ext) + 1.2 * low - 0.9, 0.0, 0.4)           # mussel beds, black-blue
    img = _mix(img, (0.02, 0.025, 0.035), 0.9 * mus)
    sponge = _smooth(_value_noise(rng, U, V, 0.35, ext), 1.3, 1.8)
    img = _mix(img, (0.36, 0.15, 0.04), 0.8 * sponge)                                 # orange encrusting sponge
    speck = rng.random(U.shape)
    img[(speck > 0.97 - 0.04 * low)] = (0.40, 0.38, 0.33)             # barnacle shells
    return _to_u8(img)


def rust_texture(cfg: dict, px: int = 512) -> np.ndarray:
    """Corroded steel over 2 x 2 m: rust of two shades, flakes of the old yellow paint, dark run-off, weed."""
    U, V = _px_coords(px, RUST_UV_M, RUST_UV_M)
    rng = np.random.default_rng([int(get(cfg, "seed")), 3103])
    ext = (RUST_UV_M, RUST_UV_M)
    t = _smooth(fbm(rng, U, V, 0.4, 5, ext), -0.6, 0.8)
    img = _mix(np.broadcast_to(np.array([0.13, 0.055, 0.025]), U.shape + (3,)).copy(), (0.30, 0.12, 0.04), t)
    paint = _smooth(fbm(rng, U, V, 0.25, 4, ext), 0.55, 0.75)
    img = _mix(img, (0.42, 0.36, 0.16), 0.8 * paint)
    run = _value_noise(rng, U * 6.0, V * 0.3, 1.0, (ext[0] * 6, ext[1] * 0.3))
    img *= np.clip(1.0 + 0.2 * run, 0.6, 1.3)[..., None]
    weed = _smooth(fbm(rng, U, V, 0.6, 3, ext), 0.15, 0.7)
    img = _mix(img, (0.05, 0.07, 0.025), 0.85 * weed)                  # weed and slime over most of it
    mud = _smooth(fbm(rng, U, V, 0.3, 3, ext), 0.4, 0.8)
    img = _mix(img, (0.10, 0.085, 0.06), 0.6 * mud)                   # silt caught in the growth
    speck = rng.random(U.shape)
    img[speck > 0.975] = (0.38, 0.36, 0.31)                           # barnacle shells
    return _to_u8(img)


def _texture(texture_dir: Path, name: str, cfg: dict, make) -> Path:
    """Write a texture once per config (the name carries a hash of what it depends on)."""
    key = hashlib.sha1(json.dumps([get(cfg, "seed"), cfg["site"], get(cfg, "pool.size"), name],
                                  sort_keys=True, default=str).encode()).hexdigest()[:10]
    path = texture_dir / f"site_{name}_{key}.png"
    if not path.is_file():
        texture_dir.mkdir(parents=True, exist_ok=True)
        write_png(path, make())
    return path


# ------------------------------------------------------------------------------------------------ meshes

def _mesh(stage, path: str, points, counts, indices, st=None, st_interp=UsdGeom.Tokens.faceVarying, normals=None,
          colors=None):
    points = np.ascontiguousarray(points, np.float32)
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr().Set(Vt.Vec3fArray.FromNumpy(points))
    m.CreateFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.ascontiguousarray(counts, np.int32)))
    m.CreateFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(np.ascontiguousarray(indices, np.int32).ravel()))
    m.CreateSubdivisionSchemeAttr().Set(UsdGeom.Tokens.none)
    m.CreateDoubleSidedAttr().Set(True)
    lo, hi = points.min(0), points.max(0)
    m.CreateExtentAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*map(float, lo)), Gf.Vec3f(*map(float, hi))]))
    pv = UsdGeom.PrimvarsAPI(m)
    if st is not None:
        p = pv.CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, st_interp)
        p.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(st, np.float32)))
    if normals is not None:
        m.CreateNormalsAttr().Set(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(normals, np.float32)))
        m.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    if colors is not None:
        c = m.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)
        c.Set(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(colors, np.float32)))
    return m


def _vertex_normals(points: np.ndarray, tris: np.ndarray) -> np.ndarray:
    fn = np.cross(points[tris[:, 1]] - points[tris[:, 0]], points[tris[:, 2]] - points[tris[:, 0]])
    n = np.zeros_like(points)
    for k in range(3):
        np.add.at(n, tris[:, k], fn)
    return n / (np.linalg.norm(n, axis=1, keepdims=True) + 1e-12)


_BOX_FACES = ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))


def box_mesh(stage, path: str, box: pool_geometry.Box, uv_m):
    """A box solid as a mesh in site coordinates with world-projected st: on the sides u runs along the face and
    v = z / uv_m[1] (so a texture can change with the height), on top and bottom (x, y) / uv_m[0]."""
    h = np.asarray(box.size, float) / 2
    a = math.radians(box.yaw_deg)
    rot = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
    local = np.array([[sx, sy, sz] for sz in (-1, 1) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]) * h
    pts = local @ rot.T + np.asarray(box.center, float)
    st = []
    for f in _BOX_FACES:
        c = pts[list(f)]
        n = np.cross(c[1] - c[0], c[2] - c[0])
        n /= np.linalg.norm(n) + 1e-12
        if abs(n[2]) > 0.5:
            st.extend(c[:, :2] / uv_m[0])
        else:
            tang = np.array([-n[1], n[0]])
            st.extend(np.stack([c[:, :2] @ tang / uv_m[0], c[:, 2] / uv_m[1]], 1))
    return _mesh(stage, path, pts, [4] * 6, np.array(_BOX_FACES), st=np.array(st))


def cylinder_mesh(stage, path: str, center, radius: float, length: float, axis: str, segments: int = 20,
                  uv_m: float = RUST_UV_M):
    """A closed cylinder along a coordinate axis, smooth sides, st wrapping around it."""
    k = {"X": 0, "Y": 1, "Z": 2}[axis]
    p, q = [i for i in range(3) if i != k]
    ang = np.linspace(0, 2 * math.pi, segments + 1)
    pts, nrm, st = [], [], []
    for s in (-0.5, 0.5):                                               # the side rings (the seam duplicated)
        for a in ang:
            v = np.zeros(3)
            v[p], v[q], v[k] = radius * math.cos(a), radius * math.sin(a), s * length
            n = np.zeros(3)
            n[p], n[q] = math.cos(a), math.sin(a)
            pts.append(v)
            nrm.append(n)
            st.append((a * radius / uv_m, (s + 0.5) * length / uv_m))
    m = segments + 1
    faces = [(i, i + 1, m + i + 1, m + i) for i in range(segments)]
    counts = [4] * segments
    for s, sign in ((-0.5, -1.0), (0.5, 1.0)):                          # caps
        base = len(pts)
        for a in ang[:-1]:
            v = np.zeros(3)
            v[p], v[q], v[k] = radius * math.cos(a), radius * math.sin(a), s * length
            n = np.zeros(3)
            n[k] = sign
            pts.append(v)
            nrm.append(n)
            st.append((0.5 + 0.5 * math.cos(a) * radius / uv_m, 0.5 + 0.5 * math.sin(a) * radius / uv_m))
        ring = list(range(base, base + segments))
        faces.append(tuple(ring if sign > 0 else ring[::-1]))
        counts.append(segments)
    pts = np.array(pts) + np.asarray(center, float)
    return _mesh(stage, path, pts, counts, np.concatenate([np.asarray(f) for f in faces]), st=np.array(st),
                 st_interp=UsdGeom.Tokens.vertex, normals=np.array(nrm))


def torus_mesh(stage, path: str, center, major: float, minor: float, nu: int = 28, nv: int = 12):
    """A tyre lying flat (axis z)."""
    u = np.linspace(0, 2 * math.pi, nu, endpoint=False)
    v = np.linspace(0, 2 * math.pi, nv, endpoint=False)
    U, V = np.meshgrid(u, v, indexing="ij")
    r = major + minor * np.cos(V)
    pts = np.stack([r * np.cos(U), r * np.sin(U), minor * 0.85 * np.sin(V)], -1).reshape(-1, 3)
    nrm = np.stack([np.cos(V) * np.cos(U), np.cos(V) * np.sin(U), np.sin(V)], -1).reshape(-1, 3)
    faces = [(i * nv + j, ((i + 1) % nu) * nv + j, ((i + 1) % nu) * nv + (j + 1) % nv, i * nv + (j + 1) % nv)
             for i in range(nu) for j in range(nv)]
    return _mesh(stage, path, pts + np.asarray(center, float), [4] * len(faces), np.array(faces), normals=nrm)


def icosphere(subdiv: int = 2):
    t = (1 + 5 ** 0.5) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t),
         (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6),
         (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10),
         (8, 6, 7), (9, 8, 1)]
    verts = [np.array(p, float) / np.linalg.norm(p) for p in v]
    for _ in range(subdiv):
        cache, nf = {}, []

        def mid(a, b):
            key = (min(a, b), max(a, b))
            if key not in cache:
                m = verts[a] + verts[b]
                verts.append(m / np.linalg.norm(m))
                cache[key] = len(verts) - 1
            return cache[key]
        for a, b, c in f:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            nf += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        f = nf
    return np.array(verts), np.array(f)


def rock_shape(rng, radius: float):
    """A lumpy, slightly flattened boulder whose mean radius is ``radius`` (the DVL's sphere), with vertex colours:
    grey-brown stone, darker underneath, green on what faces up."""
    v, f = icosphere(2)
    r = np.ones(len(v))
    for _ in range(9):                                                  # facets and bulges
        c = rng.normal(size=3)
        c /= np.linalg.norm(c)
        r += rng.uniform(-0.12, 0.16) * np.clip(v @ c, 0, None) ** 3
    r += 0.04 * rng.normal(size=len(v))
    pts = v * r[:, None]
    pts[:, 2] *= rng.uniform(0.6, 0.9)
    pts *= radius / np.mean(np.linalg.norm(pts, axis=1))
    n = _vertex_normals(pts, f)
    base = np.array([0.17, 0.155, 0.13]) * rng.uniform(0.7, 1.25) + rng.normal(0, 0.012, 3)
    shade = np.clip(0.75 + 0.3 * n[:, 2], 0.45, 1.05)
    col = base[None, :] * shade[:, None] * (1 + 0.12 * rng.normal(size=(len(v), 1)))
    up = _smooth(n[:, 2] + 0.15 * rng.normal(size=len(v)), 0.35, 0.85)
    col = col * (1 - up[:, None]) + np.array([0.06, 0.09, 0.03]) * up[:, None]
    return pts, f, n, np.clip(col, 0, 1)


def ribbon(n: int, width, bend: float, twist: float, droop: float = 0.0, along=(0.0, 0.0, 1.0)):
    """A tapered strip from the origin, unit length along ``along`` (z or x), ``n`` segments: algae blades and weed."""
    s = np.linspace(0.0, 1.0, n + 1)
    w = np.interp(s, np.linspace(0, 1, len(width)), width)
    spine = np.zeros((n + 1, 3))
    if along[2]:
        spine[:, 2], spine[:, 0] = s, bend * s ** 2
        side0 = np.array([1.0, 0.0, 0.0])
        rot_axis = 2
    else:
        spine[:, 0], spine[:, 2] = s, -droop * s ** 2 + bend * s
        side0 = np.array([0.0, 1.0, 0.0])
        rot_axis = 0
    pts = []
    for i in range(n + 1):
        a = twist * s[i]
        c, sn = math.cos(a), math.sin(a)
        if rot_axis == 2:
            side = np.array([c * side0[0], sn, 0.0])
        else:
            side = np.array([0.0, c, sn])
        pts += [spine[i] - side * w[i] / 2, spine[i] + side * w[i] / 2]
    faces = [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(n)]
    return np.array(pts), np.array(faces), s


def heightfield_mesh(stage, path: str, bed: site_geometry.Seabed):
    ny, nx = bed.z.shape
    L, W = bed.size
    X, Y = np.meshgrid(np.linspace(0, L, nx), np.linspace(0, W, ny))
    pts = np.stack([X, Y, bed.z], -1).reshape(-1, 3)
    i, j = np.meshgrid(np.arange(nx - 1), np.arange(ny - 1))
    a = (j * nx + i).ravel()
    quads = np.stack([a, a + 1, a + nx + 1, a + nx], 1)
    gy, gx = np.gradient(bed.z, bed.cell)
    nrm = np.stack([-gx, -gy, np.ones_like(gx)], -1).reshape(-1, 3)
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True)
    st = np.stack([X / L, Y / W], -1).reshape(-1, 2)
    return _mesh(stage, path, pts, np.full(len(quads), 4), quads, st=st, st_interp=UsdGeom.Tokens.vertex, normals=nrm)


# ------------------------------------------------------------------------------------------------ quaternions

def q_axis_angle(axis, angle):
    """(N, 4) w, x, y, z."""
    axis = np.asarray(axis, float)
    axis = axis / (np.linalg.norm(axis, axis=-1, keepdims=True) + 1e-12)
    h = np.asarray(angle, float)[..., None] / 2
    return np.concatenate([np.cos(h), axis * np.sin(h)], -1)


def q_mul(a, b):
    w1, x1, y1, z1 = np.moveaxis(a, -1, 0)
    w2, x2, y2, z2 = np.moveaxis(b, -1, 0)
    return np.stack([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2], -1)


def quath(q) -> Vt.QuathArray:
    """w, x, y, z -> USD's half quaternions (laid out i, j, k, real)."""
    q = np.asarray(q, float)
    return Vt.QuathArray.FromNumpy(np.ascontiguousarray(q[:, [1, 2, 3, 0]], np.float16))


def vec3f(p) -> Vt.Vec3fArray:
    return Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(p, np.float32))


# ------------------------------------------------------------------------------------------------ the stage

@dataclass
class _Swaying:
    inst: UsdGeom.PointInstancer
    q0: np.ndarray
    axis: np.ndarray
    phase: np.ndarray
    amp: np.ndarray                     # radians
    bias: float
    omega: float


@dataclass
class _Cloud:
    """Particles carried by the water: integrated every frame, put back somewhere sensible when they leave."""
    inst: UsdGeom.PointInstancer
    p: np.ndarray                       # (N, 3) current positions
    vel: np.ndarray                     # (N, 3) own motion on top of the water's (sinking, rising, drift)
    amp: np.ndarray                     # (N, 3) wander amplitude [m]
    omega: np.ndarray                   # (N, 3)
    phase: np.ndarray                   # (N, 3)
    rot_axis: np.ndarray
    rot_rate: np.ndarray
    respawn: object                     # f(mask, rng, u) -> new positions for the masked particles
    keep: object                        # f(p) -> bool mask of the particles that may stay where they are
    age: np.ndarray = None
    life: np.ndarray = None             # seconds; None: forever


class SiteFx:
    """The site's moving parts: ``step(stage, t, focus, gate_u)`` once a frame. ``t`` seconds, ``focus`` the
    vehicle's position (the marine snow lives in a box around it), ``gate_u`` the gate's opening velocity as the
    physics process has it (None: the config's law at ``t``, as for still renders)."""

    def __init__(self, enabled: bool, flow=None, background=(0.0, 0.0, 0.0), seed: int = 0):
        self.enabled = enabled
        self.flow = flow                                    # vehicles.common.gate_flow.GateFlow, or None
        self.background = np.asarray(background, float)     # the uniform drift (site.drift.mean_mps + current)
        self.clouds: list[_Cloud] = []
        self.snow: dict | None = None
        self.swaying: list[_Swaying] = []
        self.rng = np.random.default_rng([int(seed), 3501])
        self._t = None
        self.gate_u = 0.0

    def water(self, p: np.ndarray) -> np.ndarray:
        v = np.broadcast_to(self.background, p.shape).copy()
        if self.flow is not None and self.gate_u != 0.0:
            v += self.flow.field_enu(p, self.gate_u)
        return v

    def step(self, stage, t: float, focus=(0.0, 0.0, 0.0), gate_u: float | None = None) -> None:
        if self.flow is not None:
            self.gate_u = float(self.flow.gate_speed(t)[0] if gate_u is None else gate_u)
        if not self.enabled:
            t = 0.0
        dt = 0.0 if self._t is None else float(np.clip(t - self._t, 0.0, 0.1))
        if self._t is not None and dt == 0.0 and not self.enabled:
            return
        self._t = t
        for c in self.clouds:
            wander = c.amp * c.omega * np.cos(c.omega * t + c.phase)          # d/dt of amp sin(omega t + phase)
            c.p += (self.water(c.p) + c.vel + wander) * dt
            out = ~c.keep(c.p)
            if c.life is not None:
                c.age += dt
                out |= c.age > c.life
                c.age[out] = 0.0
            if np.any(out):
                c.p[out] = c.respawn(out, self.rng, self.gate_u)
            c.inst.GetPositionsAttr().Set(vec3f(c.p))
            c.inst.GetOrientationsAttr().Set(quath(q_axis_angle(c.rot_axis, c.rot_rate * t + c.phase[:, 0])))
        if self.snow is not None:
            s = self.snow
            s["p"] += (self.water(s["p"]) + s["vel"]) * dt
            c = np.asarray(focus, float)
            B = s["box"]
            s["p"] = c + np.mod(s["p"] - c + B / 2, B) - B / 2                  # world-fixed, recycled at the faces
            s["inst"].GetPositionsAttr().Set(vec3f(s["p"]))
        for w in self.swaying:
            ang = w.bias + w.amp * np.sin(w.omega * t + w.phase)
            w.inst.GetOrientationsAttr().Set(quath(q_mul(q_axis_angle(w.axis, ang), w.q0)))


def build(stage, cfg: dict, texture_dir: Path) -> SiteFx:
    """The site under /World/pool and /World/site_fx; returns its animator."""
    UsdGeom.Xform.Define(stage, ps.POOL)
    bed = site_geometry.seabed(cfg)
    px = int(cfg["site"]["seabed"]["texture_px"])
    sea_png = _texture(texture_dir, "seabed", cfg, lambda: seabed_texture(cfg, bed, px))
    _bind(heightfield_mesh(stage, f"{ps.POOL}/seabed", bed), ps._surface(stage, f"{ps.LOOKS}/seabed", None, 0.95,
                                                                         texture=sea_png))
    _solids(stage, cfg, texture_dir)
    L, W, _ = (float(v) for v in get(cfg, "pool.size"))
    if get(cfg, "water.surface"):
        ps.water_surface(stage, L, W, float(get(cfg, "pool.water_level")))
    _lights(stage, cfg)
    from vehicles.common import gate_flow
    cur, cdir = float(get(cfg, "current.speed_mps")), math.radians(float(get(cfg, "current.direction_deg")))
    background = (float(cfg["site"]["drift"]["mean_mps"]) + cur * math.cos(cdir), cur * math.sin(cdir), 0.0)
    fx = SiteFx(bool(cfg["site"]["drift"]["enabled"]), gate_flow.from_config(cfg), background, int(get(cfg, "seed")))
    UsdGeom.Xform.Define(stage, FX)
    _algae(stage, cfg, fx)
    _fouling(stage, cfg, fx, np.random.default_rng([int(get(cfg, "seed")), 3302]))
    _drift(stage, cfg, fx)
    return fx


def _solids(stage, cfg: dict, texture_dir: Path) -> None:
    concrete = ps._surface(stage, f"{ps.LOOKS}/site_concrete", None, 0.9,
                           texture=_texture(texture_dir, "concrete", cfg, lambda: concrete_texture(cfg)))
    rust = ps._surface(stage, f"{ps.LOOKS}/site_rust", None, 0.75, metallic=0.25,
                       texture=_texture(texture_dir, "rust", cfg, lambda: rust_texture(cfg)))
    looks = {"wall": concrete, "rubble": concrete, "guide": rust, "gate": rust, "pipe": rust, "can": rust,
             "rebar": rust,
             "rock": _material(stage, f"{ps.LOOKS}/site_rock", (0.15, 0.14, 0.12), 0.95, 0.0, vertex_color=True),
             "tire": ps._surface(stage, f"{ps.LOOKS}/site_rubber", (0.025, 0.025, 0.025), 0.8),
             "plank": ps._surface(stage, f"{ps.LOOKS}/site_wood", (0.13, 0.10, 0.065), 0.9)}
    objects = {s.name: pl for pl, s in pool_geometry.placed_objects(cfg)}
    rng = np.random.default_rng([int(get(cfg, "seed")), 3201])
    for solid in pool_geometry.solids(cfg):
        path = f"{ps.POOL}/{solid.name}"
        if solid.name in objects:                                       # the COCO junk and the diver
            if not ps._object_asset(stage, path, objects[solid.name]):
                prim = _plain_solid(stage, path, solid)
                _bind(prim, ps._prop_look(stage, solid.role, texture_dir))
                ps.label(prim.GetPrim(), objects[solid.name]["coco"])
            continue
        look = looks.get(solid.role)
        if solid.role == "rock":
            pts, f, n, col = rock_shape(rng, solid.radius)
            prim = _mesh(stage, path, pts + np.asarray(solid.center), np.full(len(f), 3), f, normals=n, colors=col)
        elif solid.role == "tire":
            prim = torus_mesh(stage, path, solid.center, solid.radius - 0.11, 0.11)
        elif isinstance(solid, pool_geometry.Box):
            prim = box_mesh(stage, path, solid, CONCRETE_UV_M if look is concrete else (RUST_UV_M, RUST_UV_M))
        elif isinstance(solid, pool_geometry.Cylinder):
            prim = cylinder_mesh(stage, path, solid.center, solid.radius, solid.length, solid.axis,
                                 segments=8 if solid.radius < 0.05 else 20)
        else:
            prim = _plain_solid(stage, path, solid)
        if look is None:
            look = ps._prop_look(stage, solid.role, texture_dir)
        _bind(prim, look)


def _plain_solid(stage, path, solid):
    if isinstance(solid, pool_geometry.Box):
        return ps._box(stage, path, solid.center, solid.size, ps._rot_z(math.radians(solid.yaw_deg)))
    if isinstance(solid, pool_geometry.Sphere):
        prim = UsdGeom.Sphere.Define(stage, path)
        prim.CreateRadiusAttr(float(solid.radius))
        UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(*map(float, solid.center)))
        return prim
    if isinstance(solid, pool_geometry.Cylinder):
        return ps._cylinder(stage, path, solid.center, solid.radius, solid.length, axis=solid.axis)
    c = np.asarray(solid.corners, float)
    return ps._quad(stage, path, c, float(np.linalg.norm(c[1] - c[0])))


def _lights(stage, cfg: dict) -> None:
    sun = cfg["site"]["sun"]
    el, az = math.radians(float(sun["elevation_deg"])), math.radians(float(sun["azimuth_deg"]))
    towards_sun = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    light = UsdLux.DistantLight.Define(stage, f"{ps.WORLD}/sun")
    light.CreateIntensityAttr(float(sun["intensity"]))
    light.CreateAngleAttr(float(sun["angle_deg"]))
    light.CreateColorAttr(Gf.Vec3f(*map(float, sun["color"])))
    UsdGeom.Xformable(light).AddTransformOp().Set(_matrix(_look_at(towards_sun, (0.0, 0.0, 0.0)), (0.0, 0.0, 0.0)))
    dome = float(get(cfg, "lights.dome"))
    if dome > 0:
        d = UsdLux.DomeLight.Define(stage, f"{ps.WORLD}/dome")
        d.CreateIntensityAttr(dome)
        d.CreateColorAttr(Gf.Vec3f(0.55, 0.85, 0.80))                   # the light that reaches 25 m is green-blue


def _instancer(stage, path: str, protos: list, proto_indices, positions, orientations, scales):
    """A PointInstancer with its prototypes (path, mesh-builder, material) under it."""
    inst = UsdGeom.PointInstancer.Define(stage, path)
    targets = []
    for name, make, look in protos:
        p = f"{path}/protos/{name}"
        prim = make(p)
        _bind(prim, look)
        targets.append(prim.GetPath())
    inst.CreatePrototypesRel().SetTargets(targets)
    inst.CreateProtoIndicesAttr().Set(Vt.IntArray.FromNumpy(np.ascontiguousarray(proto_indices, np.int32)))
    inst.CreatePositionsAttr().Set(vec3f(positions))
    inst.CreateOrientationsAttr().Set(quath(orientations))
    inst.CreateScalesAttr().Set(vec3f(scales))
    return inst


def _yaw_to(normal_xy) -> np.ndarray:
    n = np.asarray(normal_xy, float)
    return np.arctan2(n[..., 1], n[..., 0])


def _algae(stage, cfg: dict, fx: SiteFx) -> None:
    """Kelp-like blades in clumps on the seabed (the weed on the structures is ``_fouling``'s)."""
    al = cfg["site"]["algae"]
    L, W, _ = (float(v) for v in get(cfg, "pool.size"))
    g = site_geometry.gate(cfg)
    bed = site_geometry.seabed(cfg)
    rng = np.random.default_rng([int(get(cfg, "seed")), 3301])
    sway = math.radians(float(al["sway_deg"]))
    omega = 2 * math.pi / float(al["sway_period_s"])

    roots, q0, scales = [], [], []
    for _ in range(int(al["kelp_clumps"])):
        for _ in range(100):
            c = rng.uniform((1.0, 1.0), (L - 1.0, W - 1.0))
            if site_geometry._free(c[0], c[1], g, True, margin=1.0):
                break
        n = int(rng.integers(al["blades_per_clump"][0], al["blades_per_clump"][1] + 1))
        l0, l1 = (float(v) for v in al["blade_length_m"])
        for _ in range(n):
            p = c + rng.normal(0.0, 0.25, 2)
            roots.append((p[0], p[1], float(bed.height(*p)) - 0.03))
            yaw = q_axis_angle([0, 0, 1], rng.uniform(0, 2 * math.pi))
            lean = q_axis_angle(np.append(rng.normal(size=2), 0.0), rng.uniform(0.0, 0.35))
            q0.append(q_mul(lean, yaw))
            wscale = rng.uniform(0.7, 1.4)
            scales.append((wscale, wscale, l0 + (l1 - l0) * rng.beta(1.6, 2.2)))
    blade_pts, blade_f, s = ribbon(10, (0.03, 0.10, 0.12, 0.08, 0.015), bend=0.18, twist=1.2)
    col = np.array([0.09, 0.07, 0.025]) * (1 - s[:, None]) + np.array([0.15, 0.17, 0.045]) * s[:, None]
    col = np.repeat(col, 2, axis=0)
    kelp_look = _material(stage, f"{ps.LOOKS}/site_kelp", (0.12, 0.12, 0.04), 0.55, 0.0, vertex_color=True)
    if roots:
        q0 = np.array(q0)
        inst = _instancer(stage, f"{FX}/kelp",
                          [("blade", lambda p: _mesh(stage, p, blade_pts, [4] * len(blade_f), blade_f, colors=col),
                            kelp_look)],
                          np.zeros(len(roots)), np.array(roots), q0, np.array(scales))
        fx.swaying.append(_Swaying(inst, q0, np.tile([0.0, 1.0, 0.0], (len(roots), 1)), rng.uniform(0, 2 * math.pi,
                                   len(roots)) + 0.15 * np.array(roots)[:, 0], sway * rng.uniform(0.6, 1.2, len(roots)),
                                   0.25 * sway, omega))



# ------------------------------------------------------------------------------------------------ fouling

FOULED_ROLES = {"wall": 1.0, "guide": 3.0, "gate": 3.0, "rubble": 1.5, "pipe": 2.0, "tire": 1.0, "plank": 0.6}


def surface_samples(cfg: dict, n: int, rng, up_bias: float = 0.0):
    """``n`` points on the structures' surfaces with their outward normals, area-weighted, more on the steel than on
    the concrete (``FOULED_ROLES``), thinning out with height above the seabed (``site.fouling.low_bias_m``), never
    under the seabed or inside another solid. ``up_bias`` > 0 favours faces looking up (silt, sponges)."""
    bed = site_geometry.seabed(cfg)
    fo = cfg["site"]["fouling"]
    faces = []                                          # (corner, edge u, edge v, normal, weight)
    boxes = []
    for sld in site_geometry.solids(cfg):
        w = FOULED_ROLES.get(sld.role)
        if w is None:
            continue
        if isinstance(sld, pool_geometry.Box):
            c, h = np.asarray(sld.center, float), np.asarray(sld.size, float) / 2
            a = math.radians(sld.yaw_deg)
            R = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])
            boxes.append((c, h, R))
            for k in range(3):
                i, j = [m for m in range(3) if m != k]
                for sg in (-1.0, 1.0):
                    nrm = R[:, k] * sg
                    o = c + R[:, k] * sg * h[k] - R[:, i] * h[i] - R[:, j] * h[j]
                    faces.append((o, R[:, i] * 2 * h[i], R[:, j] * 2 * h[j], nrm, w))
        elif isinstance(sld, pool_geometry.Cylinder):                   # the sides, as 8 strips
            k = {"X": 0, "Y": 1, "Z": 2}[sld.axis]
            i, j = [m for m in range(3) if m != k]
            ax = np.eye(3)[k]
            for q in range(8):
                ang = 2 * math.pi * (q + 0.5) / 8
                nrm = math.cos(ang) * np.eye(3)[i] + math.sin(ang) * np.eye(3)[j]
                tang = np.cross(ax, nrm)
                width = 2 * math.pi * sld.radius / 8
                o = np.asarray(sld.center) + nrm * sld.radius - ax * sld.length / 2 - tang * width / 2
                faces.append((o, ax * sld.length, tang * width, nrm, w))
    area = np.array([np.linalg.norm(np.cross(f[1], f[2])) * f[4] * (1 + up_bias * max(f[3][2], 0)) for f in faces])
    pick = rng.choice(len(faces), size=4 * n, p=area / area.sum())
    uv = rng.random((4 * n, 2))
    P = np.array([faces[f][0] + uv[m, 0] * faces[f][1] + uv[m, 1] * faces[f][2] for m, f in enumerate(pick)])
    N = np.array([faces[f][3] for f in pick])
    zb = bed.height(P[:, 0], P[:, 1])
    keep = P[:, 2] > zb + 0.02
    keep &= rng.random(len(P)) < np.exp(-np.clip(P[:, 2] - zb, 0, None) / float(fo["low_bias_m"]))
    probe = P + 0.03 * N                                                # not buried in a neighbour (wall/guide)
    for c, h, R in boxes:
        loc = (probe - c) @ R
        keep &= ~np.all(np.abs(loc) < h - 1e-4, axis=1)
    L, W, _ = (float(v) for v in get(cfg, "pool.size"))
    keep &= (P[:, 0] > 0.02) & (P[:, 0] < L - 0.02) & (P[:, 1] > 0.02) & (P[:, 1] < W - 0.02)
    P, N = P[keep][:n], N[keep][:n]
    return P, N


def q_x_to(normals, rng) -> np.ndarray:
    """Quaternions turning +x onto each normal, with a random roll about it."""
    n = np.asarray(normals, float)
    x = np.array([1.0, 0.0, 0.0])
    axis = np.cross(np.broadcast_to(x, n.shape), n)
    s = np.linalg.norm(axis, axis=1)
    c = n @ x
    ang = np.arctan2(s, c)
    axis = np.where(s[:, None] > 1e-8, axis, np.array([0.0, 0.0, 1.0]))
    q = q_axis_angle(axis, ang)
    roll = q_axis_angle(np.broadcast_to(x, n.shape), rng.uniform(0, 2 * math.pi, len(n)))
    return q_mul(q, roll)


def _fouling(stage, cfg: dict, fx: SiteFx, rng) -> None:
    """What grows on the wall, the guides, the leaf, the rubble and the junk: barnacles, mussel clumps, sponges,
    weed hanging in tufts, and silt settled on every ledge. Visual only (a few centimetres: the DVL ignores it)."""
    fo = cfg["site"]["fouling"]
    al = cfg["site"]["algae"]
    sway = math.radians(float(al["sway_deg"]))
    omega = 2 * math.pi / float(al["sway_period_s"])

    # barnacles: little volcanoes, +x out of the surface
    def barnacle(p):
        k = 7
        a = np.linspace(0, 2 * math.pi, k, endpoint=False)
        ring0 = np.stack([np.zeros(k), 0.5 * np.cos(a), 0.5 * np.sin(a)], 1)
        ring1 = np.stack([np.full(k, 0.55), 0.22 * np.cos(a + 0.4), 0.22 * np.sin(a + 0.4)], 1)
        ring2 = np.stack([np.full(k, 0.40), 0.10 * np.cos(a), 0.10 * np.sin(a)], 1)    # the crater
        pts = np.vstack([ring0, ring1, ring2])
        f = [(i, (i + 1) % k, k + (i + 1) % k, k + i) for i in range(k)]
        f += [(k + i, k + (i + 1) % k, 2 * k + (i + 1) % k, 2 * k + i) for i in range(k)]
        f = np.array(f)
        return _mesh(stage, p, pts, [4] * len(f), f)

    def clump(p, n_blob=7, elong=2.2, noise=0.15):
        allp, allf = [], []
        v, f = icosphere(1)
        for b in range(n_blob):
            pts = v * np.array([elong, 1.0, 0.8]) * 0.18 * rng.uniform(0.7, 1.2)
            pts *= 1 + noise * rng.uniform(-1, 1, (len(v), 1))
            yaw = rng.uniform(-1.2, 1.2)
            pitch = rng.uniform(-0.3, 0.9)
            Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1.0]])
            Ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
            pts = pts @ (Rz @ Ry).T + np.array([0.12, *rng.normal(0, 0.18, 2)])
            allf.append(f + sum(len(x) for x in allp))
            allp.append(pts)
        P, F = np.concatenate(allp), np.concatenate(allf)
        return _mesh(stage, p, P, np.full(len(F), 3), F, normals=_vertex_normals(P, F))

    def sponge(p, squash=0.45, lumps=0.35):
        v, f = icosphere(2)
        r = 1 + lumps * np.clip(rng.normal(0, 0.5, len(v)), -1, 1)
        for _ in range(5):
            c = rng.normal(size=3)
            c /= np.linalg.norm(c)
            r += 0.4 * np.clip(v @ c, 0, None) ** 4
        pts = v * r[:, None] * 0.5
        pts[:, 0] = np.abs(pts[:, 0]) * squash                          # flat against the surface along +x
        return _mesh(stage, p, pts, np.full(len(f), 3), f, normals=_vertex_normals(pts, f))

    looks = {
        "barnacle": ps._surface(stage, f"{ps.LOOKS}/foul_barnacle", (0.34, 0.33, 0.29), 0.9),
        "mussel": ps._surface(stage, f"{ps.LOOKS}/foul_mussel", (0.022, 0.026, 0.038), 0.45),
        "sponge_o": ps._surface(stage, f"{ps.LOOKS}/foul_sponge_orange", (0.40, 0.16, 0.04), 0.95),
        "sponge_y": ps._surface(stage, f"{ps.LOOKS}/foul_sponge_yellow", (0.38, 0.32, 0.08), 0.95),
        "sponge_p": ps._surface(stage, f"{ps.LOOKS}/foul_sponge_purple", (0.17, 0.07, 0.12), 0.95),
    }
    for name, count, protos, size, up in (
            ("barnacles", int(fo["barnacles"]), [("cone", barnacle, looks["barnacle"])], (0.012, 0.045), 0.0),
            ("mussels", int(fo["mussel_clusters"]), [("clump", clump, looks["mussel"])], (0.08, 0.24), 0.3),
            ("sponges", int(fo["sponges"]), [("orange", sponge, looks["sponge_o"]),
                                             ("yellow", sponge, looks["sponge_y"]),
                                             ("purple", sponge, looks["sponge_p"])], (0.06, 0.28), 1.5)):
        if count <= 0:
            continue
        P, N = surface_samples(cfg, count, rng, up_bias=up)
        if not len(P):
            continue
        sz = size[0] + (size[1] - size[0]) * rng.beta(1.3, 3.0, len(P))
        _instancer(stage, f"{FX}/{name}", protos, rng.integers(0, len(protos), len(P)), P - 0.004 * N,
                   q_x_to(N, rng), np.repeat(sz[:, None], 3, 1))

    # weed hanging in tufts: a few drooping strands from one root, pointing out of the surface (+x)
    tuft_pts, tuft_f, tuft_c = [], [], []
    for k in range(6):
        p, f, s = ribbon(6, (0.03, 0.022, 0.004), bend=rng.uniform(-0.2, 0.3), twist=0.6, droop=0.9,
                         along=(1.0, 0.0, 0.0))
        yaw = rng.uniform(-0.6, 0.6)
        rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1.0]])
        tuft_f.append(f + sum(len(x) for x in tuft_pts))
        tuft_pts.append(p @ rz.T * rng.uniform(0.6, 1.0))
        c = np.array([0.05, 0.07, 0.022]) * (1 - s[:, None]) + np.array([0.11, 0.13, 0.035]) * s[:, None]
        tuft_c.append(np.repeat(c, 2, axis=0))
    tuft_pts, tuft_f, tuft_c = np.concatenate(tuft_pts), np.concatenate(tuft_f), np.concatenate(tuft_c)
    P, N = surface_samples(cfg, int(fo["weed_tufts"]), rng)
    if len(P):
        side = np.abs(N[:, 2]) < 0.7                     # on a wall-like face: the strands droop; on top: they stand
        q0 = q_x_to(N, rng)
        scale = rng.uniform(0.10, 0.45, len(P)) * np.where(side, 1.0, 0.6)
        weed_look = _material(stage, f"{ps.LOOKS}/site_weed", (0.07, 0.09, 0.03), 0.6, 0.0, vertex_color=True)
        inst = _instancer(stage, f"{FX}/weed",
                          [("tuft", lambda p: _mesh(stage, p, tuft_pts, [4] * len(tuft_f), tuft_f, colors=tuft_c),
                            weed_look)],
                          np.zeros(len(P)), P, q0, np.repeat(scale[:, None], 3, 1))
        fx.swaying.append(_Swaying(inst, q0, np.tile([1.0, 0.0, 0.0], (len(P), 1)),
                                   rng.uniform(0, 2 * math.pi, len(P)) + 0.2 * P[:, 0], 0.6 * sway * np.ones(len(P)),
                                   0.0, omega))
    if fo["silt_caps"]:
        _silt_caps(stage, cfg, rng)


def _silt_caps(stage, cfg: dict, rng) -> None:
    """A lumpy layer of silt on every ledge that looks up: the tops of the leaf's frame and stiffeners, the guides,
    the gantry, the wall, the rubble, the planks."""
    bed = site_geometry.seabed(cfg)
    look = _material(stage, f"{ps.LOOKS}/silt_cap", (0.17, 0.15, 0.11), 1.0, 0.0, vertex_color=True)
    pts_all, faces_all, col_all = [], [], []
    for sld in site_geometry.solids(cfg):
        if not isinstance(sld, pool_geometry.Box) or sld.role not in FOULED_ROLES:
            continue
        c, h = np.asarray(sld.center, float), np.asarray(sld.size, float) / 2
        top = c[2] + h[2]
        if h[0] * h[1] < 0.004 or top < float(bed.height(c[0], c[1])) + 0.05:
            continue
        nx = max(2, min(40, int(2 * h[0] / 0.1) + 1))
        ny = max(2, min(40, int(2 * h[1] / 0.1) + 1))
        u, v = np.meshgrid(np.linspace(-1, 1, nx), np.linspace(-1, 1, ny))
        edge = np.clip(np.minimum(1 - np.abs(u), 1 - np.abs(v)) * min(h[0], h[1]) / 0.03, 0, 1)
        thick = (0.012 + 0.03 * rng.random() + 0.02 * _value_noise(rng, u * 3 + 5, v * 3 + 5, 1.0, (12, 12))) * edge
        thick = np.clip(thick, 0.0, None)
        a = math.radians(sld.yaw_deg)
        R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        xy = np.stack([u.ravel() * h[0] * 0.995, v.ravel() * h[1] * 0.995], 1) @ R.T + c[:2]
        pts = np.column_stack([xy, top + 0.001 + thick.ravel()])
        i, j = np.meshgrid(np.arange(nx - 1), np.arange(ny - 1))
        q = (j * nx + i).ravel()
        quads = np.stack([q, q + 1, q + nx + 1, q + nx], 1)
        shade = 0.85 + 0.3 * rng.random(len(pts))
        col = np.array([0.17, 0.15, 0.11])[None, :] * shade[:, None]
        faces_all.append(quads + sum(len(x) for x in pts_all))
        pts_all.append(pts)
        col_all.append(col)
    if pts_all:
        P, F = np.concatenate(pts_all), np.concatenate(faces_all)
        _bind(_mesh(stage, f"{FX}/silt_caps", P, np.full(len(F), 4), F, colors=np.concatenate(col_all)), look)


def _drift_protos(stage, rng):
    """The floating bits: a dead leaf, a plastic shred, a twig, a foam crumb, a weed fragment, a sludge clump
    (each about 1 unit big: the instance's scale is its size in metres)."""
    def leaf(p):
        a = np.linspace(0, 2 * math.pi, 14, endpoint=False)
        pts = np.stack([0.5 * np.cos(a), 0.22 * np.sin(a), 0.12 * np.cos(a) ** 2], 1)
        return _mesh(stage, p, np.vstack([[0, 0, 0.0], pts]), [3] * 14,
                     np.array([(0, 1 + i, 1 + (i + 1) % 14) for i in range(14)]))

    def shred(p):
        a = np.sort(rng.uniform(0, 2 * math.pi, 9))
        r = rng.uniform(0.25, 0.5, 9)
        pts = np.stack([r * np.cos(a), r * np.sin(a), rng.normal(0, 0.05, 9)], 1)
        return _mesh(stage, p, np.vstack([[0, 0, 0.0], pts]), [3] * 9,
                     np.array([(0, 1 + i, 1 + (i + 1) % 9) for i in range(9)]))

    def twig(p):
        return cylinder_mesh(stage, p, (0, 0, 0), 0.035, 1.0, "X", segments=6)

    def blob(p, squash=1.0, noise=0.25):
        v, f = icosphere(1)
        pts = v * (1 + noise * rng.uniform(-1, 1, (len(v), 1))) * 0.4
        pts[:, 2] *= squash
        return _mesh(stage, p, pts, np.full(len(f), 3), f, normals=_vertex_normals(pts, f))

    def weed(p):
        pts, f, _ = ribbon(4, (0.15, 0.25, 0.05), bend=0.3, twist=1.5)
        return _mesh(stage, p, pts - (0, 0, 0.5), [4] * len(f), f)

    return [("leaf", leaf, ps._surface(stage, f"{ps.LOOKS}/drift_leaf", (0.16, 0.09, 0.03), 0.8)),
            ("shred", shred, ps._surface(stage, f"{ps.LOOKS}/drift_plastic", (0.50, 0.55, 0.56), 0.35)),
            ("twig", twig, ps._surface(stage, f"{ps.LOOKS}/drift_twig", (0.07, 0.045, 0.025), 0.9)),
            ("foam", lambda p: blob(p, 0.7, 0.3),
             ps._surface(stage, f"{ps.LOOKS}/drift_foam", (0.50, 0.45, 0.28), 0.9)),
            ("weed", weed, ps._surface(stage, f"{ps.LOOKS}/drift_weed", (0.08, 0.13, 0.035), 0.6)),
            ("sludge", lambda p: blob(p, 0.8, 0.35),
             ps._surface(stage, f"{ps.LOOKS}/drift_sludge", (0.045, 0.04, 0.028), 1.0))]


def _drift(stage, cfg: dict, fx: SiteFx) -> None:
    """Marine snow around the vehicle; debris over the whole site on both sides of the wall; a stream of bits
    near the opening. All of it moves with the water (``SiteFx.water``: the gate's flow plus the uniform drift),
    so it streams out of the gate, fans out towards the open sides, and turns round when the flow does."""
    dr = cfg["site"]["drift"]
    L, W, _ = (float(v) for v in get(cfg, "pool.size"))
    g = site_geometry.gate(cfg)
    bed = site_geometry.seabed(cfg)
    base = float(cfg["site"]["seabed"]["base_m"])
    rng = np.random.default_rng([int(get(cfg, "seed")), 3401])

    n = int(dr["snow_count"])                                            # marine snow
    if n > 0:
        B = float(dr["snow_box_m"])
        r0, r1 = (float(v) * 1e-3 for v in dr["snow_radius_mm"])
        sv = rng.normal(0, 0.008, (n, 3))
        sv[:, 2] = -float(dr["snow_sink_mps"]) * rng.uniform(0.4, 1.6, n)
        x, y, z = (float(v) for v in get(cfg, "vehicle.start")[:3])
        p0 = np.array([x, y, z]) + rng.uniform(-B / 2, B / 2, (n, 3))
        snow_look = _material(stage, f"{ps.LOOKS}/drift_snow", (0.62, 0.60, 0.52), 1.0, 0.0)
        v, f = icosphere(0)
        inst = _instancer(stage, f"{FX}/snow",
                          [("flake", lambda p: _mesh(stage, p, v, np.full(len(f), 3), f), snow_look)],
                          np.zeros(n), p0, np.tile([1.0, 0, 0, 0], (n, 1)),
                          np.repeat((r0 + (r1 - r0) * rng.beta(1.2, 4.0, n))[:, None], 3, 1))
        fx.snow = {"inst": inst, "p": p0, "vel": sv, "box": B}

    protos = _drift_protos(stage, rng)
    s0, s1 = (float(v) for v in dr["debris_size_m"])
    A = float(dr["wander_m"])
    z_hi = 9.0
    guard = g["slot"][0] - g["guide_t"] - 0.15                          # in front of the guides and the leaf
    half = g["opening"] / 2

    def in_water(p):
        """Inside the site, above the seabed, below z_hi, out of the concrete (the throat is water)."""
        x, y, z = p[:, 0], p[:, 1], p[:, 2]
        inside = (x > 0) & (x < L) & (y > 0) & (y < W) & (z < z_hi) & (z > bed.height(x, y) + 0.05)
        band = (y > guard) & (y < g["y_back"] + 0.15)
        throat = (np.abs(x - g["xc"]) < half - 0.15) & (z > g["sill"] + 0.05) & (z < g["leaf_z0"] - 0.05)
        return inside & (~band | throat)

    def anywhere(mask, rng_, u):
        """A new place for the masked particles: either side of the wall, in the lower water."""
        k = int(mask.sum())
        y = np.where(rng_.random(k) < guard / (guard + W - g["y_back"]), rng_.uniform(0.3, guard - 0.2, k),
                     rng_.uniform(g["y_back"] + 0.3, W - 0.3, k))
        x = rng_.uniform(0.3, L - 0.3, k)
        z = bed.height(x, y) + 0.3 + (z_hi - base - 0.6) * rng_.beta(1.2, 2.0, k)
        return np.stack([x, y, z], 1)

    def upstream(mask, rng_, u):
        """For the stream: near the opening on the side the water comes from, inside the jet layer."""
        k = int(mask.sum())
        x = g["xc"] + rng_.uniform(-half + 0.4, half - 0.4, k)
        d = rng_.uniform(0.2, 5.0, k)
        y = g["y_back"] + d if u >= 0 else guard - d
        z = g["sill"] + 0.15 + rng_.uniform(0.0, 1.0, k) * max(0.3, min(g["leaf_z0"] - g["sill"] - 0.3, 3.5))
        return np.stack([x, y, z], 1)

    def cloud(name, count, place, life):
        if count <= 0:
            return
        idx = rng.integers(0, len(protos), count)
        size = s0 + (s1 - s0) * rng.beta(1.3, 3.0, count)
        p0 = place(np.ones(count, bool), rng, 1.0)
        inst = _instancer(stage, f"{FX}/{name}", protos, idx, p0, np.tile([1.0, 0, 0, 0], (count, 1)),
                          np.repeat(size[:, None], 3, 1))
        vel = np.zeros((count, 3))
        vel[:, 2] = rng.normal(0.0, 0.006, count)                       # some sink, some rise
        amp = np.tile([A, A, 0.5 * A], (count, 1)) * rng.uniform(0.3, 1.0, (count, 1))
        fx.clouds.append(_Cloud(inst, p0, vel, amp, rng.uniform(2 * math.pi / 40, 2 * math.pi / 8, (count, 3)),
                                rng.uniform(0, 2 * math.pi, (count, 3)), rng.normal(size=(count, 3)),
                                rng.uniform(-0.6, 0.6, count), place, in_water,
                                age=rng.uniform(0, life, count) if life else None,
                                life=np.full(count, life) if life else None))

    cloud("debris", int(dr["debris_count"]), anywhere, None)
    if g["leaf_z0"] - g["sill"] > 0.3:                                  # the gate is open: a stream near it
        cloud("jet", int(dr["jet_count"]), upstream, 25.0)
