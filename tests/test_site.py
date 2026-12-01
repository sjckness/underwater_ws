"""The gate30 site (host, numpy only): physics/site_geometry.py, the DVL against it, vehicles/common/gate_flow.py.

The USD stage (textures, fouling, drifting particles) is tested in tests/gpu/test_site_scene.py (needs pxr).
"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from uw import config  # noqa: E402
from physics import pool_geometry, site_geometry  # noqa: E402
from vehicles.common import frames, gate_flow  # noqa: E402

DOWN = np.array([[0.0, 0.0, -1.0]])


@pytest.fixture(scope="module")
def cfg():
    return config.load(config.POOL_CONFIG, presets=["gate30"])


def _by_name(cfg):
    return {s.name: s for s in pool_geometry.solids(cfg)}


def _x_extent(box):
    return box.center[0] - box.size[0] / 2, box.center[0] + box.size[0] / 2


# ------------------------------------------------------------------------------------------- geometry

def test_the_site_is_30_m_with_30_m_of_water(cfg):
    assert cfg["pool"]["size"] == [30.0, 30.0, 30.0]
    bed = site_geometry.seabed(cfg)
    assert bed.size == (30.0, 30.0)
    assert 0.0 < bed.z.min() and bed.z.max() < 3.0, "uneven, but above the soft bound's floor and well under water"
    assert bed.z.std() > 0.15, "the seabed is not flat"


def test_the_opening_is_8_m_between_guides_20_cm_thick(cfg):
    s = _by_name(cfg)
    g = site_geometry.gate(cfg)
    left_tip = _x_extent(s["site/guide_left/flange_front"])[1]
    right_tip = _x_extent(s["site/guide_right/flange_front"])[0]
    assert right_tip - left_tip == pytest.approx(8.0)
    assert _x_extent(s["site/wall/right"])[0] - _x_extent(s["site/wall/left"])[1] == pytest.approx(8.0)
    for side in ("left", "right"):
        assert s[f"site/guide_{side}/web"].size[0] == pytest.approx(0.20)
        for fl in ("front", "back"):
            assert s[f"site/guide_{side}/flange_{fl}"].size[1] == pytest.approx(0.20)
        web = s[f"site/guide_{side}/web"]
        flange = s[f"site/guide_{side}/flange_front"]
        assert web.size[2] == flange.size[2] and web.center[2] == flange.center[2]
    gap = s["site/guide_left/flange_back"].center[1] - s["site/guide_left/flange_front"].center[1] - 0.20
    assert gap == pytest.approx(g["slot"][1] - g["slot"][0])
    assert s["site/guide_left/flange_back"].center[1] + 0.10 == pytest.approx(g["y_front"]), "against the wall"


def test_the_leaf_is_a_grating_running_in_the_guides(cfg):
    s = _by_name(cfg)
    g = site_geometry.gate(cfg)
    bars = [v for k, v in s.items() if k.startswith("site/leaf/bar_")]
    assert len(bars) >= 15
    xs = sorted(b.center[0] for b in bars)
    assert np.allclose(np.diff(xs), cfg["site"]["gate"]["bar_pitch_m"])
    lo, hi = _x_extent(s["site/leaf/frame_bottom"])
    assert lo < g["x_left"] and hi > g["x_right"], "the leaf's edges are inside the guides"
    web_l = _x_extent(s["site/guide_left/web"])[1]
    web_r = _x_extent(s["site/guide_right/web"])[0]
    assert web_l < lo and hi < web_r, "and short of the webs"
    assert s["site/leaf/frame_bottom"].center[2] - s["site/leaf/frame_bottom"].size[2] / 2 == pytest.approx(
        g["sill"] + cfg["site"]["gate"]["open"] * g["opening_height"])


def test_open_moves_the_leaf_and_the_guides_hold_it_fully_lifted(cfg):
    closed = config.load(config.POOL_CONFIG, presets=["gate30"], overrides=["site.gate.open=0"])
    full = config.load(config.POOL_CONFIG, presets=["gate30"], overrides=["site.gate.open=1"])
    gc, gf = site_geometry.gate(closed), site_geometry.gate(full)
    assert gc["leaf_z0"] == pytest.approx(gc["sill"])
    assert gf["leaf_z0"] + gf["leaf_h"] < gf["guide_top"]


def test_nothing_is_scattered_on_the_wall_or_in_the_passage(cfg):
    g = site_geometry.gate(cfg)
    for s in site_geometry.scatter_solids(cfg):
        x, y = s.center[0], s.center[1]
        assert not (g["y_front"] - 0.3 < y < g["y_back"] + 0.3), s.name
        if s.role == "rock":
            assert not (abs(x - g["xc"]) < g["opening"] / 2 and abs(y - g["y"]) < 6.0), s.name


def test_coco_objects_sit_on_the_seabed(cfg):
    bed = site_geometry.seabed(cfg)
    for pl, solid in pool_geometry.placed_objects(cfg):
        x, y, z = pl["xyz"]
        lift = 1.2 if pl["id"] == "diver" else 0.0
        assert z == pytest.approx(float(bed.height(x, y)) + lift), pl["name"]


def test_deterministic_for_a_seed(cfg):
    a = site_geometry.solids(cfg)
    site_geometry._CACHE.clear()
    assert site_geometry.solids(cfg) == a
    other = config.load(config.POOL_CONFIG, presets=["gate30"], overrides=["seed=1"])
    assert site_geometry.scatter_solids(other) != site_geometry.scatter_solids(cfg)


# ------------------------------------------------------------------------------------------- the DVL's view

def test_beams_hit_the_seabed_where_it_is(cfg):
    b = pool_geometry.PoolBottom(cfg)
    bed = site_geometry.seabed(cfg)
    rng = np.random.default_rng(0)
    for _ in range(20):
        x, y = rng.uniform(1, 29), rng.uniform(1, 12)
        t, n, role = b.ray_bottom((x, y, 20.0), DOWN)
        if role[0] != "floor":
            continue                                    # a rock or junk below: fine
        assert t[0] == pytest.approx(20.0 - float(bed.height(x, y)), abs=2e-3)
        assert n[0][2] > 0.7
    t, n, role = b.ray_bottom((5.0, 5.0, 20.0), np.array([[0.3, 0.0, -1.0]]))
    assert role[0] in ("floor", "rock", "rubble", "tire", "pipe", "plank", "can", "rebar")


def test_beams_hit_the_leaf_and_the_gantry_and_pass_under_it(cfg):
    b = pool_geometry.PoolBottom(cfg)
    g = site_geometry.gate(cfg)
    above = g["guide_top"] + 3.0
    _, _, role = b.ray_bottom((g["xc"], g["slot"][0] - g["guide_t"] - 0.05, above), DOWN)
    assert role[0] in ("guide", "gate")                 # the gantry over the slot
    t, _, role = b.ray_bottom((g["xc"], 10.0, g["sill"] + 1.0), np.array([[0.0, 1.0, 0.0]]))
    assert role[0] is None or role[0] not in ("gate", "wall"), "under the leaf and through the opening"
    bar = _by_name(cfg)["site/leaf/bar_03"]
    _, _, role = b.ray_bottom((bar.center[0], 10.0, g["leaf_z0"] + 1.0), np.array([[0.0, 1.0, 0.0]]))
    assert role[0] == "gate"                             # on a bar
    gap_x = bar.center[0] + cfg["site"]["gate"]["bar_pitch_m"] / 2
    z_gap = g["leaf_z0"] + 1.0
    _, _, role = b.ray_bottom((gap_x, 10.0, z_gap), np.array([[0.0, 1.0, 0.0]]))
    assert role[0] != "gate", "between two bars the beam goes through the grating"
    t, _, role = b.ray_bottom((3.0, 10.0, 5.0), np.array([[0.0, 1.0, 0.0]]))
    assert role[0] == "wall" and t[0] == pytest.approx(g["y_front"] - 10.0)


def test_the_broad_phase_changes_nothing(cfg):
    b = pool_geometry.PoolBottom(cfg)
    rng = np.random.default_rng(4)
    for _ in range(40):
        o = rng.uniform((1, 1, 2), (29, 29, 15))
        d = rng.normal(size=(1, 3))
        d[0, 2] = -abs(d[0, 2]) - 0.2
        t, _, role = b.ray_bottom(o, d)
        best = b._shell(o, d[0] / np.linalg.norm(d))[0]
        brute = best
        for s in b.solids:                              # every solid, no culling
            dn = d[0] / np.linalg.norm(d)
            if isinstance(s, pool_geometry.Box):
                tt, _ = pool_geometry._ray_box_yawed(o, dn, s.center, s.size, s.yaw_deg)
            elif isinstance(s, pool_geometry.Sphere):
                tt, _ = pool_geometry._ray_sphere(o, dn, s.center, s.radius)
            elif isinstance(s, pool_geometry.Cylinder):
                tt, _ = pool_geometry._ray_cylinder(o, dn, s.center, s.radius, s.length, s.axis)
            else:
                tt, _ = pool_geometry._ray_quad(o, dn, s.corners)
            brute = min(brute, tt)
        if brute <= 50.0:
            assert t[0] == pytest.approx(brute)


# ------------------------------------------------------------------------------------------- the gate's flow

@pytest.fixture(scope="module")
def flow(cfg):
    return gate_flow.from_config(cfg)


def test_what_goes_through_the_opening_leaves_by_the_open_sides(flow):
    for xs, es, ux, ue in (flow.front, flow.back):
        dx, de = xs[1] - xs[0], es[1] - es[0]
        inflow = gate_flow.trapezoid(ue[0], dx=dx)
        outflow = gate_flow.trapezoid(ue[-1], dx=dx) + gate_flow.trapezoid(-ux[:, 0], dx=de) + gate_flow.trapezoid(ux[:, -1], dx=de)
        assert inflow == pytest.approx(flow.g["opening"], rel=0.01)
        assert outflow == pytest.approx(inflow, rel=0.01)


def test_the_volume_flow_is_the_same_through_every_section_towards_the_gate(cfg, flow):
    """Through a closed box around the opening on the outflow side, in 3-D: the jet layer carries the plan field's
    transport, so the flux is U * A whatever the box."""
    g = flow.g
    bed = site_geometry.seabed(cfg)

    def flux(y_cut, x0, x1):
        x = np.linspace(x0, x1, 241)
        z = np.linspace(0.0, flow.wl, 900)
        X, Z = np.meshgrid(x, z)
        v = flow.field_enu(np.stack([X.ravel(), np.full(X.size, y_cut), Z.ravel()], 1), 1.0)[:, 1].reshape(X.shape)
        v[Z < bed.height(x, np.full_like(x, y_cut))[None, :]] = 0.0
        return -gate_flow.trapezoid(gate_flow.trapezoid(v, z, axis=0), x)

    near = flux(g["y_front"] - 0.05, g["x_left"] - 2.0, g["x_right"] + 2.0)
    assert near == pytest.approx(flow.area, rel=0.08)


def test_the_jet_is_u_in_the_opening_and_reverses_with_it(flow):
    g = flow.g
    inside = np.array([[g["xc"], g["y"], g["sill"] + flow.h / 2]])
    assert flow.field_enu(inside, 0.8)[0] == pytest.approx([0.0, -0.8, 0.0], abs=1e-6)
    assert flow.field_enu(inside, -0.8)[0] == pytest.approx([0.0, 0.8, 0.0], abs=1e-6)
    above = np.array([[g["xc"], g["y"], g["leaf_z0"] + 1.0]])
    assert np.allclose(flow.field_enu(above, 1.0), 0.0), "the lintel: no water"
    concrete = np.array([[3.0, g["y"], 2.0]])
    assert np.allclose(flow.field_enu(concrete, 1.0), 0.0)
    front = np.array([[g["xc"], g["y_front"] - 4.0, g["sill"] + 0.5]])
    back = np.array([[g["xc"], g["y_back"] + 4.0, g["sill"] + 0.5]])
    assert flow.field_enu(front, 1.0)[0, 1] < -0.2 and flow.field_enu(back, 1.0)[0, 1] < -0.1, \
        "out of the gate on the front, towards it on the back"
    side = np.array([[3.0, g["y_front"] - 3.0, 1.5]])
    assert flow.field_enu(side, 1.0)[0, 0] < 0.0, "spreading towards the x = 0 side"


def test_the_law_varies_reverses_and_ramps(cfg):
    law = gate_flow.GateLaw(speed_mps=0.2, amplitude_mps=0.5, period_s=100.0)
    u = np.array([law.at(t)[0] for t in np.linspace(0, 100, 201)])
    assert u.max() == pytest.approx(0.7, abs=1e-3) and u.min() == pytest.approx(-0.3, abs=1e-3)
    for t in (3.0, 41.0):
        e = 1e-4
        assert law.at(t)[1] == pytest.approx((law.at(t + e)[0] - law.at(t - e)[0]) / (2 * e), rel=1e-5)
    tab = gate_flow.GateLaw(table=((0.0, 0.0), (10.0, 1.0), (20.0, -1.0)))
    assert tab.at(5.0)[0] == pytest.approx(0.5) and tab.at(25.0)[0] == pytest.approx(0.5), "repeats"
    f = gate_flow.from_config(cfg)
    assert f.gate_speed(0.0)[0] == pytest.approx(0.0), "starts from still water"
    f.set_law(gate_flow.GateLaw(speed_mps=-0.6), ramp_s=10.0)
    u0 = f.gate_speed(100.0)[0]
    assert f.gate_speed(110.0)[0] == pytest.approx(-0.6)
    assert u0 != pytest.approx(-0.6)
    with pytest.raises(gate_flow.GateFlowError):
        gate_flow.law_from_dict({"speed": 1.0})


def test_the_flow_pushes_a_still_vehicle_out_of_the_gate(cfg):
    from uw.config import WS, get
    from vehicles.common import dynamics
    c = config.load(config.POOL_CONFIG, presets=["gate30"], overrides=[
        "site.flow.speed_mps=1.0", "site.flow.amplitude_mps=0", "site.flow.gust.sigma_mps=0", "site.flow.ramp_s=0"])
    wl = float(get(c, "pool.water_level"))
    veh = dynamics.make_vehicle(Path(WS) / str(get(c, "vehicle.params")), tank_size=get(c, "pool.size"),
                                sand_base=0.0, water_level=wl, surface_model=True)
    veh.flow = gate_flow.from_config(c)
    g = veh.flow.g
    p_ned, q = frames.pose_tank_to_ned(np.array([g["xc"], g["y_front"] - 2.0, g["sill"] + 1.2]),
                                       frames.quat_from_rpy_deg((0, 0, 90)), wl)
    st = dynamics.State.rest(veh.params.n_thrusters, p_ned, q)
    for _ in range(400 * 8):
        st = veh.step(st, np.zeros(veh.params.n_thrusters))
    p = frames.position_ned_to_tank(st.position_ned, wl)
    assert p[1] < g["y_front"] - 4.0, f"carried away from the gate: {p}"
    assert abs(p[0] - g["xc"]) < 0.5, "straight out, the field is symmetric"
