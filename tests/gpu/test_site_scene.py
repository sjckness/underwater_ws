"""The gate30 site's USD stage (sim/site_scene.py): built in memory with pxr, no Kit app."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

pytest.importorskip("pxr")
from pxr import Usd, UsdGeom  # noqa: E402

from sim import pool_scene, site_scene  # noqa: E402
from uw import config  # noqa: E402


@pytest.fixture(scope="module")
def cfg():
    return config.load(config.POOL_CONFIG, presets=["gate30"])


@pytest.fixture(scope="module")
def built(cfg, tmp_path_factory):
    stage = Usd.Stage.CreateInMemory()
    info = pool_scene.build(stage, cfg, texture_dir=tmp_path_factory.mktemp("textures"))
    return stage, info


def test_the_site_replaces_the_tank(built):
    stage, info = built
    assert isinstance(info.site, site_scene.SiteFx)
    for path in ("/World/pool/seabed", "/World/pool/site/wall/left", "/World/pool/site/guide_left/web",
                 "/World/pool/site/leaf/bar_00", "/World/pool/site/gantry/hoist", "/World/pool/water_surface",
                 "/World/sun", "/World/site_fx/kelp", "/World/site_fx/weed", "/World/site_fx/barnacles",
                 "/World/site_fx/mussels", "/World/site_fx/sponges", "/World/site_fx/silt_caps",
                 "/World/site_fx/snow", "/World/site_fx/debris", "/World/site_fx/jet", info.camera):
        assert stage.GetPrimAtPath(path).IsValid(), path
    assert not stage.GetPrimAtPath("/World/pool/floor").IsValid()
    assert not stage.GetPrimAtPath("/World/hall").IsValid()


def test_the_seabed_mesh_is_the_dvl_seabed(built, cfg):
    from physics import site_geometry
    stage, _ = built
    pts = np.array(UsdGeom.Mesh(stage.GetPrimAtPath("/World/pool/seabed")).GetPointsAttr().Get())
    bed = site_geometry.seabed(cfg)
    assert np.allclose(pts[:, 2], bed.height(pts[:, 0], pts[:, 1]), atol=1e-4)


def test_fouling_sits_on_the_structures(built, cfg):
    stage, _ = built
    from physics import site_geometry
    bed = site_geometry.seabed(cfg)
    p = np.array(UsdGeom.PointInstancer(stage.GetPrimAtPath("/World/site_fx/barnacles")).GetPositionsAttr().Get())
    assert len(p) > 1000
    assert np.all(p[:, 2] > bed.height(p[:, 0], p[:, 1])), "nothing under the seabed"
    g = site_geometry.gate(cfg)
    near = (p[:, 1] > g["slot"][0] - g["guide_t"] - 0.05) & (p[:, 1] < g["y_back"] + 0.05)
    assert near.mean() > 0.5, "most of it on the wall, the guides and the leaf"


def test_particles_move_with_the_flow_and_turn_round_with_it(built):
    stage, info = built
    fx = info.site
    jet = next(c for c in fx.clouds if str(c.inst.GetPath()).endswith("/jet"))
    g = fx.flow.g
    for k in range(1, 900):
        fx.step(stage, 1000.0 + k / 30, (15.0, 9.0, 3.0), gate_u=1.0)
    out_side = np.mean(jet.p[:, 1] < g["y_front"])
    for k in range(900, 2700):
        fx.step(stage, 1000.0 + k / 30, (15.0, 9.0, 3.0), gate_u=-1.0)
    in_side = np.mean(jet.p[:, 1] > g["y_back"])
    assert out_side > 0.5 and in_side > 0.5
    pos = np.array(jet.inst.GetPositionsAttr().Get())
    assert np.allclose(pos, jet.p, atol=1e-4), "the instancer shows the integrated positions"
