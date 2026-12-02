"""occ_services/freeblend.py: a blend between two bodies built as its own body, where the kernel's fillet is not asked."""
import os
import sys

import pytest

BACKEND = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, BACKEND)
sys.path.insert(0, os.path.join(BACKEND, "occ_services"))
bd = pytest.importorskip("build123d")


def test_blend_takes_the_crease_out_of_a_seam():
    import freeblend
    from cad_bench import surface_quality as q
    a, b = bd.Sphere(100), bd.Pos(0, 0, 60) * bd.Cylinder(40, 160)
    plain = a + b
    seam_len = sum(e.length for e in freeblend.seam(a, b)[1])
    assert abs(seam_len - 2 * 3.14159 * 40) < 1.0
    got, log = freeblend.blend(a, b, reach=25)
    assert got.is_valid and len(got.solids()) == 1, log
    assert 3000 < got.volume - plain.volume < 9000          # the blend adds material in the corner (6 cm3)
    kinds = lambda s: {k: sum(j["length"] for j in q.joins(s) if j["kind"] == k) for k in ("sharp", "crease", "tangent")}
    before, after = kinds(plain), kinds(got)
    assert before["sharp"] - after["sharp"] > 0.9 * seam_len  # the seam is no longer an edge
    assert after["crease"] < 1.0                              # and no crease was left in its place
    assert after["tangent"] > 1.8 * seam_len                  # the blend meets each skin tangent, along its two rails


def test_blend_says_so_when_the_skins_are_nearly_tangent():
    import freeblend
    a = bd.Sphere(100)
    b = bd.Pos(0, 0, 8) * bd.Sphere(100)                      # two spheres 8 apart: they cross at about 5 deg
    got, log = freeblend.blend(a, b, reach=20)
    assert got.is_valid and any("skins meet at under" in line for line in log), log


def test_pcad_blend_fairing_is_a_separate_body_that_touches_both():
    import pcad
    a, b = bd.Sphere(100), bd.Pos(0, 0, 60) * bd.Cylinder(40, 160)
    f = pcad.blend_fairing(a, b, reach=25)
    assert f is not None and f.is_valid and len(f.solids()) >= 1
    assert (f & a).volume > 0 and (f & b).volume > 0          # it starts under both skins
    air = f - a - b                                            # and what shows of it fills the corner
    assert 3000 < air.volume < 9000
    assert pcad.FILLET_LOG[-1]["call"] == "blend_fairing"
    assert pcad.blend_fairing(bd.Sphere(50), bd.Pos(500, 0, 0) * bd.Sphere(50), reach=10) is None   # they do not touch


def test_united_is_one_solid_made_without_a_boolean():
    import freeblend
    from cad_bench import surface_quality as q
    a, b = bd.Sphere(100), bd.Pos(0, 0, 60) * bd.Cylinder(40, 160)
    got, log = freeblend.united(a, b, 25.0)
    assert got is not None and got.is_valid and len(got.solids()) == 1, log
    assert 20000 < got.volume - (a + b).volume < 40000       # the blend at its full reach (about 0.21 x 25 x 25 x the seam), in the one solid
    kinds = {k: sum(j["length"] for j in q.joins(got) if j["kind"] == k) for k in ("sharp", "crease", "tangent")}
    assert kinds["crease"] < 1.0 and kinds["tangent"] > 500 and kinds["sharp"] < 260      # only the cylinder's top rim is an edge


def test_united_takes_a_seam_the_kernel_split_into_pieces(monkeypatch):
    """a loop the kernel splits where it crosses a lofted skin's own parameter seam (a controller's grip into its
    body came back as 3 edges) is chained into one wire and blended all the way round"""
    import freeblend
    a, b = bd.Sphere(100), bd.Pos(0, 0, 60) * bd.Cylinder(40, 160)
    whole = freeblend.seam

    def split(a_, b_, u=None):
        u_, edges = whole(a_, b_, u)
        e = edges[0]
        return u_, [e.trim(0.0, 0.4), e.trim(0.4, 1.0)]        # the same loop, in two pieces
    monkeypatch.setattr(freeblend, "seam", split)
    got, log = freeblend.united(a, b, 25.0)
    assert any("chained into one loop" in line for line in log), log
    assert got is not None and got.is_valid and len(got.solids()) == 1, log
    assert 20000 < got.volume - (a + b).volume < 40000

def test_fast_nearest_point_matches_the_exact_one():
    """_Skin.near seeds a local projection from a KD-tree of face samples (40 ms -> under 1 ms a call on a lofted
    body); it must give the kernel's exact answer, or fall back to it"""
    import os
    import numpy as np
    import freeblend
    secs = [bd.Pos(0, 0, z) * bd.Ellipse(30 + 10 * (z / 100) ** 2, 18 + 4 * z / 100).wire() for z in (0, 40, 80, 120)]
    body = bd.Solid.make_loft(secs)
    fast = freeblend._Skin(body)
    os.environ["FREEBLEND_EXACT"] = "1"
    try:
        exact = freeblend._Skin(body)
    finally:
        del os.environ["FREEBLEND_EXACT"]
    rng = np.random.default_rng(3)
    for _ in range(40):
        p = np.array([rng.uniform(-50, 50), rng.uniform(-35, 35), rng.uniform(-10, 130)])
        (qa, na), (qb, nb) = fast.near(p), exact.near(p)
        assert np.linalg.norm(qa - qb) < 1e-4 and np.linalg.norm(na - nb) < 1e-4
