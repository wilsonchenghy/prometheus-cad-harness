"""The look tier's red flag: a made part that reads as boxes (its flat share) - Dec 9."""
from build123d import Box, Cylinder, Sphere

from cad_bench.agent_build import FLAT_RED, flat_share


def test_boxes_are_flagged_and_rounded_forms_are_not():
    assert flat_share(Box(40, 20, 10) + Box(10, 10, 30)) > FLAT_RED
    assert flat_share(Sphere(20)) < FLAT_RED
    assert flat_share(Cylinder(20, 10)) > 0.3          # (a puck: two flat faces of three - a judgement, near the line)


def test_link_curves_pass_through_every_station_without_overshoot(tmp_path):
    import numpy as np
    from occ_services.scdesign import link_curves, link_sketch
    st = [dict(x=0.0, yc=0.0, hw=9.0, zb=80.0, zt=200.0), dict(x=40.0, yc=5.0, hw=10.0, zb=150.0, zt=200.0),
          dict(x=200.0, yc=20.0, hw=38.0, zb=140.0, zt=206.0)]
    x0, x1, f = link_curves(st)
    for s in st:
        assert np.allclose(f(s["x"]), (s["yc"], s["hw"], s["zb"], s["zt"]))
    zb = [f(x)[2] for x in np.linspace(x0, x1, 200)]
    assert min(zb) >= 80.0 - 1e-6 and max(zb) <= 150.0 + 1e-6    # (shape-preserving: no dip below a station)
    assert (tmp_path / "s.png").exists() is False
    link_sketch(st, tmp_path / "s.png")
    assert (tmp_path / "s.png").stat().st_size > 1000
