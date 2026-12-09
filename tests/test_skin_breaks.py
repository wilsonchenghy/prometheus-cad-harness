import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import pytest
bd = pytest.importorskip("build123d")


def test_a_post_through_a_lofted_shell_is_a_skin_break():
    """a pin from inside reaching past a lofted wall shows as a small face on the skin; trimmed inside it, nothing"""
    from form_check import skin_breaks
    secs = [bd.Plane.XY.offset(z) * bd.Ellipse(30 - z / 3, 20 - z / 4) for z in (0, 20, 40)]
    outer = bd.loft([bd.Face(bd.Wire(s.edges())) for s in secs])
    shell = outer - bd.scale(outer, (0.9, 0.9, 0.9))
    pin = bd.Pos(12.0, 0, 20) * bd.Rot(0, 90, 0) * bd.Cylinder(1.2, 24.0)   # (out to x = 24, past the wall at ~23.3)
    through = shell + pin
    trimmed = shell + (pin & bd.scale(outer, (0.97, 0.97, 0.97)))
    assert skin_breaks(through) and not skin_breaks(trimmed)
