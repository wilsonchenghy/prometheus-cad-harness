"""cad_bench.surface_quality: joins between faces told apart, and the helmet recipe's other heads build."""
import os
import sys

import pytest

BACKEND = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, BACKEND)
sys.path.insert(0, os.path.join(BACKEND, "occ_services"))
bd = pytest.importorskip("build123d")


def test_joins_tell_sharp_from_tangent_from_crease():
    from cad_bench import surface_quality as q
    box = bd.Box(40, 30, 20)
    assert {j["kind"] for j in q.joins(box)} == {"sharp"}
    one = box.fillet(5.0, [e for e in box.edges() if abs(e.center().X - 20) < 1e-6 and abs(e.center().Y - 15) < 1e-6])
    kinds = [j["kind"] for j in q.joins(one)]
    assert kinds.count("tangent") == 2                       # a fillet meets its two flats tangent, the curvature jumps
    # two cylinders' walls meeting at 10 deg: neither an edge nor smooth
    a = bd.Box(40, 40, 20, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.CENTER))
    wedge = a + bd.Rot(0, 0, 170) * a
    assert any(j["kind"] == "crease" and 9 < j["angle"] < 11 for j in q.joins(wedge))


def test_helmet_recipe_makes_other_heads():
    import helmet
    for kw in (dict(crown_r=120, half_width=106, roll_r=96, side_lean_r=330, front_lean_r=420, face_drop=118, chin_r=40, visor=(0, 60, -92)),
               dict(crown_r=135, half_width=78, roll_r=58, side_lean_r=150, front_lean_r=260, face_drop=175, chin_r=22, visor=(5, 55, -140))):
        shell, visor, log = helmet.helmet(**kw)
        assert shell.is_valid and visor.is_valid and len(shell.solids()) == 1 and len(visor.solids()) == 1, log
    with pytest.raises(ValueError):
        helmet.helmet(half_width=130)                        # wider than the crown's radius
