"""
Every build123d fact stated in the v2 system prompt's cheat-sheet, executed.
If build123d changes behaviour, this fails before the model is told something false.
"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "occ_services"))
b3d = pytest.importorskip("build123d")
from build123d import *  # noqa: E402,F401,F403


def size(s):
    bb = s.bounding_box()
    return [round(bb.size.X, 4), round(bb.size.Y, 4), round(bb.size.Z, 4)]


def test_primitives_centred_by_default_and_align_min_sits_on_xy():
    b = Box(10, 20, 30)
    assert abs(b.bounding_box().min.Z + 15) < 1e-6
    b = Box(10, 20, 30, align=(Align.CENTER, Align.CENTER, Align.MIN))
    assert abs(b.bounding_box().min.Z) < 1e-6


def test_cylinder_takes_radius():
    assert size(Cylinder(5, 10)) == [10, 10, 10]


def test_rot_rotates_about_origin_then_pos():
    p = Pos(10, 0, 0) * Rot(0, 0, 90) * Box(4, 2, 2)
    bb = p.bounding_box()
    assert abs(bb.center().X - 10) < 1e-6 and abs(bb.size.Y - 4) < 1e-6
    q = Rot(0, 0, 90) * (Pos(10, 0, 0) * Box(4, 2, 2))     # rotating after moving swings it around the origin
    assert abs(q.bounding_box().center().Y - 10) < 1e-6


def test_plane_normals_as_stated():
    # Plane.XZ normal is -Y: extrude(+h) goes toward -Y
    s = extrude(Plane.XZ * Rectangle(10, 10), 5)
    assert s.bounding_box().max.Y < 1e-6 and abs(s.bounding_box().min.Y + 5) < 1e-6
    s = extrude(Plane.YZ * Rectangle(10, 10), 5)      # normal +X
    assert abs(s.bounding_box().max.X - 5) < 1e-6
    s = extrude(Plane.XY * Rectangle(10, 10), 5)      # normal +Z
    assert abs(s.bounding_box().max.Z - 5) < 1e-6


def test_booleans_and_patterns():
    base = Box(40, 40, 5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for loc in GridLocations(20, 20, 2, 2):
        base -= loc * Cylinder(2, 20)
    for loc in PolarLocations(10, 6):
        base -= loc * Cylinder(1, 20)
    assert base.is_valid and len(base.faces().filter_by(GeomType.CYLINDER)) == 10


def test_fillet_and_chamfer_algebra_forms():
    b = Box(20, 20, 10)
    f = fillet(b.edges().filter_by(Axis.Z), radius=2)
    assert f.is_valid and f.volume < b.volume
    c = chamfer(b.edges().group_by(Axis.Z)[-1], length=1)
    assert c.is_valid and c.volume < b.volume


def test_selectors_top_face():
    b = Box(10, 10, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
    assert abs(b.faces().sort_by(Axis.Z)[-1].center().Z - 10) < 1e-6


def test_2d_shapes_and_polyline_face():
    for sk in (Rectangle(10, 5), RectangleRounded(10, 5, 1), Circle(3), Ellipse(4, 2), RegularPolygon(5, 6),
               SlotOverall(20, 6), SlotCenterToCenter(14, 6)):
        assert extrude(sk, 2).is_valid
    f = make_face(Polyline((0, 0), (10, 0), (10, 5), (0, 0)))
    assert extrude(f, 3).is_valid


def test_builder_hole_cuts_down_from_its_location():
    # the two forms the prompt recommends
    with BuildPart() as p:
        Box(20, 20, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(p.faces().sort_by(Axis.Z)[-1]):
            Hole(radius=2, depth=5)
    assert p.part.is_inside(Vector(0, 0, 2)) and not p.part.is_inside(Vector(0, 0, 8))
    with BuildPart() as q:
        Box(20, 20, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
        with Locations(Pos(0, 0, 10)):
            Hole(radius=2, depth=5)
    assert q.part.is_inside(Vector(0, 0, 2)) and not q.part.is_inside(Vector(0, 0, 8))


def test_nested_buildpart_cannot_cut():
    # the prompt warns against this; keep the warning true
    with pytest.raises(RuntimeError):
        with BuildPart() as p:
            Box(20, 20, 10, align=(Align.CENTER, Align.CENTER, Align.MIN))
            with BuildPart(Plane.XY.offset(10), mode=Mode.SUBTRACT):
                Hole(radius=2, depth=5)


def test_revolve_and_loft_and_sweep():
    face = make_face(Polyline((0, 0), (5, 0), (5, 10), (0, 10), close=True))
    r = revolve(Plane.XZ * face, axis=Axis.Z)
    assert abs(r.volume - 3.14159 * 25 * 10) < 1.0
    lo = loft([Circle(10), Pos(0, 0, 20) * Rectangle(10, 10)])
    assert lo.is_valid
    path = Polyline((0, 0, 0), (0, 0, 20), (20, 0, 20))
    sw = sweep(Plane.XY * Circle(2), path=path, transition=Transition.ROUND)
    assert sw.is_valid


def test_every_pcad_helper_in_the_prompt_exists_with_those_keywords():
    import inspect
    import re
    import pcad
    from occ_services.ai_prompts_v2 import BUILD123D_SYSTEM_PROMPT_V2 as P
    section = P[P.index("# pcad HELPERS"):P.index("# SELF-CHECK")]
    calls = re.findall(r"\b([a-z][a-z0-9_]+)\(([^()]*)\)", section)
    checked = 0
    for name, args in calls:
        if name in ("from", "import") or not hasattr(pcad, name):
            assert not name.endswith(("_gear", "_cut", "_box", "_hole")), f"prompt mentions pcad.{name} which does not exist"
            continue
        params = inspect.signature(getattr(pcad, name)).parameters
        for kw in re.findall(r"\b([a-z_]+)=", args):
            assert kw in params, f"pcad.{name} has no parameter '{kw}' (prompt says so)"
        checked += 1
    assert checked >= 25
