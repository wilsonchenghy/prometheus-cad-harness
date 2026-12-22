"""The look tier's red flag: a made part that reads as boxes (its flat share) - Dec 9."""
from build123d import Box, Sphere

from cad_bench.agent_build import SHARP_RED, sharp_edges


def test_unioned_blocks_are_flagged_and_rounded_forms_are_not():
    assert sharp_edges(Box(40, 20, 10) + Box(10, 10, 30))[0] > SHARP_RED
    assert sharp_edges(Sphere(20))[0] == 0
    b = Box(40, 20, 10)
    assert sharp_edges(b.fillet(3, b.edges()))[0] < SHARP_RED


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


def test_view_solid_is_the_intersection_of_its_views():
    import os, sys
    import pytest
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
    import scdesign
    try:
        d = scdesign.Design()
    except Exception as e:                              # noqa: BLE001
        pytest.skip(f"no SolidCraft: {e}")
    # an L in side view (x, z) and a 20 wide strip in plan (x, y): a 20 thick L, sharp corners
    side = ([(0, 0), (60, 0), (60, 10), (10, 10), (10, 50), (0, 50)], [0.0] * 6)
    plan = ([(0, -10), (60, -10), (60, 10), (0, 10)], [0.0] * 4)
    scdesign.view_solid(d, "l", side=side, plan=plan)
    v = d.measure("l")["l"]["volume_mm3"]
    assert abs(v - 20 * (60 * 10 + 10 * 40)) < 1.0


def test_profile_into_a_body_is_one_feature_tree():
    import os, sys
    import pytest
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
    import scdesign
    try:
        d = scdesign.Design()
    except Exception as e:                              # noqa: BLE001
        pytest.skip(f"no SolidCraft: {e}")
    b = d.profile("p", [(0, 0), (60, 0), (60, 40), (0, 40)], 0.0, 10.0)
    d.profile(None, [(20, 10), (40, 10), (40, 30), (20, 30)], 0.0, 15.0, z0=10.0, into=b)          # (a boss, flush on it)
    d.profile(None, [(5, 5), (15, 5), (15, 15), (5, 15)], 0.0, 10.0, z0=0.0, into=b, op="cut")    # (a hole through)
    assert sorted(d.bodies()) == ["p"]
    v = d.measure("p")["p"]["volume_mm3"]
    assert abs(v - (60 * 40 * 10 + 20 * 20 * 15 - 10 * 10 * 10)) < 1.0


def test_fused_primitives_are_refused_and_features_are_not(tmp_path, monkeypatch):
    import os, sys
    import pytest
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
    import scdesign, scraft
    monkeypatch.delenv("SC_UNIONS", raising=False)
    try:
        d = scdesign.Design()
    except Exception as e:                              # noqa: BLE001
        pytest.skip(f"no SolidCraft: {e}")
    b = d.box_corner("p", (60, 40, 10), (0, 0, 0))
    d.cylinder(None, 8, 20, (30, 20, 10), into=b)                  # (a boss, a feature)
    d.cylinder(None, 4, 10, (10, 10, 0), into=b, op="cut")         # (a hole, a feature)
    assert sorted(d.bodies()) == ["p"]
    d.save(str(tmp_path / "ok.sc"))
    d2 = scdesign.Design()
    p = d2.box_corner("p", (60, 40, 10), (0, 0, 0))
    d2.fuse(p, d2.cylinder(None, 8, 20, (30, 20, 10)), d2.cylinder(None, 8, 20, (10, 20, 10)),
            d2.box_corner(None, (5, 5, 5), (50, 30, 10)))
    with pytest.raises(scraft.SolidCraftError, match="feature tree"):
        d2.save(str(tmp_path / "bad.sc"))


def test_isogrid_cells_fit_inside_and_clear_keep_outs():
    import os, sys
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
    from shapely.geometry import Polygon, Point
    from scdesign import isogrid_cells
    outline = [(0, 0), (120, 0), (120, 60), (0, 60)]
    cells = isogrid_cells(outline, cell=20, rib=3, margin=5, keep_out=[((60, 30), 10)])
    assert len(cells) > 6
    inner = Polygon(outline).buffer(-5)
    for c in cells:
        t = Polygon(c)
        assert inner.contains(t) and t.distance(Point(60, 30)) >= 10 + 5 - 1e-6


def test_saved_design_is_coloured_and_hides_its_probes(tmp_path):
    import os, sys
    import pytest
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
    import scdesign, scraft
    from build123d import Box, Pos
    try:
        d = scdesign.Design()
    except Exception as e:                              # noqa: BLE001
        pytest.skip(f"no SolidCraft: {e}")
    d.box_corner("plate", (40, 20, 5), (0, 0, 0))
    d.shape("motor_m", Pos(10, 10, 5) * Box(8, 8, 8))
    p = str(tmp_path / "t.sc")
    d.save(p)
    look = lambda b: [s["look"] for s in d.run("appearance.chain", target={"body": b})["steps"] if s.get("look")][0]
    assert look("plate")["color"] in ("#eeece8", [238, 236, 232])
    assert look("motor_m")["color"] in ("#1b1c1f", [27, 28, 31])
    ps = scraft.parts(p)
    assert sorted(ps) == ["motor_m", "plate"]                      # (the hidden probe still places the bought part,
    assert len(ps["motor_m"].faces()) == 6                         #  exact: not SolidCraft's faceted re-export -
    #   hiding probes once made a bearing come back as 37 162 triangles and a part round take 6 min, Dec 9)


def test_gripper_sizing_finds_the_rail_limit():
    import os, sys
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
    from sizing import rack_pinion_gripper
    s = rack_pinion_gripper("damiao_j4310", 1.0, 16, payload_kg=1.5, max_object_mm=60)
    assert 180 < s["force_per_finger_rated_n"] < 200 and 30 < s["force_needed_n"] < 45
    assert s["reach_mm"] == 80 and any("cap the gripper motor" in w for w in s["warnings"])


def test_junction_sheet_finds_where_parts_meet(tmp_path):
    import trimesh
    from cad_bench.agent_build import junction_sheet
    a = trimesh.creation.box((40, 40, 10))
    b = trimesh.creation.box((20, 20, 20)); b.apply_translation((0, 0, 15))          # (standing on a)
    c = trimesh.creation.box((10, 10, 10)); c.apply_translation((100, 0, 0))         # (apart)
    named = [("plate", [(a, (230, 230, 230))]), ("block", [(b, (90, 95, 100))]), ("far", [(c, (90, 95, 100))])]
    assert junction_sheet(named, tmp_path / "j.png") == 1 and (tmp_path / "j.png").exists()



def test_assembly_joints_pose_the_parts_from_parameters(tmp_path):
    """Fusion-style joints: parts drawn once at the zero pose, a revolute joint whose angle is a parameter - the
    child stays where it was drawn at 0 and turns about the joint's axis with the parameter (Dec 10)"""
    import os, sys
    import pytest
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
    sys.path.insert(0, os.path.dirname(__file__))
    import scdesign, scraft
    from _joint_parts import build_part
    try:
        scdesign.Design()
    except Exception as e:                              # noqa: BLE001
        pytest.skip(f"no SolidCraft: {e}")
    out = str(tmp_path / "j.sc")
    scdesign.assembly(out, build_part, ["a", "b"], {"J": "30 deg"},
                      joints=[{"name": "J", "parent": "a", "child": "b", "origin": (40, 0, 10), "axis": (0, 0, 1),
                               "value": "J", "limits": (-90, 120)}], ground="a")
    c = lambda **kw: [round(v, 1) for v in tuple(scraft.parts(out, **kw)["b"].center())]
    assert c(J="0 deg") == [60.0, 0.0, 5.0]
    assert c(J="90 deg") == [40.0, 20.0, 5.0]


def test_isogrid_node_holes_sit_between_the_cells():
    import os, sys
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
    from shapely.geometry import Point, Polygon
    from scdesign import isogrid_cells, isogrid_nodes
    o = [(0, 0), (120, 0), (120, 80), (0, 80)]
    cells = isogrid_cells(o, 18, 4, 5)
    nodes = isogrid_nodes(cells, o, 4, 2.2, 5)
    assert len(nodes) >= 8
    for x, y in nodes:                                  # (each relief hole clear of every triangle)
        assert all(Polygon(c).distance(Point(x, y).buffer(2.2)) >= 0.79 for c in cells)


def test_solidcraft_is_the_default_engine(monkeypatch):
    from occ_services.ai_prompts_v2 import solidcraft_default
    monkeypatch.delenv("PROMETHEUS_ENGINE", raising=False)
    assert solidcraft_default("make me an rc car")
    assert not solidcraft_default("make me an rc car in build123d")
    monkeypatch.setenv("PROMETHEUS_ENGINE", "build123d")
    assert not solidcraft_default("make me an rc car")


def test_gear_coupled_fingers_open_symmetrically(tmp_path):
    import os, sys
    import pytest
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
    sys.path.insert(0, os.path.dirname(__file__))
    import scdesign, scraft
    from _joint_parts import build_pair
    try:
        scdesign.Design()
    except Exception as e:                              # noqa: BLE001
        pytest.skip(f"no SolidCraft: {e}")
    out = str(tmp_path / "g.sc")
    scdesign.assembly(out, build_pair, ["base", "fl", "fr"], {"GRIP": "0 deg"}, ground="base", joints=[
        {"name": "LF", "parent": "base", "child": "fl", "origin": (-20, 0, 0), "axis": (0, 0, 1), "value": "GRIP"},
        {"name": "RF", "parent": "base", "child": "fr", "origin": (20, 0, 0), "axis": (0, 0, 1), "value": None},
        {"type": "gear", "a": "LF", "b": "RF"}])
    p = scraft.parts(out, GRIP="30 deg")
    xl, xr = p["fl"].center().X, p["fr"].center().X
    assert abs(xl + xr) < 0.2 and xl < -21                 # (mirror images, both turned)
