"""form_check.edge_breaks / bare_box and the quality benchmark's score and image comparison."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

bd = pytest.importorskip("build123d")
pytest.importorskip("trimesh")
Image = pytest.importorskip("PIL.Image")

import form_check as fc  # noqa: E402


def test_edge_breaks_raw_rounded_chamfered():
    b = bd.Box(40, 30, 20)
    assert fc.edge_breaks(b)["share"] == 1.0
    assert fc.edge_breaks(bd.fillet(b.edges(), 1))["share"] == 0.0
    assert fc.edge_breaks(bd.chamfer(b.edges(), 1))["share"] == 0.0       # 45 deg chamfer edges are broken


def test_edge_breaks_ignores_pocket_rims_and_holes():
    b = bd.fillet(bd.Box(40, 30, 20).edges(), 2)
    pocket = b - bd.Pos(0, 0, 6) * bd.Box(30, 20, 10)                  # a sharp-rimmed pocket in a rounded block
    holed = b - bd.Cylinder(4, 40)
    r = fc.edge_breaks(pocket)
    assert r["share"] is not None and r["share"] < 0.05, r                # the rim is not outer skin
    assert fc.edge_breaks(holed)["share"] == 0.0                           # a hole's rim is not counted


def test_bare_box():
    assert fc.bare_box(bd.Box(20, 10, 5))
    assert not fc.bare_box(bd.Box(5, 5, 5))                                # under min_dim
    assert not fc.bare_box(bd.fillet(bd.Box(20, 10, 5).edges(), 1))


def test_score_and_ssim():
    from cad_bench import quality_bench as qb
    clean = {"sharp": 0.0, "sharp_parts": [], "ledges": 0, "families": 2, "seams": 0, "scoops": 0, "stacked": 0, "boxes": []}
    assert qb.score(clean) == 100.0
    assert qb.score({**clean, "sharp": 1.0, "sharp_parts": ["a"]}) < qb.score({**clean, "sharp": 0.3})
    a = Image.new("RGB", (64, 64), (200, 200, 200))
    b = a.copy()
    b.paste((20, 20, 20), (10, 10, 40, 40))
    assert qb._ssim(a, a) > 0.999 and qb._ssim(a, b) < qb.SSIM_CHANGED


def test_pcad_edge_break_rounds_only_outside_edges():
    import pcad
    b = bd.Box(60, 40, 20) - bd.Pos(0, 0, 6) * bd.Box(40, 20, 10) - bd.Cylinder(3, 40)
    out = pcad.edge_break(b, 1.0)
    assert out.is_valid and fc.edge_breaks(out)["share"] == 0.0
    assert abs(out.volume - b.volume) < 0.01 * b.volume                 # rounds, nothing else
    kept = pcad.edge_break(b, 1.0, keep=lambda e: e.center().Z < -9.9)   # the bed face's border stays sharp
    assert 0.1 < fc.edge_breaks(kept)["share"] < 0.5


def test_looks_report():
    parts = [("block", bd.Box(40, 30, 20)), ("round", bd.fillet(bd.Box(40, 30, 20).edges(), 2)),
             ("battery", bd.Box(70, 35, 20)), ("plate", bd.Box(100, 100, 2))]
    r = fc.looks_report(parts, bought=["battery"], process={"plate": "sheet"})
    assert [x["part"] for x in r["edge_breaks"]] == ["block"] and r["raw_boxes"] == ["block"]
    assert [x["part"] for x in r["stand_ins"]] == ["battery"]


def test_looks_report_finds_near_flush_steps():
    stepped = bd.Box(40, 30, 10) + bd.Pos(25, 0, 0) * bd.Box(10, 31, 10)     # a 31 mm block on a 30 mm beam
    flush = bd.Box(40, 30, 10) + bd.Pos(25, 0, 0) * bd.Box(10, 30, 10)
    assert fc.looks_report([("a", stepped)])["ledges"][0]["gap"] == 0.5
    assert fc.looks_report([("a", flush)])["ledges"] == []


def test_xt_pair_fills_the_stand_in_envelope():
    import pcad
    x = pcad.xt_pair(40.0, 21.0, 11.0)
    b = x.bounding_box()
    assert x.is_valid and len(x.solids()) == 1 and not fc.bare_box(x)
    assert all(abs(a - e) < 1e-6 for a, e in zip((b.size.X, b.size.Y, b.size.Z), (40.0, 21.0, 11.0)))


def test_plug_fills_the_stand_in_envelope_and_keeps_its_mating_face():
    import pcad
    lo, hi = (-37.3, -61.2, 0.0), (-21.7, -50.2, 6.4)
    p = pcad.plug(lo, hi, cable=(0, -1, 0), pins=3)
    b = p.bounding_box()
    assert p.is_valid and len(p.solids()) == 1 and not fc.bare_box(p)
    assert all(abs(a - e) < 1e-6 for a, e in zip((b.min.X, b.min.Y, b.min.Z, b.max.X, b.max.Y, b.max.Z), (*lo, *hi)))
    # the mating face (the end opposite the cable, y = -50.2 here) is a full flat face
    mate = [f for f in p.faces() if abs(f.center().Y - hi[1]) < 1e-6 and abs(abs(f.normal_at().Y) - 1) < 1e-6]
    assert mate and mate[0].area > 0.9 * (hi[0] - lo[0] - 1.6) * (hi[2] - lo[2] - 1.6)


def test_ledges_skip_counterbore_floors_but_find_steps():
    plate = bd.Box(40, 40, 6) - bd.Pos(0, 0, 2.5) * bd.Cylinder(3.25, 1.0) - bd.Cylinder(1.6, 10)
    assert fc.ledges(plate) == []                          # a 1 mm counterbore's floor is a seat
    step = bd.Pos(0, 0, 5) * bd.Box(30, 16, 10) + bd.Pos(0, 0, -3) * bd.Box(30, 14, 6)
    assert len(fc.ledges(step)) == 2                       # a 14 mm base under 16 mm cheeks: the lamp's old fork


def test_bare_box_skips_strips_and_labels():
    assert not fc.bare_box(bd.Box(60, 8, 0.15))          # a nickel strip is rectangular for real
    assert not fc.bare_box(bd.Box(40, 40, 0.1))          # a label
    assert fc.bare_box(bd.Box(46, 36, 31))                # an ESC drawn as a block is a stand-in


def test_finish_breaks_designed_parts_and_keeps_seats():
    import pcad
    base = bd.Box(60, 40, 10)
    block = bd.Pos(0, 0, 10) * bd.Box(20, 20, 10)               # sits on the base
    parts = {"base": base, "block": block, "battery": bd.Pos(0, 30, 0) * bd.Box(30, 15, 10), "plate": bd.Pos(0, -40, 0) * bd.Box(50, 30, 2)}
    out = pcad.finish(parts, purchased=["battery"], process={"plate": "sheet"})
    assert out["battery"] is parts["battery"] and out["plate"] is parts["plate"]
    assert fc.edge_breaks(out["block"])["share"] > 0                 # its seat on the base stays sharp ...
    assert fc.edge_breaks(out["block"])["share"] < 0.5               # ... the rest is broken
    assert out["base"].is_valid and out["block"].is_valid


def test_looks_items_stay_out_of_the_repair_loop():
    """studio.check_feedback (what the app's repair loops read) leaves the advisory looks items out (a bought stand-in
    blocks: it stays in); the plan split
    (agent_build, the check matrix, the viewer) lists them as advisory."""
    from occ_services import check_plan, studio
    res = {"ok": True, "edge_breaks": {"parts": [{"part": "block", "share": 1.0, "sharp_mm": 300.0, "worst": []}],
                                       "raw_boxes": [], "share": 1.0},
           "stand_ins": [{"part": "battery", "size": [70.0, 35.0, 20.0]}], "ledges": [{"part": "block", "n": 1, "gap": 0.5, "at": [0, 0, 0]}],
           "seams": [{"part": "block", "n": 4, "length": 10.0, "at": [20.0, -10.0, 0.0]}],
           "radius_families": [{"part": "block", "n": 5, "radii": [1.0, 3.0, 6.0, 10.0, 16.0]}]}
    assert not [p for p in studio.check_feedback(res) if p.startswith("Looks:")]
    assert [p for p in studio.check_feedback(res) if p.startswith("Stand-in:")]      # (a stand-in blocks)
    sp = check_plan.split(res, check_plan.plan_for(""), studio.check_feedback)
    assert len([p for p in sp["advisory"] if p.startswith("Looks:")]) == 4
    assert [p for p in sp["feedback"] if p.startswith("Stand-in:")] and len(sp["feedback"]) == 1
    assert set(sp["by_check"]) >= {"edge_breaks", "stand_ins", "ledges", "seams", "radius_families"}


def test_looks_report_finds_seams_and_radius_families():
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    a, b = bd.Box(40, 20, 10), bd.Pos(40, 0, 0) * bd.Box(40, 20, 10)
    seamed = bd.Solid(BRepAlgoAPI_Fuse(a.wrapped, b.wrapped).Shape())     # a raw union: the top / bottom stay split
    c = bd.Box(80, 60, 40)
    for (x, y), r in zip(((40, 30), (-40, 30), (-40, -30), (40, -30)), (3.0, 6.0, 10.0, 16.0)):
        e = min(c.edges().filter_by(bd.Axis.Z), key=lambda e: (e.center().X - x) ** 2 + (e.center().Y - y) ** 2)
        c = c.fillet(r, [e])
    top = [e for e in c.edges().group_by(bd.Axis.Z)[-1] if e.geom_type == bd.GeomType.LINE]
    c = c.fillet(1.0, [max(top, key=lambda e: e.length)])               # five unrelated radii on one part
    r = fc.looks_report([("seamed", seamed), ("many_radii", c), ("clean", a + b)])
    assert [x["part"] for x in r["seams"]] == ["seamed"]
    assert [x["part"] for x in r["radius_families"]] == ["many_radii"]


def test_edge_breaks_skips_mating_edges():
    block = bd.Pos(0, 0, 10) * bd.Box(20, 20, 10)
    base = bd.Box(60, 40, 10)
    alone = fc.edge_breaks(block)["share"]
    seated = fc.edge_breaks(block, neighbours=[base])["share"]        # its bottom rim sits on the base
    assert alone == 1.0 and seated == 1.0 and fc.edge_breaks(block, neighbours=[base])["outer_mm"] < fc.edge_breaks(block)["outer_mm"]


def test_near_coaxial_finds_holes_meant_to_line_up():
    plate = lambda z, dx: bd.Pos(0, 0, z) * bd.Box(40, 40, 5) - bd.Pos(dx, 0, z) * bd.Cylinder(1.7, 10)
    off = fc.near_coaxial([("bracket", plate(0, 0.0)), ("plate", plate(5, 0.3))])
    assert len(off) == 1 and off[0]["gap"] == 0.3 and {off[0]["a"], off[0]["b"]} == {"bracket", "plate"}
    assert fc.near_coaxial([("bracket", plate(0, 0.0)), ("plate", plate(5, 0.0))]) == []      # one axis: fine
    assert fc.near_coaxial([("bracket", plate(0, 0.0)), ("plate", plate(5, 0.05))]) == []     # under the floor
    assert fc.near_coaxial([("a", plate(0, 0.0)), ("b", plate(5, 0.3))], bought=["a", "b"]) == []   # two bought parts
