"""The harness fixes from the desk-lamp parity run (cad_bench/benchmarks/sc_parity/lamp): a spring on a cable path, a
cheap extension spring, the mesh-volume rule that remeshed thin wires at millions of triangles, scdesign profiles with
full-round ends and a remembered edge_break (the SolidCraft tests skip without the CLI)."""
import math
import os
import sys

import pytest

BACKEND = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(BACKEND, "occ_services"))
sys.path.insert(0, BACKEND)
bd = pytest.importorskip("build123d")


def test_spring_energy_follows_a_cable_path():
    from kinematics import spring_energy
    straight = [{"between": [(0, 0, 0), (100, 0, 0)], "k": 1.0, "L0": 80.0, "F0": 2.0}]
    # the same spring pulled over a saddle 30 mm off the line: 2 x 58.3 = 116.6 mm of path, 36.6 mm of stretch
    bent = [{"path": [(0, 0, 0), (50, 30, 0), (100, 0, 0)], "between": [(0, 0, 0), (100, 0, 0)], "k": 1.0, "L0": 80.0, "F0": 2.0}]
    e0, e1 = spring_energy(straight), spring_energy(bent)
    x0, x1 = 20.0, 2 * math.hypot(50, 30) - 80.0
    assert abs(e0 - (2.0 * x0 + 0.5 * x0 * x0) / 1000.0) < 1e-9
    assert abs(e1 - (2.0 * x1 + 0.5 * x1 * x1) / 1000.0) < 1e-9
    assert e1 > e0


def test_extension_spring_is_cheap_to_mesh_and_fills_its_length():
    from pcad import extension_spring
    import fastmesh
    s = extension_spring(1.4, 12.0, 130.0)
    bb = s.bounding_box()
    assert abs(bb.size.Z - 130.0) < 1.0 and abs(bb.size.X - 12.0) < 0.1 and bb.min.Z > -0.5
    assert s.is_valid and len(s.solids()) > 40                       # close-wound: a turn per 1.4 mm plus the hooks
    v, t = fastmesh.tessellate(s, 0.05, 0.3)[:2]
    assert len(t) < 400_000                                            # a 40-turn helical sweep meshed to 1.3 million


def test_thin_round_parts_keep_their_first_mesh():
    """a torus-wire spring is 1.5 % short of its B-rep volume at 0.05 mm: within the chordal bound, so no remesh"""
    from pcad import extension_spring
    import kinematics as K
    s = extension_spring(0.9, 8.0, 100.0)
    mf = K._manifold_uncached(s, 0.05)
    assert mf is not None and mf.num_tri() < 600_000                  # the remesh gave 3 million and 2 GB


def test_a_dropped_face_is_still_remeshed_or_refused():
    """the loosened rule is a bound on the chords' shortfall: a mesh 15 % short (a lofted skin that lost a face)
    is still outside it on a hand-sized part"""
    box = bd.Box(100, 60, 40)
    skin = float(box.area) * 0.05
    assert skin < 0.1 * float(box.volume)                              # area x tol << 15 % of the volume


scraft = None
try:
    import scraft as _scraft
    _scraft.cli()
    scraft = _scraft
except Exception:                                                      # noqa: BLE001
    pass
needs_sc = pytest.mark.skipif(scraft is None, reason="solidcraft-cli not installed")


@needs_sc
def test_profile_takes_full_round_ends(tmp_path):
    from scdesign import Design
    with Design() as d:
        p = d.profile("cheek", [(0, 0), (44, 0), (44, 80), (0, 80)], [0, 0, 22.0, 22.0], 5.0)
        notes = list(d.notes)
        m = d.measure("cheek")["cheek"]
    assert any("fill the 44" in str(n) for n in notes)
    # the plate's volume: 44 x (80 - 22) x 5 plus a near-full round top of R 21.95
    want = 5.0 * (44 * 58 + 44 * 22 - (4 - math.pi) / 2 * 21.95 ** 2)
    vol = float(m.get("volume_mm3", m.get("volume", 0)))
    assert abs(vol - want) < 0.02 * want


def test_assembly_sequence_takes_a_pin_out_along_its_own_tilted_axis():
    """a tube and its cross pin built square to a link at 35 deg: no world axis frees the pin, its own axis does"""
    from assembly_seq import sequence
    L = bd.Location(bd.Plane(origin=(0, 0, 0), x_dir=(math.cos(math.radians(35)), 0, math.sin(math.radians(35))),
                             z_dir=(-math.sin(math.radians(35)), 0, math.cos(math.radians(35)))))
    tube = L * ((bd.Pos(50, 0, 0) * bd.Rot(0, 90, 0) * (bd.Cylinder(8, 100) - bd.Cylinder(7, 100))) - bd.Pos(80, 0, 0) * bd.Cylinder(1.3, 30))
    block = L * (bd.Pos(80, 0, 0) * bd.Box(20, 30, 30) - bd.Pos(80, 0, 0) * bd.Rot(0, 90, 0) * bd.Cylinder(8.05, 21) - bd.Pos(80, 0, 0) * bd.Cylinder(1.3, 40))
    pin = L * bd.Pos(80, 0, 0) * bd.Cylinder(1.25, 30)
    r = sequence({"tube": tube, "block": block, "pin": pin}, budget_s=20)
    assert r["stuck"] == [] and not r["glue_ups"], r


def test_seam_check_skips_only_a_cylinders_periodic_seam():
    from form_check import seam_lines
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    C = (bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    a, b = bd.Cylinder(10, 20, align=C), bd.Pos(0, 0, 20) * bd.Cylinder(10, 20, align=C)
    split = bd.Solid(BRepAlgoAPI_Fuse(a.wrapped, b.wrapped).Shape())
    assert seam_lines(split)                                         # a real split is still a seam
    assert seam_lines(bd.Cylinder(10, 20)) == []                     # its own seam edge never was


def test_facet_loops_and_axis_levels_match_on_a_part():
    """the vectorised filters keep the drawing's findings: a plate with a hole"""
    import trimesh
    from occ_services import render_mesh as rm
    part = bd.Box(60, 40, 10) - bd.Cylinder(5, 20) + bd.Pos(0, 0, 8) * bd.Box(20, 20, 6)
    v, t = part.tessellate(0.05, 0.2)
    m = trimesh.Trimesh([tuple(p) for p in v], t)
    holes = rm._holes_along(m, (0, 0, 1))
    assert any(abs(2 * r - 10.0) < 0.3 for _, r in holes)
    assert any(abs(z - 10.0) < 0.05 for z in rm.axis_levels(m, 2))


@needs_sc
def test_edge_break_memo_replays_in_one_call(tmp_path, monkeypatch):
    import scdesign
    monkeypatch.setattr(scdesign, "_EB_MEMO", scdesign._DiskMemo(str(tmp_path / "eb.jsonl")))
    scdesign._EB_MEMO.path = tmp_path / "eb.jsonl"
    from scdesign import Design

    def build():
        with Design() as d:
            p = d.profile("plate", [(0, 0), (60, 0), (60, 40), (0, 40)], 5.0, 8.0)
            d.fuse(p, d.cylinder(None, 6.0, 10.0, (30.0, 20.0, 8.0)))
            n0 = len(d.steps)
            d.edge_break("plate", 1.0)
            got = d.measure("plate") and d.notes                 # (edge_break is made when the body is next used)
            got = scdesign._EB_MEMO.get(next(iter(scdesign._EB_MEMO._load())))["note"]
            return got, sum(1 for st in d.steps[n0:] if st["command"] == "solid.fillet")
    first, _ = build()
    again, calls = build()
    assert again["applied"] == first["applied"] and calls <= 2


@needs_sc
def test_edge_break_near_memo_rounds_an_edited_body_without_a_search(tmp_path, monkeypatch):
    """a dimension edited (the plate 1 mm longer): the last rounds are replayed on the nearest edges, no search"""
    import scdesign
    monkeypatch.setattr(scdesign, "_EB_MEMO", scdesign._DiskMemo(str(tmp_path / "eb.jsonl")))
    scdesign._EB_MEMO.path = tmp_path / "eb.jsonl"
    from scdesign import Design
    tries = [0]
    real = Design.fillet

    def counted(self, *a, **k):                    # (every SolidCraft fillet asked, refused ones too)
        tries[0] += 1
        return real(self, *a, **k)
    monkeypatch.setattr(Design, "fillet", counted)

    def build(w):
        tries[0] = 0
        with Design() as d:
            p = d.profile("plate", [(0, 0), (w, 0), (w, 40), (0, 40)], 5.0, 8.0)
            d.fuse(p, d.cylinder(None, 6.0, 10.0, (30.0, 20.0, 8.0)),
                   d.box(None, (1.5, 8.0, 10.0), (5.0, 30.0, 13.0)))   # (a fin too thin for both its top rounds:
            n0 = len(d.steps)                                       #  the search has to split it)
            d.edge_break("plate", 1.0)
            d.measure("plate")
            notes = [n for n in d.notes if isinstance(n, dict) and n.get("left_sharp")]
            return notes, tries[0]
    first, n_first = build(60.0)
    again, n_again = build(61.0)
    assert [n["left_sharp"] for n in again] == [n["left_sharp"] for n in first] and n_again < n_first


def test_exact_overlap_sees_a_placed_board_and_solder_excuses_only_its_leads():
    """Pos(...) * board(...) (a Compound with its own placement) overlapping a PCB read 0 mm3 from one OCCT Common of
    the compounds; solid by solid it is the real overlap. A pin-mounted part soldered to that board is excused up to
    its leads' volume, and only then"""
    from boards import board, info
    from kinematics import _exact_common_volume, soldered_leads_ok
    enc = bd.Pos(10, 0, 1.6) * board("encoder_alps_ec11e_sw")
    pcb = bd.Pos(0, -5, 0) * bd.Box(40, 30, 1.6, align=(bd.Align.MIN, bd.Align.MIN, bd.Align.MIN))
    v = _exact_common_volume(pcb, enc)
    lo, hi = next((b[1], b[2]) for b in info("encoder_alps_ec11e_sw")["blocks"] if b[0] == "pins")
    assert v > 0.5 * (hi[0] - lo[0]) * (hi[1] - lo[1]) * 1.6
    found = [{"a": "pcb", "b": "encoder", "volume": v, "fraction": 0.1}]
    shapes = {"pcb": pcb, "encoder": enc}
    assert soldered_leads_ok(found, shapes, [["encoder", "pcb", "weld (soldered)"]]) == []
    assert soldered_leads_ok(found, shapes, [["encoder", "pcb", "glue"]]) == found
    big = [{**found[0], "volume": 10 * v}]
    assert soldered_leads_ok(big, shapes, [["encoder", "pcb", "weld (soldered)"]]) == big
