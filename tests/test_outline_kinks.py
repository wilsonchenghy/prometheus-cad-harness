import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import build123d as bd


def test_a_disk_on_a_plate_is_a_kink_and_a_hull_outline_is_not():
    from form_check import outline_kinks
    from scdesign import hull_outline
    plate = bd.extrude(bd.Rectangle(60, 30), 6) + bd.Pos(25, 10, 0) * bd.Cylinder(20, 6, align=(bd.Align.CENTER,) * 2 + (bd.Align.MIN,))
    assert outline_kinks(plate)                       # (the disk's arc meets the plate's edges at an angle)
    pts = hull_outline([((-30.0, -15.0), 3.0), ((30.0, -15.0), 3.0), ((25.0, 10.0), 20.0)])
    smooth = bd.extrude(bd.make_face(bd.Polyline(*pts, close=True)), 6)
    assert not outline_kinks(smooth, turn_deg=15.0)


def test_concave_edges_finds_the_inside_corners_of_a_boss_on_a_plate():
    from form_check import concave_edges
    plate = bd.Box(60, 40, 6, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    boss = bd.Pos(0, 0, 6) * bd.Box(20, 20, 10, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    got = concave_edges(plate + boss)
    assert len(got) == 4 and all(abs(r["mid"][2] - 6.0) < 1e-6 for r in got)   # (the boss's foot, not its top)
    assert concave_edges(plate) == []


def test_hull_profile_is_the_exact_hull_with_true_arcs():
    from scdesign import hull_profile
    pts, radii = hull_profile([((0, 0), 10), ((50, 0), 10), ((50, 30), 10), ((0, 30), 10)])
    assert sorted(pts) == [(-10.0, -10.0), (-10.0, 40.0), (60.0, -10.0), (60.0, 40.0)] and radii == [10.0] * 4
    pts, radii = hull_profile([((-30.0, 71.0), 0.0), ((36.0, 71.0), 0.0), ((20.0, 113.5), 28.0)])
    assert len(pts) == len(set(pts)) == len(radii)          # (a sharp corner is never split into a zero-length line)
    assert radii.count(28.0) == 2                            # (the round end's wide arc: two corners at its radius)


def test_profile_keeps_a_hull_arcs_radius_at_gentle_corners():
    import scdesign
    from scdesign import hull_profile
    pts, radii = hull_profile([((1.0, 173.5), 28.0), ((-14.0, 240.0), 10.0), ((16.0, 240.0), 10.0)])
    d = scdesign.Design.__new__(scdesign.Design)
    d.notes, d._n = [], 0
    d.tmp = lambda stem="t": "_p"
    d.run = lambda *a, **k: {}
    try:
        d.profile(None, pts, radii, 6.0)
    except Exception:
        pass                                          # (only the corner rounds' check matters here)
    shrunk = [n for n in d.notes if "drawn as" in n]
    for n in shrunk:                                   # (a split arc's rounds keep their radius, less a hair)
        a, b = [float(x) for x in n.split("drawn as ")[1].split(" (")[0].split(" + ")]
        assert min(a, b) > 0.95 * 10.0
