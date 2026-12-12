import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import pytest
bd = pytest.importorskip("build123d")


def test_a_join_naming_screws_or_tabs_needs_them_in_the_model():
    from kinematics import join_claims
    from pcad import socket_head_screw
    lid = bd.Pos(0, 0, 1.25) * bd.Box(20, 20, 2.5) - bd.Cylinder(1.1, 20)
    base = bd.Pos(0, 0, -5) * bd.Box(20, 20, 10)
    joins = [["lid", "base", "two M2 screws"], ["lid", "base", "snap tabs each side"]]
    bare = join_claims([("lid", lid), ("base", base)], joins)
    held = join_claims([("lid", lid), ("base", base),
                        ("screw_lid", bd.Pos(0, 0, 2.5) * socket_head_screw("M2", 5, thread="pilot"))], joins[:1])
    assert [c["kind"] for c in bare] == ["screws", "a snap fit"] and not held


def test_asides_and_adhesives_are_not_fastener_claims():
    from kinematics import join_claims
    lid = bd.Pos(0, 0, 1.25) * bd.Box(20, 20, 2.5)
    base = bd.Pos(0, 0, -5) * bd.Box(20, 20, 10)
    joins = [["lid", "base", "double-sided foam tape (no screw reaches them)"], ["lid", "base", "on its spline (its centre screw)"],
             ["lid", "base", "snap fit and a drop of CA"]]
    assert join_claims([("lid", lid), ("base", base)], joins) == []


def test_screws_said_not_modelled_are_still_a_finding():
    from kinematics import join_claims
    lid = bd.Pos(0, 0, 1.25) * bd.Box(20, 20, 2.5)
    base = bd.Pos(0, 0, -5) * bd.Box(20, 20, 10)
    got = join_claims([("lid", lid), ("base", base)], [["lid", "base", "M2 screws (not modelled)"]])
    assert [(c["kind"], c["stated"]) for c in got] == [("screws", True)]
