import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import pytest
bd = pytest.importorskip("build123d")


def test_a_head_half_buried_in_an_edge_and_a_good_seat():
    """a plate 2.5 thick on a block, an M2 down through it into the block: its head on the plate's face is fine; the
    head sunk in a pocket that the plate's edge runs across (the seat broken out through the side) is not"""
    from kinematics import loose_and_thin
    from pcad import socket_head_screw
    block = bd.Pos(0, 0, -5) * bd.Box(20, 20, 10)
    hole = bd.Cylinder(1.1, 20)
    good = loose_and_thin([("block", block), ("plate", bd.Pos(0, 0, 1.25) * bd.Box(20, 20, 2.5) - hole),
                           ("screw_a", bd.Pos(0, 0, 2.5) * socket_head_screw("M2", 5, thread="pilot"))])[0]
    edge = bd.Pos(10.0, 0, 1.75) * bd.Box(20, 20, 3.5) - hole - bd.Pos(0, 0, 3.0) * bd.Cylinder(2.1, 4.0)
    bad = loose_and_thin([("block", block), ("plate", edge),
                          ("screw_a", bd.Pos(0, 0, 1.0) * socket_head_screw("M2", 5, thread="pilot"))])[0]
    assert not good, good
    assert bad and "half-buried" in bad[0].get("why", ""), bad


def test_a_head_on_the_part_its_thread_is_in_clamps_nothing():
    """head and thread in the same block, a wall standing just beside the head: two parts touched, nothing clamped"""
    from kinematics import loose_and_thin
    from pcad import socket_head_screw
    block = bd.Pos(0, 0, -5) * bd.Box(20, 20, 10)
    wall = bd.Pos(2.2 + 2.5, 0, 5) * bd.Box(5, 20, 10)     # (0.3 off the head's side)
    r = loose_and_thin([("block", block), ("wall", wall), ("screw_a", socket_head_screw("M2", 5, thread="pilot"))])[0]
    assert r and "clamps nothing" in r[0].get("why", ""), r
