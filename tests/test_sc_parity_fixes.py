"""Harness fixes a SolidCraft desk-arm parity run found."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "occ_services"))



def test_bench_groups_are_the_nested_assembly_lists():
    from occ_runner import _bench_groups
    order = ["base", "servo_1", ["turret", "servo_2"], ["upper_arm", ["servo_3", "bus_3"]], "deck"]
    assert _bench_groups(order) == [["turret", "servo_2"], ["upper_arm", "servo_3", "bus_3"], ["servo_3", "bus_3"]]
    assert _bench_groups(None) == []


def test_a_bench_group_is_put_together_in_its_own_frame():
    """a peg in a socket tilted 35 deg: no world-axis move takes it out, the socket's own axis does; declared as a bench
    sub-assembly it is not stuck"""
    from build123d import Box, Cylinder, Pos, Rot
    from assembly_seq import sequence
    tilt = Pos(0, 0, 20) * Rot(0, 35, 0)
    socket = tilt * (Box(30, 30, 30) - Pos(0, 0, 5) * Cylinder(6, 30))
    peg = tilt * (Pos(0, 0, 5) * Cylinder(6, 20))
    base = Pos(0, 0, -30) * Box(120, 120, 10)
    parts = {"base": base, "socket": socket, "peg": peg}
    assert sequence(parts, root="base")["stuck"] == ["peg", "socket"]
    assert sequence(parts, root="base", groups=[["socket", "peg"]])["stuck"] == []
