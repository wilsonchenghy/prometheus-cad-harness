"""The harness fixes the SolidCraft desk-arm parity benchmark found (cad_bench/benchmarks/sc_parity/arm/)."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "occ_services"))


def test_solidcraft_names_the_refused_edge():
    from scdesign import _err_point, _edge_dist
    msg = ('{"error": "not supported yet: the fillet is larger than the faces beside its edges allow, at the edge at '
           '(9.048, -23.900, 126.000), limited by the face containing (7.502, -22.900, 126.000)"}')
    assert _err_point(msg) == (9.048, -23.9, 126.0)
    assert _err_point("the fillet cannot be built") is None
    row = {"mid": (9.0, -23.9, 126.0), "start": (0.0, -23.9, 126.0), "end": (18.0, -23.9, 126.0)}
    assert _edge_dist(row, (9.048, -23.9, 126.0)) < 0.1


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
