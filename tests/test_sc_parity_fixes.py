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
    assert sequence(parts, root="base", groups=[["socket", "peg"]])["stuck"] == []


def _has_solidcraft():
    try:
        import scraft
        scraft.cli()
        return True
    except Exception:
        return False


def test_a_twin_insert_is_not_copied_from_a_reshaped_body():
    """the same piece inserted twice: the second may be copied from the first, but not once the first has been
    renamed and joined into something bigger (the copy would be the whole joined part)"""
    import pytest
    if not _has_solidcraft():
        pytest.skip("solidcraft-cli not installed")
    from build123d import Box, Pos
    from scdesign import Design
    piece = Box(10, 10, 10)
    with Design() as d:
        d.shape("first", Pos(0, 0, 5) * piece, probe=False)
        d.rename("first", "link")
        d.fuse("link", d.box(None, (40, 10, 10), (25, 0, 5)))
        d.shape("second", Pos(0, 100, 5) * piece, probe=False)
        assert abs(d.body_shape("second").volume - 1000.0) < 1.0     # the piece, not the joined link


def test_meshes_closed():
    from build123d import Box
    from scdesign import _meshes_closed
    assert _meshes_closed(Box(10, 10, 10))


def test_a_wrapped_beam_does_not_poke_through_its_cover():
    """wrap(): a round cover over a square beam, the beam trimmed inside it - no corner outside the cover's radius
    over its span (the bimanual's forearm, Dec 11)"""
    import math
    import pytest
    if not _has_solidcraft():
        pytest.skip("solidcraft-cli not installed")
    from scdesign import Design
    with Design() as d:
        beam = d.box(None, (100, 60, 60), (0, 0, 0))             # (a 60 x 60 beam: corners 42.4 out)
        d.rename(beam, "beam")
        d.wrap("cover", "beam", 33.0, -30.0, 30.0, (0, 0, 0), "X")
        b = d.body_shape("beam")
        mid = [v for v in b.vertices() if -29.0 < v.X < 29.0]
        assert all(math.hypot(v.Y, v.Z) <= 33.0 for v in mid)     # inside the cover over its span
        assert abs(d.body_shape("cover").bounding_box().size.Y - 66.0) < 0.5


def test_a_reference_board_keeps_each_photos_aspect(tmp_path):
    """ref_board scales by height only: a tall photo stays tall (a crop forced into a box stretched R1 Pro 1.6x)"""
    from PIL import Image
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
    from cad_bench.ref_board import board
    a, b = tmp_path / "a.png", tmp_path / "b.png"
    Image.new("RGB", (252, 315)).save(a)          # tall (0.8)
    Image.new("RGB", (800, 400)).save(b)          # wide (2.0)
    out = Image.open(board([str(a), str(b)], str(tmp_path / "o.png"), height=300, per_row=2))
    assert out.size == (240 + 600, 300)           # 252/315*300 = 240, 800/400*300 = 600


def test_a_faired_loft_follows_its_control_curves():
    """faired_loft: the body's extents are the control values' (half width, front, back) - a smooth shell from curves"""
    import pytest
    if not _has_solidcraft():
        pytest.skip("solidcraft-cli not installed")
    from scdesign import Design
    with Design() as d:
        d.faired_loft("t", [0.0, 50.0, 100.0], [40.0, 60.0, 40.0], [30.0, 45.0, 30.0], [25.0, 30.0, 25.0])
        bb = d.body_shape("t").bounding_box()
        assert abs(bb.max.Y - 60.0) < 1.0 and abs(bb.max.X - 45.0) < 1.0 and abs(bb.min.X + 30.0) < 1.0
        assert abs(bb.size.Z - 100.0) < 0.5


def test_a_faired_panel_is_a_skin_cut_to_its_region():
    """faired_panel: a skin t thick over the faired body, only inside its region (a layered shell's one panel)"""
    import pytest
    if not _has_solidcraft():
        pytest.skip("solidcraft-cli not installed")
    from scdesign import Design
    with Design() as d:
        z, w, f, b = [0.0, 50.0, 100.0], [40.0, 60.0, 40.0], [30.0, 45.0, 30.0], [25.0, 30.0, 25.0]
        reg = d.box_corner(None, [100.0, 200.0, 100.0], [10.0, -100.0, 0.0])          # (the front: x > 10)
        d.faired_panel("p", z, w, f, b, 3.0, reg)
        bb = d.body_shape("p").bounding_box()
        assert bb.min.X >= 9.5 and abs(bb.max.X - 48.0) < 1.0                          # (45 + 3, front only)
