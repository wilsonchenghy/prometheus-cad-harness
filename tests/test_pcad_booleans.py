"""pcad.solids_of and pcad.cut_each: boolean results without stray pieces, and cuts that are checked to have taken."""
import os
import sys

import pytest

BACKEND = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(BACKEND, "occ_services"))
bd = pytest.importorskip("build123d")


def test_cut_each_takes_every_tool():
    from pcad import cut_each
    block = bd.Box(100, 40, 20)
    tools = [bd.Pos(x, 0, 0) * bd.Cylinder(5, 30) for x in (-30, 0, 30)]
    tools.append(bd.Pos(200, 0, 0) * bd.Box(5, 5, 5))           # misses the block: skipped, not an error
    out = cut_each(block, tools)
    assert out.is_valid and len(out.solids()) == 1
    hole = 3.14159265 * 25 * 20
    assert abs((block.volume - out.volume) - 3 * hole) < 0.01 * 3 * hole
    for t in tools[:3]:
        left = out & t
        assert (left.volume if left else 0.0) < 0.5


def test_cut_each_fuses_a_tool_made_of_overlapping_pieces():
    from pcad import cut_each
    block = bd.Box(100, 40, 20)
    tool = bd.Compound(children=[bd.Pos(-5, 0, 0) * bd.Box(20, 10, 30), bd.Pos(5, 0, 0) * bd.Box(20, 10, 30)])
    out = cut_each(block, [tool])
    assert abs((block.volume - out.volume) - 30 * 10 * 20) < 1.0


def test_solids_of_drops_slivers_and_unwraps_one_solid():
    from pcad import solids_of
    one = solids_of(bd.Compound(children=[bd.Box(10, 10, 10), bd.Pos(50, 0, 0) * bd.Box(0.5, 0.5, 0.5)]))
    assert isinstance(one, bd.Solid) and abs(one.volume - 1000) < 1e-6
    two = solids_of(bd.Compound(children=[bd.Box(10, 10, 10), bd.Pos(50, 0, 0) * bd.Box(5, 5, 5)]))
    assert len(two.solids()) == 2


def _tight_volume(s):
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(s.wrapped, g, 1e-9, True)
    return g.Mass()


def test_tile_surface_boolean_untile_is_the_plain_boolean():
    import math
    from pcad import common_and_cut, tile_surface, untile
    pts = [(10 * math.cos(a / 20 * 2 * math.pi), 10 * math.sin(a / 20 * 2 * math.pi) * (1 + 0.3 * (a % 3))) for a in range(20)]
    loft = bd.Solid.make_loft([bd.Pos(0, 0, z) * bd.Wire([bd.Spline(*[(x * (1 + z / 80), y, 0) for x, y in pts],
                                                                    periodic=True)]) for z in (0, 20, 40, 60)])
    tiled, tiles = tile_surface(loft, 4, 2)
    assert tiles and len(tiled.faces()) > len(loft.faces()) and tiled.is_valid
    for tool in (bd.Box(5, 5, 200), bd.Pos(10, 0, 30) * bd.Box(8, 30, 8)):
        plain, fast = loft - tool, untile(tiled - tool, tiles)
        assert fast.is_valid and abs(_tight_volume(fast) - _tight_volume(plain)) < 1e-6 * _tight_volume(plain)
        assert not (plain - fast).solids() and not (fast - plain).solids()
    a, b = common_and_cut(loft, bd.Box(15, 15, 30))
    assert abs(_tight_volume(a) - _tight_volume(loft & bd.Box(15, 15, 30))) < 1e-6 * _tight_volume(a)
    assert abs(_tight_volume(b) - _tight_volume(loft - bd.Box(15, 15, 30))) < 1e-6 * _tight_volume(b)
    assert tile_surface(loft - bd.Box(100, 100, 10))[1] == []          # a trimmed face: left as it is
