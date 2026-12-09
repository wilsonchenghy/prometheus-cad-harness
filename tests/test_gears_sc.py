import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import math
import pytest


def test_involute_outlines_are_clean_polygons():
    from shapely.geometry import Polygon
    from scdesign import involute_outline
    for z, lo, hi in ((12, 4.75, 7.0), (24, 10.75, 13.0), (60, 29.0, 31.25)):
        p = involute_outline(1.0, z, math.pi / 2 - 0.03, lo, hi)
        assert Polygon(p).is_valid and len(set(p)) == len(p)
        for i in range(len(p)):                # (no three in a row on one line: SolidCraft refuses those)
            (ax, ay), (bx, by), (cx, cy) = p[i - 2], p[i - 1], p[i]
            assert abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)) > 1e-9


def test_planetary_refuses_what_cannot_be_built():
    from scdesign import planetary
    with pytest.raises(ValueError, match="tips"):
        planetary(12, 24, 60, 4)                # (four 24-tooth planets do not fit round a 12 sun)
    with pytest.raises(ValueError, match="whole"):
        planetary(12, 24, 60, 5)
    with pytest.raises(ValueError, match="zs \\+ 2 zp"):
        planetary(12, 24, 61, 3)
    g = planetary(12, 24, 60, 3)
    assert g["ratio"] == 6 and g["a"] == 18 and len(g["planets"]) == 3
