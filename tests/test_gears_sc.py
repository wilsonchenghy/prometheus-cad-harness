import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import math
import pytest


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
