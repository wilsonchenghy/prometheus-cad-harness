"""The GEAR_PAIRS check meshes only what can meet the partner: a rack printed on a whole jaw (Dec 5)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
bd = pytest.importorskip("build123d")

from build123d import Pos, Rot, Box                                     # noqa: E402
from pcad import spur_gear, rack                                        # noqa: E402
import kinematics                                                       # noqa: E402


def test_clip_keeps_the_teeth_and_drops_the_far_body():
    m, z = 1.25, 12
    pin = spur_gear(m, z, 5.0, backlash=0.15)
    rk = Pos(-15.7, m * z / 2 + 8 - m, 2.5) * Rot(90, 0, 0) * rack(m, 31.4, 5.0, 8.0, backlash=0.15)
    jaw = rk + Pos(0, 20, 40) * Box(10, 10, 60)                          # a body far from the pinion
    cut = kinematics._clip_to(jaw, pin, 2.0)
    assert cut is not None and cut.volume < jaw.volume
    rows = kinematics.gear_mesh({"pinion": pin, "jaw": jaw}, [("pinion", "jaw")])
    assert "error" not in rows[0], rows
