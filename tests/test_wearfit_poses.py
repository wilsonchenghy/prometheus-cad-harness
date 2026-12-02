"""cad_bench.wearfit.pose_check: a program re-run per pose, its moving parts found and checked by themselves"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

PROG = '''
from build123d import Axis, Box, Pos
ANG = 0.0
wall = Pos(0, 36, 0) * Box(60, 4, 40)
door = Pos(20, 0, 0) * Box(40, 2, 30)
knob = Pos(35, 0, 18) * Box(4, 4, 4)
door, knob = (s.rotate(Axis((0, 0, 0), (0, 0, 1)), ANG) for s in (door, knob))
parts = {"wall": wall, "door": door, "knob": knob}
'''


def test_pose_check_finds_the_swing_clash(tmp_path):
    from cad_bench.wearfit import pose_check
    p = tmp_path / "door.py"
    p.write_text(PROG)
    out = pose_check(str(p), [{"ANG": 0.0}, {"ANG": 45.0}, {"ANG": 90.0}], min_mm3=1.0)
    assert out[0] == [] and out[1] == []
    assert any({h[0], h[1]} == {"door", "wall"} for h in out[2])          # at 90 deg the door is in the wall
    assert not any({h[0], h[1]} == {"door", "knob"} for h in out[2])     # (they move together: not checked)
