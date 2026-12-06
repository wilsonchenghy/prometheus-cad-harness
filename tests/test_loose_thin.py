"""kinematics.loose_and_thin: a screw standing on a post clamps nothing; a hood drawn as a 0.3 mm skin is not a part"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
from build123d import Box, Cylinder, Pos  # noqa: E402
from kinematics import loose_and_thin  # noqa: E402


def _screw(x, head_z):
    """an M3 socket head: its head from head_z up, its shank 10 mm below"""
    return Pos(x, 0, head_z + 1.5) * Cylinder(2.75, 3) + Pos(x, 0, head_z - 5) * Cylinder(1.5, 10)


def test_a_screw_on_a_post_is_loose_a_clamping_one_is_not():
    base = Box(40, 40, 10)
    plate = Pos(0, 0, 6.5) * Box(20, 20, 3)                    # clamped: the head bears on the plate, the shank in the base
    clamp = _screw(0, 8)
    post = Pos(30, 0, 0) * Cylinder(4, 10)                      # a post with a screw standing on it, nothing under the head
    lone = _screw(30, 5)
    loose, thin = loose_and_thin([("base", base), ("plate", plate), ("screw_clamp", clamp), ("post", post),
                                  ("screw_lone", lone)])
    assert [r["part"] for r in loose] == ["screw_lone"], loose
    assert not thin


def test_a_skin_is_thin_a_wall_is_not():
    loose, thin = loose_and_thin([("hood", Box(40, 30, 0.3)), ("cover", Box(40, 30, 2)),
                                  ("label_front", Box(30, 10, 0.1))])
    assert [r["part"] for r in thin] == ["hood"] and not loose
