"""occ_services/posing.py: an assembly poses its modules by their top-level literals"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
from posing import run_posed, scaled  # noqa: E402


def test_run_posed_sets_literals(tmp_path):
    p = tmp_path / "m.py"
    p.write_text("FACE = 0.0\nOTHER = 2\nout = FACE * 2 + OTHER\n")
    assert run_posed(str(p))["out"] == 2
    assert run_posed(str(p), {"FACE": 10.0})["out"] == 22
    assert run_posed(str(p), scaled({"m.py": {"FACE": 10.0}}, "m.py", 0.5))["out"] == 12


def test_missing_literal_raises(tmp_path):
    p = tmp_path / "m.py"
    p.write_text("x = 1\n")
    with pytest.raises(ValueError):
        run_posed(str(p), {"FACE": 1.0})
    assert scaled({"m.py": {"FACE": 1.0}}, "m.py", 0.0) == {}


def test_between_interpolates_a_hinge():
    import numpy as np
    from build123d import Axis, Box, Pos
    from posing import between, rigid, scale_motion
    a = Pos(50, 0, 0) * Box(20, 10, 5)
    b = a.rotate(Axis((0, 0, 0), (0, 0, 1)), 90.0)
    M = rigid(a, b)
    assert M is not None and np.allclose(M[:3, :3], [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-6)
    H = scale_motion(M, 0.5)                                 # half way: 45 deg about the same axis
    c = H @ np.array([50.0, 0, 0, 1])
    assert np.allclose(c[:3], [50 * np.cos(np.pi / 4), 50 * np.sin(np.pi / 4), 0], atol=1e-6)
    pose = between({"p": a, "q": Box(1, 1, 1)}, {"p": b, "q": Box(1, 1, 1)})
    assert pose.moving == ["p"] and set(pose({"OPEN": 0.3})["moves"]) == {"p"}
