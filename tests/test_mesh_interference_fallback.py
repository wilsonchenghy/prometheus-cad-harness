"""mesh_interference: a part that will not mesh into a closed manifold is checked exactly, never skipped (Oct 15: a
torsion spring 210 mm3 into the wearer's head never showed in the helmet's swing check)"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from build123d import Box, Pos  # noqa: E402

import kinematics  # noqa: E402


def test_unmeshable_part_checked_exactly(monkeypatch):
    real = kinematics._manifold
    a, b = Box(20, 20, 20), Pos(15, 0, 0) * Box(20, 20, 20)          # 5 x 20 x 20 = 2000 mm3 in common
    monkeypatch.setattr(kinematics, "_manifold", lambda s, tol=0.05: None if s is b else real(s, tol))
    hits = kinematics.mesh_interference([("a", a), ("b", b)])
    assert len(hits) == 1 and hits[0]["exact"]
    assert abs(hits[0]["volume"] - 2000.0) < 1.0


def test_unmeshable_clear_part_not_reported(monkeypatch):
    real = kinematics._manifold
    a, b = Box(20, 20, 20), Pos(25, 0, 0) * Box(20, 20, 20)
    monkeypatch.setattr(kinematics, "_manifold", lambda s, tol=0.05: None if s is b else real(s, tol))
    assert kinematics.mesh_interference([("a", a), ("b", b)]) == []
