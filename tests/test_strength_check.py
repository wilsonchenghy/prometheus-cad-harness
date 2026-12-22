"""strength_check: a thin web between two bolted ends is found, a thick one passes"""
import sys
from pathlib import Path

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[1] / "occ_services")]


def _margin(web):
    import trimesh
    from build123d import Box, Pos
    from cad_bench import strength_check as sc
    s = Pos(-40, 0, 0) * Box(30, 60, 20) + Pos(40, 0, 0) * Box(30, 60, 20) + Box(60, 60, web)
    v, t = s.tessellate(0.05)
    m = trimesh.Trimesh([tuple(p) for p in v], t)
    screws = [(f"screw_{g}_{i}", trimesh.creation.cylinder(1.5, 16, transform=trimesh.transformations.translation_matrix([x, y, 0])))
              for g, x0 in (("a", -45), ("b", 45)) for i, (x, y) in enumerate(((x0 - 5, -20), (x0 - 5, 20), (x0 + 5, 0)))]
    for _, c in screws:
        m = m.difference(c)
    g = sc.groups_on(m, screws)
    assert sorted(g) == ["screw_a", "screw_b"]
    return sc.one(("p", (m.vertices, m.faces), sc.MATERIALS["PA6-CF"], g["screw_a"], g["screw_b"], [27.0] * 3, 3000))[1]["margin"]


def test_a_thin_web_is_weak_and_a_thick_one_holds():
    from cad_bench.strength_check import spread
    pts = np.array([[0, 0, 0], [10, 0, 0], [0, 10, 0.0]])
    F = spread(pts, [0, 0, 5.0])
    assert abs(F.sum(0)).max() < 1e-6 and abs(np.cross(pts, F).sum(0) - [0, 0, 5000]).max() < 1e-3
    assert _margin(2.5) < 1.0 and _margin(16.0) > 2.0
