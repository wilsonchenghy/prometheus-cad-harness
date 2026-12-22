"""cad_bench.fit_audit on made-up bodies: a hidden overlap and a buried screw are found, a contact, a tapped screw and a
clear joint pass, a joint swinging into its neighbour is named (no SolidCraft needed)"""
import sys
from pathlib import Path

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1])]
import trimesh  # noqa: E402

from cad_bench import fit_audit as fa  # noqa: E402


def box(size, at):
    return trimesh.creation.box(size, trimesh.transformations.translation_matrix(at))


def test_fits():
    base = box([40, 40, 10], [0, 0, 5])
    inside = box([10, 10, 10], [0, 0, 12])             # 3 deep into the base
    on_top = box([10, 10, 10], [14, 0, 15])            # touching
    screw = trimesh.creation.cylinder(1.5, 8, transform=trimesh.transformations.translation_matrix([-12, 0, 5]))
    F, S, _ = fa.fits([("a", "base", base), ("b", "lump", inside), ("c", "cap", on_top), ("a", "screw_1", screw)],
                      5.0, 0.12, [])
    assert [(f["a"], f["b"], f["mm3"]) for f in F] == [("a/base", "b/lump", 300)]
    assert len(S) == 1 and "screw_1" in S[0]["b"]
    assert not fa.fits([("a", "base", base), ("b", "lump", inside)], 5.0, 0.12, [("base", "lump")])[0]


def test_sweep():
    post = box([10, 10, 60], [0, 0, 30])
    arm = box([40, 6, 6], [30, 0, 30])
    wall = box([10, 10, 60], [0, 40, 30])
    j = [{"name": "J1", "type": "revolute", "a": "post", "b": "arm", "frame": {"origin": [0, 0, 0], "z": [0, 0, 1]},
          "value": 0.0, "limits": [0, 60]},
         {"name": "fix_wall", "type": "rigid", "a": "post", "b": "wall", "frame": {}, "value": None, "limits": None}]
    B = [("post", "p", post), ("arm", "a", arm), ("wall", "w", wall)]
    assert fa.sweeps(B, j, 9, 20.0) == []
    j[0]["limits"] = [0, 120]
    hit = fa.sweeps(B, j, 9, 20.0)
    assert hit and {hit[0]["a"], hit[0]["b"]} == {"arm", "wall"} and fa.apart(j, "arm", "wall") == 1
