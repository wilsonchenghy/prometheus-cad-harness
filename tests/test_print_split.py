"""print_split: parts printed as one piece (PRINT_AS_ONE) unioned as meshes, and a mesh bigger than the bed halved"""
import numpy as np
import trimesh

from cad_bench.print_split import _mesh_fits, _mesh_split


def test_union_of_touching_boxes_is_one_body():
    a = trimesh.creation.box((40, 40, 10))
    b = trimesh.creation.box((40, 40, 10))
    b.apply_translation((39.0, 0, 0))                       # (overlapping 1 mm: a glued lap)
    u = trimesh.boolean.union([a, b], engine="manifold")
    assert len(u.split(only_watertight=False)) == 1
    assert u.is_watertight
    assert abs(u.volume - (79.0 * 40 * 10)) < 1.0


def test_mesh_split_fits_the_bed():
    m = trimesh.creation.box((400, 60, 20))
    assert not _mesh_fits(m, [256, 256, 256])
    pieces = _mesh_split(m, [256, 256, 256])
    assert len(pieces) == 2
    assert all(_mesh_fits(p, [256, 256, 256]) and p.is_watertight for p in pieces)
    assert abs(sum(p.volume for p in pieces) - m.volume) < 1e-3 * m.volume
