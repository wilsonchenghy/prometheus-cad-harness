import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
import numpy as np


def test_surface_cells_match_trimesh_voxels():
    import trimesh
    from build123d import Box, Cylinder, Pos
    from pcad import _surface_cells
    for sh in (Box(40, 20, 10), Pos(3, 2, 1) * Cylinder(8, 30)):
        v, f = sh.tessellate(0.3, 0.5)
        V, F = np.array([(p.X, p.Y, p.Z) for p in v]), np.array(f)
        for pitch in (1.0, 0.5):
            a = trimesh.Trimesh(V, F, process=False).voxelized(pitch).points
            b = _surface_cells(V, F, pitch)
            cells = lambda p: set(map(tuple, np.round(p / pitch).astype(int)))
            assert cells(a) == cells(b)
