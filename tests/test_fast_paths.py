"""The geometry session's caches keep results identical: a GLB read back from the mesh cache is the mesh as parsed"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))


def test_glb_mesh_cache_gives_the_parsed_mesh(tmp_path, monkeypatch):
    import build123d as bd
    import printability
    monkeypatch.setenv("PROMETHEUS_CAD_CACHE", str(tmp_path / "cache" / "blend"))
    part = bd.Box(20, 10, 5) - bd.Cylinder(3, 10)
    glb = tmp_path / "p.glb"
    bd.export_gltf(part, str(glb), binary=True, linear_deflection=0.1, angular_deflection=0.3)
    a = printability.load_glb_part(str(glb))                 # parsed, and kept
    assert list((tmp_path / "cache" / "glbmesh").glob("*.npz"))
    b = printability.load_glb_part(str(glb))                 # from the cache
    assert np.array_equal(a.vertices, b.vertices) and np.array_equal(a.faces, b.faces)
    assert np.allclose(a.face_normals, b.face_normals) and abs(a.volume - b.volume) < 1e-9

