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



def test_glb_facets_follow_the_largest_curve_not_the_part_s_size(tmp_path):
    """the GLB's angular step comes from the part's largest curve radius: an R56 drum is meshed smooth (~0.1 rad), a
    long swept cable keeps the 0.3 rad cap (its 1 mm round: the part's size made every small circle 105 facets, a 5
    inch quad's full round 36 s -> 137 s)"""
    import math
    import os
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
    import build123d as bd
    import occ_runner
    from pcad import cable
    drum = bd.Cylinder(56, 30)
    lead = cable([(0, 0, 0), (120, 0, 0), (120, 80, 0), (200, 80, 20)], od=1.9)
    assert abs(occ_runner._largest_curve_radius(drum) - 56) < 1e-6
    r = occ_runner._largest_curve_radius(lead)
    assert r < 10.0, r                                          # the bend's radius, not the 230 mm run
    ang = lambda R: min(0.3, max(0.06, 2 * math.acos(1 - 0.08 / max(1.0, R))))
    assert ang(56) < 0.11 and ang(r) == 0.3
    for name, part in (("drum", drum), ("lead", lead)):
        assert occ_runner._export_glb(part, str(tmp_path / f"{name}.glb"), 0.1)
