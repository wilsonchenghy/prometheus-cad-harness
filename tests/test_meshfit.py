"""Scan-to-CAD (occ_services/meshfit.py): a meshed panel rebuilt as a B-rep solid matches the mesh it came from."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

bd = pytest.importorskip("build123d")
trimesh = pytest.importorskip("trimesh")
pytest.importorskip("scipy")
pytest.importorskip("shapely")


def _cap_mesh():
    """a 2 mm spherical shell panel (outer R 100) cut to a rounded square outline with a hole: an STL-like mesh"""
    shell = bd.Sphere(100.0) - bd.Sphere(98.0)
    panel = shell & bd.Pos(0, 0, 100) * bd.Box(110, 90, 120)
    panel = panel - bd.Pos(20, 0, 100) * bd.Cylinder(12, 200)
    v, f = panel.tessellate(0.02, 0.1)
    m = trimesh.Trimesh(np.array([tuple(p) for p in v]), np.array(f))
    m.merge_vertices()
    return panel, m


def test_panel_matches_its_mesh():
    import meshfit
    exact, m = _cap_mesh()
    sol, info = meshfit.panel(m, centre=(0, 0, 0), cell=2.0)
    assert sol.is_valid and info["solids"] == 1
    assert abs(sol.volume - exact.volume) / exact.volume < 0.02, (sol.volume, exact.volume)
    v, f = sol.tessellate(0.05, 0.2)
    M = trimesh.Trimesh(np.array([tuple(p) for p in v]), np.array(f))
    pts = trimesh.sample.sample_surface(m, 4000, seed=0)[0]
    d = np.abs(trimesh.proximity.closest_point(M, pts)[1])
    assert np.median(d) < 0.05 and np.percentile(d, 99) < 0.6, (np.median(d), np.percentile(d, 99), d.max())
    # the hole survived as a hole: a point in its middle, on the shell's mid-surface, is outside the solid
    p = np.array([20.0, 0.0, 0.0])
    p = p + np.array([0, 0, np.sqrt(99.0 ** 2 - 20.0 ** 2)])
    assert not M.contains([p])[0]


def test_describe_mesh_reports_bodies():
    from cad_bench.reference.match import describe_mesh
    _, m = _cap_mesh()
    two = trimesh.util.concatenate([m, m.copy().apply_translation((300, 0, 0))])
    bodies, dropped = describe_mesh(two)
    assert len(bodies) == 2                     # (stray slivers of the tessellation are dropped, as in an STL)
    assert all(b["closed"] and abs(b["thickness"] - 2.0) < 0.15 for b in bodies), bodies


def test_sldprt_display_list_decodes_a_strip():
    """cad_bench/reference/sldprt.py: one face's triangle strip (the layout of SolidWorks' display lists) -> 2 triangles"""
    import struct
    from cad_bench.reference.sldprt import display_mesh
    P = np.array([[0, 0, 0], [0, 0.01, 0], [0.01, 0, 0], [0.01, 0.01, 0]], "<f4")         # metres
    N = np.tile(np.array([0, 0, 1], "<f4"), (4, 1))
    blob = (b"\x00" * 16 + struct.pack("<6i", 2, 1, 4, 8, 2, 1) + struct.pack("<i", 4) + struct.pack("<4i", 12, 100, 2, 4)
            + P.tobytes() + struct.pack("<4i", 12, 100, 2, 4) + N.tobytes() + b"\x00" * 16)
    m = display_mesh(blob)
    assert len(m.faces) == 2 and abs(m.area - 100.0) < 1e-3                # mm2 (float32 vertices)
    assert (m.face_normals[:, 2] > 0.99).all()                              # wound to the normals


def test_shellpanels_faceted_panel_and_shared_edge():
    """occ_services/shellpanels.py: a panel of a faceted face is one valid solid, its outside on the facets (a flat
    facet stays flat); two panels drawn on one shared line with a gap do not touch"""
    import shellpanels as sp
    head = sp.ellipsoid(front=130, back=140, side=110, top=170, bottom=170, n=2.5)
    planes = sp.mirrored([((1, 0, 0), 120.0), (tuple(sp.unit(-40, 0)), 112.0)])
    face = lambda d: sp.smin(sp.facets(d, planes), head(d), 3.0)
    a = sp.panel(face, [(-30, -20), (0, -20), (0, 20), (-30, 20)], wall=2.0, gap=1.0)
    b = sp.panel(face, [(0, -20), (30, -20), (30, 20), (0, 20)], wall=2.0, gap=1.0)
    assert a.is_valid and b.is_valid and a.volume > 0 and b.volume > 0
    assert (a & b) is None or sum(s.volume for s in (a & b).solids()) < 1e-6
    # on the front facet (x = 120) the outside is flat: a point straight ahead, just inside it, is in the panel
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt
    p = sp.unit(-10, 0) * (120.0 / sp.unit(-10, 0)[0]) - sp.unit(-10, 0) * 1.0
    k = BRepClass3d_SolidClassifier(a.wrapped, gp_Pnt(*map(float, p)), 1e-6)
    assert str(k.State()).endswith("IN")


def test_shellpanels_limb_panel():
    """a panel round a limb (cylindrical frame): one valid solid, on the side its outline says, its wall as asked"""
    import shellpanels as sp
    from build123d import Location, Plane
    loc = Location(Plane(origin=(0, 0, 0), x_dir=(1, 0, 0), z_dir=(0, 0, -1)))          # a limb pointing down
    surf = lambda th, s: sp.superellipse_r(th, 55.0, 50.0, 48.0, 2.4)
    p = sp.limb_panel(surf, [(-60, 20), (60, 20), (60, 200), (-60, 200)], loc, wall=3.0)
    bb = p.bounding_box()
    assert p.is_valid and bb.min.X > 15 and -201 < bb.min.Z < -199 and -21 < bb.max.Z < -19
    # the front's wall: 3 mm, from 52 to 55 mm ahead of the axis
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt
    state = lambda x: str(BRepClass3d_SolidClassifier(p.wrapped, gp_Pnt(x, 0.0, -100.0), 1e-6).State())
    assert state(53.5).endswith("IN") and state(56.0).endswith("OUT") and state(51.0).endswith("OUT")


def test_shellpanels_relief_tilted_and_open_line():
    """relief(): a region stood proud by its step inside, untouched outside, a smooth step at its edge; tilted(): a
    panel's own step leaning per degree; convert(open_line=True): an open line is not closed back to its start"""
    import shellpanels as sp
    flat = lambda d: np.full(np.asarray(d).shape[:-1], 100.0)
    sq = [(-10, -10), (10, -10), (10, 10), (-10, 10)]
    r = sp.relief(flat, [(sq, 3.0, 2.0)])(sp.unit(np.array([0.0, 9.0, 10.0, 11.0, 40.0, 180.0]), np.zeros(6)))
    assert np.allclose(r, [103, 103, 101.5, 100, 100, 100], atol=1e-6), r
    t = sp.tilted(flat, 2.0, per_az=0.1, about=(0.0, 0.0))(sp.unit(np.array([0.0, 10.0, -20.0]), np.zeros(3)))
    assert np.allclose(t, [102.0, 103.0, 100.0]), t
    pts = sp.convert([(0, 30), (-90, 30), (-180, 30)], None, sp.SAGITTAL, step=5.0, open_line=True)
    assert abs(pts[-1][0] % 360 - 150.0) < 1e-6 and len(pts) == 37      # ends at the back, not back at the front


def test_radial_map_scores_a_shape_against_itself_scaled():
    """cad_bench/reference/radial_map.py: a mesh against a copy of itself 1.4x bigger fits back with ~0 error"""
    from cad_bench.reference import radial_map as rm
    m = trimesh.creation.icosphere(subdivisions=5, radius=100.0)
    m.apply_scale((1.2, 1.0, 0.9))
    big = m.copy()
    big.apply_scale(1.4)
    Pd, Pr = rm.points(m, n=300_000), rm.points(big, n=300_000)
    Q, s = rm.fit(Pd, Pr, (0.0, 0.0, 0.0))
    rep, *_ = rm.report(rm.rmap(Pd, (0, 0, 0), 2.0), rm.rmap(Q, (0, 0, 0), 2.0), res=2.0)
    assert abs(s - 1 / 1.4) < 0.01 and rep["all"]["median"] < 0.5, (s, rep["all"])


def test_shellpanels_local_frame_and_lift_net():
    """local_frame centres a panel on itself; fit_lift_net + lift_net give a fair panel shape back from samples"""
    import shellpanels as sp
    F = sp.local_frame((-1.0, -0.5, 0.2))
    d = sp.unit(np.array([0.0]), np.array([0.0]), F)[0]
    assert np.allclose(d, np.array([-1.0, -0.5, 0.2]) / np.linalg.norm([-1.0, -0.5, 0.2]))
    base = lambda d: np.full(np.asarray(d).shape[:-1], 100.0)
    rng = np.random.default_rng(0)
    a, e = rng.uniform(-20, 20, 3000), rng.uniform(-15, 15, 3000)
    shape = lambda a, e: 100 + 3 * np.cos(np.radians(a) * 4) + 0.05 * e
    V, rms = sp.fit_lift_net(base, F, (-22, 22, -17, 17), a, e, shape(a, e), (7, 6), 0.01)
    f = sp.lift_net(base, F, (-22, 22, -17, 17), V)
    q = np.array([0.0, 10.0, -12.0])
    got = f(sp.unit(q, q * 0.5, F))
    assert rms < 0.05 and np.allclose(got, shape(q, q * 0.5), atol=0.1), (rms, got)
