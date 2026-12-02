"""A cable is the same shape every time it is built. build123d's FilletPolyline closed each corner's fillet triangle
with an edge between a *set* of two vertices (hashed by their OCC address), so the arc, the sweep and every mesh of a
cable changed from build to build and every content cache missed on cables; pcad.fillet_polyline fixes the order."""
import hashlib
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))

ROUTES = [  # the social wheelbot's right hip lead, its battery lead, and a generic 3-D route
    ([(8.3e-15, -90.0, 332.5), (1.09e-14, -90.0, 321.0), (0.0, -76.0, 342.6), (78.0, -42.0, 342.6),
      (78.0, -42.0, 333.9)], 6.5),
    ([(-116.0, 0.0, 254.0), (-100.0, 0.0, 254.0), (-97.0, -10.0, 285.0), (-96.0, -30.0, 289.0),
      (-96.0, -30.0, 307.0), (-80.0, -55.0, 356.6), (-51.6, -65.0, 341.6), (-51.6, -65.0, 329.6)], 8.0),
    ([(0, 0, 0), (40, 0, 0), (40, 30, 5), (80, 30, 20), (80, -10, 40), (10, -10, 40)], 3.0),
]


def _brep_hash(shape):
    from OCP.BRepTools import BRepTools
    fd, p = tempfile.mkstemp(suffix=".brep")
    os.close(fd)
    try:
        BRepTools.Write_s(shape.wrapped, p)
        with open(p, "rb") as f:
            return hashlib.sha1(f.read()).hexdigest()
    finally:
        os.remove(p)


def _mesh_hash(shape):
    import fastmesh
    v, t = fastmesh.tessellate(shape, 0.3, 0.2)[:2]
    return hashlib.sha1(np.ascontiguousarray(v).tobytes() + np.ascontiguousarray(t).tobytes()).hexdigest()


def test_a_cable_builds_the_same_every_time():
    import pcad
    for route, od in ROUTES:
        breps = {_brep_hash(pcad.cable(route, od)) for _ in range(6)}
        assert len(breps) == 1, f"cable through {route[:2]}...: {len(breps)} different shapes in 6 builds"
        meshes = {_mesh_hash(pcad.cable(route, od)) for _ in range(3)}
        assert len(meshes) == 1


def test_fillet_polyline_is_build123ds_wire():
    import pcad
    from build123d import FilletPolyline, GeomType
    for route, od in ROUTES:
        ours = pcad.fillet_polyline(*route, radius=1.5)
        theirs = FilletPolyline(*route, radius=1.5)
        assert len(ours.edges()) == len(theirs.edges())
        assert sorted(e.geom_type == GeomType.CIRCLE for e in ours.edges()) == \
            sorted(e.geom_type == GeomType.CIRCLE for e in theirs.edges())
        assert abs(ours.length - theirs.length) < 1e-9
        for a, b in zip(sorted(ours.edges(), key=lambda e: tuple(e.center())),
                        sorted(theirs.edges(), key=lambda e: tuple(e.center()))):
            assert (a.center() - b.center()).length < 1e-9
            assert abs(a.length - b.length) < 1e-9
