"""
Fast tessellation: the same triangles as build123d's ``Shape.tessellate``, as numpy arrays, about 4x faster.

build123d builds a ``Vector`` per node and reads every coordinate and triangle index with its own Python call
(~2.2 s of the 2.7 s it takes on the leader arm's 31 parts at 0.3 mm). This reads each node with one call
(``gp_Pnt.Coord``) and each triangle with one (``Poly_Triangle.Get``) straight into arrays. The mesher call is
build123d's own (``Shape.mesh``: a RELATIVE deflection, in parallel, kept on the shape), so vertex order, triangles
and winding are identical to ``tessellate``: ``tessellate(s, tol, ang)`` equals
``(np.array([v.to_tuple() for v in V]), np.array(T))`` from ``s.tessellate(tol, ang)``.

    from occ_services.fastmesh import tessellate
    V, T = tessellate(shape, 0.3, 0.2)          # (n, 3) float64, (m, 3) int64

``mesh_absolute(shape, deflection, angle)`` meshes with an ABSOLUTE deflection first (what the studio renders need:
a relative one sags ~7 mm on a 150 mm face) and then reads the same way.
"""
from __future__ import annotations

from itertools import chain as _ch

import numpy as np

_chain = _ch.from_iterable


def _read(shape, faces=None, strict: bool = True):
    """the triangulation already on ``shape``'s faces as (V, T). A face the mesher left without one raises, as
    build123d's tessellate() does (callers fall back on that: the checks use the exact B-rep, the look meshes face by
    face; Nov 16: skipping it instead sent a part down a repair path that crashed OpenCascade); ``strict=False``
    skips such faces."""
    from OCP.BRep import BRep_Tool
    from OCP.TopAbs import TopAbs_REVERSED
    from OCP.TopLoc import TopLoc_Location
    vs, ts, off = [], [], 0
    for f in (faces if faces is not None else shape.faces()):
        loc = TopLoc_Location()
        p = BRep_Tool.Triangulation_s(f.wrapped, loc)
        if p is None:
            if strict:
                raise ValueError("a face has no triangulation")
            continue
        nn, nt = p.NbNodes(), p.NbTriangles()
        if not nn or not nt:
            continue
        # streamed into the arrays (no list of tuples: a dense gear mesh's list held hundreds of MB and pushed a
        # build over its 4 GB address-space limit, Nov 16)
        if loc.IsIdentity():
            P = np.fromiter(_chain(p.Node(i).Coord() for i in range(1, nn + 1)), np.float64, 3 * nn).reshape(nn, 3)
        else:
            tr = loc.Transformation()
            P = np.fromiter(_chain(p.Node(i).Transformed(tr).Coord() for i in range(1, nn + 1)), np.float64,
                            3 * nn).reshape(nn, 3)
        T = np.fromiter(_chain(p.Triangle(i).Get() for i in range(1, nt + 1)), np.int64, 3 * nt).reshape(nt, 3) + (off - 1)
        if f.wrapped.Orientation() == TopAbs_REVERSED:
            T = T[:, [0, 2, 1]]
        vs.append(P)
        ts.append(T)
        off += nn
    if not vs:
        return np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int64)
    return np.concatenate(vs), np.concatenate(ts)


def tessellate(shape, tolerance: float, angular_tolerance: float = 0.1):
    """``shape.tessellate(tolerance, angular_tolerance)`` as (V (n, 3) float64, T (m, 3) int64), same triangles"""
    if shape.wrapped is None:
        raise ValueError("Cannot tessellate an empty shape")
    if PARALLEL:
        shape.mesh(tolerance, angular_tolerance)
    else:                                                # build123d's mesh(), on one thread (the same triangles)
        from OCP.BRepMesh import BRepMesh_IncrementalMesh
        from OCP.BRepTools import BRepTools
        if not BRepTools.Triangulation_s(shape.wrapped, tolerance):
            BRepMesh_IncrementalMesh(shape.wrapped, tolerance, True, angular_tolerance, False)
    return _read(shape)


PARALLEL = True          # OCCT's own threads inside a shape; False in a forked worker (see subd.mesh_many)


def mesh_absolute(shape, deflection: float, angle: float = 0.12, parallel: bool = True, clean: bool = True):
    """mesh with an ABSOLUTE deflection (mm) and read it: (V, T). ``clean`` drops any triangulation the shape
    carries first (one read back from a cache keeps the one it was written with)."""
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.BRepTools import BRepTools
    from OCP.IMeshTools import IMeshTools_Parameters
    if clean:
        BRepTools.Clean_s(shape.wrapped)
    prm = IMeshTools_Parameters()
    prm.Deflection, prm.Angle, prm.InParallel = float(deflection), float(angle), bool(parallel)
    BRepMesh_IncrementalMesh(shape.wrapped, prm)
    return _read(shape, strict=False)
