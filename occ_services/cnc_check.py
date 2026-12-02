"""
3-axis CNC machinability of a part (6061 frames, brackets): what a mill with a flat end mill can and cannot cut.

    from occ_services.cnc_check import cnc_report
    cnc_report(solid, min_corner_r=1.0) -> {"setups": ["+Z", "-Z"], "unreachable": [...], "sharp_corners": [...],
                                            "notes": [...]}

- Access: a 3-axis tool comes straight down its own axis; with re-fixturing the part can be cut from the six sides
  (+-X, +-Y, +-Z). A face is reachable from a side when its normal does not face away from the tool (walls parallel
  to the tool are cut by its flank) and a straight line from the face out along that side meets no material. Faces
  reachable from no side are undercuts (a T-slot, a hidden groove, a cross hole's far side in a pocket).
- Setups: the fewest sides that reach every reachable face (greedy set cover): each is a fixturing, so fewer is
  cheaper. Holes along X or Y are side setups too.
- Internal corners: an end mill of radius r leaves r in every inside corner along its axis. A sharp concave edge is
  only cuttable when one of its two faces is a floor square to a side that reaches both faces (the tool's flat end
  cuts the floor, its flank the wall); otherwise it needs a radius >= min_corner_r (give it one: fillet the edge).
"""

from __future__ import annotations

import math
from typing import Dict, List

import numpy as np

SIDES = {"+X": (1, 0, 0), "-X": (-1, 0, 0), "+Y": (0, 1, 0), "-Y": (0, -1, 0), "+Z": (0, 0, 1), "-Z": (0, 0, -1)}


def _part_mesh(shape):
    import trimesh
    try:
        from kinematics import _manifold
    except ImportError:
        from .kinematics import _manifold
    mf = _manifold(shape, tol=0.02)
    if mf is not None:
        m = mf.to_mesh()
        return trimesh.Trimesh(np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts), process=False)
    v, t = shape.tessellate(0.02, 0.2)
    return trimesh.Trimesh(np.array([(p.X, p.Y, p.Z) for p in v]), np.array(t), process=True)


def _face_samples(face, max_n: int = 24):
    """Points on a face with their outward normals (triangle centroids of the face's own tessellation)."""
    v, t = face.tessellate(0.05, 0.3)
    if not t:
        c = face.center()
        n = face.normal_at(c)
        return np.array([[c.X, c.Y, c.Z]]), np.array([[n.X, n.Y, n.Z]])
    P = np.array([(p.X, p.Y, p.Z) for p in v])
    T = np.array(t)
    cen = P[T].mean(axis=1)
    nr = np.cross(P[T[:, 1]] - P[T[:, 0]], P[T[:, 2]] - P[T[:, 0]])
    ln = np.linalg.norm(nr, axis=1)
    ok = ln > 1e-12
    cen, nr = cen[ok], nr[ok] / ln[ok, None]
    # triangle winding follows the face orientation in OCC's tessellation; check one against normal_at and flip
    # (normal_at honours the face orientation; a point-in-solid probe does not work on curved faces: a triangle's
    # centroid sits inside the true surface by the chord sag)
    try:
        import build123d as bd
        n0 = face.normal_at(bd.Vector(*cen[0]))
        if np.dot(nr[0], [n0.X, n0.Y, n0.Z]) < 0:
            nr = -nr
    except Exception:
        pass
    if len(cen) > max_n:
        idx = np.linspace(0, len(cen) - 1, max_n).astype(int)
        cen, nr = cen[idx], nr[idx]
    try:                                    # exact surface normals: coarse triangles on a curved or spline face tilt
        import build123d as bd              # ~0.1 off, which failed walls parallel to the tool
        ex = np.array([[v.X, v.Y, v.Z] for v in (face.normal_at(bd.Vector(*c)) for c in cen)])
        ex *= np.sign(np.sum(ex * nr, axis=1, keepdims=True) + 1e-12)    # keep the outward sense found above
        nr = ex
    except Exception:
        pass
    return cen, nr


def cnc_report(shape, min_corner_r: float = 1.0, tol_blocked: float = 0.1, corner_tol: float = 0.02) -> Dict:
    import build123d as bd
    mesh = _part_mesh(shape)
    try:
        from trimesh.ray.ray_triangle import RayMeshIntersector
        ray = RayMeshIntersector(mesh)
    except Exception:
        ray = mesh.ray
    faces = list(shape.faces())
    reach = []                                          # per face: set of sides reaching it
    areas = []
    for f in faces:
        pts, nrm = _face_samples(f)
        areas.append(f.area)
        ok_sides = set()
        cover = {}
        for s, d in SIDES.items():
            d = np.asarray(d, float)
            facing = nrm @ d > -0.05                   # walls parallel to the tool (tessellated splines wobble)
            origins = pts + nrm * 0.25 + d * 0.06     # clear of the mesh chords (samples are triangle centroids)
            hit = ray.intersects_any(origins, np.tile(d, (len(origins), 1)))
            ok = facing & ~hit
            if ok.mean() >= 1 - tol_blocked:
                ok_sides.add(s)
            cover[s] = ok
        if not ok_sides:
            # a big face can be reached in parts from different sides (a floor under a pocketed wall: most of it from
            # above, the strips under the wall sideways through the pockets): reachable if the union covers it
            union = np.zeros(len(pts), bool)
            for s in sorted(cover, key=lambda s: -cover[s].sum()):
                if (cover[s] & ~union).any():
                    ok_sides.add(s)
                    union |= cover[s]
            if union.mean() < 1 - tol_blocked:
                ok_sides = set()
        reach.append(ok_sides)
    unreachable = [{"at": [round(c, 1) for c in tuple(f.center())], "area": round(a, 1), "type": str(f.geom_type).split(".")[-1]}
                   for f, r, a in zip(faces, reach, areas) if not r and a > 0.5]
    # greedy set cover of the reachable faces by sides
    todo = {i for i, r in enumerate(reach) if r}
    setups = []
    while todo:
        best = max(SIDES, key=lambda s: sum(1 for i in todo if s in reach[i]))
        cov = {i for i in todo if best in reach[i]}
        if not cov:
            break
        setups.append(best)
        todo -= cov
    # sharp concave straight edges between planar faces
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_IN
    clf = BRepClass3d_SolidClassifier(shape.wrapped)
    idx = {}
    for i, f in enumerate(faces):
        for e in f.edges():
            idx.setdefault(hash(e), []).append((e, i))
    sharp = []
    for lst in idx.values():
        fids = []
        for e, i in lst:
            if i not in fids:
                fids.append(i)
        if len(fids) != 2:
            continue
        e = lst[0][0]
        if e.geom_type != bd.GeomType.LINE or e.length < 0.5:
            continue
        f1, f2 = faces[fids[0]], faces[fids[1]]
        if f1.geom_type != bd.GeomType.PLANE or f2.geom_type != bd.GeomType.PLANE:
            continue
        m = e @ 0.5
        n1, n2 = f1.normal_at(m), f2.normal_at(m)
        if abs(n1.dot(n2)) > 0.999:
            continue
        # what the cutter leaves in a corner that turns by t: r * (1 / cos(t / 2) - 1). A curve drawn as short chords
        # (a cycloid disc's lobes, a faceted arc) turns a few degrees a vertex: the cutter rounds each by microns.
        # Only a corner that keeps more than corner_tol (0.02 mm: 23 deg at r = 1) is one the design must radius.
        _c = max(-1.0, min(1.0, n1.dot(n2)))
        if _c > 0 and min_corner_r * (1.0 / math.sqrt((1.0 + _c) / 2.0) - 1.0) < corner_tol:
            continue
        p = m + (n2 - n1) * 0.05
        clf.Perform(gp_Pnt(p.X, p.Y, p.Z), 1e-6)
        if clf.State() != TopAbs_IN:
            continue                                    # convex edge
        ed = (e @ 1) - (e @ 0)
        ed = ed.normalized()
        ok = False
        for s, d in SIDES.items():
            dv = bd.Vector(*d)
            if abs(ed.dot(dv)) > 1e-3:
                continue                                # the edge must lie across the tool axis
            for fl, wl, fi, wi in ((n1, n2, fids[0], fids[1]), (n2, n1, fids[1], fids[0])):
                if fl.dot(dv) > 0.999 and s in reach[fi] and s in reach[wi]:
                    ok = True                           # a floor facing the tool + a wall cut by its flank
        if not ok:
            c = e.center()
            sharp.append({"at": [round(c.X, 1), round(c.Y, 1), round(c.Z, 1)], "length": round(e.length, 1),
                          "dir": [round(ed.X, 3), round(ed.Y, 3), round(ed.Z, 3)]})
    notes = []
    if unreachable:
        notes.append(f"{len(unreachable)} face(s) no 3-axis tool reaches from any of the six sides (undercuts): "
                     + "; ".join(f"{u['type']} {u['area']:g} mm2 at {tuple(u['at'])}" for u in unreachable[:4]))
    if sharp:
        notes.append(f"{len(sharp)} sharp inside corner(s) an end mill cannot cut (along "
                     + "; ".join(f"{tuple(s_['dir'])} at {tuple(s_['at'])}" for s_ in sharp[:4])
                     + f"): fillet them R >= {min_corner_r:g} (the cutter's radius)")
    return {"setups": setups, "unreachable": unreachable, "sharp_corners": sharp, "notes": notes}
