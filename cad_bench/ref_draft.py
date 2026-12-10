"""Draft a part from a reference as an engineer traces a drawing: the reference's outlines in plan (x, y), side (x, z)
and front (y, z), each its silhouette simplified to a polyline (``tol`` mm), ready for ``scdesign.view_solid`` - the
part as the intersection of three extrudes, then its pockets and holes as ``into=`` cuts.

    from cad_bench.ref_draft import outlines
    v = outlines("part.step")            # {"plan": (pts, radii), "side": ..., "front": ...}
    scdesign.view_solid(d, "part", **v)

A silhouette with holes (a window through the part) keeps only its outer loop here; ``holes(...)`` gives the inner
loops of one view, to cut through. Exact for a part made of extrudes along the three axes; a curved freeform part
comes out as its visual hull, measured against the reference by ``compare`` (volume and the largest gap)."""
import numpy as np


def _mesh(ref):
    import trimesh
    if isinstance(ref, str) and ref.lower().endswith((".step", ".stp")):
        from build123d import import_step
        s = import_step(ref)
        v, f = s.tessellate(0.05, 0.1)
        return trimesh.Trimesh([(p.X, p.Y, p.Z) for p in v], f)
    return trimesh.load(ref, force="mesh") if isinstance(ref, str) else ref


def _silhouette(m, axes):
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    tri = m.vertices[m.faces][:, :, list(axes)]
    polys = [Polygon(t) for t in tri if abs(np.cross(t[1] - t[0], t[2] - t[0])) > 1e-6]
    return unary_union([p.buffer(1e-4) for p in polys]).buffer(-1e-4)


def _largest(g):
    return max(g.geoms, key=lambda p: p.area) if hasattr(g, "geoms") else g


VIEWS = {"plan": (0, 1), "side": (0, 2), "front": (1, 2)}
SNAP = 0.01                                            # (mm)


def _snap(pts):
    """points on a 0.01 mm grid, repeats dropped: traced corners 1e-4 apart (-24.0000001 / -23.99994) made faces
    meant to coincide nearly coincide, and the third view's intersection failed (a Specialist base, Dec 10)"""
    out = []
    for x, y in pts:
        q = (round(x / SNAP) * SNAP, round(y / SNAP) * SNAP)
        if not out or q != out[-1]:
            out.append(q)
    if len(out) > 1 and out[0] == out[-1]:
        out.pop()
    return out


def outlines(ref, tol: float = 0.25, views=("plan", "side", "front")) -> dict:
    m = _mesh(ref)
    out = {}
    for v in views:
        p = _largest(_silhouette(m, VIEWS[v])).simplify(tol, preserve_topology=True)
        pts = _snap([tuple(map(float, q)) for q in list(p.exterior.coords)[:-1]])
        out[v] = (pts, [0.0] * len(pts))
    return out


def holes(ref, view: str, tol: float = 0.25, min_area: float = 4.0) -> list:
    m = _mesh(ref)
    p = _largest(_silhouette(m, VIEWS[view])).simplify(tol, preserve_topology=True)
    return [_snap([tuple(map(float, q)) for q in list(r.coords)[:-1]]) for r in p.interiors
            if __import__("shapely.geometry", fromlist=["Polygon"]).Polygon(r).area >= min_area]


def compare(ref, shape) -> dict:
    """the drafted part against its reference: volumes, and the largest distance of the draft's surface from the
    reference's (sampled) - how far the visual hull stands proud where the reference is curved or pocketed"""
    import trimesh
    from scipy.spatial import cKDTree
    a = _mesh(ref)
    v, f = shape.tessellate(0.05, 0.1)
    b = trimesh.Trimesh([(p.X, p.Y, p.Z) for p in v], f)
    d, _ = cKDTree(a.sample(20000)).query(b.sample(20000))
    return {"ref_cm3": round(a.volume / 1000, 2), "draft_cm3": round(b.volume / 1000, 2),
            "max_gap_mm": round(float(d.max()), 2), "p95_gap_mm": round(float(np.percentile(d, 95)), 2)}
