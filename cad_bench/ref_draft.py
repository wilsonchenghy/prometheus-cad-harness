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
    try:
        v, f = shape.tessellate(0.05, 0.1)
        b = trimesh.Trimesh([(p.X, p.Y, p.Z) for p in v], f)
    except AttributeError:                              # (a face OCCT cannot mesh - a 0.2 mm2 sliver - fails the
        ms = []                                         #  whole shape: mesh face by face, that one left out)
        for fc in shape.faces():
            try:
                v, f = fc.tessellate(0.05, 0.1)
                ms.append(trimesh.Trimesh([(p.X, p.Y, p.Z) for p in v], f))
            except AttributeError:
                pass
        b = trimesh.util.concatenate(ms)
    d, _ = cKDTree(a.sample(20000)).query(b.sample(20000))
    return {"ref_cm3": round(a.volume / 1000, 2), "draft_cm3": round(shape.volume / 1000, 2),
            "max_gap_mm": round(float(d.max()), 2), "p95_gap_mm": round(float(np.percentile(d, 95)), 2)}


AXES = {"z": ("plan", 2), "y": ("side", 1), "x": ("front", 0)}
_SIL = {}


def _band(m, k, z, view):
    """the region of ``view``'s plane the OTHER two views allow at level ``z`` along axis ``k``: each of them cut by
    the line at z gives intervals of one in-plane coordinate; their product is the three-view solid's slice"""
    from shapely.geometry import LineString, box
    from shapely.ops import unary_union
    ax = VIEWS[view]
    big = 1e4
    region = box(-big, -big, big, big)
    for other, (i, j) in VIEWS.items():
        if other == view:
            continue
        key = (id(m), other)
        if key not in _SIL:
            _SIL[key] = _largest(_silhouette(m, (i, j)))
        sil = _SIL[key]
        along, cross = (i, j) if j == k else (j, i)   # (the other view's axes: one is k, the other in our plane)
        line = LineString([(-big, z), (big, z)]) if j == k else LineString([(z, -big), (z, big)])
        cut = sil.intersection(line)
        segs = list(cut.geoms) if hasattr(cut, "geoms") else ([cut] if not cut.is_empty else [])
        ivs = []
        for sg in segs:
            cs = [c[0] if j == k else c[1] for c in sg.coords]
            if len(cs) >= 2:
                ivs.append((min(cs), max(cs)))
        coord = along if along != k else cross        # (the in-plane coordinate these intervals measure)
        u = 0 if ax[0] == coord else 1
        strips = [box(a_, -big, b_, big) if u == 0 else box(-big, a_, big, b_) for a_, b_ in ivs]
        region = region.intersection(unary_union(strips)) if strips else region.intersection(box(0, 0, 0, 0))
    return region


def pockets(ref, axis: str = "z", step: float = 0.5, tol: float = 0.3, min_area: float = 6.0,
            merge: float = 0.3, min_depth: float = 1.5) -> list:
    """the pockets the outlines miss, as an engineer reads them off a part: the reference sliced along ``axis``
    every ``step`` mm; at each level, what the view's outline covers but the slice does not is a pocket there;
    levels with the same pocket shape merge into one depth range -> [(points in the view's plane, lo, hi)], each one
    ``into=`` cut (the outline extruded from lo to hi along the axis). Exact for stepped prismatic pockets."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    m = _mesh(ref)
    view, k = AXES[axis]
    sil = _largest(_silhouette(m, VIEWS[view]))
    lo, hi = float(m.bounds[0][k]), float(m.bounds[1][k])
    normal = [0.0, 0.0, 0.0]
    normal[k] = 1.0
    open_, done = [], []                                # [poly, z0, z1] being extended / finished
    for z in np.arange(lo + step / 2, hi, step):
        sec = m.section(plane_origin=[z if i == k else 0.0 for i in range(3)], plane_normal=normal)
        if sec is None:
            cover = Polygon()
        else:
            pts = [p for e in sec.discrete for p in [e[:, list(VIEWS[view])]]]
            rings = [Polygon(p) for p in pts if len(p) >= 3]
            cover = unary_union([r.buffer(0) for r in rings if r.is_valid or r.buffer(0).area > 0])
            # (a section's rings: outer loops and holes - their symmetric union is the solid's cut face)
            from functools import reduce
            cover = reduce(lambda a, b: a.symmetric_difference(b), [r.buffer(0) for r in rings], Polygon())
        hull = sil.intersection(_band(m, k, z, view))   # (the three-view solid's own slice: a slope the other views
        miss = hull.difference(cover.buffer(0.05)).buffer(-0.2).buffer(0.2)   # already cut is not a pocket)
        comps = [c for c in (miss.geoms if hasattr(miss, "geoms") else [miss]) if c.area >= min_area]
        edge = hull.boundary                            # (a thin miss on the outline is a curved OUTER face, not a
        comps = [(c, c.distance(edge) < 0.3) for c in comps]   # pocket: stepped it read as grooves; Dec 10)
        nxt = []
        for c, on_edge in comps:
            hit = next((o for o in open_ if o[0].symmetric_difference(c).area < merge * max(c.area, o[0].area)), None)
            if hit is not None:                       # (levels alike merge; the range keeps their common shape -
                open_.remove(hit)                     #  a curved wall stepped, never overcut)
                hit[0] = hit[0].intersection(c).buffer(0)
                hit[2] = z + step / 2
                hit[3] = hit[3] and on_edge
                nxt.append(hit)
            else:
                nxt.append([c, z - step / 2, z + step / 2, on_edge])
        done += open_
        open_ = nxt
    done += open_
    out = []
    for c, z0, z1, on_edge in done:
        if z1 - z0 < min_depth or c.is_empty or c.area < min_area or (on_edge and z1 - z0 < 3.0):
            continue
        if hasattr(c, "geoms"):
            c = _largest(c)
        p = c.simplify(tol, preserve_topology=True)
        out.append((_snap([tuple(map(float, q)) for q in list(p.exterior.coords)[:-1]]), round(z0, 2), round(z1, 2)))
    return out


def _fit_circle(P):
    """least-squares circle through points P (n x 2) -> (cx, cy, r, rms residual)"""
    x, y = P[:, 0], P[:, 1]
    A = np.c_[2 * x, 2 * y, np.ones(len(P))]
    b = x * x + y * y
    (cx, cy, c), *_ = np.linalg.lstsq(A, b, rcond=None)
    r = float(np.sqrt(max(c + cx * cx + cy * cy, 0.0)))
    res = float(np.sqrt(np.mean((np.hypot(x - cx, y - cy) - r) ** 2)))
    return cx, cy, r, res


def rounded(ring, coarse: float = 1.2, fine: float = 0.05, fit_tol: float = 0.12):
    """a traced outline as a designer draws it: a coarse polygon of lines, each corner rounded by the radius of the
    reference's own curve there (a least-squares circle through the original points near the corner, kept when they
    fit it within ``fit_tol``) - smooth arcs where the part is curved, sharp corners where it is sharp, no facets
    (Dec 10: polyline traces faceted the Specialist's fingers). ``ring``: a shapely LinearRing / Polygon exterior."""
    from shapely.geometry import LinearRing, Polygon
    lr = ring if isinstance(ring, LinearRing) else LinearRing(ring)
    dense = np.array(Polygon(lr).simplify(fine, preserve_topology=True).exterior.coords)[:-1]
    cpts = _snap([tuple(map(float, q)) for q in list(Polygon(lr).simplify(coarse, preserve_topology=True)
                                                     .exterior.coords)[:-1]])
    n = len(cpts)
    C = np.array(cpts)
    radii = []
    for i in range(n):
        a, v, b = C[i - 1], C[i], C[(i + 1) % n]
        la, lb = np.linalg.norm(v - a), np.linalg.norm(b - v)
        u1, u2 = (v - a) / (la or 1), (b - v) / (lb or 1)
        turn = float(np.arccos(np.clip(np.dot(u1, u2), -1, 1)))
        if turn < np.radians(8) or turn > np.radians(172):
            radii.append(0.0)
            continue
        near = dense[np.linalg.norm(dense - v, axis=1) < 0.45 * min(la, lb)]
        if len(near) < 4:
            radii.append(0.0)
            continue
        *_, r, res = _fit_circle(near)
        tmax = 0.45 * min(la, lb)                      # (the round must leave each edge half for its neighbour)
        rmax = tmax / max(np.tan(turn / 2), 1e-6)
        radii.append(round(min(r, rmax), 2) if res < fit_tol and r < 5 * min(la, lb) else 0.0)
    return cpts, radii


def outlines_rounded(ref, coarse: float = 1.2, views=("plan", "side", "front")) -> dict:
    """outlines() with each corner's radius fitted to the reference (rounded): (points, radii) per view"""
    m = _mesh(ref)
    out = {}
    for v in views:
        p = _largest(_silhouette(m, VIEWS[v]))
        out[v] = rounded(p.exterior, coarse=coarse)
    return out


def _line_dev(P):
    a, b = P[0], P[-1]
    d = b - a
    L = np.linalg.norm(d)
    if L < 1e-9:
        return float(np.max(np.linalg.norm(P - a, axis=1)))
    nrm = np.array([-d[1], d[0]]) / L
    return float(np.max(np.abs((P - a) @ nrm)))


def segment(dense, tol: float = 0.08, min_arc_pts: int = 5):
    """a closed outline (n x 2, no repeat) split into lines and circular arcs, each within ``tol``: greedy, from the
    sharpest corner -> [("line", P) | ("arc", P, (cx, cy, r))] with P the run's points (first == last of previous)"""
    n = len(dense)
    v1 = dense - np.roll(dense, 1, axis=0)
    v2 = np.roll(dense, -1, axis=0) - dense
    ang = np.abs(np.arctan2(v1[:, 0] * v2[:, 1] - v1[:, 1] * v2[:, 0], (v1 * v2).sum(1)))
    s = int(np.argmax(ang))
    P = np.vstack([np.roll(dense, -s, axis=0), dense[s:s + 1]])   # (closed: from the sharpest corner back to it)
    out, i = [], 0
    while i < len(P) - 1:
        j = i + 1
        while j + 1 < len(P) and _line_dev(P[i:j + 2]) < tol:
            j += 1
        jl = j
        ja, circ = i, None
        k = i + min_arc_pts - 1
        while k < len(P):
            cx, cy, r, _ = _fit_circle(P[i:k + 1])
            dev = np.max(np.abs(np.hypot(P[i:k + 1, 0] - cx, P[i:k + 1, 1] - cy) - r))
            if dev >= tol or r > 1e4:
                break
            ja, circ = k, (cx, cy, r)
            k += 1
        if circ is not None and ja - i > jl - i and ja - i >= min_arc_pts - 1:
            out.append(("arc", P[i:ja + 1], circ))
            i = ja
        else:
            out.append(("line", P[i:jl + 1]))
            i = jl
    return out


def _isect(p, d, q, e):
    """intersection of the line p + t d with q + u e (None when parallel)"""
    M = np.array([[d[0], -e[0]], [d[1], -e[1]]])
    if abs(np.linalg.det(M)) < 1e-9:
        return None
    t, _ = np.linalg.solve(M, q - p)
    return p + t * d


def arcs_to_corners(segs):
    """the segments as a profile's (points, radii): line-line junctions sharp corners; each arc split into pieces of
    90 deg or less, each piece one corner at its end tangents' intersection with the arc's radius - the sketch a
    designer would draw, one R30 arc not a run of small rounds"""
    pts, radii = [], []
    for sg in segs:
        if sg[0] == "line":
            pts.append(tuple(sg[1][0])); radii.append(0.0)
            continue
        P, (cx, cy, r) = sg[1], sg[2]
        c = np.array([cx, cy])
        a0 = np.arctan2(*(P[0] - c)[::-1])
        a1 = np.arctan2(*(P[-1] - c)[::-1])
        mid = P[len(P) // 2] - c
        sweep = (a1 - a0 + np.pi) % (2 * np.pi) - np.pi
        am = np.arctan2(mid[1], mid[0])
        if abs(((am - a0 + np.pi) % (2 * np.pi) - np.pi)) > abs(sweep) + 1e-6:   # (the long way round)
            sweep = sweep - np.sign(sweep) * 2 * np.pi
        k = max(1, int(np.ceil(abs(sweep) / (np.pi / 2) - 1e-9)))
        sgn = np.sign(sweep) or 1.0
        pts.append(tuple(P[0])); radii.append(0.0)    # (the arc's start: a tangent point, dropped below if smooth)
        for m_ in range(k):
            t0, t1 = a0 + sweep * m_ / k, a0 + sweep * (m_ + 1) / k
            p0, p1 = c + r * np.array([np.cos(t0), np.sin(t0)]), c + r * np.array([np.cos(t1), np.sin(t1)])
            d0 = sgn * np.array([-np.sin(t0), np.cos(t0)])
            d1 = sgn * np.array([-np.sin(t1), np.cos(t1)])
            x = _isect(p0, d0, p1, d1)
            if x is not None:
                pts.append(tuple(x)); radii.append(float(r))
    out_p, out_r = [], []                              # (tangent points on a straight run add nothing: dropped)
    n = len(pts)
    for i in range(n):
        a, b, c_ = np.array(pts[i - 1]), np.array(pts[i]), np.array(pts[(i + 1) % n])
        if radii[i] == 0.0 and _line_dev(np.array([a, b, c_])) < 1e-3 and np.dot(b - a, c_ - b) > 0:
            continue
        out_p.append(tuple(map(float, pts[i]))); out_r.append(round(radii[i], 3))
    return _snap(out_p) if len(_snap(out_p)) == len(out_p) else out_p, out_r


def profile_polygon(pts, radii, seg: int = 8):
    """the outline a profile's (points, corner radii) draws, as a shapely polygon (each round as its arc)"""
    from shapely.geometry import Polygon
    P = np.array(pts, float)
    n = len(P)
    out = []
    for i in range(n):
        a, v, b = P[i - 1], P[i], P[(i + 1) % n]
        r = radii[i] if i < len(radii) else 0.0
        u1, u2 = v - a, b - v
        l1, l2 = np.linalg.norm(u1), np.linalg.norm(u2)
        if r <= 0 or l1 < 1e-9 or l2 < 1e-9:
            out.append(tuple(v))
            continue
        u1, u2 = u1 / l1, u2 / l2
        turn = np.arccos(np.clip(np.dot(u1, u2), -1, 1))
        t = min(r * np.tan(turn / 2), 0.5 * l1, 0.5 * l2)
        p0, p1 = v - u1 * t, v + u2 * t
        for k in range(seg + 1):                       # (a quadratic Bezier through the corner: close to the arc)
            w = k / seg
            out.append(tuple((1 - w) ** 2 * p0 + 2 * (1 - w) * w * v + w ** 2 * p1))
    return Polygon(out).buffer(0)


def outlines_arcs(ref, tol: float = 0.08, views=("plan", "side", "front"), max_dev: float = 0.03) -> dict:
    """outlines as lines and true arcs (segment + arcs_to_corners): (points, radii) per view"""
    from shapely.geometry import Polygon
    m = _mesh(ref)
    out = {}
    for v in views:
        p = _largest(_silhouette(m, VIEWS[v]))
        dense = np.array(Polygon(p.exterior).simplify(0.02, preserve_topology=True).exterior.coords)[:-1]
        cand = arcs_to_corners(segment(dense, tol))
        try:                                           # (checked against the reference's own outline: a view whose
            dev = profile_polygon(*cand).symmetric_difference(Polygon(p.exterior)).area / Polygon(p.exterior).area
        except Exception:                              # noqa: BLE001
            dev = 1.0
        if dev > max_dev:                              #  arcs mis-segment - a small part of sharp corners - falls
            cand = rounded(p.exterior)                 #  back to the fitted-corner trace; Dec 10)
        out[v] = cand
    return out


def pocket_chains(ref, axis: str = "z", step: float = 1.0, min_area: float = 8.0, min_levels: int = 4) -> list:
    """pockets whose shape changes gradually along ``axis`` (a sloped channel, a curved cradle): each followed from
    slice to slice as a chain [(level, points)], for ``lofted_pocket`` - one smooth cut, not a stack of steps"""
    from shapely.geometry import Polygon
    from functools import reduce
    m = _mesh(ref)
    view, k = AXES[axis]
    sil = _largest(_silhouette(m, VIEWS[view]))
    lo, hi = float(m.bounds[0][k]), float(m.bounds[1][k])
    normal = [0.0, 0.0, 0.0]
    normal[k] = 1.0
    open_, done = [], []
    for z in np.arange(lo + step / 2, hi, step):
        sec = m.section(plane_origin=[z if i == k else 0.0 for i in range(3)], plane_normal=normal)
        rings = [] if sec is None else [Polygon(e[:, list(VIEWS[view])]) for e in sec.discrete if len(e) >= 3]
        cover = reduce(lambda a, b: a.symmetric_difference(b), [r.buffer(0) for r in rings], Polygon())
        hull = sil.intersection(_band(m, k, z, view))
        miss = hull.difference(cover.buffer(0.05)).buffer(-0.3).buffer(0.3)
        comps = [c for c in (miss.geoms if hasattr(miss, "geoms") else [miss])   # (inside the outline: a pocket;
                 if c.area >= min_area and (c.distance(hull.boundary) > 0.3 or    #  open through it - a channel, a
                                            2 * c.area / c.length >= 3.0)]       #  bay - when 3 mm+ wide: a thin
        #   miss along the outline is a curved outer face, not a cut; the tilted mount's channel, Dec 10)
        nxt = []
        for c in comps:
            hit = next((ch for ch in open_ if ch[-1][1].intersects(c)), None)   # (the same pocket one slice on:
            if hit is not None:                                               #  it overlaps its last section)
                open_.remove(hit)
                hit.append((float(z), c))
                nxt.append(hit)
            else:
                nxt.append([(float(z), c)])
        done += open_
        open_ = nxt
    done += open_
    out = []
    for ch in done:
        if len(ch) >= min_levels:
            out.append([(z, _resample(c, 32)) for z, c in ch])
    return out


def _resample(poly, n: int = 32) -> list:
    """a polygon's outline as n points evenly along it, starting from its point of greatest x+y (so sections of
    one chain start alike and the loft between them does not twist)"""
    from shapely.geometry import LinearRing
    p = _largest(poly).simplify(0.1, preserve_topology=True)
    ring = LinearRing(p.exterior.coords)
    if not ring.is_ccw:
        ring = LinearRing(list(ring.coords)[::-1])
    L = ring.length
    pts = [ring.interpolate(L * i / n) for i in range(n)]
    xy = [(q.x, q.y) for q in pts]
    s = max(range(n), key=lambda i: xy[i][0] + xy[i][1])
    return [tuple(map(float, q)) for q in xy[s:] + xy[:s]]


def upright(ref, span: float = 45.0, tol: float = 2.0, about_x: float = None):
    """a part modelled tilted (a mount set at 20 deg, a sloped base) as its designer drew it: the rotation about x,
    then y, then z that makes its box smallest - its main faces square to the axes, so the three views and slices
    read flats as flats, not as stairs. -> (the mesh upright, the 4x4 matrix that puts it back) or (mesh, None)
    when no rotation is worth more than ``tol`` degrees. Trace the upright mesh, build it, then ``transform`` the
    body by the matrix."""
    import trimesh
    m = _mesh(ref).copy()
    T = np.eye(4)
    if about_x is not None:                             # (a known design angle - read off the STEP's cylinder axes,
        R = trimesh.transformations.rotation_matrix(np.radians(about_x), (1, 0, 0))   #  which a box search on an
        m.apply_transform(R)                            #  odd shape can miss: the base's 20 deg cradle read as 36)
        return m, np.linalg.inv(R)
    for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1)):
        def vol(a):
            R = trimesh.transformations.rotation_matrix(np.radians(a), axis)
            v = trimesh.transform_points(m.convex_hull.vertices, R)
            return float(np.prod(v.max(0) - v.min(0)))
        coarse = min(np.arange(-span, span + 0.01, 1.0), key=vol)
        best = min(np.arange(coarse - 1.0, coarse + 1.01, 0.1), key=vol)
        if abs(best) > tol and vol(best) < 0.97 * vol(0.0):
            R = trimesh.transformations.rotation_matrix(np.radians(best), axis)
            m.apply_transform(R)
            T = R @ T
    return (m, None) if np.allclose(T, np.eye(4)) else (m, np.linalg.inv(T))


def face_cuts(ref, side: int = 1, step: float = 0.5, min_flat: float = 20.0, min_depth: float = 1.0,
              tol: float = 0.3, axis: str = "z") -> list:
    """the cuts open to the top (``side`` 1) or the bottom (-1) of an upright part, read as a heightmap: a ray down
    (up) at every ``step`` mm finds the reference's first surface; the heights where ``min_flat`` mm2 or more sit
    level are its flats (a channel's floor, a bay's ceiling, a ledge); for each, the region whose surface lies at
    or beyond it is cut from the outer face to it -> [(points in plan, lo, hi)], the pockets_z format. Exact for
    flat-floored open cuts and never cuts what the part has (above its first surface there is only air), where
    slice-merged pockets keep the shape common to every slice (a tab low in a channel splits it to the top)."""
    from shapely.geometry import box as _box
    from shapely.ops import unary_union
    m = _mesh(ref)
    if axis != "z":                                     # (along x or y: the axes turned so it is z, the cuts then
        perm = {"x": [1, 2, 0], "y": [0, 2, 1]}[axis]   #  in that axis's pockets format - points in its view, lo, hi)
        m = m.copy()
        m.vertices = m.vertices[:, perm]
        if np.linalg.det(np.eye(3)[perm]) < 0:
            m.invert()
    lo, hi = m.bounds
    top = float(hi[2] if side > 0 else lo[2])
    xs = np.arange(lo[0] + step / 2, hi[0], step)
    ys = np.arange(lo[1] + step / 2, hi[1], step)
    X, Y = np.meshgrid(xs, ys)
    o = np.c_[X.ravel(), Y.ravel(), np.full(X.size, top + side * 2.0)]
    d = np.tile([0.0, 0.0, -float(side)], (len(o), 1))
    loc, ri, _ = m.ray.intersects_location(o, d, multiple_hits=False)
    h = np.full(len(o), np.nan)
    h[ri] = loc[:, 2]
    depth = side * (top - h)                            # (how far below the face the first surface lies)
    ok = ~np.isnan(h) & (depth > min_depth)
    if not ok.any():
        return []
    P, D = o[ok][:, :2], depth[ok]
    q = np.round(D / 0.25) * 0.25                       # (flats: a region at one depth min_flat mm2 and 3 mm+
    flats = []                                          #  across - a slope's band at each depth is narrow)
    for v in np.unique(q):
        at = P[np.abs(D - v) < 0.13]
        if len(at) * step * step < min_flat:
            continue
        reg = unary_union([_box(x - step / 2, y - step / 2, x + step / 2, y + step / 2) for x, y in at])
        if any(c.area >= min_flat and not c.buffer(-1.5).is_empty for c in getattr(reg, "geoms", [reg])):
            flats.append(float(v))
    out = []
    for f in flats:
        sel = P[D >= f - 0.13]
        reg = unary_union([_box(x - step / 2, y - step / 2, x + step / 2, y + step / 2) for x, y in sel])
        reg = reg.buffer(-0.3).buffer(0.3).buffer(-step / 2)   # (within the points measured open: a cell's square
        #   past its centre reaches over a wall's edge, and a deep cut notches it - teeth along the mount's channel)
        for c in getattr(reg, "geoms", [reg]):
            if c.area < min_flat:
                continue
            p = c.simplify(tol, preserve_topology=True)
            z_in, z_out = top - side * f, top + side * 1.0
            out.append((_snap([tuple(map(float, v)) for v in list(p.exterior.coords)[:-1]]),
                        round(min(z_in, z_out), 2), round(max(z_in, z_out), 2)))
    return out


def analytic_bores(step: str, min_span: float = 300.0) -> list:
    """the round holes and recesses as the STEP itself states them: its concave cylinder faces (the surface faces its
    axis), faces of one bore (same axis and radius, a hole is often two half faces) pooled, kept when they wrap
    ``min_span`` deg or more -> [(base point, axis direction, radius, length)], each a ``cylinder(.., into=, op="cut")``
    exact where a traced outline is a polygon (a jagged rim on a round recess). A partial one (a cradle's side, a
    fillet) is left to the trace: cutting its full circle would take what the part has."""
    from build123d import import_step
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder
    bores = []
    for f in import_step(step).faces():
        a = BRepAdaptor_Surface(f.wrapped)
        if a.GetType() != GeomAbs_Cylinder:
            continue
        c = a.Cylinder()
        ax = c.Axis()
        o = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
        d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()])
        u0, u1 = a.FirstUParameter(), a.LastUParameter()
        v0, v1 = a.FirstVParameter(), a.LastVParameter()
        pm = a.Value((u0 + u1) / 2, (v0 + v1) / 2)
        p = np.array([pm.X(), pm.Y(), pm.Z()])
        n = f.normal_at(f.center())
        radial = p - o - np.dot(p - o, d) * d
        if np.dot([n.X, n.Y, n.Z], radial) >= 0:        # (normal away from the axis: a boss, not a bore)
            continue
        ts = [np.dot(np.array([v.X, v.Y, v.Z]) - o, d) for v in f.vertices()] or [v0, v1]
        span = np.degrees(u1 - u0)
        for b in bores:                                 # (one bore: parallel, the same radius and axis line)
            if abs(b["r"] - c.Radius()) < 0.01 and abs(abs(np.dot(b["d"], d)) - 1) < 1e-4 and \
                    np.linalg.norm(np.cross(o - b["o"], b["d"])) < 0.01:
                s = np.sign(np.dot(b["d"], d))
                b["span"] += span
                b["t"] += [np.dot(o - b["o"], b["d"]) + s * t for t in ts]
                break
        else:
            bores.append({"o": o, "d": d, "r": c.Radius(), "span": span, "t": list(ts)})
    out = []
    for b in bores:
        if b["span"] < min_span:
            continue
        t0, t1 = min(b["t"]), max(b["t"])
        if t1 - t0 < 0.2:
            continue
        out.append(((b["o"] + t0 * b["d"]).round(4).tolist(), b["d"].round(6).tolist(), round(b["r"], 4),
                    round(t1 - t0, 4)))
    return out


def analytic_hexes(step: str, near: float = 9.0) -> list:
    """the hex pockets (nut traps) as the STEP states them: clusters of small planar faces, in each six side faces
    square to one axis in three opposite pairs - their across-flats from the opposite pairs, their depth from the
    side faces' extent along the axis -> [(base point, axis, across flats, depth, first flat's normal)], each a
    hexagon cut. Why: a traced outline rounds a hexagon off, and the actuated base's two nut traps came out round"""
    from build123d import import_step
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Plane
    faces = []
    for f in import_step(step).faces():
        a = BRepAdaptor_Surface(f.wrapped)
        if a.GetType() != GeomAbs_Plane or f.area > 120.0:
            continue
        n = a.Plane().Axis().Direction()
        c = f.center()
        vs = np.array([[v.X, v.Y, v.Z] for v in f.vertices()])
        faces.append((np.array([n.X(), n.Y(), n.Z()]), np.array([c.X, c.Y, c.Z]), vs))
    out, used = [], set()
    for i, (_, c, _) in enumerate(faces):
        if i in used:
            continue
        g = [j for j, (_, c2, _) in enumerate(faces) if np.linalg.norm(c2 - c) < near]
        if len(g) < 6:
            continue
        for ax_i in g:                                  # (try each face's normal as the pocket's axis)
            ax = faces[ax_i][0]
            sides = [j for j in g if abs(np.dot(faces[j][0], ax)) < 0.05]
            if len(sides) != 6:
                continue
            ns = [faces[j][0] for j in sides]
            pairs = [(a_, b_) for ii, a_ in enumerate(sides) for b_ in sides[ii + 1:]
                     if np.dot(faces[a_][0], faces[b_][0]) < -0.99]
            if len(pairs) != 3:
                continue
            af = float(np.mean([abs(np.dot(faces[a_][1] - faces[b_][1], faces[a_][0])) for a_, b_ in pairs]))
            ctr = np.mean([faces[j][1] for j in sides], axis=0)
            ts = np.concatenate([(faces[j][2] - ctr) @ ax for j in sides])
            base = ctr + ts.min() * ax
            out.append((base.round(4).tolist(), ax.round(6).tolist(), round(af, 3), round(float(ts.max() - ts.min()), 3),
                        np.array(ns[0]).round(6).tolist()))
            used |= set(g)
            break
    return out
