"""Scan-to-CAD: a meshed part (one body of an STL) rebuilt as a smooth B-rep solid.

Why (Oct 12): asked to make the owner's GrabCAD Iron Man helmet 1:1, the only exact geometry in the download was an
STL (the SolidWorks parts cannot be read here). A triangle mesh renders faceted, cannot be filleted or offset, and
booleans on 5000 triangles crawl; this fits each body with the surfaces a CAD user would have drawn.

The method, for a thin panel (a shell piece: an outside, an inside, edge walls):
  - a projection in which both of its surfaces are height fields: ``radial`` from a centre inside the part (each ray
    from it crosses the panel once: a helmet's pieces from the head's centre), or ``planar`` along a direction;
  - its triangles sorted into outside / inside / wall by their normal against the projection's height direction;
  - each surface sampled from its triangles, interpolated onto a regular (u, v) grid (cells outside the panel filled
    harmonically, so the surface runs on smoothly past the edge) and approximated by one B-spline surface
    (GeomAPI_PointsToBSplineSurface, C2, to ``tol``);
  - a slab: the two surfaces joined by ruled faces round their grid edges, sewn into a solid;
  - the slab cut by the panel's outline (the outside triangles' footprint in (u, v), its corners kept) swept along the
    projection's rays: the edge walls.
Sharp creases inside one panel are rounded to about the grid's cell; a panel the projection folds over (a hook) must
be split or given another centre. Measure the result against the mesh: ``cad_bench.reference.match compare``.

    import meshfit
    bodies = meshfit.load("helmet.stl")                       # trimesh bodies, largest first (slivers dropped)
    solid, info = meshfit.panel(bodies[0], centre=(198, 330, 280))
"""
import math

import numpy as np


# ---------------------------------------------------------------------------------------------------------- loading
def load(path, min_share=0.002, digits=3):
    """the bodies of a mesh file (trimesh), largest area first; vertices merged to ``digits`` decimals (an STL's
    triangles do not share vertices) and bodies under ``min_share`` of the total area dropped (stray triangles)"""
    import trimesh
    m = trimesh.load(path, force="mesh")
    m.merge_vertices(digits_vertex=digits)
    bodies = sorted(m.split(only_watertight=False), key=lambda b: -b.area)
    total = sum(b.area for b in bodies)
    return [b for b in bodies if b.area > min_share * total]


def as_solid(body):
    """a mesh body as it is: one planar face per triangle (exact, faceted; for a reference to cut against)"""
    import build123d as bd
    fs = [bd.Face(bd.Wire(bd.Polyline(*[tuple(map(float, body.vertices[k])) for k in t], close=True))) for t in body.faces]
    sh = bd.Shell(fs)
    try:
        return bd.Solid(sh)
    except Exception:
        return sh


# -------------------------------------------------------------------------------------------------------- projection
class Frame:
    """(u, v, h) coordinates in which a panel's surfaces are height fields h(u, v).
    radial: rays from ``centre``; (u, v) the ray's stereographic coordinates about the mean direction ``n`` (conformal,
    fine to ~150 deg across), h the distance along it. planar: (u, v) on the plane square to ``n``, h along it."""

    def __init__(self, kind, origin, n, e1=None):
        self.kind, self.o = kind, np.asarray(origin, float)
        n = np.asarray(n, float)
        self.n = n / np.linalg.norm(n)
        if e1 is None:
            a = np.array([1.0, 0, 0]) if abs(self.n[0]) < 0.9 else np.array([0, 1.0, 0])
            e1 = np.cross(self.n, a)
        e1 = np.asarray(e1, float) - np.dot(e1, self.n) * self.n
        self.e1 = e1 / np.linalg.norm(e1)
        self.e2 = np.cross(self.n, self.e1)

    def to_uvh(self, p):
        q = np.atleast_2d(p) - self.o
        if self.kind == "cyl":                       # (angle round the axis (rad), along it, distance from it)
            v = q @ self.n
            rad = q - v[:, None] * self.n
            return np.c_[np.arctan2(rad @ self.e2, rad @ self.e1), v, np.linalg.norm(rad, axis=1)]
        if self.kind == "planar":
            return np.c_[q @ self.e1, q @ self.e2, q @ self.n]
        h = np.linalg.norm(q, axis=1)
        d = q / h[:, None]
        den = 1.0 + d @ self.n
        return np.c_[(d @ self.e1) / den, (d @ self.e2) / den, h]

    def ray(self, u, v):
        """the unit direction (radial) or the plane point (planar) of (u, v)"""
        u, v = np.asarray(u, float), np.asarray(v, float)
        if self.kind == "planar":
            return self.o + u[..., None] * self.e1 + v[..., None] * self.e2
        s = u * u + v * v
        return (2 * u[..., None] * self.e1 + 2 * v[..., None] * self.e2 + (1 - s)[..., None] * self.n) / (1 + s)[..., None]

    def to_xyz(self, u, v, h):
        if self.kind == "cyl":
            u, v, h = (np.asarray(x, float) for x in (u, v, h))
            return (self.o + v[..., None] * self.n
                    + h[..., None] * (np.cos(u)[..., None] * self.e1 + np.sin(u)[..., None] * self.e2))
        r = self.ray(u, v)
        if self.kind == "planar":
            return r + np.asarray(h, float)[..., None] * self.n
        return self.o + np.asarray(h, float)[..., None] * r

    def up(self, pts):
        """the height direction at points (unit)"""
        if self.kind == "planar":
            return np.tile(self.n, (len(pts), 1))
        if self.kind == "cyl":
            q = np.asarray(pts) - self.o
            rad = q - (q @ self.n)[:, None] * self.n
            return rad / np.linalg.norm(rad, axis=1)[:, None]
        q = np.asarray(pts) - self.o
        return q / np.linalg.norm(q, axis=1)[:, None]


def frame_for(body, centre=None, direction=None):
    """radial from ``centre`` (its mean direction toward the panel), else planar along ``direction`` (default: the
    panel's thinnest principal axis, pointing away from the body's centre of the bounding box... the caller's sign)"""
    w = body.area_faces
    c = body.triangles_center
    if centre is not None:
        d = c - np.asarray(centre, float)
        d /= np.linalg.norm(d, axis=1)[:, None]
        n = (d * w[:, None]).sum(0)
        return Frame("radial", centre, n)
    if direction is None:
        q = c - np.average(c, axis=0, weights=w)
        _, _, vt = np.linalg.svd(q * np.sqrt(w)[:, None], full_matrices=False)
        direction = vt[-1]
    return Frame("planar", np.average(c, axis=0, weights=w), direction)


def folds(body, fr, side):
    """the share of the outside (and inside) area the projection folds over: triangles whose (u, v) image is turned
    the other way from the majority. 0 = a clean height field; a fold makes the fitted surface ring"""
    uv = fr.to_uvh(body.vertices)[:, :2]
    T = uv[body.faces]
    sa = (T[:, 1, 0] - T[:, 0, 0]) * (T[:, 2, 1] - T[:, 0, 1]) - (T[:, 2, 0] - T[:, 0, 0]) * (T[:, 1, 1] - T[:, 0, 1])
    w = body.area_faces
    worst = 0.0
    for k in (1, -1):
        m = side == k
        if m.any():
            pos, neg = w[m & (sa > 0)].sum(), w[m & (sa < 0)].sum()
            worst = max(worst, min(pos, neg) / (pos + neg))
    return float(worst)


def best_frame(body, centre, thr=0.3, backs=(0.0, 60.0, 150.0, 400.0)):
    """the projection that folds the panel least: rays from ``centre``, from points moved back from the panel along
    its mean direction (the rays grow more parallel), or planar along that direction. Returns (frame, fold share)"""
    fr0 = frame_for(body, centre)
    best = None
    for b in backs:
        fr = frame_for(body, np.asarray(centre, float) - b * fr0.n)
        f = folds(body, fr, sides(body, fr, thr))
        if best is None or f < best[1] - 1e-4:
            best = (fr, f)
    frp = frame_for(body, direction=fr0.n)
    f = folds(body, frp, sides(body, frp, thr))
    if f < best[1] - 1e-4:
        best = (frp, f)
    return best


def sides(body, fr, thr=0.3):
    """per triangle: +1 outside (normal along the height direction), -1 inside, 0 wall"""
    dot = (body.face_normals * fr.up(body.triangles_center)).sum(1)
    return np.where(dot > thr, 1, np.where(dot < -thr, -1, 0))


# ------------------------------------------------------------------------------------------------------- the surfaces
def _samples(body, mask, per_mm2=0.5, seed=0):
    import trimesh
    sub = body.submesh([np.nonzero(mask)[0]], append=True)
    n = int(min(400000, max(2000, sub.area * per_mm2)))
    pts = trimesh.sample.sample_surface(sub, n, seed=seed)[0]
    return np.vstack([pts, sub.vertices])


def _fill(H, iters=4000):
    """NaN cells filled by harmonic extension (Jacobi): the surface carries on smoothly past the panel's edge"""
    H = H.copy()
    miss = np.isnan(H)
    if not miss.any():
        return H
    H[miss] = np.nanmean(H)
    for _ in range(iters):
        P = np.pad(H, 1, mode="edge")
        avg = (P[:-2, 1:-1] + P[2:, 1:-1] + P[1:-1, :-2] + P[1:-1, 2:]) / 4
        H[miss] = avg[miss]
    return H


def height_grid(body, fr, mask, U, V):
    """the surface of the triangles in ``mask`` as heights on the (U, V) grid (NaN-free)"""
    from scipy.interpolate import griddata
    uvh = fr.to_uvh(_samples(body, mask))
    H = griddata(uvh[:, :2], uvh[:, 2], (U, V), method="linear")
    if np.isnan(H).all():                    # a region thinner than a cell: seed the cells its samples fall in
        i = np.clip(np.rint((uvh[:, 0] - U[0, 0]) / (U[1, 0] - U[0, 0])).astype(int), 0, U.shape[0] - 1)
        k = np.clip(np.rint((uvh[:, 1] - V[0, 0]) / (V[0, 1] - V[0, 0])).astype(int), 0, U.shape[1] - 1)
        H[i, k] = uvh[:, 2]
    return _fill(H)


def bspline_face(fr, U, V, H, surface_only=False):
    """one cubic B-spline face through every point of the grid: the grid's xyz prefiltered (scipy's cubic spline
    filter) as its poles on uniform knots, so it interpolates the grid's nodes exactly. Instant, where
    GeomAPI_PointsToBSplineSurface took 250 s on a 187 x 181 grid. The face spans the grid less one cell each side"""
    import build123d as bd
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
    from OCP.Geom import Geom_BSplineSurface
    from OCP.gp import gp_Pnt
    from scipy.ndimage import spline_filter
    try:
        from OCP.collections import Array1_double, Array1_int, Array2_gp_Pnt as Arr2          # OCP 8
    except ImportError:
        from OCP.TColgp import TColgp_Array2OfPnt as Arr2
        from OCP.TColStd import TColStd_Array1OfReal as Array1_double, TColStd_Array1OfInteger as Array1_int
    X = fr.to_xyz(U, V, H)
    P = np.stack([spline_filter(X[..., k], order=3, mode="mirror") for k in range(3)], axis=-1)
    nu, nv = U.shape
    poles = Arr2(1, nu, 1, nv)
    for i in range(nu):
        for k in range(nv):
            poles.SetValue(i + 1, k + 1, gp_Pnt(*map(float, P[i, k])))

    def knots(n):
        kn, mu = Array1_double(1, n + 4), Array1_int(1, n + 4)
        for j in range(n + 4):
            kn.SetValue(j + 1, float(j - 2))
            mu.SetValue(j + 1, 1)
        return kn, mu
    (ku, mu), (kv, mv) = knots(nu), knots(nv)
    srf = Geom_BSplineSurface(poles, ku, kv, mu, mv, 3, 3)
    srf.Segment(1.0, nu - 2.0, 1.0, nv - 2.0)            # clamped ends (edges, ruled faces and sewing need them)
    if surface_only:
        return srf                                         # (its parameter (i, k) is the grid's node (i, k))
    return bd.Face(BRepBuilderAPI_MakeFace(srf, 1e-6).Face())


def fair_face(fr, U, V, H, spacing=6.0, lam=0.05, surface_only=False):
    """a FAIR cubic B-spline face over the grid: coarse knots (one every ``spacing`` grid cells, not one per cell)
    and its poles fitted to the grid's xyz by least squares with a bending penalty (``lam``: the poles' second
    differences across and along, scaled to the data). Parameterised like bspline_face (parameter (i, k) ~ the grid's
    node (i, k)), so outlines laid in grid-index space trim it alike. A class-A designer's surface: few poles, its
    curvature changing smoothly (clean zebra stripes), not every bump of the samples (an STL's facets, a formula's
    creases) followed; far lighter to mesh. Check its deviation: a crease meant to be sharp is rounded over a span"""
    import build123d as bd
    import scipy.sparse as sps
    from scipy.interpolate import BSpline
    from scipy.sparse.linalg import spsolve
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
    from OCP.Geom import Geom_BSplineSurface
    from OCP.gp import gp_Pnt
    try:
        from OCP.collections import Array1_double, Array1_int, Array2_gp_Pnt as Arr2
    except ImportError:
        from OCP.TColgp import TColgp_Array2OfPnt as Arr2
        from OCP.TColStd import TColStd_Array1OfReal as Array1_double, TColStd_Array1OfInteger as Array1_int
    X = fr.to_xyz(U, V, H)
    nu, nv = U.shape

    def basis(n):
        nk = max(0, int(round((n - 1) / spacing)) - 1)
        inner = list(np.linspace(0.0, n - 1.0, nk + 2)[1:-1])
        t = np.r_[[0.0] * 4, inner, [n - 1.0] * 4]
        B = BSpline.design_matrix(np.arange(n, dtype=float), t, 3).tocsr()
        m = B.shape[1]
        D = sps.diags([1.0, -2.0, 1.0], [0, 1, 2], shape=(max(m - 2, 1), m)).tocsr()
        return B, D, [0.0] + inner + [n - 1.0], m
    Bu, Du, ku, mu_ = basis(nu)
    Bv, Dv, kv, mv_ = basis(nv)
    A = sps.kron(Bu, Bv).tocsr()                                       # rows: grid node (i, k) -> i * nv + k
    R = sps.vstack([sps.kron(Du, sps.identity(mv_)), sps.kron(sps.identity(mu_), Dv)]).tocsr()
    scale = A.shape[0] / max(1, R.shape[0])
    N = (A.T @ A + lam * scale * (R.T @ R)).tocsc()
    P = np.stack([spsolve(N, A.T @ X[..., c].ravel()) for c in range(3)], axis=-1).reshape(mu_, mv_, 3)
    poles = Arr2(1, mu_, 1, mv_)
    for i in range(mu_):
        for k in range(mv_):
            poles.SetValue(i + 1, k + 1, gp_Pnt(*map(float, P[i, k])))

    def knots(kk):
        kn, mul = Array1_double(1, len(kk)), Array1_int(1, len(kk))
        for j, v in enumerate(kk):
            kn.SetValue(j + 1, float(v))
            mul.SetValue(j + 1, 4 if j in (0, len(kk) - 1) else 1)
        return kn, mul
    (a, b), (c, d) = knots(ku), knots(kv)
    srf = Geom_BSplineSurface(poles, a, c, b, d, 3, 3)
    if surface_only:
        return srf
    return bd.Face(BRepBuilderAPI_MakeFace(srf, 1e-6).Face())


def bspline_lsq(fr, U, V, H, rms=0.03, knots=None):
    """a cubic B-spline surface through the grid in the least-squares sense, its knots chosen adaptively (FITPACK's
    smoothing spline of the heights to ``rms`` mm: dense at creases, sparse where it is smooth), x, y and z fitted
    on those knots. Far fewer knots than the interpolating surface (the kernel's mesher puts points in every knot
    span: 145 000 triangles on one 41 000 mm2 face before). Returns (surface, (tx, ty)); ``knots`` reuses another
    surface's knots (an outside and inside of one panel)"""
    from scipy.interpolate import LSQBivariateSpline, RectBivariateSpline
    from OCP.Geom import Geom_BSplineSurface
    from OCP.gp import gp_Pnt
    try:
        from OCP.collections import Array1_double, Array1_int, Array2_gp_Pnt as Arr2
    except ImportError:
        from OCP.TColgp import TColgp_Array2OfPnt as Arr2
        from OCP.TColStd import TColStd_Array1OfReal as Array1_double, TColStd_Array1OfInteger as Array1_int
    u, v = U[:, 0], V[0, :]
    if knots is None:
        sp = RectBivariateSpline(u, v, H, kx=3, ky=3, s=U.size * rms * rms)
        tx, ty = sp.get_knots()
        knots = (tx[1:-1] if len(tx) > 2 else tx[:0], ty[1:-1] if len(ty) > 2 else ty[:0])
        knots = (np.unique(knots[0]), np.unique(knots[1]))
        knots = (knots[0][(knots[0] > u[0]) & (knots[0] < u[-1])], knots[1][(knots[1] > v[0]) & (knots[1] < v[-1])])
    X = fr.to_xyz(U, V, H)
    coef, full = [], None
    for c in range(3):
        sp = LSQBivariateSpline(U.ravel(), V.ravel(), X[..., c].ravel(), knots[0], knots[1], kx=3, ky=3,
                                bbox=[u[0], u[-1], v[0], v[-1]])
        full = sp.get_knots()
        coef.append(sp.get_coeffs())
    tu = np.r_[[u[0]] * 4, knots[0], [u[-1]] * 4]
    tv = np.r_[[v[0]] * 4, knots[1], [v[-1]] * 4]
    nu_, nv_ = len(tu) - 4, len(tv) - 4
    P = np.stack(coef, axis=-1).reshape(nu_, nv_, 3)
    poles = Arr2(1, nu_, 1, nv_)
    for i in range(nu_):
        for k in range(nv_):
            poles.SetValue(i + 1, k + 1, gp_Pnt(*map(float, P[i, k])))

    def kn(t):
        uq, cnt = np.unique(t, return_counts=True)
        a, m = Array1_double(1, len(uq)), Array1_int(1, len(uq))
        for j, (x, c) in enumerate(zip(uq, cnt)):
            a.SetValue(j + 1, float(x))
            m.SetValue(j + 1, int(c))
        return a, m
    (ku, mu), (kv, mv) = kn(tu), kn(tv)
    return Geom_BSplineSurface(poles, ku, kv, mu, mv, 3, 3), knots


def slab(f_out, f_in):
    """the solid between two faces over the same grid: their four edge pairs joined by ruled faces, sewn"""
    import build123d as bd
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeSolid, BRepBuilderAPI_Sewing
    from OCP.BRepFill import BRepFill
    from OCP.TopoDS import TopoDS
    eo, ei = list(f_out.edges()), list(f_in.edges())
    sew = BRepBuilderAPI_Sewing(1e-3)
    sew.Add(f_out.wrapped)
    sew.Add(f_in.wrapped)
    for e in eo:
        m = e.position_at(0.5)
        j = min(range(len(ei)), key=lambda k: (ei[k].position_at(0.5) - m).length)
        a, b = e, ei[j]
        if (a.position_at(0) - b.position_at(0)).length > (a.position_at(0) - b.position_at(1)).length:
            b = bd.Edge(b.wrapped.Reversed())
        sew.Add(BRepFill.Face_s(a.wrapped, b.wrapped))
    sew.Perform()
    sh = (TopoDS.Shell_s if hasattr(TopoDS, "Shell_s") else TopoDS.Shell)(sew.SewedShape())   # (OCP 8 dropped the _s)
    sol = bd.Solid(BRepBuilderAPI_MakeSolid(sh).Solid())
    if sol.volume < 0:
        sol = bd.Solid(sol.wrapped.Reversed())
    return sol


# --------------------------------------------------------------------------------------------------------- the outline
def outline(body, fr, mask, simplify=0.0):
    """the footprint in (u, v) of the triangles in ``mask``: a shapely (Multi)Polygon, holes kept. Unsimplified, its
    vertices are the mesh's own, so two facets' outlines share their common boundary exactly"""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    uv = fr.to_uvh(body.vertices)[:, :2]
    tris = [Polygon(uv[t]) for t in body.faces[mask]]
    shp = unary_union([t for t in tris if t.area > 0])
    if not shp.is_valid:
        shp = shp.buffer(0)
    return shp.simplify(simplify) if simplify else shp


def facets(body, side, k=1, crease_deg=25.0, min_share=0.01):
    """the ``k`` side's triangles in smooth regions: split where two neighbours meet at more than ``crease_deg``; a
    region under ``min_share`` of the side's area joins its biggest neighbour. Returns a list of face-index arrays"""
    import trimesh
    adj, ang = body.face_adjacency, body.face_adjacency_angles
    both = (side[adj[:, 0]] == k) & (side[adj[:, 1]] == k)
    nodes = np.nonzero(side == k)[0]
    comps = [np.asarray(c) for c in trimesh.graph.connected_components(adj[both & (ang < np.radians(crease_deg))], nodes=nodes, min_len=1)]
    w = body.area_faces
    total = w[nodes].sum()
    label = -np.ones(len(body.faces), int)
    for j, c in enumerate(comps):
        label[c] = j
    area = np.array([w[c].sum() for c in comps])
    for j in np.argsort(area):                                   # small regions join a neighbour, smallest first
        if area[j] >= min_share * total:
            continue
        e = adj[both & ((label[adj[:, 0]] == j) ^ (label[adj[:, 1]] == j))]
        nb = [label[x] for pair in e for x in pair if label[x] != j]
        if not nb:
            continue
        t = max(set(nb), key=lambda q: area[q])
        label[label == j] = t
        area[t] += area[j]
        area[j] = 0
    return [np.nonzero(label == j)[0] for j in range(len(comps)) if (label == j).any()]


def cutter(fr, poly, h0, h1):
    """the outline swept along the projection's rays between heights h0 and h1 (radial: two planar caps square to n
    at distances h0 and h1 from the centre; planar: a prism)"""
    import build123d as bd

    def ring(coords, h):
        uv = np.asarray(coords)[:-1]
        if fr.kind == "planar":
            P = fr.to_xyz(uv[:, 0], uv[:, 1], np.full(len(uv), h))
        else:
            d = fr.ray(uv[:, 0], uv[:, 1])
            P = fr.o + d * (h / (d @ fr.n))[:, None]
        return bd.Face(bd.Wire(bd.Polyline(*[tuple(map(float, p)) for p in P], close=True)))

    def frustum(coords):
        return bd.Solid(bd.loft([ring(coords, h0), ring(coords, h1)], ruled=True).wrapped)

    polys = list(poly.geoms) if hasattr(poly, "geoms") else [poly]
    out = None
    for p in polys:
        s = frustum(p.exterior.coords)
        for hole in p.interiors:
            s = s - frustum(hole.coords)
        out = s if out is None else out + s
    return out


# ------------------------------------------------------------------------------------------------- trimming, no booleans
def _rings(poly):
    polys = list(poly.geoms) if hasattr(poly, "geoms") else [poly]
    return [(list(p.exterior.coords)[:-1], [list(h.coords)[:-1] for h in p.interiors]) for p in polys]


def trimmed_solid(srf_out, srf_in, rings, to_par, smooth=True, corner_deg=25.0):
    """the panel as a solid with no boolean: each outline ring laid on both surfaces as straight lines in their
    parameter space (``to_par``: (u, v) -> the surfaces' parameters), the outside and inside faces trimmed by them,
    and each pair of matching edges joined by a ruled wall; sewn. ``smooth``: each run of the outline between sharp
    corners is one B-spline edge (one wall face), not a line per segment (hundreds of faces each carrying the whole
    surface: a 44 MB crown). (A boolean of the slab with the outline swept
    along the rays took 20 s a panel and failed on some.)"""
    import build123d as bd
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeSolid, \
        BRepBuilderAPI_MakeWire, BRepBuilderAPI_Sewing
    from OCP.BRepFill import BRepFill
    from OCP.BRepLib import BRepLib
    from OCP.Geom2d import Geom2d_Line, Geom2d_TrimmedCurve
    from OCP.ShapeFix import ShapeFix_Face, ShapeFix_Solid
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Dir2d, gp_Pnt2d
    from OCP.Geom2dAPI import Geom2dAPI_Interpolate
    try:
        from OCP.collections import HArray1_gp_Pnt2d
    except ImportError:
        from OCP.TColgp import TColgp_HArray1OfPnt2d as HArray1_gp_Pnt2d

    def curves(ring):
        """the ring in parameter space as 2D curves: a straight line per segment (smooth=False), or one B-spline per
        run between sharp corners (turns over ``corner_deg``; a ring with none in four runs)"""
        P = [to_par(*q) for q in ring]
        P = [p for j, p in enumerate(P) if math.hypot(p[0] - P[j - 1][0], p[1] - P[j - 1][1]) > 1e-7]
        m = len(P)
        line = lambda a, b: Geom2d_TrimmedCurve(Geom2d_Line(gp_Pnt2d(*a), gp_Dir2d(b[0] - a[0], b[1] - a[1])), 0.0,
                                                math.hypot(b[0] - a[0], b[1] - a[1]))
        if not smooth or m < 8:
            return [line(a, b) for a, b in zip(P, P[1:] + P[:1])]
        A = np.array(P)
        d_in, d_out = A - np.roll(A, 1, 0), np.roll(A, -1, 0) - A
        cos = (d_in * d_out).sum(1) / (np.linalg.norm(d_in, axis=1) * np.linalg.norm(d_out, axis=1))
        cut = list(np.nonzero(cos < math.cos(math.radians(corner_deg)))[0])
        if len(cut) < 2:
            cut = sorted(set(int(c) for c in cut) | {int(k * m / 4) for k in range(4)})
        out = []
        for i, j in zip(cut, cut[1:] + [cut[0] + m]):
            run = [P[k % m] for k in range(i, j + 1)]
            if len(run) < 4:
                out += [line(a, b) for a, b in zip(run, run[1:])]
                continue
            arr = HArray1_gp_Pnt2d(1, len(run))
            for k, q in enumerate(run):
                arr.SetValue(k + 1, gp_Pnt2d(*q))
            fit = Geom2dAPI_Interpolate(arr, False, 1e-9)          # (through every point: an approximation overshot)
            fit.Perform()
            if not fit.IsDone():
                out += [line(a, b) for a, b in zip(run, run[1:])]
                continue
            out.append(fit.Curve())
        return out

    def edges_on(srf, c2s):
        out = []
        for c2 in c2s:
            e = BRepBuilderAPI_MakeEdge(c2, srf).Edge()
            BRepLib.BuildCurves3d_s(e)
            out.append(e)
        return out

    def face(srf, ext, holes):
        w = BRepBuilderAPI_MakeWire()
        for e in ext:
            w.Add(e)
        mf_ = BRepBuilderAPI_MakeFace(srf, w.Wire(), True)
        for h in holes:
            wh = BRepBuilderAPI_MakeWire()
            for e in h:
                wh.Add(e)
            mf_.Add(TopoDS.Wire_s(wh.Wire().Reversed()) if hasattr(TopoDS, "Wire_s") else TopoDS.Wire(wh.Wire().Reversed()))
        fx = ShapeFix_Face(mf_.Face())
        fx.Perform()
        return fx.Face()

    sew = BRepBuilderAPI_Sewing(1e-3)
    for ext, holes in rings:
        ce, ch = curves(ext), [curves(h) for h in holes]
        eo, ei = edges_on(srf_out, ce), edges_on(srf_in, ce)
        ho = [edges_on(srf_out, c) for c in ch]
        hi = [edges_on(srf_in, c) for c in ch]
        sew.Add(face(srf_out, eo, ho))
        sew.Add(face(srf_in, ei, hi))
        for A, B in [(eo, ei)] + list(zip(ho, hi)):
            for a, b in zip(A, B):
                sew.Add(BRepFill.Face_s(a, b))
    sew.Perform()
    shp = sew.SewedShape()
    sols = []
    from OCP.TopAbs import TopAbs_SHELL
    from OCP.TopExp import TopExp_Explorer
    ex = TopExp_Explorer(shp, TopAbs_SHELL)
    while ex.More():
        sh = (TopoDS.Shell_s if hasattr(TopoDS, "Shell_s") else TopoDS.Shell)(ex.Current())
        so = BRepBuilderAPI_MakeSolid(sh).Solid()
        fx = ShapeFix_Solid(so)
        fx.Perform()
        sol = bd.Solid(fx.Solid())
        if sol.volume < 0:
            sol = bd.Solid(sol.wrapped.Reversed())
        sols.append(sol)
        ex.Next()
    return sols


def fuse_all(solids, fuzzy=0.02):
    """the solids fused into one (a general fuse with a small fuzzy value: facets meet along walls that coincide to
    within the fit), same-domain faces merged"""
    import build123d as bd
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
    from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
    try:
        from OCP.collections import List_TopoDS_Shape as LS
    except ImportError:
        from OCP.TopTools import TopTools_ListOfShape as LS
    if len(solids) == 1:
        return solids[0]
    a, t = LS(), LS()
    a.Append(solids[0].wrapped)
    for x in solids[1:]:
        t.Append(x.wrapped)
    op = BRepAlgoAPI_Fuse()
    op.SetArguments(a)
    op.SetTools(t)
    op.SetFuzzyValue(fuzzy)
    op.SetRunParallel(True)
    op.Build()
    u = ShapeUpgrade_UnifySameDomain(op.Shape(), True, True, True)
    u.Build()
    return bd.Compound(u.Shape())


# ----------------------------------------------------------------------------------------------------------- a panel
def panel(body, centre=None, direction=None, cell=2.5, tol=0.05, simplify=None, pad=0.06, wall_thr=0.3, auto=True,
          crease_deg=None, fair=None, outline_extra=None, thickness=None):
    """``body`` (a trimesh panel) as a B-rep solid; returns (solid, info). ``cell``: the fitting grid's cell (mm on the
    surface); ``simplify``: the outline's tolerance (default a fifth of a cell). With ``auto`` and a centre, the
    projection that folds the panel least is used (best_frame). ``fair``: {"mm": knot spacing, "lam": bending
    penalty}: the surfaces fitted fair (fair_face) instead of through every grid node (an STL's facets show as
    ripples in the highlights; fair surfaces are also far lighter)"""
    import build123d as bd
    if auto and centre is not None and direction is None:
        fr, fold = best_frame(body, centre, wall_thr)
    else:
        fr = frame_for(body, centre, direction)
        fold = None
    side = sides(body, fr, wall_thr)
    if (side > 0).sum() == 0 or ((side < 0).sum() == 0 and thickness is None):
        raise ValueError("no outside or no inside triangles in this projection: another centre / direction")
    uvh = fr.to_uvh(body.vertices if outline_extra is None else np.vstack([body.vertices, outline_extra.vertices]))
    h_mean = float(np.mean(uvh[:, 2]))
    scale = 1.0 if fr.kind == "planar" else 2.0 * h_mean          # mm per unit of (u, v) near the middle
    lo, hi = uvh[:, :2].min(0), uvh[:, :2].max(0)
    span = hi - lo
    lo, hi = lo - pad * span, hi + pad * span
    nu, nv = (np.ceil((hi - lo) * scale / cell).astype(int) + 1).clip(8, 260)
    U, V = np.meshgrid(np.linspace(lo[0], hi[0], nu), np.linspace(lo[1], hi[1], nv), indexing="ij")
    Ho = height_grid(body, fr, side > 0, U, V)
    # ``thickness``: the inside is the outside moved in by it (a sheet of even thickness: no inside triangles needed)
    Hi = Ho - thickness if thickness is not None else height_grid(body, fr, side < 0, U, V)
    # past the panel's edge the two filled surfaces may cross, and a slab whose faces cross is no solid (the cubic
    # through the grid also overshoots between nodes where they run close): keep the inside at least 0.8 of the
    # panel's median thickness under the outside (inside the panel it is the full thickness, so nothing moves there)
    t_med = float(np.median(Ho - Hi))
    Hi = np.minimum(Hi, Ho - max(0.3, 0.8 * t_med))
    du, dv = (hi[0] - lo[0]) / (nu - 1), (hi[1] - lo[1]) / (nv - 1)
    to_par = lambda u, v: ((u - lo[0]) / du, (v - lo[1]) / dv)
    regions = facets(body, side, 1, crease_deg) if crease_deg else [np.nonzero(side > 0)[0]]
    if len(regions) <= 1:
        if fair:
            sp_ = fair.get("mm", 15.0) / cell
            so = fair_face(fr, U, V, Ho, sp_, fair.get("lam", 0.05), True)
            si = fair_face(fr, U, V, Hi, sp_, fair.get("lam", 0.05), True)
        else:
            so, si = bspline_face(fr, U, V, Ho, True), bspline_face(fr, U, V, Hi, True)
        poly = outline(body, fr, side > 0, simplify=(cell / scale / 5 if simplify is None else simplify))
        if outline_extra is not None and len(outline_extra.faces):     # (mitre_rebuild: grown across its creases)
            poly = poly.union(outline(outline_extra, fr, np.ones(len(outline_extra.faces), bool))).buffer(0)
        sols = trimmed_solid(so, si, _rings(poly), to_par)
    else:
        # a faceted panel: each smooth region of the outside fitted on its own (its creases stay sharp), over the
        # inside's triangles beneath it; the regions' solids share their walls exactly (unsimplified outlines) and
        # are fused into one
        from matplotlib.path import Path
        uv_c = fr.to_uvh(body.triangles_center)[:, :2]
        pieces = []
        for R in regions:
            m = np.zeros(len(body.faces), bool)
            m[R] = True
            poly = outline(body, fr, m)
            ho = height_grid(body, fr, m, U, V)
            near = poly.buffer(3 * max(du, dv))
            inside = np.zeros(len(body.faces), bool)
            for g in (near.geoms if hasattr(near, "geoms") else [near]):
                inside |= Path(np.asarray(g.exterior.coords)).contains_points(uv_c)
            mi = (side < 0) & inside
            hi_ = height_grid(body, fr, mi if mi.sum() >= 3 else side < 0, U, V)
            hi_ = np.minimum(hi_, ho - max(0.3, 0.8 * t_med))
            pieces += trimmed_solid(bspline_face(fr, U, V, ho, True), bspline_face(fr, U, V, hi_, True), _rings(poly), to_par)
        sols = [fuse_all(pieces)] if pieces else []
    sols = sorted([x for x in sols for x in (x.solids() if hasattr(x, "solids") else [x])], key=lambda s: -s.volume)
    if not sols:
        raise ValueError("the trimmed faces did not sew into a solid")
    out = sols[0] if len(sols) == 1 else bd.Compound(children=sols)
    info = {"facets": len(regions), "frame": fr.kind, "origin": [round(float(x), 1) for x in fr.o], "fold": fold, "grid": (int(nu), int(nv)), "outside_tris": int((side > 0).sum()),
            "inside_tris": int((side < 0).sum()), "wall_tris": int((side == 0).sum()), "solids": len(sols),
            "volume": round(sum(s.volume for s in sols), 1), "mesh_volume": round(float(body.volume), 1) if body.is_watertight else None}
    return out, info


# ------------------------------------------------------------------------------------------- measured, with a fallback
def to_trimesh(shape, deflection=0.05, angle=0.2):
    """the kernel's mesh of a shape at ``deflection`` mm (every face; for measuring)"""
    import trimesh
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_REVERSED
    from OCP.TopLoc import TopLoc_Location
    BRepMesh_IncrementalMesh(shape.wrapped, deflection, False, angle, True)
    vs, fs, n = [], [], 0
    for q in shape.faces():
        loc = TopLoc_Location()
        t = BRep_Tool.Triangulation_s(q.wrapped, loc)
        if t is None or not t.NbTriangles():
            continue
        tr = loc.Transformation()
        P = np.array([(lambda p: (p.X(), p.Y(), p.Z()))(t.Node(k).Transformed(tr)) for k in range(1, t.NbNodes() + 1)])
        T = np.array([t.Triangle(k).Get() for k in range(1, t.NbTriangles() + 1)]) - 1
        if q.wrapped.Orientation() == TopAbs_REVERSED:
            T = T[:, [0, 2, 1]]
        vs.append(P)
        fs.append(T + n)
        n += len(P)
    return trimesh.Trimesh(np.vstack(vs), np.vstack(fs), process=False)


def deviation(shape, body, n=20000, seed=0):
    """{"fit_to_mesh", "mesh_to_fit"}: (median, p99, worst) mm between a rebuilt solid and its mesh, both ways"""
    import trimesh
    from scipy.spatial import cKDTree
    M = to_trimesh(shape)
    a = trimesh.sample.sample_surface(M, n, seed=seed)[0]
    d1 = np.abs(trimesh.proximity.closest_point(body, a)[1])
    dense = trimesh.sample.sample_surface(M, int(min(3e6, max(2e5, M.area * 40))), seed=seed)[0]
    b = trimesh.sample.sample_surface(body, n, seed=seed)[0]
    d2 = cKDTree(dense).query(b)[0]
    st = lambda d: (round(float(np.median(d)), 3), round(float(np.percentile(d, 99)), 3), round(float(d.max()), 3))
    return {"fit_to_mesh": st(d1), "mesh_to_fit": st(d2), "triangles": len(M.faces)}


def _fittable(body, centre, dirs=None):
    """the best frame for a piece of a panel and its badness (fold share + share of the area seen edge-on): radial
    from ``centre``, best_frame's variants, planar along ~60 directions round the piece's mean normal"""
    w = body.area_faces
    cands = [best_frame(body, centre)[0]]
    n0 = (body.face_normals * w[:, None]).sum(0)
    n0 = n0 / (np.linalg.norm(n0) or 1.0)
    if dirs is None:
        k = np.arange(120) + 0.5
        ph, th = np.arccos(1 - 2 * k / 120), np.pi * (1 + 5 ** 0.5) * k
        dirs = np.c_[np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)]
    cands += [frame_for(body, direction=d) for d in dirs if d @ n0 > 0.3]
    best = None
    for fr in cands:
        sd = sides(body, fr, 0.3)
        if (sd > 0).sum() == 0 or (sd < 0).sum() == 0:
            continue
        bad = folds(body, fr, sd) + w[sd == 0].sum() / w.sum()
        if best is None or bad < best[1]:
            best = (fr, bad)
    return best


def split_rebuild(body, centre, fair=None, p99=1.0, depth=2, overlap=4.0, cell=2.0):
    """a panel no single projection sees as one height field (it wraps round a jaw, steps under a chin) rebuilt in
    pieces: cut by the plane (along one of its principal axes, at one of five offsets) whose two halves each have a
    clean projection; each half (extended ``overlap`` mm past the cut) fitted fair from its own frame, trimmed exactly
    at the plane, the halves fused (the seam is that plane: the two outsides meet within the fit's error). A half
    still out of tolerance is split again (``depth``). Returns (solid, info)"""
    import build123d as bd
    fairs = fair if isinstance(fair, (list, tuple)) else [fair]
    c0 = body.triangles_center.mean(0)
    axes = np.linalg.svd(body.vertices - body.vertices.mean(0), full_matrices=False)[2]
    best = None
    for ax in axes:
        proj = body.vertices @ ax
        for q in (0.3, 0.4, 0.5, 0.6, 0.7):
            o = float(np.quantile(proj, q))
            halves = []
            for sgn in (1, -1):
                try:
                    hm = body.slice_plane(ax * (o - sgn * overlap), sgn * ax, cap=False)
                except Exception:                                  # noqa: BLE001
                    hm = None
                if hm is None or len(hm.faces) < 50:
                    break
                fb = _fittable(hm, centre)
                if fb is None:
                    break
                halves.append((hm, fb, sgn))
            if len(halves) == 2:
                score = max(h[1][1] for h in halves)
                if best is None or score < best[0]:
                    best = (score, ax, o, halves)
    if best is None:
        raise ValueError("split_rebuild: no plane splits this panel into two fittable halves")
    _, ax, o, halves = best
    big = 4 * float(np.ptp(body.vertices, axis=0).max())
    pieces, infos = [], []
    for hm, (fr, bad), sgn in halves:
        sol = None
        for f in fairs:
            for kw in ({"direction": fr.n} if fr.kind == "planar" else {"centre": fr.o},):
                try:
                    cand, info = panel(hm, cell=cell, fair=f, auto=False, **kw)
                except Exception:                                  # noqa: BLE001
                    continue
                dev = deviation(cand, hm)
                worst = max(dev["fit_to_mesh"][1], dev["mesh_to_fit"][1])
                if worst <= p99:
                    sol, info = cand, {**info, **dev, "fair": f}
                    break
            if sol is not None:
                break
        if sol is None:
            if depth <= 1:
                raise ValueError("split_rebuild: a half did not fit")
            sol, info = split_rebuild(hm, centre, fair, p99, depth - 1, overlap, cell)
        # keep the half's side of the plane exactly: a box on that side
        pl = bd.Plane(origin=tuple(ax * o), z_dir=tuple(sgn * ax))
        keep = pl * bd.Box(big, big, big, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
        cut = sol & keep
        pieces += list(cut.solids()) if hasattr(cut, "solids") else [cut]
        infos.append({"bad": round(float(bad), 4), "frame": fr.kind, **{k: info.get(k) for k in ("fit_to_mesh", "mesh_to_fit", "fair")}})
    out = fuse_all(pieces, fuzzy=0.05)
    sols = sorted(out.solids(), key=lambda x: -x.volume)
    res = sols[0] if len(sols) == 1 else bd.Compound(children=sols)
    return res, {"split": [round(float(x), 3) for x in ax], "at": round(o, 1), "halves": infos, "solids": len(sols)}


def mitre_rebuild(body, centre, fair=None, crease_deg=20.0, margin=6.0, cell=2.0, min_share=0.02):
    """a panel made like bent sheet metal (flat or gently curved facets joined by sharp folds: a jaw that wraps
    from the cheeks under the chin) rebuilt facet by facet: the outside's triangles split where neighbours turn by
    over ``crease_deg``; each facet with the inside opposite it fitted fair from straight in front of it (planar
    along its mean normal), its outline grown ``margin`` mm across its folds (into its neighbours' footprint only,
    not past the panel's rim), then cut by the mitre plane of each fold (through the fold line, bisecting the two
    facets' normals) and the pieces fused: neighbours meet at the fold as mitred sheet does. Returns (solid, info)"""
    import build123d as bd
    from scipy.spatial import cKDTree
    C = np.asarray(centre, float)
    n, tc, w = body.face_normals, body.triangles_center, body.area_faces
    radial = ((tc - C) / np.linalg.norm(tc - C, axis=1, keepdims=True) * n).sum(1)
    outer = radial > 0.15
    side = np.where(outer, 1, 0)
    regions = facets(body, side, 1, crease_deg, min_share)
    label = -np.ones(len(body.faces), int)
    for j, r in enumerate(regions):
        label[r] = j
    # every other triangle (inside, walls) goes with the facet of its nearest outside triangle
    kd = cKDTree(tc[outer])
    rest = np.nonzero(~outer)[0]
    label[rest] = label[np.nonzero(outer)[0][kd.query(tc[rest])[1]]]
    normals = [(n[r] * w[r, None]).sum(0) for r in regions]
    normals = [v / np.linalg.norm(v) for v in normals]
    # the folds: adjacent outside triangles of two facets; their shared vertices make the fold line
    adj = body.face_adjacency
    la, lb = label[adj[:, 0]], label[adj[:, 1]]
    fold = outer[adj[:, 0]] & outer[adj[:, 1]] & (la != lb) & (la >= 0) & (lb >= 0)
    folds_ = {}
    for (a, b), e in zip(np.c_[la[fold], lb[fold]], body.face_adjacency_edges[fold]):
        key = (min(a, b), max(a, b))
        folds_.setdefault(key, []).append(body.vertices[e])
    big = 4 * float(np.ptp(body.vertices, axis=0).max())
    fairs = fair if isinstance(fair, (list, tuple)) else [fair]
    t_sheet = float(2 * body.volume / body.area) if body.is_watertight else 2.0      # the sheet's thickness
    pieces, info = [], []
    for j, r in enumerate(regions):
        sub = body.submesh([r], append=True)                       # the facet's outside only
        # the footprint grown across this facet's folds: neighbours' outside triangles within ``margin`` of the fold
        band = []
        for (a, b), pts in folds_.items():
            if j not in (a, b):
                continue
            o = b if a == j else a
            P = np.vstack(pts).reshape(-1, 3)
            near = cKDTree(P).query(tc[regions[o]])[0] < margin
            band.append(regions[o][near])
        extra = body.submesh([np.concatenate(band)], append=True) if band and sum(len(x) for x in band) else None
        sol = None
        for f in fairs:
            try:
                sol, inf = panel(sub, direction=normals[j], cell=cell, fair=f, auto=False, outline_extra=extra,
                                 thickness=t_sheet)
                break
            except Exception as e:                                 # noqa: BLE001
                inf = {"error": repr(e)[:100]}
        if sol is None:
            info.append({"facet": j, **inf})
            continue
        for (a, b), pts in folds_.items():                     # mitre at each fold: keep this facet's side
            if j not in (a, b):
                continue
            o = b if a == j else a
            P = np.vstack(pts).reshape(-1, 3)
            d = np.linalg.svd(P - P.mean(0), full_matrices=False)[2][0]           # the fold's direction
            m = normals[j] - normals[o]
            m = m - (m @ d) * d
            if np.linalg.norm(m) < 1e-6:
                continue
            m /= np.linalg.norm(m)
            # the half-space of this facet: the side its own centre is on
            if (tc[r].mean(0) - P.mean(0)) @ m < 0:
                m = -m
            keep = bd.Plane(origin=tuple(P.mean(0)), z_dir=tuple(m)) * bd.Box(big, big, big, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
            cut = sol & keep
            sol = max(cut.solids(), key=lambda x: x.volume) if cut is not None and cut.solids() else sol
        pieces.append(sol)
        info.append({"facet": j, "area": round(float(w[r].sum())), "fair": f})
    if not pieces:
        raise ValueError("mitre_rebuild: no facet fitted")
    out = fuse_all(pieces, fuzzy=0.05)
    sols = sorted(out.solids(), key=lambda x: -x.volume)
    res = sols[0] if len(sols) == 1 else bd.Compound(children=sols)
    return res, {"facets": len(regions), "pieces": len(pieces), "solids": len(sols), "detail": info}


def as_clean_solid(body, angle_deg=0.5):
    """the mesh as an exact faceted solid (as_solid), its coplanar triangles merged into flat faces (neighbours whose
    planes differ by under ``angle_deg``) and healed: a sheet-like panel of flat facets and folds becomes its flats
    as single planes (clean highlights on them) within ~0.2 mm of the mesh. Over ~0.5 deg the merge moves the
    surface: 2 deg put the Mk VII's chin plate 2 mm off"""
    import build123d as bd
    from OCP.ShapeFix import ShapeFix_Shape
    from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
    s0 = as_solid(body)
    u = ShapeUpgrade_UnifySameDomain(s0.wrapped, True, True, False)
    u.SetAngularTolerance(np.radians(angle_deg))
    u.SetLinearTolerance(0.01)
    u.Build()
    fx = ShapeFix_Shape(u.Shape())
    fx.Perform()
    out = bd.Shape.cast(fx.Shape())
    return out if out.is_valid else s0


def rebuild(body, centre=None, p99=1.0, cells=(5.0, 2.5), **kw):
    """the panel fitted (panel()) on each grid in ``cells`` in turn (coarse first: the kernel's mesher puts points in
    every knot span, so a 2.5 mm grid weighs 4x a 5 mm one) and measured against its mesh; the first fit within
    ``p99`` mm at its 99th percentile both ways is kept. Where none is (a panel with steps the projection cannot see
    as one surface), the mesh itself as a faceted solid (exact, but faceted). Returns (solid, info); info["kind"] is
    "fit" or "mesh", info["tried"] what each grid gave. ``fair``: a fair_face setting or a list of them, fairest first
    (None in the list: interpolate the grid), each tried on every cell"""
    tried = []
    fair = kw.pop("fair", None)
    fairs = fair if isinstance(fair, (list, tuple)) else [fair]  # fairest first: the first within p99 is kept
    for f in fairs:
        for cell in cells:
            try:
                sol, info = panel(body, centre=centre, cell=cell, fair=f, **kw)
                dev = deviation(sol, body)
                info.update(dev, cell=cell, fair=f)
                worst = max(dev["fit_to_mesh"][1], dev["mesh_to_fit"][1])
                tried.append((cell, f and f.get("mm"), worst))
                if worst <= p99:
                    info.update(kind="fit", tried=tried)
                    return sol, info
            except Exception as e:                             # noqa: BLE001 - any failure: try the next
                tried.append((cell, f and f.get("mm"), f"failed: {e!r}"[:120]))
    return as_clean_solid(body), {"kind": "mesh", "tried": tried}
