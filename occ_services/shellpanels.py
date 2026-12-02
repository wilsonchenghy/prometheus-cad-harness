"""Panelled shells designed from scratch: a helmet, a visor, armour made of panels with sharp facets, steps and gaps.

Why (Oct 12): a from-prompt Iron Man helmet came out far from the GrabCAD Mk VII, and rebuilding that model from its
STL (meshfit.py) showed what such a helmet is made of: ~20 panels, each a 2 mm skin over the head at its own height
(gold plates proud of red ones, a recessed strip), outlines with sharp corners, faces of flat facets meeting in
creases, gaps between panels. This module draws exactly that, with no reference:
  - a panel's OUTLINE is drawn in degrees round the head's centre: (azimuth, elevation), azimuth 0 straight ahead,
    +90 the wearer's left, elevation +90 straight up (the way one sketches panel lines on a helmet buck);
  - its SURFACE is any function of direction: r(d) = distance from the centre along the unit vector d. Build it from
    `ellipsoid` (a superellipsoid head shape, different front / back / sides / top / bottom), `facets` (a convex
    polyhedron's faces: flat planes, creases where they meet), `smin` / `smax` (blend or cut one with another),
    plus a constant for a layer standing proud or sunk;
  - a panel is the skin between r(d) and r(d) - wall inside its outline, its edges along the rays (meshfit's
    machinery: a cubic B-spline through a grid of r, trimmed in its own parameter space, ruled walls, no boolean);
  - `gap` shrinks the outline by half a gap each side, so neighbouring panels drawn on one shared line get a reveal.

    import shellpanels as sp
    head = sp.ellipsoid(front=150, back=135, side=118, top=165, bottom=150, n=2.3)
    face = lambda d: sp.smin(head(d), sp.facets(d, [((1, 0, 0.1), 148), ((0.9, 0.42, 0), 140)]), 6)
    brow = sp.panel(face, [(-60, 5), (60, 5), (55, 40), (-55, 40)], wall=2.0, raise_=2.0)
"""
import math

import numpy as np

import meshfit as mf


# outline frames: STANDARD (azimuth round the vertical, 0 ahead, +90 the wearer's left; elevation up) and SAGITTAL
# (azimuth round the left-right axis: 0 ahead, 90 straight up, 180 behind; elevation toward the wearer's RIGHT), for
# panels that run front to back over the top (a crown's centre strip) where the standard frame has its pole
STANDARD = np.eye(3)
SAGITTAL = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])


def unit(az_deg, el_deg, frame=None):
    """the unit direction of (azimuth, elevation) in degrees in ``frame`` (default STANDARD): X ahead, Y left, Z up"""
    a, e = np.radians(az_deg), np.radians(el_deg)
    d = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], axis=-1)
    return d if frame is None else d @ np.asarray(frame).T


def angles(d, frame=None):
    """(azimuth, elevation) in degrees of unit directions, in ``frame``"""
    d = np.asarray(d)
    if frame is not None:
        d = d @ np.asarray(frame)
    return np.degrees(np.arctan2(d[..., 1], d[..., 0])), np.degrees(np.arcsin(np.clip(d[..., 2], -1, 1)))


def convert(outline, src, dst, step=2.0, unwrap=True, open_line=False):
    """an outline (or a line) drawn in frame ``src`` as points in frame ``dst`` (densified every ``step`` degrees, so
    its sides keep their course): two panels drawn in different frames then share an edge exactly. An outline is
    closed (its last point joined back to its first); ``open_line``: an open polyline (densified with line())"""
    if open_line:
        P = np.asarray(line(outline, step), float)
    else:
        P = np.asarray(_densify(outline, step) if len(outline) > 2 else outline, float)
    a, e = angles(unit(P[:, 0], P[:, 1], src), dst)
    if unwrap:
        a = np.degrees(np.unwrap(np.radians(a)))
    return list(zip(a.tolist(), e.tolist()))


def line(points, step=2.0):
    """an open polyline in degrees densified every ``step`` degrees (its last point kept)"""
    out = []
    for (a0, e0), (a1, e1) in zip(points[:-1], points[1:]):
        k = max(1, int(math.ceil(max(abs(a1 - a0), abs(e1 - e0)) / step)))
        out += [(a0 + (a1 - a0) * t / k, e0 + (e1 - e0) * t / k) for t in range(k)]
    return out + [tuple(points[-1])]


# ------------------------------------------------------------------------------------------------ surfaces r(d)
def ellipsoid(front, back, side, top, bottom, n=2.0, n_top=None, side_left=None, n_bottom=None):
    """a superellipsoid about the centre with its own reach in each direction (ahead, behind, to each side, up,
    down) and exponent ``n`` round the horizontal (2 = an ellipse, higher = boxier), ``n_top`` up, ``n_bottom`` down
    (a higher one: sides that run straight down, a helmet's jaw)"""
    nt0 = n if n_top is None else n_top
    nb0 = nt0 if n_bottom is None else n_bottom
    sl = side if side_left is None else side_left

    def r(d):
        d = np.asarray(d, float)
        ax = np.where(d[..., 0] >= 0, front, back)
        ay = np.where(d[..., 1] >= 0, sl, side)
        az = np.where(d[..., 2] >= 0, top, bottom)
        nt = np.where(d[..., 2] >= 0, nt0, nb0)
        h = (np.abs(d[..., 0] / ax) ** n + np.abs(d[..., 1] / ay) ** n) ** (nt / n) + np.abs(d[..., 2] / az) ** nt
        return h ** (-1.0 / nt)
    return r


def facets(d, planes, k=0.0):
    """the convex polyhedron of ``planes`` [(normal, distance)...] (each the half-space n.x <= dist) seen from the
    centre: r(d) = min over the planes facing d of dist / (n.d). Flat faces, creases where two meet (rounded over
    about ``k`` mm with k > 0)"""
    d = np.asarray(d, float)
    rs = []
    for n, h in planes:
        n = np.asarray(n, float)
        n = n / np.linalg.norm(n)
        c = d @ n
        rs.append(np.where(c > 1e-6, h / np.maximum(c, 1e-6), np.inf))
    rs = np.stack(rs)
    out = rs.min(axis=0)
    if k > 0:                                    # creases rounded over ~k mm (a soft minimum: two layers built on it
        w = np.exp(-(rs - out) / k)              # follow it alike; a sharp crease makes each grid's cubic overshoot)
        out = out - k * np.log(np.where(np.isfinite(rs), w, 0.0).sum(axis=0))
    return out


def mirrored(planes):
    """planes and their mirror images across the centre plane (y -> -y): a symmetric face from its right half"""
    out = []
    for n, h in planes:
        out.append((n, h))
        if abs(n[1]) > 1e-9:
            out.append(((n[0], -n[1], n[2]), h))
    return out


def smooth_floor(x, lo, w=0.1):
    """max(x, lo) with its corner rounded over about ``w`` (C1): a hard floor in a surface's formula leaves a crease
    where it starts to bite (a plate pulled toward its plane, wrapped far round a limb, showed it as ripples)"""
    x = np.asarray(x, float)
    return 0.5 * (x + lo + np.sqrt((x - lo) ** 2 + w * w))


def smin(a, b, k):
    """a smooth minimum (the nearer surface, the corner rounded over about ``k`` mm); k = 0: the sharp minimum"""
    if k <= 0:
        return np.minimum(a, b)
    a, b = np.asarray(a, float), np.asarray(b, float)
    fin = np.isfinite(a) & np.isfinite(b)                 # (facets() is infinite where no face looks that way)
    a_, b_ = np.where(fin, a, 0.0), np.where(fin, b, 0.0)
    h = np.clip(0.5 + 0.5 * (b_ - a_) / k, 0, 1)
    return np.where(fin, b_ + (a_ - b_) * h - k * h * (1 - h), np.minimum(a, b))


def smax(a, b, k):
    return -smin(-np.asarray(a), -np.asarray(b), k)


# -------------------------------------------------------------------------------------------------------- a panel
def _densify(outline, step=1.0):
    """an outline in degrees with points every ``step`` degrees along each side (its sides run straight in angle)"""
    out = []
    P = list(outline)
    for (a0, e0), (a1, e1) in zip(P, P[1:] + P[:1]):
        k = max(1, int(math.ceil(max(abs(a1 - a0), abs(e1 - e0)) / step)))
        out += [(a0 + (a1 - a0) * t / k, e0 + (e1 - e0) * t / k) for t in range(k)]
    return out


def rounded(outline, r, n=4):
    """an outline's corners rounded with radius ``r`` degrees (as armor.rounded in mm)"""
    pts = [np.asarray(p, float) for p in outline]
    out = []
    m = len(pts)
    for i in range(m):
        p0, p1, p2 = pts[i - 1], pts[i], pts[(i + 1) % m]
        a, b = p0 - p1, p2 - p1
        la, lb = np.linalg.norm(a), np.linalg.norm(b)
        a, b = a / la, b / lb
        ang = math.acos(max(-1.0, min(1.0, float(a @ b))))
        if ang > math.radians(175) or r <= 0:
            out.append(tuple(p1))
            continue
        dd = min(r / math.tan(ang / 2), 0.45 * la, 0.45 * lb)
        rr = dd * math.tan(ang / 2)
        q0, q1 = p1 + a * dd, p1 + b * dd
        bis = (a + b) / np.linalg.norm(a + b)
        c = p1 + bis * (rr / math.sin(ang / 2))
        a0 = math.atan2(*(q0 - c)[::-1])
        a1 = math.atan2(*(q1 - c)[::-1])
        da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
        for k in range(n + 1):
            t = a0 + da * k / n
            out.append((c[0] + rr * math.cos(t), c[1] + rr * math.sin(t)))
    return out



def mirror_outline(half):
    """a symmetric outline from its right half (azimuth <= 0), listed from the top centre round to the bottom centre"""
    return list(half) + [(-a, e) for a, e in reversed(half) if abs(a) > 1e-9]


def _edge_drop(X, Y, poly, rho):
    """how far a rolled edge brings the outside down at grid points (X, Y) (the outline's own plane, mm): rho at the
    outline, 0 from rho inside it, a parabola between (rho (1 - d / rho)^2: tangent to the face inside, a 2:1 slope at
    the edge, which a spline follows; a true quarter circle ends vertical and rings). Outside the outline: rho"""
    from matplotlib.path import Path
    pts = np.c_[X.ravel(), Y.ravel()]
    rings = [np.asarray(poly.exterior.coords)] + [np.asarray(h.coords) for h in poly.interiors] if poly.geom_type == "Polygon" else \
        [np.asarray(g.exterior.coords) for g in poly.geoms] + [np.asarray(h.coords) for g in poly.geoms for h in g.interiors]
    d = np.full(len(pts), np.inf)
    for R in rings:
        a, b = R[:-1], R[1:]
        ab = b - a
        L2 = np.maximum((ab * ab).sum(1), 1e-12)
        for k in range(0, len(pts), 20000):
            q = pts[k:k + 20000]
            t = np.clip(((q[:, None, :] - a[None]) * ab[None]).sum(-1) / L2[None], 0, 1)
            dd = np.linalg.norm(q[:, None, :] - (a[None] + t[..., None] * ab[None]), axis=-1).min(1)
            d[k:k + 20000] = np.minimum(d[k:k + 20000], dd)
    inside = np.zeros(len(pts), bool)
    for g in (poly.geoms if hasattr(poly, "geoms") else [poly]):
        inside |= Path(np.asarray(g.exterior.coords)).contains_points(pts)
    d = np.where(inside, d, 0.0)
    return (rho * np.clip(1.0 - d / rho, 0.0, 1.0) ** 2).reshape(X.shape)


def _outline_dirs(outline, frame=None):
    """an outline's unit directions: degrees (n x 2, densified), or already directions / points round the centre
    (n x 3: a line drawn in a view and laid on the surface, any span - degrees cannot hold a loop round a pole)"""
    P = np.asarray(outline, float)
    if P.shape[-1] == 3:
        return P / np.linalg.norm(P, axis=-1, keepdims=True)
    return unit(*np.asarray(_densify(outline)).T, frame)


def panel(surface, outline, wall=2.0, raise_=0.0, gap=0.0, centre=(0.0, 0.0, 0.0), cell=3.0, holes=(), pad_deg=4.0,
          frame=None, roll=0.0, fair_mm=None, inner=None, normal=False, towards=None):
    """one panel: the skin between ``surface`` + ``raise_`` and that less ``wall``, inside ``outline`` (degrees, or
    n x 3 directions: see _outline_dirs),
    less ``holes`` (outlines in degrees), its edges along the rays from ``centre``; ``gap`` (mm) a reveal round it;
    ``frame``: the outline's frame (STANDARD or SAGITTAL). ``inner(d)``, if given, is the inside instead (a plate on
    a substructure: its inside on the substructure, its outside designed; never thinner than 0.6 mm).
    ``towards``: the direction the panel is mapped round (default its outline's mean): a panel wider than a
    hemisphere (a helmet's front shell, crown to chin) needs one well inside it.
    ``normal``: ``raise_`` and ``wall`` are depths square to the surface, not along the rays (where the rays graze a
    tapered plate - a deltoid, the lower back - a wall along them came out a third of its depth through the plate).
    Returns a build123d Solid"""
    from shapely.geometry import Polygon
    C = np.asarray(centre, float)
    dirs = _outline_dirs(outline, frame)
    n = dirs.mean(axis=0) if towards is None else np.asarray(towards, float)
    n /= np.linalg.norm(n)
    fr = mf.Frame("radial", C, n)

    def to_uv(ol):
        P = C + _outline_dirs(ol, frame)
        return fr.to_uvh(P)[:, :2]
    uv = to_uv(outline)
    poly = Polygon(uv).buffer(0)
    for h in holes:                                  # (a cut-out may cross the outline: a strip running off an edge)
        poly = poly.difference(Polygon(to_uv(h)).buffer(0))
    # mm per unit of (u, v): 2 r near the middle of the stereographic map
    r_mid = float(np.median(surface(dirs)))
    scale = 2.0 * r_mid
    if gap > 0:
        poly = poly.buffer(-0.5 * gap / scale, join_style=2)
    lo, hi = np.array(poly.bounds[:2]), np.array(poly.bounds[2:])
    padd = math.radians(pad_deg) / 2 + 3 * cell / scale
    lo, hi = lo - padd, hi + padd
    nu, nv = (np.ceil((hi - lo) * scale / cell).astype(int) + 1).clip(8, 400)
    U, V = np.meshgrid(np.linspace(lo[0], hi[0], nu), np.linspace(lo[1], hi[1], nv), indexing="ij")
    D = fr.ray(U, V)
    H0 = surface(D)
    sec = 1.0
    if normal:                                       # (a depth d square to the surface is d / cos along the ray, cos
        P = C + D * H0[..., None]                    #  the ray's angle to the surface's normal; at most 3.3x)
        nrm = np.cross(np.gradient(P, axis=0), np.gradient(P, axis=1))
        cos = np.abs((nrm * D).sum(-1)) / np.maximum(np.linalg.norm(nrm, axis=-1), 1e-12)
        sec = 1.0 / np.clip(cos, 0.3, 1.0)
    Ho = H0 + raise_ * sec
    Hi = Ho - wall * sec if inner is None else np.minimum(inner(D), Ho - 0.6)
    if roll > 0:                                     # rolled edges: the outside curves down to the outline (a round
        from shapely import affinity                 #  the light catches; the outline in mm like the grid)
        Ho = Ho - _edge_drop(U * scale, V * scale, affinity.scale(poly, scale, scale, origin=(0, 0)), roll)
        Hi = np.minimum(Hi, Ho - 0.6)
    if fair_mm:                                      # (see limb_panel)
        so = mf.fair_face(fr, U, V, Ho, fair_mm / cell, 0.002, True)
        si = mf.fair_face(fr, U, V, Hi, fair_mm / cell, 0.002, True)
    else:
        so, si = mf.bspline_face(fr, U, V, Ho, True), mf.bspline_face(fr, U, V, Hi, True)
    du, dv = (hi[0] - lo[0]) / (nu - 1), (hi[1] - lo[1]) / (nv - 1)
    sols = mf.trimmed_solid(so, si, mf._rings(poly), lambda u, v: ((u - lo[0]) / du, (v - lo[1]) / dv))
    if not sols:
        raise ValueError("panel: the trimmed faces did not sew into a solid")
    return max(sols, key=lambda s: s.volume)


# ------------------------------------------------------------------------------------------- relief: stepped regions
def soft_inside(d, outline, blend=2.0, frame=None):
    """0..1: how far each direction ``d`` lies inside ``outline`` (degrees): 1 deeper than ``blend``/2 degrees inside,
    0 that far outside, a smooth step between (measured flat in a stereographic map round the outline's own centre,
    so it behaves alike anywhere on the head; nothing on the far side of the head)"""
    from matplotlib.path import Path
    d = np.asarray(d, float)
    pts = unit(*np.asarray(_densify(outline, 0.5)).T, frame)
    n = pts.mean(axis=0)
    n /= np.linalg.norm(n)
    fr = mf.Frame("radial", np.zeros(3), n)
    deg = 360.0 / math.pi                                  # stereographic (u, v) -> degrees near the centre
    poly = fr.to_uvh(pts)[:, :2] * deg
    flat = d.reshape(-1, 3)
    with np.errstate(divide="ignore", invalid="ignore"):
        q = np.nan_to_num(fr.to_uvh(flat)[:, :2] * deg, nan=1e6, posinf=1e6, neginf=-1e6)
    inside = Path(poly).contains_points(q)
    a, b = poly, np.roll(poly, -1, axis=0)                 # distance to the outline's sides
    ab = b - a
    t = np.clip(((q[:, None, :] - a[None]) * ab[None]).sum(-1) / np.maximum((ab * ab).sum(-1), 1e-12)[None], 0, 1)
    dist = np.linalg.norm(q[:, None, :] - (a[None] + t[..., None] * ab[None]), axis=-1).min(axis=1)
    sd = np.where(inside, dist, -dist)
    x = np.clip(0.5 + sd / max(blend, 1e-6), 0.0, 1.0)
    w = x * x * (3 - 2 * x)
    w = np.where(flat @ n > 0.05, w, 0.0)
    return w.reshape(d.shape[:-1])


def plate_r(d, normal, dist):
    """r(d) of the plane n.x = dist (n a unit normal) seen from the centre (inf where the ray misses it)"""
    n = np.asarray(normal, float)
    n = n / np.linalg.norm(n)
    c = np.asarray(d, float) @ n
    return np.where(c > 1e-6, dist / np.maximum(c, 1e-6), np.inf)


def tilted(surface, delta=0.0, per_az=0.0, per_el=0.0, about=(0.0, 0.0), frame=None):
    """``surface`` stood off by ``delta`` mm at the direction ``about`` (azimuth, elevation), leaning ``per_az`` /
    ``per_el`` mm per degree away from it: one panel's own step, applied everywhere (build each panel on its own
    tilted() surface, not on a relief(): a step inside a panel's padded grid makes the grid's cubics ripple along its
    edges; here every step falls at a panel's wall, crisp)"""
    ca, ce = about

    def r(d):
        a, e = angles(d, frame)
        return np.asarray(surface(d), float) + delta + per_az * ((a - ca + 180.0) % 360.0 - 180.0) + per_el * (e - ce)
    return r


def relief(surface, regions, frame=None):
    """``surface`` with regions reshaped: ``regions`` [(outline in degrees, spec, blend degrees)...], spec either
    a number: the region stood proud (+) or sunk (-) by that many mm (a pocket, a raised disc, a step along a contour);
    (delta, per_deg_az, per_deg_el): a step tilted across the region (delta at its outline's mean point, changing so
    many mm per degree: a plate leaning out more at one edge than the other, as the Mk VII's cheeks and brow);
    or (normal, dist): the region a flat plate on that plane (the Mk VII's faceted plates: each flat, tilted its own
    way, blended into its neighbours over ``blend``). Regions apply in order (a later one over an earlier). The shape
    a panel's raise_ gives one panel, built into the surface itself, so neighbouring panels, a fit to a reference and
    a mechanism's clearance all see it"""
    def r(d):
        out = np.asarray(surface(d), float).copy()
        for outline, spec, blend in regions:
            w = soft_inside(d, outline, blend, frame)
            if np.isscalar(spec):
                out = out + spec * w
            elif len(spec) == 3 and np.isscalar(spec[0]):      # (delta, mm per degree of azimuth, of elevation)
                ca, ce = np.mean(np.asarray(outline, float), axis=0)
                a, e = angles(d, frame)
                da = (a - ca + 180.0) % 360.0 - 180.0
                out = out + (spec[0] + spec[1] * da + spec[2] * (e - ce)) * w
            else:
                pr = plate_r(d, *spec)
                out = np.where(w > 0, out * (1 - w) + np.where(np.isfinite(pr), pr, out) * w, out)
        return out
    return r


# ----------------------------------------------------------------------------- per-panel frames and fair lift nets
def local_frame(direction, up=(0.0, 0.0, 1.0)):
    """a frame (for unit / angles / panel's ``frame``) whose azimuth 0, elevation 0 is ``direction``: a panel drawn
    in it is centred on itself, so its outline never wraps round the back (azimuth +-180) or crosses a pole"""
    m = np.asarray(direction, float)
    m = m / np.linalg.norm(m)
    u = np.asarray(up, float)
    if abs(m @ u) > 0.95:                                   # looking straight up or down: take forward as the up
        u = np.array([1.0, 0.0, 0.0]) if abs(m[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    y = np.cross(u, m)
    y /= np.linalg.norm(y)
    z = np.cross(m, y)
    return np.stack([m, y, z]).T                            # unit(a, e, F) = d_local @ F.T: columns are the axes


def _bspline_basis(x, lo, hi, n):
    """cubic B-spline basis on n uniform clamped control points over [lo, hi], at x: (len(x), n)"""
    from scipy.interpolate import BSpline
    t = np.r_[[lo] * 3, np.linspace(lo, hi, n - 2), [hi] * 3]
    return BSpline.design_matrix(np.clip(np.asarray(x, float), lo, hi), t, 3).toarray()


def lift_net(base, frame, box, values):
    """``base`` lifted by a smooth bicubic net: ``box`` (a0, a1, e0, e1) degrees in ``frame``, ``values`` an
    (n_a x n_e) grid of lifts in mm (outward +) at evenly spread control points over it. Fair by construction (a
    cubic B-spline of a few values): the way to give one panel its own curved shape (a Mk VII cheek, a crown) without
    facets. Outside the box the lift holds its edge value"""
    V = np.asarray(values, float)
    a0, a1, e0, e1 = box

    def r(d):
        d = np.asarray(d, float)
        a, e = angles(d, frame)
        flat_a, flat_e = a.reshape(-1), e.reshape(-1)
        Ba = _bspline_basis(flat_a, a0, a1, V.shape[0])
        Be = _bspline_basis(flat_e, e0, e1, V.shape[1])
        lift = np.einsum("pi,ij,pj->p", Ba, V, Be).reshape(a.shape)
        return np.asarray(base(d), float) + lift
    return r


def fit_lift_net(base, frame, box, az, el, r, n=(6, 6), lam=0.3):
    """the ``lift_net`` values (n_a x n_e) that bring ``base`` to measured radii ``r`` at (``az``, ``el``) degrees in
    ``frame`` (least squares, with a bending penalty ``lam`` on the net's second differences: fair). Returns
    (values, rms mm)"""
    na, ne = n
    a0, a1, e0, e1 = box
    d = unit(np.asarray(az, float), np.asarray(el, float), frame)
    target = np.asarray(r, float) - np.asarray(base(d), float)
    Ba, Be = _bspline_basis(az, a0, a1, na), _bspline_basis(el, e0, e1, ne)
    A = np.einsum("pi,pj->pij", Ba, Be).reshape(len(target), na * ne)
    D2 = lambda m: np.diff(np.eye(m), 2, axis=0)
    R = np.vstack([np.kron(D2(na), np.eye(ne)), np.kron(np.eye(na), D2(ne))])
    w = len(target) / max(1, R.shape[0])
    x = np.linalg.solve(A.T @ A + lam * w * R.T @ R, A.T @ target)
    return x.reshape(na, ne), float(np.sqrt(np.mean((A @ x - target) ** 2)))


# ------------------------------------------------------------------------------- surfaces from tables, enclosing planes
def stations_r(stations, centre, z_lo=None, iters=40, r_max=600.0):
    """r(d) of a lofted station table (armor's rows: z, cx, cy, af, ab, bl, br, nf, nb; superellipse sections, PCHIP
    between them) seen from ``centre``: where each ray leaves the body (bisection). Below the table's first row the
    first section runs straight down (to ``z_lo``, default 200 mm below it); above its last the body ends."""
    from scipy.interpolate import PchipInterpolator
    st = np.array(sorted(stations, key=lambda r: r[0]), float)
    fs = [PchipInterpolator(st[:, 0], st[:, k]) for k in range(1, 9)]
    z0, z1 = st[0, 0], st[-1, 0]
    zl = z0 - 200.0 if z_lo is None else z_lo
    C = np.asarray(centre, float)

    def inside(P):
        z = np.clip(P[..., 2], z0, z1)
        cx, cy, af, ab, bl, br, nf, nb = (f(z) for f in fs)
        dx, dy = P[..., 0] - cx, P[..., 1] - cy
        front = dx >= 0
        a = np.where(front, af, ab)
        b = np.where(dy >= 0, bl, br)
        n = np.where(front, nf, nb)
        v = np.abs(dx / np.maximum(a, 1e-6)) ** n + np.abs(dy / np.maximum(b, 1e-6)) ** n
        return (v <= 1.0) & (P[..., 2] <= z1) & (P[..., 2] >= zl)

    def r(d):
        d = np.asarray(d, float)
        lo = np.zeros(d.shape[:-1])
        hi = np.full(d.shape[:-1], r_max)
        for _ in range(iters):
            mid = (lo + hi) / 2
            ins = inside(C + d * mid[..., None])
            lo = np.where(ins, mid, lo)
            hi = np.where(ins, hi, mid)
        return (lo + hi) / 2
    return r


def support_planes(surface, normals, margins=None, n=181):
    """facet planes [(normal, distance)] each just touching ``surface`` (plus its margin): the convex polyhedron they
    make encloses the surface everywhere (sampled every 1 deg), so a faceted shell built on them keeps any clearance
    the smooth surface had (a faceplate that must swing clear of a crown)"""
    az, el = np.meshgrid(np.linspace(-180, 180, 2 * n), np.linspace(-89.5, 89.5, n))
    D = unit(az, el)
    P = D * surface(D)[..., None]
    out = []
    for k, nv in enumerate(normals):
        nv = np.asarray(nv, float) / np.linalg.norm(nv)
        h = float((P @ nv).max()) + (0.0 if margins is None else margins[k])
        out.append((tuple(nv), h))
    return out


def band(points, width_deg, step=1.0):
    """an outline (degrees) round a polyline drawn in degrees, ``width_deg`` wide: a groove or a raised strip"""
    from shapely.geometry import LineString
    P = line(points, step)
    g = LineString(P).buffer(width_deg / 2, cap_style=2, join_style=2)
    return [tuple(p) for p in list(g.exterior.coords)[:-1]]



# ------------------------------------------------------------------------------------------- limbs: cylindrical frames
def limb_panel(surface, outline, loc, wall=2.0, raise_=0.0, gap=0.0, cell=3.0, holes=(), r_ref=None, pad=6.0, roll=0.0,
               fair_mm=None, inner=None):
    """a panel round a limb (or a torso): ``loc`` a build123d Location whose z axis is the limb's axis (armor's
    segment frames: z down the segment, x forward); ``outline`` in (theta degrees round the axis from its x, s mm
    along it); ``surface(theta_deg, s)`` -> mm from the axis (arrays). The skin between surface + raise_ and that
    less wall, its edges square to the axis (radial), ``gap`` (mm) a reveal round it. ``inner(theta_deg, s)``, if given,
    is the inside instead of the outside less wall (a skin glued on a plate: its inside on the plate, its outside
    sculpted). Returns a build123d Solid"""
    from shapely.geometry import Polygon
    o = np.asarray(tuple(loc.position), float)
    import build123d as bd
    zdir = np.asarray(tuple((loc * bd.Pos(0, 0, 1)).position - loc.position), float)
    xdir = np.asarray(tuple((loc * bd.Pos(1, 0, 0)).position - loc.position), float)
    fr = mf.Frame("cyl", o, zdir, xdir)
    P = np.asarray(_densify(outline, 1.0), float)
    rm = float(np.median(surface(P[:, 0], P[:, 1]))) if r_ref is None else r_ref
    to_mm = lambda pts: [(math.radians(a) * rm, s_) for a, s_ in pts]
    poly = Polygon(to_mm(_densify(outline, 1.0))).buffer(0)
    for h in holes:
        poly = poly.difference(Polygon(to_mm(_densify(h, 1.0))).buffer(0))
    if gap > 0:
        poly = poly.buffer(-0.5 * gap, join_style=2)
    lo, hi = np.array(poly.bounds[:2]) - pad, np.array(poly.bounds[2:]) + pad
    nu, nv = (np.ceil((hi - lo) / cell).astype(int) + 1).clip(8, 400)
    X, Y = np.meshgrid(np.linspace(lo[0], hi[0], nu), np.linspace(lo[1], hi[1], nv), indexing="ij")
    U = X / rm                                                  # radians
    Ho = surface(np.degrees(U), Y) + raise_
    Hi = Ho - wall if inner is None else np.minimum(inner(np.degrees(U), Y), Ho - 0.6)
    if roll > 0:                                     # rolled edges (see panel)
        Ho = Ho - _edge_drop(X, Y, poly, roll)
        Hi = np.minimum(Hi, Ho - 0.6)
    if fair_mm:                                      # a fair spline with a knot every fair_mm mm, not one per cell:
        so = mf.fair_face(fr, U, Y, Ho, fair_mm / cell, 0.002, True)    # the mesher puts points in every knot span
        si = mf.fair_face(fr, U, Y, Hi, fair_mm / cell, 0.002, True)    # (a 1.5 mm grid's pec: 12 GB to mesh)
    else:
        so, si = mf.bspline_face(fr, U, Y, Ho, True), mf.bspline_face(fr, U, Y, Hi, True)
    du, dv = (hi[0] - lo[0]) / (nu - 1), (hi[1] - lo[1]) / (nv - 1)
    sols = mf.trimmed_solid(so, si, mf._rings(poly), lambda u, v: ((u - lo[0]) / du, (v - lo[1]) / dv))
    if not sols:
        raise ValueError("limb_panel: the trimmed faces did not sew into a solid")
    return max(sols, key=lambda s: s.volume)


def superellipse_r(theta_deg, a_front, a_back, b_side, n=2.0, b_other=None):
    """the distance from the centre to a superellipse section at angle theta (0 = its x, forward; +90 its y):
    half-extents ahead / behind / to +y (b_side) / to -y (b_other, default b_side), exponent n"""
    t = np.radians(theta_deg)
    c, s_ = np.cos(t), np.sin(t)
    a = np.where(c >= 0, a_front, a_back)
    b = np.where(s_ >= 0, b_side, b_side if b_other is None else b_other)
    return (np.abs(c / a) ** n + np.abs(s_ / b) ** n) ** (-1.0 / n)
