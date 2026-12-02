"""A styled shell as ONE implicit shape, sliced and lofted into a B-spline solid (Oct 17).

    import sdfsolid as sf
    f = sf.smooth_union(sf.ellipsoid((0, 10, 150), (90, 108, 118)), jaw, k=25)      # fields: f(X, Y, Z) -> mm
    f = sf.smooth_subtract(f, sf.tube(sf.project(f, outline_xz, "y"), 1.5), k=1.5)  # a panel line, edges rounded
    body = sf.slice_loft(f, z0=0, box=(-130, 130, -150, 150))                       # z sections, capped at the top

Why: a head built from a loft of superellipses plus B-rep cuts is an egg with flat cuts: features stop with a hard
edge, a "raised" band is a step, nothing flows. In a field every feature is a smooth boolean of width k: a panel
line is a tube subtracted from the skin (its shoulders rounded by k), an eye socket a soft dent, a raised panel an
offset field intersected with a region, all in one surface with no crease. The field is traced at stations up z
(scikit-image), each outline resampled at even angles round its centroid (no twist), smoothed round and along, and lofted; the top closes on a vertex at the field's highest point.

Rules learnt making the heads: (1) keep the field close to a distance (the primitives here are, near the surface)
so ``level=-wall`` traces the cavity at the wall's depth and k means millimetres; (2) a feature must be several grid
cells wide (cell 0.8 mm: a 3 mm groove, not a 1 mm one); (3) a slice must be ONE loop - a feature that cuts a
section in two (a slot through the wall) is a B-rep cut after the loft, not part of the field; (4) split a part into
panels down the middle of a field groove: each panel's edge is then the groove's rounded shoulder.
Primitives: profile_body (the main mass from its views) + normalized, ellipsoid, plane, rbox, cyl_x, prism (a 2D outline extruded through the shape), tube (a polyline),
smooth_union / smooth_intersect / smooth_subtract, offset, curve2d + groove (a panel line where a view's
curve meets the skin), raised (a panel standing proud), pocket (a recess),
project (lay a 2D view curve on the surface).
"""
import math

import numpy as np


# ---------------------------------------------------------------- primitives: each returns f(X, Y, Z) (mm, <0 inside)
def ellipsoid(c, r):
    c, r = np.asarray(c, float), np.asarray(r, float)

    def f(X, Y, Z):
        p = [(X - c[0]) / r[0], (Y - c[1]) / r[1], (Z - c[2]) / r[2]]
        k0 = np.sqrt(p[0] ** 2 + p[1] ** 2 + p[2] ** 2)
        k1 = np.sqrt((p[0] / r[0]) ** 2 + (p[1] / r[1]) ** 2 + (p[2] / r[2]) ** 2)
        return k0 * (k0 - 1.0) / np.maximum(k1, 1e-9)
    return f


def plane(n, through):
    """the half space behind a plane: n points out of the shape"""
    n = np.asarray(n, float)
    n = n / np.linalg.norm(n)
    d = float(np.dot(n, through))
    return lambda X, Y, Z: n[0] * X + n[1] * Y + n[2] * Z - d


def rbox(c, half, r):
    c, h = np.asarray(c, float), np.asarray(half, float) - r

    def f(X, Y, Z):
        q = [np.abs(X - c[0]) - h[0], np.abs(Y - c[1]) - h[1], np.abs(Z - c[2]) - h[2]]
        out = np.sqrt(sum(np.maximum(v, 0.0) ** 2 for v in q))
        return out + np.minimum(np.maximum(q[0], np.maximum(q[1], q[2])), 0.0) - r
    return f


def cyl_x(c, r, half_len):
    """a cylinder along x (an ear disc), flat ends"""
    def f(X, Y, Z):
        d0 = np.sqrt((Y - c[1]) ** 2 + (Z - c[2]) ** 2) - r
        d1 = np.abs(X - c[0]) - half_len
        return np.minimum(np.maximum(d0, d1), 0.0) + np.sqrt(np.maximum(d0, 0) ** 2 + np.maximum(d1, 0) ** 2)
    return f


def _poly2d(P, U, V):
    """signed distance to a closed 2D polygon P (n x 2) on the grid (U, V)"""
    P = np.asarray(P, float)
    d = (U - P[0, 0]) ** 2 + (V - P[0, 1]) ** 2
    s = np.ones_like(U)
    n = len(P)
    for i in range(n):
        a, b = P[i], P[i - 1]
        e = b - a
        wu, wv = U - a[0], V - a[1]
        t = np.clip((wu * e[0] + wv * e[1]) / max(e @ e, 1e-12), 0.0, 1.0)
        bu, bv = wu - e[0] * t, wv - e[1] * t
        d = np.minimum(d, bu * bu + bv * bv)
        c1 = V >= a[1]
        c2 = V < b[1]
        c3 = e[0] * wv > e[1] * wu
        flip = (c1 & c2 & c3) | (~c1 & ~c2 & ~c3)
        s = np.where(flip, -s, s)
    return s * np.sqrt(d)


def prism(P, view):
    """a closed 2D outline P drawn in a view, extruded through the whole shape: view 'y' = the front view (x, z),
    'x' = the side view (y, z), 'z' = the top view (x, y)"""
    P = np.asarray(P, float)
    pick = {"y": (0, 2), "x": (1, 2), "z": (0, 1)}[view]
    return lambda X, Y, Z: _poly2d(P, (X, Y, Z)[pick[0]], (X, Y, Z)[pick[1]])


def _view(view):
    pick = {"y": (0, 2), "x": (1, 2), "z": (0, 1)}[view]
    return lambda X, Y, Z: ((X, Y, Z)[pick[0]], (X, Y, Z)[pick[1]])


def curve2d(pts, view):
    """the distance (unsigned) to an open polyline drawn in a view, extruded through the shape: a cutting sheet"""
    P = np.asarray(pts, float)
    uv = _view(view)

    def f(X, Y, Z):
        U, V = uv(X, Y, Z)
        d = None
        for a, b in zip(P[:-1], P[1:]):
            e = b - a
            t = np.clip(((U - a[0]) * e[0] + (V - a[1]) * e[1]) / max(e @ e, 1e-12), 0.0, 1.0)
            q = np.hypot(U - a[0] - e[0] * t, V - a[1] - e[1] * t)
            d = q if d is None else np.minimum(d, q)
        return d
    return f


def groove(f, pts, view, w, depth, k=1.0, within=None):
    """a panel line: where the view's curve pts meets the skin, w wide and depth deep, its shoulders rounded by k;
    ``within`` (a field) limits it (a front-view curve meets the back of the head too)"""
    c = curve2d(pts, view)

    def cutter(X, Y, Z):
        d = np.maximum(c(X, Y, Z) - w / 2, -(f(X, Y, Z) + depth))
        return d if within is None else np.maximum(d, within(X, Y, Z))
    return smooth_subtract(f, cutter, k=k)


def pocket(f, region, depth, k=2.0):
    """the skin sunk depth over a region (a field), the edge rounded by k (a recess a visor sits in)"""
    cutter = lambda X, Y, Z: np.maximum(region(X, Y, Z), -(f(X, Y, Z) + depth))
    return smooth_subtract(f, cutter, k=k)


def raised(f, region, h, k_edge=2.0, k_foot=2.0):
    """a panel standing h proud of the skin over a region (a field, e.g. a prism), its edge rounded by k_edge and
    its foot by k_foot"""
    pad = smooth_intersect(offset(f, h), region, k=k_edge)
    return smooth_union(f, pad, k=k_foot)


def tube(pts, r):
    """a round tube of radius r along a 3D polyline (a groove's cutter)"""
    pts = np.asarray(pts, float)

    def f(X, Y, Z):
        d = None
        for a, b in zip(pts[:-1], pts[1:]):
            e = b - a
            w = [X - a[0], Y - a[1], Z - a[2]]
            t = np.clip((w[0] * e[0] + w[1] * e[1] + w[2] * e[2]) / max(e @ e, 1e-12), 0.0, 1.0)
            q = np.sqrt((w[0] - e[0] * t) ** 2 + (w[1] - e[1] * t) ** 2 + (w[2] - e[2] * t) ** 2)
            d = q if d is None else np.minimum(d, q)
        return d - r
    return f


def profile_body(zs, a, yf, yb, n_front=2.4, n_back=2.4, cap_from=None):
    """a head's main mass from its views: at each height z a superellipse of half width a(z) (the front view),
    reaching yf(z) forward (negative, the face) and yb(z) back (the side view); knots zs with the values, joined by
    monotone cubics. Above ``cap_from`` the sizes close on an elliptical cap to zero at the last knot (a dome with no
    point). Exponents: 2 an ellipse, larger squarer (each may be a list per knot). Use ``normalized`` on it before
    features: the raw field is a distance only across each section"""
    from scipy.interpolate import PchipInterpolator
    zs = np.asarray(zs, float)
    I = {k: PchipInterpolator(zs, np.broadcast_to(np.asarray(v, float), zs.shape)) for k, v in
         (("a", a), ("yf", yf), ("yb", yb), ("nf", n_front), ("nb", n_back))}
    z0, zt = zs[0], zs[-1]
    zc = zt - 0.3 * (zt - z0) if cap_from is None else cap_from

    def f(X, Y, Z):
        Zc = np.clip(Z, z0, zt)
        t = np.clip((Zc - zc) / (zt - zc), 0.0, 1.0)
        s = np.sqrt(np.maximum(1.0 - t * t, 1e-4))
        A, F, B = I["a"](Zc) * s, -I["yf"](Zc) * s, I["yb"](Zc) * s
        front = Y < 0
        n = np.where(front, I["nf"](Zc), I["nb"](Zc))
        D = np.where(front, F, B)
        q = (np.abs(X) / A) ** n + (np.abs(Y) / D) ** n
        d = (q ** (1.0 / n) - 1.0) * np.minimum(A, D)
        return np.maximum(d, np.maximum(Z - zt, z0 - Z))
    return f


def normalized(f, h=0.5):
    """f divided by its gradient's length (central differences): close to a true distance near the surface, so a
    groove, an offset or a k keeps its size on the crown as on the sides"""
    def g(X, Y, Z):
        v = f(X, Y, Z)
        gx = f(X + h, Y, Z) - f(X - h, Y, Z)
        gy = f(X, Y + h, Z) - f(X, Y - h, Z)
        gz = f(X, Y, Z + h) - f(X, Y, Z - h)
        return v * (2 * h) / np.maximum(np.sqrt(gx * gx + gy * gy + gz * gz), 1e-6)
    return g


# ---------------------------------------------------------------- combinations (polynomial smooth min, width k mm)
def smooth_union(*fs, k=10.0):
    def f(X, Y, Z):
        out = fs[0](X, Y, Z)
        for g in fs[1:]:
            b = g(X, Y, Z)
            h = np.clip(0.5 + 0.5 * (b - out) / k, 0.0, 1.0)
            out = b * (1 - h) + out * h - k * h * (1 - h)
        return out
    return f


def smooth_intersect(*fs, k=10.0):
    neg = [lambda X, Y, Z, g=g: -g(X, Y, Z) for g in fs]
    u = smooth_union(*neg, k=k)
    return lambda X, Y, Z: -u(X, Y, Z)


def smooth_subtract(a, b, k=4.0):
    return smooth_intersect(a, lambda X, Y, Z: -b(X, Y, Z), k=k)


def offset(f, d):
    """grown by d (mm; negative shrinks)"""
    return lambda X, Y, Z: f(X, Y, Z) - d


def project(f, uv, view, side=-1, reach=400.0):
    """lay a curve drawn in a view on the surface: each (u, v) found where the view's line through it first meets
    the shape, coming from the side's direction (view 'y', side -1: from the front, -y; 'x', +1: from the robot's
    left, +x). Returns 3D points"""
    out = []
    for u, v in uv:
        def at(t):
            p = {"y": (u, t, v), "x": (t, u, v), "z": (u, v, t)}[view]
            return p, float(f(*[np.array(c, float) for c in p]))
        lo, hi = side * reach, 0.0                      # outside -> towards the centre
        p, fl = at(lo)
        if fl <= 0:
            raise ValueError(f"project: {u, v} starts inside")
        ts = np.linspace(lo, hi, 400)
        prev = lo
        for t in ts:
            if at(t)[1] <= 0:
                a, b = prev, t
                for _ in range(40):
                    m = 0.5 * (a + b)
                    a, b = (m, b) if at(m)[1] > 0 else (a, m)
                out.append(at(0.5 * (a + b))[0])
                break
            prev = t
        else:
            raise ValueError(f"project: {u, v} misses the shape")
    return np.array(out, float)


# ---------------------------------------------------------------- slicing and lofting
def top_of(f, box, z_lo, z_hi, cell=1.0, level=0.0):
    """the highest z where the shape (the contour at level) still exists, and where (x, y)"""
    x0, x1, y0, y1 = box
    U, V = np.meshgrid(np.arange(x0, x1, cell), np.arange(y0, y1, cell), indexing="ij")
    a, b = z_lo, z_hi
    for _ in range(30):
        m = 0.5 * (a + b)
        a, b = (m, b) if (f(U, V, np.full_like(U, m)) < level).any() else (a, m)
    F = f(U, V, np.full_like(U, a))
    i = np.unravel_index(np.argmin(F), F.shape)
    return a, float(U[i]), float(V[i])


def section_loop(f, z, box, cell=0.8, level=0.0):
    """the outline of the field's slice at z (the largest loop), or None"""
    from skimage import measure
    x0, x1, y0, y1 = box
    U, V = np.meshgrid(np.arange(x0, x1 + cell, cell), np.arange(y0, y1 + cell, cell), indexing="ij")
    F = f(U, V, np.full_like(U, z))
    loops = [l for l in measure.find_contours(F, level) if len(l) > 8 and np.allclose(l[0], l[-1], atol=1e-6)]
    if not loops:
        return None
    P = max(loops, key=len)
    return np.column_stack([x0 + P[:, 0] * cell, y0 + P[:, 1] * cell])[:-1]


def by_angle(P, n, c=None):
    """n points of a closed, star-shaped outline at even angles round c (default its centroid), from straight back
    (+y) counter-clockwise: every section's i-th point at the same bearing, so a loft cannot twist (resampling between
    landmarks - the widest point, the front - twisted a head whose jaw has flat sides: the widest point jumped up and
    down the flat from one section to the next)"""
    c = P.mean(axis=0) if c is None else np.asarray(c, float)
    th = np.arctan2(P[:, 0] - c[0], P[:, 1] - c[1])                 # 0 straight back, increasing toward +x
    order = np.argsort(th)
    th, Q = th[order], P[order]
    th = np.concatenate([th[-1:] - 2 * np.pi, th, th[:1] + 2 * np.pi])
    Q = np.vstack([Q[-1:], Q, Q[:1]])
    t = np.linspace(-np.pi, np.pi, n, endpoint=False) + np.pi    # from straight back
    t = np.where(t > np.pi, t - 2 * np.pi, t)
    return np.column_stack([np.interp(t, th, Q[:, 0]), np.interp(t, th, Q[:, 1])])


def _section_wire(p, z):
    """a periodic B-spline through the outline's points at uniform parameters: every section then shares one knot
    vector and the loft has nothing to reconcile (with build123d's chord-length splines a fine loft took 7 min)"""
    import build123d as bd
    from OCP.GeomAPI import GeomAPI_Interpolate
    from OCP.collections import HArray1_gp_Pnt, HArray1_double
    from OCP.gp import gp_Pnt
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
    n = len(p)
    pts = HArray1_gp_Pnt(1, n)
    par = HArray1_double(1, n + 1)                     # periodic: one more, the closing parameter
    for i, (x, y) in enumerate(p):
        pts.SetValue(i + 1, gp_Pnt(float(x), float(y), float(z)))
    for i in range(n + 1):
        par.SetValue(i + 1, float(i))
    it = GeomAPI_Interpolate(pts, par, True, 1e-6)
    it.Perform()
    return bd.Wire([bd.Edge(BRepBuilderAPI_MakeEdge(it.Curve()).Edge())])


def stations(f, box, z0, zt, ds, level=0.0, cell=1.5):
    """heights ds apart along the shape's meridian (its equivalent radius against z), not in z: over the crown the
    outline shrinks fast and z-even stations left a nub round the top vertex where the loft overshot"""
    x0, x1, y0, y1 = box
    U, V = np.meshgrid(np.arange(x0, x1, cell), np.arange(y0, y1, cell), indexing="ij")
    z = np.linspace(z0, zt, max(int((zt - z0) / 1.0), 8))
    r = np.array([math.sqrt((f(U, V, np.full_like(U, zz)) < level).sum() * cell * cell / math.pi) for zz in z])
    r[-1] = 0.0
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(z), np.diff(r)))])
    n = max(int(round(s[-1] / ds)), 4)
    out = list(np.interp(np.linspace(0.0, s[-1], n + 1), s, z))[:-1]
    return [zz for zz in out if np.interp(zz, z, r) > 2.0 * ds]       # the last ~2 ds close on the vertex


def slice_loft(f, z0, box, dz=4.0, cell=0.8, n_pts=96, level=0.0, z_top=None, smooth=3, along=2, cap=True, log=None):
    """one lofted solid through the field's z sections from z0 to near its top (``level`` < 0: the contour that far
    inside - a shell's cavity), closed on a vertex at the top"""
    import build123d as bd
    log = [] if log is None else log
    zt, xt, yt = top_of(f, box, z0, z0 + 2000.0, cell, level) if z_top is None else (z_top, None, None)
    zs = stations(f, box, z0, zt, dz, level)
    secs = []
    for z in zs:
        P = section_loop(f, z, box, cell, level)
        if P is None:
            continue
        p = by_angle(P, 4 * n_pts)
        for _ in range(smooth * 4):
            p = 0.25 * np.roll(p, 1, axis=0) + 0.5 * p + 0.25 * np.roll(p, -1, axis=0)
        secs.append((float(z), p[::4]))
    if len(secs) > 4 and all(len(p) == len(secs[0][1]) for _, p in secs):
        stack = np.array([p for _, p in secs])
        for _ in range(along):
            inner = 0.25 * stack[:-2] + 0.5 * stack[1:-1] + 0.25 * stack[2:]
            stack = np.concatenate([stack[:1], inner, stack[-1:]])
        secs = [(z, stack[i]) for i, (z, _) in enumerate(secs)]
    objs = [_section_wire(p, z) for z, p in secs]
    if cap and xt is not None:
        c = secs[-1][1].mean(axis=0)
        objs.append(bd.Vertex(float(c[0]), float(c[1]), zt))
    body = bd.Solid.make_loft(objs)
    if body.volume < 0:
        body = bd.Solid(body.wrapped.Reversed())
    log.append(f"{len(secs)} sections z {secs[0][0]:.0f}..{secs[-1][0]:.1f}, top {zt:.1f}; valid {body.is_valid}")
    return body, log
