"""The controller's outer form: a lofted body and two lofted grips, joined by freeblend (pcad.blend_join).

World: x to the player's right, y forward (away from the player, toward the triggers), z up; the top face's
centre near z = 15, mm. The body is ONE loft across x through superellipse sections in the y-z plane whose numbers
are monotone splines of |x|; each grip is ONE loft along a curved spine. Both close with elliptical end caps (the
sections shrink along a quarter ellipse), so there is no planar end to round off.
"""
import math

import build123d as bd
import numpy as np
from scipy.interpolate import CubicSpline, PchipInterpolator


def section(o, xd, yd, a, bt, bb, nu=2.6, nd=2.6, slope=0.0, n=44, t0=math.pi / 4):
    """a closed superellipse in the plane through o spanned by xd (half width a) and yd (top bt, bottom bb); the top
    half leans by ``slope`` (dv/du, rising toward +xd) and fades to nothing at the widest line. t0: where the spline
    starts (the loft's own seam line runs through it: put it where nothing joins)"""
    o, xd, yd = (np.asarray(v, float) for v in (o, xd, yd))
    pts = []
    for t in np.linspace(0, 2 * math.pi, n, endpoint=False) + t0:
        c, s = math.cos(t), math.sin(t)
        e = nu if s >= 0 else nd
        u = a * math.copysign(abs(c) ** (2 / e), c)
        w = abs(s) ** (2 / e)
        v = bt * w + slope * u * w if s >= 0 else -bb * w
        pts.append(tuple(o + u * xd + v * yd))
    return bd.Wire([bd.Spline(*pts, periodic=True)])


def _cap(d, length):
    """1 away from the end, a quarter ellipse over the last ``length`` (d = distance from the end)"""
    k = 1.0 - max(length - d, 0.0) / length
    return max(math.sqrt(max(1 - (1 - k) ** 2, 0.0)), 0.07)


def _round_ends(sol, r):
    for f in [f for f in sol.faces() if f.geom_type == bd.GeomType.PLANE]:
        try:
            sol = sol.fillet(r, f.edges())
        except Exception:
            pass
    return sol


# body stations: |x|, yc (section centre, y), a (half depth along y), top, bottom (z, below 0), nu, nd, slope
BODY = [(0, 5.0, 30.0, 18.0, 14.0, 3.1, 2.3, 0.10),
        (22, 3.5, 31.0, 17.8, 14.5, 3.1, 2.3, 0.11),
        (40, 1.0, 33.0, 17.0, 15.0, 3.0, 2.3, 0.12),
        (50, -1.0, 31.5, 16.0, 14.5, 2.8, 2.3, 0.12),
        (58, -2.0, 28.0, 14.0, 13.0, 2.5, 2.2, 0.10)]
BODY_X, BODY_CAP = 58.0, 13.0    # the body's ends lie inside the grips


def body(inset=0.0, n=25):
    st = np.array(BODY, float)
    f = [PchipInterpolator(st[:, 0], st[:, k]) for k in range(1, st.shape[1])]
    X = BODY_X - inset
    secs = []
    for x in X * np.sin(np.linspace(-math.pi / 2, math.pi / 2, n)):
        yc, a, zt, zb, nu, nd, sl = (float(g(min(abs(x), BODY_X))) for g in f)
        k = _cap(X - abs(x), BODY_CAP)
        secs.append(section((x, yc, 0.0), (0, 1, 0), (0, 0, 1), k * a - inset, k * zt - inset, k * zb - inset,
                            nu, nd, sl))
    return _round_ends(bd.Solid.make_loft(secs), 0.6 if inset == 0 else 0.3)


# grip spine (right grip; the left is its mirror) and its radius along the spine (u = 0..3)
GRIP_SPINE = [(40.0, 12.0, 0.0), (50.0, -12.0, -9.5), (56.0, -36.0, -14.0), (59.0, -58.0, -20.0)]
GRIP_R = [10.5, 19.0, 18.0, 15.5]


def grip(side=1, inset=0.0, n=16):
    """the right grip (side 1) or its mirror (-1). The spine runs on past its last station so the end cap is a true
    half-ellipsoid: the sections shrink along a quarter ellipse over as much spine as the end radius"""
    pts = np.array(GRIP_SPINE) * np.array([side, 1, 1])
    sp = CubicSpline([0, 1, 2, 3], pts, bc_type="natural")
    R = PchipInterpolator([0, 1, 2, 3], GRIP_R)
    uu = np.linspace(0, 3.6, 400)                                  # arc length along the spine (extrapolated past 3)
    ss = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(sp(uu), axis=0), axis=1))])
    s_end = float(np.interp(3.0, uu, ss)) + 0.15 * GRIP_R[-1] - inset   # the tip: a little past the last station
    # (inset: the cavity's tip stops a wall short of the outside's, or it pierces the tip)
    cap = 0.95 * GRIP_R[-1]
    s_list = np.concatenate([np.linspace(0, s_end - cap, n - 7), s_end - cap + cap * np.sin(np.linspace(0, math.pi / 2, 8)[1:])])
    secs = []
    for s_ in s_list:
        u = float(np.interp(s_, ss, uu))
        p, t = sp(u), sp(u, 1)
        t = t / np.linalg.norm(t)
        out = np.cross(t, (0, 0, 1.0)) * side
        out /= np.linalg.norm(out)
        up = np.cross(t, out) * side
        k = _cap(s_end - s_, cap)
        r = float(R(min(u, 3.0))) * k - inset
        secs.append(section(p, out, up, 0.92 * r, 1.06 * r, 1.06 * r, 2.25, 2.25, t0=0.0))     # (seam on the outer side: the blend patch is on the inner)
    return _round_ends(bd.Solid.make_loft(secs), 0.6 if inset == 0 else 0.3)


def outer(blend_reach=10.0):
    """the outside of the controller as one solid (blend_reach 0: plain unions, for quick looks)"""
    from pcad import blend_join
    b = body()
    if blend_reach <= 0:
        return b.fuse(grip(1), grip(-1)).clean()
    # the body runs INTO each grip (its end inside it): the grip is the skin the patch is cut from (a), the body
    # the one the blend goes round (b). The left grip is blended with the body; the right half is that half's
    # mirror image (the form is symmetric). (Blended on its own the right grip left 71 mm unsewn at the same place
    # every time, the left none: the mirrored sections run the other way round the seam.) The halves are joined
    # on the plane x = 0, far from either blend.
    left = blend_join(grip(-1), b, blend_reach, step=2.5)
    half = left & bd.Box(400, 400, 400, align=(bd.Align.MAX, bd.Align.CENTER, bd.Align.CENTER))
    half = half.solids()[0]
    one = half.fuse(bd.mirror(half, bd.Plane.YZ)).clean()
    sol = one.solids()
    return sol[0] if len(sol) == 1 else one


def inner(wall=2.0):
    """the cavity: the same forms inset by the wall (plain unions: nobody sees them)"""
    return body(inset=wall).fuse(grip(1, inset=wall), grip(-1, inset=wall)).clean()


def hits(shape, p, d):
    """the points where the line from p along d crosses the shape's skin, sorted along d"""
    from OCP.gp import gp_Dir, gp_Lin, gp_Pnt
    from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
    it = IntCurvesFace_ShapeIntersector()
    it.Load(shape.wrapped, 1e-6)
    it.Perform(gp_Lin(gp_Pnt(*p), gp_Dir(*d)), -1e4, 1e4)
    out = sorted((it.WParameter(i) for i in range(1, it.NbPnt() + 1)))
    return [tuple(np.asarray(p) + w * np.asarray(d) / np.linalg.norm(d)) for w in out]


def top_z(shape, x, y):
    """the height of the shape's top skin over (x, y)"""
    h = hits(shape, (x, y, 0.0), (0, 0, 1))
    return h[-1][2] if h else None


def outline_at(shape, z, inset=0.0):
    """the shape's outline in the plane z as a shapely polygon (biggest piece), shrunk by ``inset``"""
    import shapely
    from shapely.geometry import Polygon
    sec = shape.intersect(bd.Pos(0, 0, z) * bd.Box(1000, 1000, 1e-3))
    polys = []
    for f in (sec.faces() if sec is not None else []):
        if abs(f.normal_at().Z) < 0.9:
            continue
        pts = [(v.X, v.Y) for v in f.outer_wire().positions(np.linspace(0, 1, 400))] if hasattr(f.outer_wire(), "positions") else \
              [tuple(f.outer_wire().position_at(t))[:2] for t in np.linspace(0, 1, 400)]
        polys.append(Polygon(pts).buffer(0))
    poly = shapely.union_all(polys) if polys else Polygon()
    if inset:
        poly = poly.buffer(-inset, join_style=1)
    if poly.geom_type == "MultiPolygon":
        poly = max(poly.geoms, key=lambda g: g.area)
    return poly
