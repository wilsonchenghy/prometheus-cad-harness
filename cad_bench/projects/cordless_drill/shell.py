"""The drill's styled housing: three lofted bodies (barrel, grip, battery foot) made ONE skin by freeblend.united,
then hollowed, ribbed, bossed, cut and split into the two clamshell halves. Used by drill.py.

Frame: x forward (the chuck at +x), y left, z up, the battery's underside on z = 0, the motor axis at z = ZA.
Every body is one loft through closed superellipse sections whose numbers are monotone splines of the station
(cad_bench/projects/f1_car's method), so each is a single fair B-spline face; the two joins (grip into barrel, grip
into foot) are tangent blends (occ_services/freeblend.united: no fillet asked of the kernel). The skin and the
finished halves are cached on disk (step_assembly.memo): the blends take about three minutes.
"""
import math
import os
import sys

import build123d as bd
import numpy as np
from scipy.interpolate import PchipInterpolator

import pcad
import step_assembly as _sa

sys.path.insert(0, os.path.dirname(os.path.abspath(pcad.__file__)))
import freeblend  # noqa: E402

ZA = 200.0                                   # motor axis height
WALL = 2.2                                   # housing wall (PA6-GF15 / PC-ABS clamshell)
FOOT_Z0 = 63.0                               # the foot's flat underside (the battery interface)

# barrel along x: (x, half width, top, bottom, widest at, exponent up, exponent down), heights from the axis
BARREL = [(-101.4, 2.5, 3.0, -3.0, 0.0, 2.2, 2.2),
          (-99.0, 14.0, 16.0, -15.0, 0.5, 2.2, 2.2),
          (-95.0, 21.0, 23.5, -22.0, 0.5, 2.3, 2.3),
          (-88.0, 25.0, 28.0, -26.5, 0.5, 2.4, 2.4),
          (-70.0, 26.5, 29.5, -28.5, 0.5, 2.5, 2.5),
          (-45.0, 26.5, 29.5, -28.5, 0.5, 2.5, 2.5),
          (-25.0, 26.0, 28.5, -29.5, 0.0, 2.5, 2.5),
          (-5.0, 25.5, 27.0, -32.0, -1.0, 2.4, 2.6),
          (5.0, 25.3, 26.6, -31.5, -1.0, 2.3, 2.6),
          (14.0, 25.0, 26.0, -27.0, -0.5, 2.3, 2.4)]
# grip along its own axis: s down from G0, (s, half width, front, back, 0, exponent front, exponent back)
G0 = np.array([-52.0, 0.0, ZA])
TILT = math.radians(12.0)                    # the grip leans forward at the bottom: the pack sits under the mass
GD = np.array([math.sin(TILT), 0.0, -math.cos(TILT)])        # down the grip
GF = np.array([math.cos(TILT), 0.0, math.sin(TILT)])         # forward, across it
GRIP = [(0.0, 17.0, 25.0, -27.0, 0.0, 2.3, 2.3),
        (35.0, 17.5, 24.0, -26.0, 0.0, 2.2, 2.6),
        (65.0, 16.5, 21.5, -24.0, 0.0, 2.1, 2.6),
        (95.0, 17.0, 22.0, -24.0, 0.0, 2.1, 2.6),
        (128.0, 18.5, 25.0, -26.0, 0.0, 2.3, 2.6)]
# foot along x: (x, half width, top, bottom, widest at, exponents) as heights from z = 0
FOOT = [(-82.0, 6.0, 84.0, 66.0, 75.0, 2.2, 3.0),
        (-79.0, 22.0, 92.0, 63.5, 77.0, 2.4, 4.0),
        (-70.0, 34.0, 96.0, 61.0, 78.0, 2.6, 6.0),
        (-40.0, 38.0, 97.0, 60.0, 78.0, 2.8, 7.0),
        (0.0, 38.0, 95.0, 60.0, 78.0, 2.8, 7.0),
        (28.0, 35.0, 90.0, 60.0, 76.0, 2.6, 6.0),
        (40.0, 27.0, 85.0, 61.0, 73.0, 2.4, 4.0),
        (45.0, 10.0, 78.0, 65.0, 72.0, 2.2, 3.0)]
REACH_GRIP, REACH_FOOT = 16.0, 12.0          # how far each blend runs along the two skins (mm)
SEW_TOL = 1.5                                # mm: the sewing tolerance (0.5 left 238 mm of 1 mm gaps along the grip blend)


def section(o, ex, ey, a, ut, ub, uc, nu, nd, n=48):
    """a closed section in the plane through o spanned by ex (half width a either side) and ey (from ub to ut, widest
    at uc); superellipse exponents nu above uc, nd below (2 = an ellipse, higher = squarer)"""
    o, ex, ey = map(np.asarray, (o, ex, ey))
    pts = []
    for t in np.linspace(0, 2 * math.pi, n, endpoint=False):
        c, s = math.cos(t), math.sin(t)
        x = a * math.copysign(abs(c) ** (2 / (nu if s >= 0 else nd)), c)
        y = uc + (ut - uc) * abs(s) ** (2 / nu) if s >= 0 else uc - (uc - ub) * abs(s) ** (2 / nd)
        pts.append(tuple(map(float, o + x * ex + y * ey)))
    return bd.Wire([bd.Spline(*pts, periodic=True)])


def loft_along(stations, frame, n=24, s_range=None):
    """one loft through sections whose numbers are monotone splines of the station; frame(s) -> (origin, ex, ey).
    Sections are spaced closer at the ends (cosine), so a body closing to a small section reads as a dome"""
    st = np.array(sorted(stations, key=lambda r: r[0]))
    f = [PchipInterpolator(st[:, 0], st[:, k]) for k in range(1, st.shape[1])]
    s0, s1 = s_range or (st[0, 0], st[-1, 0])
    u = (1 - np.cos(np.linspace(0, math.pi, n))) / 2
    secs = []
    for s in s0 + (s1 - s0) * u:
        o, ex, ey = frame(float(s))
        secs.append(section(o, ex, ey, *[float(g(min(max(s, st[0, 0]), st[-1, 0]))) for g in f]))
    so = bd.Solid.make_loft(secs)
    return bd.Solid(so.wrapped.Reversed()) if so.volume < 0 else so


def shrink(stations, d, keep_bottom=False):
    """the same stations moved in by d (the wall): a superellipse offset is near enough for a cavity"""
    out = []
    for s, a, ut, ub, uc, nu, nd in stations:
        if a - d < 1.0:
            continue
        out.append((s, a - d, ut - d, ub if keep_bottom else ub + d, uc, nu, nd))
    return out


BARREL_F = lambda s: ((s, 0.0, ZA), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
GRIP_F = lambda s: (tuple(G0 + s * GD), (0.0, 1.0, 0.0), tuple(GF))
FOOT_F = lambda s: ((s, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def gpt(s, u, y=0.0):
    """a point in the grip's frame: s down its axis, u forward across it, y to the left"""
    return tuple(map(float, G0 + s * GD + u * GF + np.array([0.0, y, 0.0])))


GRIP_LOC = bd.Location(bd.Plane(origin=tuple(G0), x_dir=tuple(GF), z_dir=tuple(-GD)))   # local (u, y, -s)


def bodies():
    barrel = loft_along(BARREL, BARREL_F, n=26)
    grip = loft_along(GRIP, GRIP_F, n=12)
    foot = loft_along(FOOT, FOOT_F, n=24)
    foot = foot & bd.Pos(0, 0, FOOT_Z0) * bd.Box(400, 200, 100, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return barrel, grip, foot.solids()[0]


def _skin():
    barrel, grip, foot = bodies()
    log = []
    bg, log = freeblend.united(barrel, grip, REACH_GRIP, log=log, tol=SEW_TOL)
    if bg is None:
        raise RuntimeError("barrel + grip blend: " + " | ".join(log[-4:]))
    whole, log = freeblend.united(foot, bg, REACH_FOOT, log=log, tol=SEW_TOL)
    if whole is None:
        raise RuntimeError("foot blend: " + " | ".join(log[-4:]))
    return whole


def skin():
    """the outer skin as one solid (cached on disk by its numbers)"""
    key = ("drill_skin", 4, repr(BARREL), repr(GRIP), repr(FOOT), repr(G0.tolist()), TILT, FOOT_Z0, REACH_GRIP,
           REACH_FOOT, SEW_TOL)
    return _sa.memo(key, _skin, disk=True)


def half_width(outer, x, z, y_max=60.0):
    """|y| of the skin at (x, z): the clamshell's outer face there (a bisection on the solid)"""
    lo, hi = 0.0, y_max
    if not outer.is_inside((x, 0.0, z)):
        return None
    for _ in range(30):
        m = 0.5 * (lo + hi)
        if outer.is_inside((x, m, z)):
            lo = m
        else:
            hi = m
    return lo


def skin_hit(outer, p, d, reach=60.0):
    """the point where the line from p (inside the skin) along d leaves it"""
    p, d = np.asarray(p, float), np.asarray(d, float) / np.linalg.norm(d)
    lo, hi = 0.0, reach
    for _ in range(30):
        m = 0.5 * (lo + hi)
        if outer.is_inside(tuple(p + m * d)):
            lo = m
        else:
            hi = m
    return tuple(map(float, p + lo * d))
