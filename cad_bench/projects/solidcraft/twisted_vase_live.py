# DESIGN SPEC: TWISTED_VASE_LIVE - the twisted vase (twisted_vase.py) as a design a person reshapes in SolidCraft:
# every spline point of every section, outside and in, is an expression of the design's parameters TWIST (the turn
# from foot to lip) and BELLY (how full it is), so changing either in the app's parameter table re-sculpts the vase
# and its cavity together, walls staying 2.4 mm. Same function and checks as twisted_vase.py.
# Build: as twisted_vase.py; a point (x, y) of a section at height z, turned by TWIST * z / H and scaled by the
#   profile's radius (BELLY scales the profile's swell about the foot and lip), is written as
#   "s * x0 * cos(a) - s * y0 * sin(a)" ... with s, a expressions; the cavity's points are the same, moved a wall in
#   along the section's normal before the turn (the normal does not change with the scale).
# World: Z up.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

TWIST = 120.0                                    # deg (the design's parameter)
BELLY = 1.0                                      # x the profile's swell (the design's parameter)
H = 250.0                                        # (fits a 256 mm print bed upright: at 300 it fit none, Nov 29)
PROFILE = [(round(z * 250 / 300, 2), r) for z, r in [(0.0, 52.0), (40.0, 66.0), (95.0, 78.0), (150.0, 70.0), (200.0, 50.0),
           (235.0, 42.0), (262.0, 44.0), (285.0, 52.0), (300.0, 58.0)]]
LOBE = 0.16
WALL, FLOOR = 2.4, 6.0
N = 12
R_REF = 52.0                                     # the foot's radius: BELLY swells the profile about it


def unit(n=N):
    """the unit three-lobed outline (radius 1 mean) and its outward normals"""
    pts = [((1 + LOBE * math.cos(3 * t)) * math.cos(t), (1 + LOBE * math.cos(3 * t)) * math.sin(t))
           for t in [2 * math.pi * k / n for k in range(n)]]
    nrm = []
    for i in range(n):
        (x0, y0), (x2, y2) = pts[i - 1], pts[(i + 1) % n]
        tx, ty = x2 - x0, y2 - y0
        m = math.hypot(tx, ty)
        nrm.append((ty / m, -tx / m))            # counter-clockwise: the right of the tangent is outward
    return pts, nrm


def r_expr(r):
    """the profile radius r with BELLY applied: R_REF + BELLY * (r - R_REF)"""
    return f"({R_REF!r} mm + BELLY * {r - R_REF!r} mm)"


def section(r, z, inset=0.0):
    """the section at height z as expression points: the unit outline x the radius (BELLY), moved ``inset`` in along
    its normals, turned TWIST * z / H"""
    pts, nrm = unit()
    a = f"(TWIST * {z / H!r})"
    out = []
    for (x0, y0), (nx, ny) in zip(pts, nrm):
        ox, oy = f"({r_expr(r)} * {x0!r} - {inset * nx!r} mm)", f"({r_expr(r)} * {y0!r} - {inset * ny!r} mm)"
        out.append((f"{ox} * cos({a}) - {oy} * sin({a})", f"{ox} * sin({a}) + {oy} * cos({a})"))
    return out


def r_at(z):
    for (z0, r0), (z1, r1) in zip(PROFILE, PROFILE[1:]):
        if z0 <= z <= z1:
            return r0 + (r1 - r0) * (z - z0) / (z1 - z0)
    return PROFILE[-1][1]


def design(d):
    d.param("TWIST", f"{TWIST!r} deg", comment="the turn from the foot to the lip")
    d.param("BELLY", f"{BELLY!r}", unit="", comment="x the profile's swell (1: as drawn)")
    pz = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("vase", [(pz(z), ("spline", section(r, z))) for z, r in PROFILE])
    inner = [(FLOOR, r_at(FLOOR))] + [(z, r) for z, r in PROFILE if z > FLOOR + 10]
    cav = d.loft(None, [(pz(z), ("spline", section(r, z, WALL))) for z, r in inner] +
                 [(pz(H + 2.0), ("spline", section(PROFILE[-1][1] + 1.0, H, WALL)))])
    d.cut("vase", cav)


SC = scdesign.build_once(design)
parts = scraft.parts(SC, TWIST=f"{float(TWIST)} deg", BELLY=f"{float(BELLY)}")

# ---- function --------------------------------------------------------------------------------------------------------
_r = lambda r: R_REF + BELLY * (r - R_REF)
_area = lambda r: 0.5 * sum(((_r(r) * (1 + LOBE * math.cos(3 * 2 * math.pi * k / 360)) - WALL) ** 2) * (2 * math.pi / 360)
                            for k in range(360))
FILL_Z = H - 25.0
CAPACITY_L = round(sum(_area(r_at(z)) for z in [FLOOR + i for i in range(int(FILL_Z - FLOOR))]) / 1e6, 3)
OUTPUTS = {"capacity_L": CAPACITY_L, "twist_deg": TWIST, "belly": BELLY}
REQUIRE = [{"output": "capacity_L", "min": 1.2, "why": "a good bunch of flowers"}]
INTENT = "styled"
MATERIALS = {"vase": "PETG"}
SUPPORT = {"feet": ["vase"], "margin": 20}
COLORS = {"vase": "#8f3a6b"}
result = Compound(children=list(parts.values()))
