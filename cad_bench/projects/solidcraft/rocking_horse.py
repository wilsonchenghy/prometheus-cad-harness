# DESIGN SPEC: ROCKING_HORSE - a child's rocking horse, sculpted natively in SolidCraft (freeform: the body lofted
# through ellipses along its length, the neck a scdesign.limb rising forward, the head lofted along its gaze with ears
# and a muzzle, the legs limbs splayed down onto two rockers swept along an arc, a mane and tail as flattened limbs, a
# saddle lofted on its back; the inline design below is built once into a .sc a person opens and edits; the harness
# checks it like any program).
# Must do:
#   - a 700 mm long, 600 mm tall horse, the seat ~420 mm up, on 900 mm rockers (a 1.4 m arc);
#   - the legs set into the rockers, the rockers joined by two stretchers; resting level on the rockers' bottoms.
# Build: the body a loft of 6 ellipses; the neck, legs, ears, mane, tail limbs; the head a loft of 4 ellipses; the
#   saddle a loft of 3 outlines on the back; each rocker a rounded section swept along a planar arc; stretchers
#   cylinders; the rockers cut to the legs.
# World: Z up from the floor, X forward (the head toward +X), Y across.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

ROCK_R, ROCK_HALF = 1400.0, 450.0               # the rockers' arc radius, half length
RY = 140.0                                      # the rockers' half spacing
BODY_Z = 430.0
BODY = [(-230.0, 40.0, 50.0, 10.0), (-180.0, 95.0, 105.0, 0.0), (-80.0, 110.0, 115.0, 0.0), (40.0, 105.0, 110.0, 5.0),
        (140.0, 85.0, 100.0, 20.0), (190.0, 45.0, 60.0, 40.0)]   # x, half y, half z, centre z offset


def rocker_z(x):
    """the rockers' underside along x (an arc touching the floor at x = 0)"""
    return ROCK_R - math.sqrt(ROCK_R ** 2 - x * x)


def design(d):
    yz = lambda x, z: {"origin": [x, 0.0, z], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.loft("horse", [(yz(x, BODY_Z + dz), ("ellipse", a * 0.55, b * 0.55)) for x, a, b, dz in BODY])
    # the neck rising forward, the head along its gaze, ears, the muzzle
    neck = [(150.0, 0.0, BODY_Z + 30.0), (215.0, 0.0, BODY_Z + 120.0), (255.0, 0.0, BODY_Z + 200.0)]
    d.fuse("horse", d.limb(None, neck, 34.0, 25.0, n=5, aspect=1.3))
    hx, hz = 255.0, BODY_Z + 200.0
    g = (0.8, 0.0, -0.6)
    up = (-g[2], 0.0, g[0])
    pl = lambda s: {"origin": [hx + s * g[0], 0.0, hz + s * g[2]], "x_dir": [0.0, 1.0, 0.0], "y_dir": list(up)}
    d.fuse("horse", d.loft(None, [(pl(-20.0), ("ellipse", 34.0, 42.0)), (pl(30.0), ("ellipse", 32.0, 40.0)),
                                  (pl(90.0), ("ellipse", 24.0, 28.0)), (pl(125.0), ("ellipse", 20.0, 22.0))]))
    for sy in (-1, 1):
        base = (hx - 10.0 * g[0] + 34.0 * up[0], sy * 16.0, hz - 10.0 * g[2] + 34.0 * up[2])
        d.fuse("horse", d.limb(None, [base, (base[0] - 6.0, sy * 20.0, base[2] + 22.0), (base[0] - 10.0, sy * 22.0, base[2] + 40.0)],
                               9.0, 2.5, n=3, aspect=0.6))
        d.cut("horse", d.sphere(None, 6.0, (hx + 22.0 * g[0] + 18.0 * up[0], sy * 29.0, hz + 22.0 * g[2] + 18.0 * up[2])))
    # the mane along the neck's back, the tail
    d.fuse("horse", d.limb(None, [(140.0, 0.0, BODY_Z + 75.0), (190.0, 0.0, BODY_Z + 160.0), (235.0, 0.0, BODY_Z + 245.0)],
                           14.0, 8.0, n=4, aspect=0.35))
    d.fuse("horse", d.limb(None, [(-225.0, 0.0, BODY_Z + 20.0), (-275.0, 0.0, BODY_Z - 30.0), (-290.0, 0.0, BODY_Z - 110.0)],
                           16.0, 6.0, n=4, aspect=0.5))
    # the legs: splayed down from the body onto the rockers
    for lx, fx in ((110.0, 230.0), (-150.0, -280.0)):
        for sy in (-1, 1):
            top = (lx, sy * 35.0, BODY_Z - 20.0)
            foot = (fx, sy * RY, rocker_z(fx) + 22.0)
            mid = ((top[0] + foot[0]) / 2, sy * (35.0 + RY) / 2, (top[2] + foot[2]) / 2)
            d.fuse("horse", d.limb(None, [top, mid, foot], 26.0, 18.0, n=4, aspect=1.0))
    # the saddle on the back
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    seat = lambda a, b: [(-30.0 + a * math.cos(t), b * math.sin(t)) for t in [2 * math.pi * k / 12 for k in range(12)]]
    d.loft("saddle", [(xy(BODY_Z + 50.0), ("spline", seat(110.0, 62.0))), (xy(BODY_Z + 66.0), ("spline", seat(100.0, 58.0))),
                      (xy(BODY_Z + 72.0), ("spline", seat(80.0, 44.0)))])
    d.cut("saddle", "horse", keep_tools=True)
    # the rockers: a rounded section swept along the arc; two stretchers
    for sy in (-1, 1):
        arc = [(x, sy * RY, rocker_z(x) + 22.0) for x in [-ROCK_HALF + ROCK_HALF * k / 6 for k in range(13)]]
        r = d.sweep(None, [(-18.0, -22.0), (18.0, -22.0), (18.0, 22.0), (-18.0, 22.0)], arc, smooth=True)
        if sy < 0:
            d.rename(r, "rockers")
        else:
            d.fuse("rockers", r)
    for x in (-ROCK_HALF + 60.0, ROCK_HALF - 60.0):
        d.fuse("rockers", d.cylinder(None, 14.0, 2 * RY + 20.0, (x, -RY - 10.0, rocker_z(x) + 22.0), axis="Y"))
    d.cut("rockers", "horse", keep_tools=True)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"seat_mm": BODY_Z + 72.0, "rocker_mm": 2 * ROCK_HALF}
INTENT = "styled"
MATERIALS = {"horse": "beech, gloss paint", "saddle": "leather", "rockers": "beech"}
JOINS = [["saddle", "horse", "nailed"], ["horse", "rockers", "legs mortised in"]]
#   (no SUPPORT: a rocking horse rests on one line across its rockers, by design - it rocks)
COLORS = {"horse": "#f0ece4", "saddle": "#8a2a1e", "rockers": "#a8784a"}
result = Compound(children=list(parts.values()))
