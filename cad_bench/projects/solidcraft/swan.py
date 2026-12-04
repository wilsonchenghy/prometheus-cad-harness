# DESIGN SPEC: SWAN - a swan gliding with its wings raised, a sculpture on tinted resin water, sculpted natively in
# SolidCraft (freeform: the body lofted through ellipses along its length, cut at the waterline; the neck a
# scdesign.limb along an S-curve; the head lofted along its gaze with a beak limb and eyes; the wings flattened limbs
# arching up over the back; the tail an upturned limb; the inline design below is built once into a .sc a person opens
# and edits; the harness checks it like any program).
# Must do:
#   - a 240 mm swan, its head ~190 mm over the water, its wings arched over its back;
#   - floating on (touching) the water, stable; one casting in white resin on a tinted base.
# Build: the body a loft of 7 ellipses along X (the waterline 40 % up it); the neck a limb 15 -> 8 mm through an S;
#   the head a loft of 3 ellipses along its gaze, the beak a limb, eyes cut; each wing a flattened limb (broad at the
#   root, tapering to the tip) arching up and back from the shoulder; the tail a short limb; everything below the water cut.
# World: Z up, the water's top at z = 12, X along the swan (the head toward +X).

import math

from build123d import *
from pcad import *
import scdesign
import scraft

WATER_Z = 12.0
BODY = [(-110.0, 10.0, 8.0, 18.0), (-85.0, 34.0, 26.0, 14.0), (-45.0, 50.0, 36.0, 10.0), (0.0, 54.0, 40.0, 8.0),
        (40.0, 46.0, 36.0, 10.0), (70.0, 30.0, 26.0, 14.0), (88.0, 12.0, 12.0, 20.0)]   # x, half y, half z, centre z
NECK = [(70.0, 0.0, 24.0), (95.0, 0.0, 60.0), (88.0, 0.0, 110.0), (80.0, 0.0, 150.0), (95.0, 0.0, 185.0), (115.0, 0.0, 192.0)]


def design(d):
    yz = lambda x, z: {"origin": [x, 0.0, z], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.loft("swan", [(yz(x, WATER_Z + cz), ("ellipse", a, b)) for x, a, b, cz in BODY])
    d.fuse("swan", d.limb(None, [(x, y, z + WATER_Z) for x, y, z in NECK], 15.0, 8.0, n=8, aspect=0.95))
    # the head: along its gaze from the neck's end, the beak, the eyes
    hx, hy, hz = NECK[-1][0], 0.0, NECK[-1][2] + WATER_Z
    g = (0.92, 0.0, -0.39)
    up = (-g[2], 0.0, g[0])
    pl = lambda s: {"origin": [hx + s * g[0], 0.0, hz + s * g[2]], "x_dir": [0.0, 1.0, 0.0], "y_dir": list(up)}
    d.fuse("swan", d.loft(None, [(pl(-10.0), ("ellipse", 8.0, 9.0)), (pl(6.0), ("ellipse", 10.0, 11.0)), (pl(18.0), ("ellipse", 6.5, 7.0))]))
    d.fuse("swan", d.limb(None, [(hx + 14.0 * g[0], 0.0, hz + 14.0 * g[2]), (hx + 32.0 * g[0], 0.0, hz + 32.0 * g[2] - 1.0),
                                  (hx + 44.0 * g[0], 0.0, hz + 44.0 * g[2] - 2.0)], 5.0, 1.5, n=3, aspect=0.8))
    for sy in (-1, 1):
        d.cut("swan", d.sphere(None, 1.8, (hx + 6.0 * g[0] + 3.0 * up[0], sy * 9.5, hz + 6.0 * g[2] + 3.0 * up[2])))
    # the wings: arching up and back from the shoulders, flattened
    for sy in (-1, 1):
        root = (10.0, sy * 30.0, WATER_Z + 38.0)
        mid = (-25.0, sy * 52.0, WATER_Z + 85.0)
        tip = (-80.0, sy * 40.0, WATER_Z + 110.0)
        d.fuse("swan", d.limb(None, [root, ((root[0] + mid[0]) / 2, sy * 46.0, (root[2] + mid[2]) / 2 + 6.0), mid,
                                     (-55.0, sy * 50.0, WATER_Z + 104.0), tip], 20.0, 4.0, n=7, aspect=0.25))   # (one limb:
        #   two joined showed a step where their flattened sections turned)
    d.fuse("swan", d.limb(None, [(-100.0, 0.0, WATER_Z + 22.0), (-118.0, 0.0, WATER_Z + 32.0), (-128.0, 0.0, WATER_Z + 44.0)],
                          9.0, 3.0, n=3, aspect=0.4))
    # the waterline; the water
    d.cut("swan", d.box_corner(None, (600.0, 400.0, 200.0), (-300.0, -200.0, WATER_Z - 200.0)))
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("water", [(xy(0.0), ("ellipse", 190.0, 120.0)), (xy(WATER_Z), ("ellipse", 190.0, 120.0))])


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"length_mm": round(BODY[-1][0] - BODY[0][0] + 50.0, 1), "head_height_mm": NECK[-1][2]}
INTENT = "styled"
MATERIALS = {"swan": "resin, white gloss", "water": "resin, tinted gloss"}
JOINS = [["swan", "water", "set into it"]]
SUPPORT = {"feet": ["water"], "margin": 10}
COLORS = {"swan": "#f6f6f2", "water": "#2a5a7a"}
result = Compound(children=list(parts.values()))
