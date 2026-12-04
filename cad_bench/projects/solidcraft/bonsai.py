# DESIGN SPEC: BONSAI - a sculpted bonsai (an informal-upright pine) in a glazed pot, sculpted natively in SolidCraft
# (freeform: the trunk lofted through tapering ellipses on planes square to an S-curved spine, the branches lofted
# the same way out of it, the foliage pads clouds of flattened ellipsoids at the branch tips; the pot a hollow loft
# of rounded rectangles on feet, the soil inside; the inline design below is built once into a .sc a person opens and
# edits; the harness checks it like any program).
# Must do:
#   - ~300 mm tall in a 240 x 170 mm pot, the trunk leaning and returning (an S), the foliage in 5 pads;
#   - every pad carried by its branch, the tree set in the soil, the soil in the pot; standing level, stable;
# Build: each limb a scdesign.limb (ellipses square to a smooth curve, tapering); the trunk and
#   branches fused into one tree; each pad 3 ellipsoids (lofts of 3 ellipses) fused, cut to the branch it sits on;
#   the pot a hollow_loft of rounded rectangles open on top, four feet; the soil a slab in it the tree is cut into.
# World: Z up from the table, X across the pot's length.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

POT = (240.0, 170.0, 70.0, 7.0)                # length, width, height, wall
FEET_H = 8.0
SOIL_Z = FEET_H + POT[2] - 12.0                # the soil's top
TRUNK = [(0.0, 0.0, SOIL_Z - 20.0), (8.0, 0.0, SOIL_Z + 40.0), (40.0, 6.0, SOIL_Z + 100.0), (20.0, 4.0, SOIL_Z + 170.0),
         (-15.0, 0.0, SOIL_Z + 220.0), (-5.0, -2.0, SOIL_Z + 260.0)]
TRUNK_R = [26.0, 18.0, 14.0, 11.0, 8.0, 5.0]
BRANCHES = [  # (start on the trunk spine index fraction, end point, start r, end r)
    (0.42, (125.0, 30.0, SOIL_Z + 120.0), 9.0, 4.0),
    (0.55, (-95.0, -20.0, SOIL_Z + 165.0), 8.0, 3.5),
    (0.68, (85.0, -35.0, SOIL_Z + 205.0), 7.0, 3.0),
    (0.8, (-80.0, 40.0, SOIL_Z + 235.0), 6.0, 3.0)]
PADS = [((140.0, 32.0, SOIL_Z + 128.0), 55.0, 14.0), ((-108.0, -22.0, SOIL_Z + 172.0), 50.0, 13.0),
        ((98.0, -38.0, SOIL_Z + 212.0), 46.0, 12.0), ((-92.0, 44.0, SOIL_Z + 242.0), 42.0, 12.0),
        ((-5.0, -2.0, SOIL_Z + 268.0), 48.0, 15.0)]   # (centre, radius, half thickness): the apex pad on the trunk


def design(d):
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    L, W, H, T = POT
    rr = lambda l, w: [(l / 2 * math.copysign(abs(math.cos(a)) ** 0.45, math.cos(a)),
                        w / 2 * math.copysign(abs(math.sin(a)) ** 0.45, math.sin(a))) for a in
                       [2 * math.pi * k / 24 for k in range(24)]]
    # the pot: a hollow loft of rounded rectangles flaring out, on four feet
    d.hollow_loft("pot", [(FEET_H, rr(L - 16.0, W - 16.0)), (FEET_H + H * 0.5, rr(L - 4.0, W - 4.0)), (FEET_H + H, rr(L, W))],
                  T, open_end="top")
    for sx in (-1, 1):
        for sy in (-1, 1):
            d.fuse("pot", d.box(None, (26.0, 18.0, FEET_H + 1.0), (sx * (L / 2 - 30.0), sy * (W / 2 - 25.0), (FEET_H + 1.0) / 2)))
    # the soil: the pot's inside filled to SOIL_Z (trimmed to its walls)
    d.loft("soil", [(xy(FEET_H + T), ("spline", rr(L - 16.0 - 2 * T, W - 16.0 - 2 * T))),
                    (xy(SOIL_Z), ("spline", rr(L - 4.0 - 2 * T, W - 4.0 - 2 * T)))])
    d.cut("soil", "pot", keep_tools=True)
    # the tree: the trunk and its branches
    d.limb("tree", TRUNK, TRUNK_R[0], TRUNK_R[-1], n=8, aspect=0.88)
    path = scdesign.catmull_rom(TRUNK, 8)
    for f, end, r0, r1 in BRANCHES:
        s = path[int(f * (len(path) - 1))]
        mid = tuple(s[j] + 0.5 * (end[j] - s[j]) + (6.0 if j == 2 else 0.0) for j in range(3))
        d.fuse("tree", d.limb(None, [s, mid, end], r0, r1, n=4, aspect=0.88))
    d.cut("soil", "tree", keep_tools=True)
    # the foliage pads: three flattened ellipsoids each, cut to the tree
    for k, ((cx, cy, cz), R, h) in enumerate(PADS):
        n = f"pad_{k + 1}"
        blobs = []
        for j, (dx, dy, dz, s) in enumerate(((0.0, 0.0, 0.0, 1.0), (R * 0.45, R * 0.2, -h * 0.3, 0.7),
                                             (-R * 0.4, -R * 0.25, h * 0.2, 0.65))):
            at = lambda z: {"origin": [cx + dx, cy + dy, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
            blobs.append(d.loft(None, [(at(cz + dz - h * s), ("ellipse", R * s * 0.45, R * s * 0.36)),
                                       (at(cz + dz), ("ellipse", R * s, R * s * 0.78)),
                                       (at(cz + dz + h * s), ("ellipse", R * s * 0.5, R * s * 0.4))]))
        d.rename(blobs[0], n)
        d.fuse(n, *blobs[1:])
        d.cut(n, "tree", keep_tools=True)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"height_mm": round(PADS[-1][0][2] + PADS[-1][2], 1), "pot_mm": POT[0], "pads": len(PADS)}
INTENT = "styled"
MATERIALS = {"pot": "stoneware, glaze", "soil": "soil", "tree": "wood (juniper)", **{f"pad_{k + 1}": "foliage"
                                                                                       for k in range(len(PADS))}}
JOINS = [["soil", "pot", "in it"], ["tree", "soil", "rooted"], *[[f"pad_{k + 1}", "tree", "grows on it"]
                                                                  for k in range(len(PADS))]]
SUPPORT = {"feet": ["pot"], "margin": 10}
MASSES = {**{f"pad_{k + 1}": 40.0 for k in range(len(PADS))}}   # g: foliage is mostly air
COLORS = {"pot": "#2f4a6a", "soil": "#4a3a2a", "tree": "#6a4a32", **{f"pad_{k + 1}": "#3f6e2e" for k in range(len(PADS))}}
result = Compound(children=list(parts.values()))
