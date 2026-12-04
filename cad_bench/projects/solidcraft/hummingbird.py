# DESIGN SPEC: HUMMINGBIRD - a hummingbird feeding at a trumpet flower, a cast sculpture, sculpted natively in
# SolidCraft (freeform: the bird's body lofted through ellipses, its wings lofted through thin NACA sections with
# dihedral and sweep, the tail a flattened limb, the beak a limb reaching into the flower - the bird's only support;
# the flower a hollow trumpet on a curving stem with two leaves (limbs, their own casting); a base; the inline design below is built once
# into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - a 90 mm bird (beak to tail) hovering nose-down at a flower ~230 mm up, held only by its beak in the flower;
#   - the bird clear of the flower but for its beak, the whole stable on its base;
#   - bronze, patinated.
# Build: the bird in its own frame (forward +X) - body loft, wings, tail, beak, eyes cut - then placed so its beak's
#   tip sits in the trumpet's closed bottom, facing down the trumpet's axis; the trumpet a hollow loft open at its
#   mouth, placed on the stem's tip; the stem and leaves limbs; the base a slab; the trumpet cut to the beak, the base
#   to the stem.
# World: Z up from the table.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

BASE = (85.0, 14.0)                            # radius, height
STEM = [(0.0, 0.0, 6.0), (6.0, 0.0, 90.0), (22.0, 0.0, 170.0), (40.0, 0.0, 212.0)]
TILT = math.radians(25.0)                      # the trumpet's axis above horizontal (toward +X)
TRUMPET = [(0.0, 3.0), (12.0, 6.0), (26.0, 15.0)]   # along its axis: z, radius (open at the mouth)
BEAK = (28.0, 62.0)                            # the beak: from, to (along the bird's forward axis)


def axis():
    return (math.cos(TILT), 0.0, math.sin(TILT))


def design(d):
    # the bird in its own frame: forward +X, up +Z
    yz = lambda x, z=0.0: {"origin": [x, 0.0, z], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.loft("bird", [(yz(x, z), ("ellipse", a, b)) for x, a, b, z in
                    ((-30.0, 3.5, 3.0, 2.0), (-14.0, 9.0, 9.5, 0.0), (2.0, 11.0, 12.0, 0.0), (16.0, 8.5, 9.5, 2.0),
                     (24.0, 8.0, 8.5, 3.0), (30.0, 4.0, 4.0, 2.0))])
    d.fuse("bird", d.limb(None, [(BEAK[0], 0.0, 2.0), ((BEAK[0] + BEAK[1]) / 2, 0.0, 0.5), (BEAK[1], 0.0, 0.0)], 1.8, 0.6, n=4))
    for sy in (-1, 1):                          # wings: thin NACA sections, swept back, raised
        xz = lambda x, y, z: {"origin": [x, y, z], "x_dir": [-1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
        d.fuse("bird", d.loft(None, [(xz(10.0, sy * 5.0, 4.0), ("airfoil", "0008", 22.0, 0.0)),
                                     (xz(6.0, sy * 30.0, 10.0), ("airfoil", "0008", 18.0, 0.0)),
                                     (xz(-6.0, sy * 56.0, 18.0), ("airfoil", "0008", 7.0, 0.0))]))
        d.cut("bird", d.sphere(None, 1.6, (22.0, sy * 7.2, 5.5)))          # the eyes
    d.fuse("bird", d.limb(None, [(-24.0, 0.0, 1.0), (-38.0, 0.0, -3.0), (-50.0, 0.0, -8.0)], 4.0, 8.0, n=3, aspect=0.25))
    # place it: its beak's tip in the trumpet's bottom, facing down the trumpet's axis
    a = axis()
    tip = [STEM[-1][i] - 2.0 * a[i] for i in range(3)]       # the trumpet's bottom: 2 mm down the stem (it ends inside)
    target = [tip[i] + 1.0 * a[i] for i in range(3)]          # 1 mm into the trumpet's closed bottom
    f = [-c for c in a]                                       # the bird looks back down the axis
    up = [-a[2], 0.0, a[0]]                                   # (square to it, upward)
    up = [-c for c in up] if up[2] < 0 else up
    origin = [target[i] - BEAK[1] * f[i] for i in range(3)]
    d.locate(["bird"], origin, f, up)
    # the flower: a trumpet on the stem's tip, the stem, two leaves (one casting with it)
    ring = lambda r: [(r * math.cos(2 * math.pi * k / 14), r * math.sin(2 * math.pi * k / 14)) for k in range(14)]
    d.hollow_loft("flower", [(z, ring(r)) for z, r in TRUMPET], 1.2, open_end="top")
    xd = [a[2], 0.0, -a[0]]
    d.locate(["flower"], tip, xd, a)
    d.limb("stem", STEM, 4.0, 2.5, n=6)
    for sy, h in ((1, 0.35), (-1, 0.55)):
        s0 = scdesign.catmull_rom(STEM, 8)[int(h * 24)]
        mid = (s0[0] + 12.0, sy * 22.0, s0[2] + 10.0)
        end = (s0[0] + 20.0, sy * 48.0, s0[2] + 22.0)
        d.fuse("stem", d.limb(None, [s0, mid], 2.0, 9.0, n=3, aspect=0.2))
        d.fuse("stem", d.limb(None, [mid, end], 9.0, 1.0, n=3, aspect=0.2))
    d.cut("flower", "stem", keep_tools=True)
    d.cut("flower", "bird", keep_tools=True)
    # the base
    d.cylinder("base", BASE[0], BASE[1], (0.0, 0.0, 0.0))
    d.edge_break("base", 3.0)
    d.cut("base", "stem", keep_tools=True)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"bird_mm": BEAK[1] + 50.0, "flower_height_mm": STEM[-1][2]}
INTENT = "styled"
MATERIALS = {"stem": "bronze, patinated", "bird": "bronze, patinated", "flower": "bronze, patinated", "base": "slate"}
PROCESS = {"bird": "cast", "flower": "cast", "stem": "cast"}
JOINS = [["bird", "flower", "its beak brazed in the trumpet"], ["flower", "stem", "brazed on"], ["stem", "base", "set in it"]]
SUPPORT = {"feet": ["base"], "margin": 10}
COLORS = {"stem": "#4a7a32", "bird": "#2f7a62", "flower": "#b8364a", "base": "#2b2b2b"}
result = Compound(children=list(parts.values()))
