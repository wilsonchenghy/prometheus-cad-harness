# DESIGN SPEC: ACOUSTIC_GUITAR - a dreadnought-style acoustic guitar, sculpted natively in SolidCraft (freeform: the
# body its figure-eight outline (a closed spline) through its depth, hollowed to 3 mm, the sound hole and a rosette
# ring; the bridge and saddle; the neck lofted through D-sections from heel to nut, a fretted fingerboard, a headstock
# angled back with six tuners; six strings from the bridge over the saddle and nut; the inline design below is built
# once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - a 500 mm body (lower bout ~390 mm, waist ~270, upper bout ~290), 100 mm deep; a 645 mm scale;
#   - the strings clear of the frets, resting on the saddle and nut; lying on its back, stable.
# Build: the body the outline lofted through its depth and hollowed by the outline 3 mm in; the sound hole a
#   cylinder cut; the rosette a ring on the top; the bridge a block with the saddle; the neck a loft of 3 ellipses;
#   the fingerboard a box with 20 frets; the headstock a plate turned back 14 deg with tuner posts; strings pipe3d
#   cut into the saddle and nut.
# World: X along the guitar (the headstock toward +X), Y across, Z up from the back (lying on it).

import math

from build123d import *
from pcad import *
import scdesign
import scraft

BODY_L, DEPTH, WALL = 500.0, 100.0, 3.0
HALF = [(0.0, 0.0), (10.0, 110.0), (60.0, 180.0), (130.0, 195.0), (200.0, 160.0), (260.0, 135.0), (320.0, 140.0),
        (390.0, 145.0), (450.0, 115.0), (490.0, 60.0), (BODY_L, 0.0)]
SCALE = 645.0
SADDLE_X = 120.0                              # the saddle (from the body's tail)
NUT_X = SADDLE_X + SCALE
NECK_W = (28.0, 22.0)                         # the fingerboard's half width at the body and the nut
STRING_Y = [-17.0, -10.2, -3.4, 3.4, 10.2, 17.0]


def outline(inset=0.0):
    pts = [(x, -y) for x, y in HALF[1:-1]] + [(BODY_L, 0.0)] + [(x, y) for x, y in reversed(HALF[1:-1])] + [(0.0, 0.0)]
    return scdesign.offset_outline(pts, inset) if inset else pts


def design(d):
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("body", [(xy(0.0), ("spline", outline())), (xy(DEPTH), ("spline", outline()))])
    d.copy("body", "_solid")                     # (the body's outside, to fit the neck's heel to)
    d.cut("body", d.loft(None, [(xy(WALL), ("spline", outline(WALL))), (xy(DEPTH - WALL), ("spline", outline(WALL)))]))
    d.cut("body", d.cylinder(None, 50.0, 10.0, (330.0, 0.0, DEPTH - 5.0)))                      # the sound hole
    d.tube("rosette", 2 * 62.0, 2 * 54.0, 1.0, (330.0, 0.0, DEPTH))
    # the bridge and saddle
    d.box_corner("bridge", (30.0, 150.0, 8.0), (SADDLE_X - 18.0, -75.0, DEPTH))
    d.fuse("bridge", d.box(None, (3.0, 76.0, 5.0), (SADDLE_X, 0.0, DEPTH + 8.0 + 2.5 - 0.5)))
    # the neck: from the heel (on the body's end) to the nut; the fingerboard on it and over the top
    yz = lambda x, z: {"origin": [x, 0.0, z], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.loft("neck", [(yz(BODY_L - 30.0, DEPTH - 30.0), ("ellipse", 30.0, 30.0)), (yz(BODY_L + 60.0, DEPTH - 14.0), ("ellipse", 27.0, 18.0)),
                    (yz(NUT_X, DEPTH - 12.0), ("ellipse", 23.0, 15.0))])
    d.cut("neck", "_solid", keep_tools=True)     # (cut to the hollow body, a piece of the heel stayed inside it)
    fb0 = BODY_L - 100.0
    d.loft("fingerboard", [(yz(fb0, DEPTH + 3.0), [(-NECK_W[0] - 1.0, -3.0), (NECK_W[0] + 1.0, -3.0), (NECK_W[0] + 1.0, 3.0), (-NECK_W[0] - 1.0, 3.0)]),
                           (yz(NUT_X, DEPTH + 3.0), [(-NECK_W[1], -3.0), (NECK_W[1], -3.0), (NECK_W[1], 3.0), (-NECK_W[1], 3.0)])])
    d.cut("neck", "fingerboard", keep_tools=True)
    for k in range(1, 21):
        fx = NUT_X - SCALE * (1 - 2 ** (-k / 12))
        if fx > fb0 + 3.0:
            w = NECK_W[1] + (NECK_W[0] - NECK_W[1]) * (NUT_X - fx) / (NUT_X - fb0)
            d.fuse("fingerboard", d.box(None, (2.2, 2 * w, 1.2), (fx, 0.0, DEPTH + 6.0 + 0.5)))
    d.fuse("fingerboard", d.box(None, (5.0, 2 * NECK_W[1], 4.0), (NUT_X - 2.5, 0.0, DEPTH + 6.0 + 1.5)))   # the nut
    # the headstock turned back, the tuners
    hs = d.box_corner("headstock", (190.0, 80.0, 14.0), (NUT_X, -40.0, DEPTH - 9.0))
    d.move([hs], axis=(0, 1, 0), origin=(NUT_X, 0.0, DEPTH + 5.0), angle=14.0)
    d.cut("headstock", "neck", keep_tools=True)
    d.cut("headstock", "fingerboard", keep_tools=True)
    a = math.radians(14.0)
    for k in range(3):
        for sy in (-1, 1):
            along = 55.0 + 45.0 * k
            px, pz = NUT_X + along * math.cos(a), DEPTH + 5.0 - along * math.sin(a)
            t = f"tuner_{'l' if sy > 0 else 'r'}{k + 1}"
            d.cylinder(t, 4.0, 13.0, (px - 1.0 * math.sin(a), sy * 25.0, pz - 1.0 * math.cos(a)), axis=[math.sin(a), 0.0, math.cos(a)])
            d.fuse(t, d.cylinder(None, 6.0, 3.0, (px + 9.0 * math.sin(a), sy * 25.0, pz + 9.0 * math.cos(a)),
                                 axis=[math.sin(a), 0.0, math.cos(a)]))   # (a post on the face, its cap)
            d.cut(t, "headstock", keep_tools=True)
    # the strings: from the bridge over the saddle and the nut, to the tuner posts (cut into what they rest on)
    zs = DEPTH + 8.0 + 5.0 - 0.5 + 0.45 - 0.3          # 0.3 mm into the saddle's top
    zn = DEPTH + 6.0 + 3.5 + 0.45 - 0.3                 # and into the nut's
    for k, y in enumerate(STRING_Y):
        n = f"string_{k + 1}"
        ny = y * NECK_W[1] / 20.0
        d.pipe3d(n, [(SADDLE_X - 10.0, y, DEPTH + 6.0), (SADDLE_X, y, zs), ((SADDLE_X + NUT_X) / 2, (y + ny) / 2, (zs + zn) / 2),
                     (NUT_X - 2.5, ny, zn), (NUT_X + 8.0, ny * 1.1, zn - 2.5)], 0.9)
        for t in ("bridge", "fingerboard", "headstock"):
            d.cut(t, n, keep_tools=True)
    d.remove("_solid")


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"scale_mm": SCALE, "body_mm": BODY_L, "lower_bout_mm": 2 * 195.0}
REQUIRE = [{"output": "scale_mm", "min": 640.0, "max": 650.0, "why": "a standard 25.4 inch scale"}]
INTENT = "styled"
MATERIALS = {"body": "spruce and rosewood, gloss lacquer", "rosette": "abalone", "bridge": "rosewood",
             "neck": "mahogany, gloss lacquer", "fingerboard": "ebony", "headstock": "mahogany, gloss lacquer",
             **{f"tuner_{s}{k}": "nickel, plated" for s in "lr" for k in (1, 2, 3)}, **{f"string_{k + 1}": "bronze" for k in range(6)}}
JOINS = [["rosette", "body", "inlaid"], ["bridge", "body", "glued"], ["neck", "body", "dovetail"], ["fingerboard", "neck", "glued"],
         ["headstock", "neck", "scarf joint"], *[[f"tuner_{s}{k}", "headstock", "screwed"] for s in "lr" for k in (1, 2, 3)],
         *[[f"string_{k + 1}", t, "rests on / held by"] for k in range(6) for t in ("bridge", "fingerboard", "headstock")]]
SUPPORT = {"feet": ["body"], "margin": 10}
COLORS = {"body": "#c88a48", "rosette": "#2a2a2a", "bridge": "#3a2418", "neck": "#7a3e1e", "fingerboard": "#1a1410",
          "headstock": "#7a3e1e", **{f"tuner_{s}{k}": "#c8c8c8" for s in "lr" for k in (1, 2, 3)},
          **{f"string_{k + 1}": "#c8a868" for k in range(6)}}
result = Compound(children=list(parts.values()))
