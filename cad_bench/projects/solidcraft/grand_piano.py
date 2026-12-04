# DESIGN SPEC: GRAND_PIANO - a 1.6 m grand piano, sculpted natively in SolidCraft (freeform: the case's outline a
# closed spline - the straight bass side, the tail, the bent treble side's S-curve - made a rim with a bottom; the gold
# plate inside it; the lid the outline again, hinged along the bass side and opening up to 45 deg; the keyboard on its
# bed between the cheeks; three legs lofted through tapering sections with casters; the pedal lyre; the inline
# design below is built once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - 1600 mm long, 1480 mm wide, the rim's top 950 mm up, the keys ~720 mm up;
#   - the lid opens 0..45 deg on its hinge line touching nothing; the piano stands on its three legs;
#   - a lacquered case, a cast-iron plate (gold), 52 white and 36 black keys.
# Build: the rim the outline lofted through its height, the inside (the outline 25 mm in) cut down to a 50 mm bottom;
#   the cheeks and the key bed blocks in front; the plate the outline 45 mm in, 40 mm thick, with openings; the lid
#   the outline 18 mm thick turning about the bass side's top edge; the white keys one block grooved into 52, the
#   black keys 36 blocks on a rail; legs lofted squares, casters cylinders; the lyre two posts and a pedal box.
# World: X from the keyboard (x = 0 at the keys' back) to the tail, Y from the bass side, Z up from the floor.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

OUTLINE = ([(0.0, 0.0)] + [(x, 0.0) for x in (150.0, 400.0, 650.0, 900.0, 1150.0, 1350.0)] +
           [(1480.0, 4.0), (1570.0, 45.0), (1600.0, 135.0), (1585.0, 270.0), (1500.0, 420.0), (1300.0, 560.0),
            (1060.0, 700.0), (860.0, 860.0), (700.0, 1050.0), (540.0, 1250.0), (380.0, 1410.0), (240.0, 1474.0),
            (120.0, 1480.0)] + [(0.0, 1480.0)] + [(0.0, y) for y in (1330.0, 1110.0, 890.0, 670.0, 450.0, 230.0, 80.0)])
#   (points every ~250 mm along the straight sides: fewer and the spline bowed 30 - 70 mm off them)
Z0, RIM_TOP, BOTTOM_T = 650.0, 950.0, 50.0
LID_T = 18.0
KEYS = (-156.0, -6.0, 700.0, 722.0)            # white keys: x from, to; z bottom, top
KEY_Y = (130.0, 1350.0)                        # the keyboard's span
LID = 0.0                                      # deg (MOTION)
HINGE_Y = -17.4                                # the lid's hinge line: just outside the outline's spline (it bows
#   17 mm past y = 0 at the corner; hinged at y = 0, that part of the lid swung down into the rim)
LEGS = [(-60.0, 60.0), (-60.0, 1420.0), (1300.0, 260.0)]


def design(d):
    d.param("LID", "0 deg", comment="the lid opened (MOTION)")
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    prism = lambda pts, z0, z1: d.loft(None, [(xy(z0), ("spline", pts)), (xy(z1), ("spline", pts))])
    # the rim with its bottom; the cheeks and the key bed in front
    d.rename(prism(OUTLINE, Z0, RIM_TOP), "case")
    d.cut("case", prism(scdesign.offset_outline(OUTLINE, 25.0), Z0 + BOTTOM_T, RIM_TOP + 1.0))
    for y0 in (0.0, KEY_Y[1] + 10.0):
        d.fuse("case", d.box_corner(None, (172.0, KEY_Y[0] - 10.0 if y0 == 0.0 else 1480.0 - y0, 110.0), (-170.0, y0, Z0)))
    d.fuse("case", d.box_corner(None, (172.0, KEY_Y[1] - KEY_Y[0] + 20.0, KEYS[2] - Z0), (-170.0, KEY_Y[0] - 10.0, Z0)))
    # the plate: gold, on the bottom, with openings
    d.rename(prism(scdesign.offset_outline(OUTLINE, 45.0), Z0 + BOTTOM_T, Z0 + BOTTOM_T + 40.0), "plate")
    for cx, cy, a, b in ((450.0, 380.0, 220.0, 140.0), (900.0, 330.0, 200.0, 120.0), (330.0, 900.0, 160.0, 220.0),
                         (1250.0, 250.0, 140.0, 90.0)):
        at = lambda z: {"origin": [cx, cy, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
        d.cut("plate", d.loft(None, [(at(Z0 + BOTTOM_T - 1.0), ("ellipse", a, b)), (at(Z0 + BOTTOM_T + 41.0), ("ellipse", a, b))]))
    # the strings: 40 over the plate from a front bar to a hitch rail swept along the bent side (one part)
    zt = Z0 + BOTTOM_T + 40.0
    ys = [80.0 + (1300.0 / 39) * k for k in range(40)]
    far = [(far_x(y), y, zt + 6.0) for y in ys]
    d.box_corner("strings", (20.0, 1330.0, 12.0), (60.0, 65.0, zt))
    d.fuse("strings", d.pipe3d(None, far[::3], 12.0))                # (every third end: 0, 3 .. 39)
    for y, (fx, _, _) in zip(ys, far):
        d.fuse("strings", d.cylinder(None, 0.8, fx - 70.0, (70.0, y, zt + 1.0), axis="X"))
    # the lid: the outline on the rim, hinged along the bass side's edge
    d.rename(prism(OUTLINE, RIM_TOP, RIM_TOP + LID_T), "lid")
    d.move(["lid"], axis=(1, 0, 0), origin=(0.0, HINGE_Y, RIM_TOP), angle="LID")
    # the keys: the white ones one block grooved, the black ones on a rail at their back
    n_white = 52
    pitch = (KEY_Y[1] - KEY_Y[0]) / n_white
    d.box_corner("white_keys", (KEYS[1] - KEYS[0], KEY_Y[1] - KEY_Y[0], KEYS[3] - KEYS[2]), (KEYS[0], KEY_Y[0], KEYS[2]))
    for k in range(1, n_white):
        d.cut("white_keys", d.box_corner(None, (KEYS[1] - KEYS[0] + 2.0, 1.0, 4.0),
                                         (KEYS[0] - 1.0, KEY_Y[0] + k * pitch - 0.5, KEYS[3] - 3.0)))
    d.box_corner("black_keys", (8.0, KEY_Y[1] - KEY_Y[0], 12.0), (KEYS[1] - 8.0, KEY_Y[0], KEYS[3]))   # (the rail)
    pattern = [1, 1, 0, 1, 1, 1, 0]                       # black keys after white keys A# C# D# - F# G# A#: from A0
    for k in range(n_white - 1):
        if pattern[k % 7]:
            y = KEY_Y[0] + (k + 1) * pitch
            d.fuse("black_keys", d.box_corner(None, (95.0, 13.0, 12.0), (KEYS[1] - 95.0, y - 6.5, KEYS[3])))
    # the legs, the casters, the lyre
    for k, (x, y) in enumerate(LEGS):
        n = f"leg_{k + 1}"
        d.loft(n, [({"origin": [x, y, Z0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}, ("spline", super_sq(48.0))),
                   ({"origin": [x, y, 300.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}, ("spline", super_sq(38.0))),
                   ({"origin": [x, y, 70.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}, ("spline", super_sq(32.0)))])
        d.fuse(n, d.cylinder(None, 30.0, 70.0, (x, y, 0.0)))
    for sy in (-1, 1):
        d.fuse("case", d.box_corner(None, (24.0, 24.0, Z0 - 120.0), (330.0, 740.0 + sy * 70.0 - 12.0, 120.0)))   # lyre posts
    d.fuse("case", d.box_corner(None, (120.0, 260.0, 70.0), (290.0, 610.0, 60.0)))                            # pedal box
    for k in range(3):
        d.box_corner(f"pedal_{k + 1}", (70.0, 22.0, 8.0), (220.0 + 0.0, 680.0 + 50.0 * k, 80.0))


def far_x(y):
    """where a string at y ends: 100 mm inside the outline's bent side / tail"""
    curved = [p for p in OUTLINE if p[0] > 200.0 and p[1] > 30.0] + [(240.0, 1474.0)]
    curved.sort(key=lambda p: p[1])
    for (x0, y0), (x1, y1) in zip(curved, curved[1:]):
        if y0 <= y <= y1:
            return x0 + (x1 - x0) * (y - y0) / (y1 - y0) - 100.0
    return curved[-1][0] - 100.0


def super_sq(h, n=12, p=6.0):
    out = []
    for k in range(n):
        t = 2 * math.pi * k / n
        c, s = math.cos(t), math.sin(t)
        out.append((h * math.copysign(abs(c) ** (2 / p), c), h * math.copysign(abs(s) ** (2 / p), s)))
    return out


SC = scdesign.build_once(design)
parts = scraft.parts(SC, LID=f"{float(LID)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"length_mm": 1600.0, "width_mm": 1480.0, "keys": 88}
INTENT = "styled"
MOTION = [{"param": "LID", "range": [0.0, 45.0], "steps": 3, "unit": "deg"}]
JOINTS = [{"name": "lid", "part": "lid", "axis": [[0, HINGE_Y, RIM_TOP], [1, 0, 0]], "range": [0, 45]}]
MATERIALS = {"strings": "steel", "case": "lacquered wood, gloss black", "lid": "lacquered wood, gloss black", "plate": "cast iron, gold",
             "white_keys": "acrylic, gloss white", "black_keys": "ebony", **{f"leg_{k + 1}": "lacquered wood, gloss black"
                                                                             for k in range(3)},
             **{f"pedal_{k + 1}": "brass" for k in range(3)}}
JOINS = [["strings", "plate", "strung over it"], ["plate", "case", "bolted to the bottom"], ["lid", "case", "piano hinge"], ["white_keys", "case", "on the key bed"],
         ["black_keys", "white_keys", "on the key frame"], *[[f"leg_{k + 1}", "case", "bolted"] for k in range(3)],
         *[[f"pedal_{k + 1}", "case", "in the lyre"] for k in range(3)]]
SUPPORT = {"feet": [f"leg_{k + 1}" for k in range(3)], "margin": 20}
COLORS = {"strings": "#d0d0d0", "case": "#0c0c0e", "lid": "#0c0c0e", "plate": "#c8a040", "white_keys": "#f4f2ea", "black_keys": "#141414",
          **{f"leg_{k + 1}": "#0c0c0e" for k in range(3)}, **{f"pedal_{k + 1}": "#c8a040" for k in range(3)}}
result = Compound(children=list(parts.values()))
