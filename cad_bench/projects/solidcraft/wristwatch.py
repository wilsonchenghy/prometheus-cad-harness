# DESIGN SPEC: WRISTWATCH - a 42 mm three-hand watch, sculpted natively in SolidCraft (freeform: the case a revolved
# profile - a rounded flank, a sloping bezel, the dial's seat - with lugs shaped in profile; a dial with a chapter
# ring and twelve indices; three hands on the centre post turning together with the time; a flat sapphire crystal;
# a knurled crown cut to the case's flank; leather straps swept round the wrist; the inline design below is built
# once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - a 42 mm case, 20 mm lugs, ~12 mm thick;
#   - the hands turn through a whole hour (the hour hand a twelfth of the minute's, the seconds 60 times it)
#     touching neither each other, the indices nor the crystal;
#   - a steel case and crown, a sapphire crystal, a lacquered dial, steel indices and hands, leather straps.
# Build: the case a revolve of its half section, the four lugs profiles extruded and fused on; the crystal a disc in
#   the bezel's opening; the dial a disc in the seat with the centre post; the chapter ring and indices
#   on it; each hand a blade with a collar round the post (the post its bore); the crown cut to the flank; each strap
#   a rectangle swept along a curve, its spring bar between the lugs.
# World: Z up out of the dial, X toward 12 o'clock, Y toward 9 o'clock (the crown at 3: -Y).

import math

from build123d import *
from pcad import *
import scdesign
import scraft

CASE = [(0.0, 0.0), (18.5, 0.0), (20.5, 1.8), (21.0, 5.0), (20.6, 9.0), (19.5, 11.0), (18.0, 12.0), (16.5, 12.0),
        (16.5, 7.0), (0.0, 7.0)]               # (r, z): the case's half section
OPEN_R, SEAT_Z, TOP_Z = 16.5, 7.0, 12.0
DIAL_T = 0.6
LUG = [(17.0, 2.0), (25.0, 3.2), (27.5, 5.6), (26.5, 8.6), (17.0, 10.0)]   # (x, z) the 12 o'clock lugs' profile
LUG_W, STRAP_W = 2.5, 20.0
BAR = (24.5, 5.8)                              # the spring bar: x, z
HANDS = {"hour": (8.0, 0.3, [(0.0, -1.2), (6.0, -0.9), (9.0, 0.0), (6.0, 0.9), (0.0, 1.2)], 1.6),
         "minute": (8.6, 0.3, [(0.0, -1.0), (10.0, -0.7), (13.0, 0.0), (10.0, 0.7), (0.0, 1.0)], 1.5),
         "second": (9.2, 0.2, [(-3.5, -0.3), (14.5, -0.15), (14.5, 0.15), (-3.5, 0.3)], 1.2)}   # z, thickness, blade, collar
POST_R = 0.8
TIME = 0.0                                     # deg the minute hand has turned (MOTION)


def design(d):
    d.param("TIME", "0 deg", comment="the minute hand's turn (MOTION)")
    d.revolve("case", CASE)
    for sx in (-1, 1):                          # the lugs: 12 and 6 o'clock, each side of the strap
        for sy in (-1, 1):
            y0 = sy * (STRAP_W / 2 + LUG_W) if sy > 0 else -STRAP_W / 2
            d.fuse("case", d.profile(None, [(sx * x, z) for x, z in (LUG if sx > 0 else list(reversed(LUG)))], 0.0, LUG_W,
                                     plane={"origin": [0.0, y0, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}))
    # the crystal: a flat sapphire in the opening (domed, the solid glass lensed the dial out of sight)
    d.cylinder("crystal", OPEN_R, TOP_Z - 11.0, (0.0, 0.0, 11.0))
    # the dial and its post; the chapter ring with the indices
    d.cylinder("dial", OPEN_R, DIAL_T, (0.0, 0.0, SEAT_Z))
    d.fuse("dial", d.cylinder(None, POST_R, 2.4, (0.0, 0.0, SEAT_Z + DIAL_T)))
    d.tube("indices", 2 * OPEN_R, 2 * 13.2, 0.3, (0.0, 0.0, SEAT_Z + DIAL_T))
    for k in range(12):
        a = 2 * math.pi * k / 12
        w = 1.6 if k % 3 == 0 else 0.9
        idx = d.box(None, (2.6, w, 0.4), (14.2, 0.0, SEAT_Z + DIAL_T + 0.3 + 0.2))
        d.move([idx], axis=(0, 0, 1), origin=(0.0, 0.0, 0.0), angle=float(-math.degrees(a)))
        d.fuse("indices", idx)
    # the hands: blades with collars round the post; turned with the time (the hour 1/12, the seconds 60x)
    for n, (z, t, blade, collar) in HANDS.items():
        d.profile(n, blade, 0.0, t, z0=z)
        d.fuse(n, d.cylinder(None, collar, t, (0.0, 0.0, z)))
        d.cut(n, d.cylinder(None, POST_R, 2.0, (0.0, 0.0, z - 0.5)))
    d.move(["minute"], axis=(0, 0, 1), origin=(0.0, 0.0, 0.0), angle="-TIME")
    d.move(["hour"], axis=(0, 0, 1), origin=(0.0, 0.0, 0.0), angle="-TIME / 12")
    d.move(["second"], axis=(0, 0, 1), origin=(0.0, 0.0, 0.0), angle="-TIME * 60")
    # the crown at 3 o'clock, knurled, cut to the flank
    d.cylinder("crown", 3.2, 5.0, (0.0, -20.2, 5.6), axis=[0.0, -1.0, 0.0])
    for k in range(16):
        a = 2 * math.pi * k / 16
        d.cut("crown", d.box(None, (0.8, 4.0, 0.8), (3.2 * math.cos(a), -23.4, 5.6 + 3.2 * math.sin(a))))
    d.cut("crown", "case", keep_tools=True)
    # the straps: a rectangle swept round the wrist from each spring bar (fused in)
    sec = [(-STRAP_W / 2, -1.6), (STRAP_W / 2, -1.6), (STRAP_W / 2, 1.6), (-STRAP_W / 2, 1.6)]
    for sx, n in ((1, "strap_12"), (-1, "strap_6")):
        path = [(sx * BAR[0], 0.0, BAR[1]), (sx * 34.0, 0.0, BAR[1] - 0.6), (sx * 46.0, 0.0, BAR[1] - 3.5),
                (sx * 58.0, 0.0, BAR[1] - 10.0), (sx * 68.0, 0.0, BAR[1] - 20.0), (sx * 75.0, 0.0, BAR[1] - 33.0)]
        d.sweep(n, sec, path, smooth=True)
        d.fuse(n, d.cylinder(None, 0.9, STRAP_W, (sx * BAR[0], -STRAP_W / 2, BAR[1]), axis="Y"))


SC = scdesign.build_once(design)
parts = scraft.parts(SC, TIME=f"{float(TIME)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"case_mm": 2 * max(r for r, _ in CASE), "lug_width_mm": STRAP_W, "thickness_mm": TOP_Z}
REQUIRE = [{"output": "thickness_mm", "max": 14.0, "why": "slides under a cuff"}]
INTENT = "styled"
MOTION = [{"param": "TIME", "range": [0.0, 360.0], "steps": 4, "unit": "deg"}]
JOINTS = [{"name": "minute", "part": "minute", "axis": [[0, 0, 0], [0, 0, -1]], "range": [0, 360]}]
MATERIALS = {"case": "stainless steel", "crown": "stainless steel", "crystal": "sapphire glass",
             "dial": "brass, gloss black lacquer", "indices": "steel", "hour": "steel", "minute": "steel", "second": "steel",
             "strap_12": "leather", "strap_6": "leather"}
JOINS = [["crystal", "case", "pressed into the bezel"], ["dial", "case", "on its seat"], ["indices", "dial", "riveted"],
         ["hour", "dial", "on the post"], ["minute", "dial", "on the post"], ["second", "dial", "on the post"],
         ["crown", "case", "on its stem"], ["strap_12", "case", "spring bar"], ["strap_6", "case", "spring bar"]]
COLORS = {"case": "#c8c8c8", "crown": "#c8c8c8", "crystal": "#e8f0f4", "dial": "#121820", "indices": "#e0e0e0",
          "hour": "#e0e0e0", "minute": "#e0e0e0", "second": "#d03020", "strap_12": "#5a3520", "strap_6": "#5a3520"}
result = Compound(children=list(parts.values()))
