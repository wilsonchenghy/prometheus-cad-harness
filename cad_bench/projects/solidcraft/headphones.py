# DESIGN SPEC: HEADPHONES - over-ear headphones, sculpted natively in SolidCraft (freeform: the headband an elliptic
# section swept along an arc, the ear cups lofted through ellipse sections domed outward, the cushions puffy rings,
# the yokes swept round the cups on pivot pins; each cup tilts on its pins and slides down on a rod in the
# headband's sleeve; the inline design below is built once into a .sc a person opens and edits; the harness checks
# it like any program).
# Must do:
#   - fit a head ~150 mm wide: the cushions' faces ~145 mm apart, the band ~200 mm over the cups' centres;
#   - each cup tilts +-12 deg on its yoke's pins and slides 0..20 mm down to fit taller heads, touching nothing;
#   - a PA12 band and yokes on steel rods, ABS cups, foam cushions.
# Build: the band an ellipse swept along a half-ellipse arc in YZ (its ends vertical), sleeves at its ends with the
#   rods' bores; per side: the cup a loft of 4 ellipse sections along Y, a pin bore each side; the cushion a loft of
#   3 ellipses less an elliptic hole; the yoke a tube swept round the cup's top in XZ with pins inward into the cup's
#   bores and a rod up into the sleeve.
# World: Z up, Y across the head (the right cup at +Y), X forward; the cups' centres at z = 0.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

CUP_Y = 95.0                                   # the yokes' plane / the pivot axis's y
CUSHION = (72.0, 84.0)                         # the cushion's inner and outer faces (|y|)
CUP = [(84.0, 38.0, 48.0), (92.0, 39.0, 49.0), (100.0, 35.0, 44.0), (106.0, 24.0, 31.0)]   # |y|, half x, half z
YOKE = (46.0, 56.0, 4.0)                       # the yoke's arc: half x, half z, tube radius
BAND = (95.0, 115.0, 85.0)                     # the band's arc: half y, rise, its ends' z
SLEEVE_TOP = BAND[2] + 12.0
ROD_R, PIN_R = 2.5, 2.5
TILT = 0.0                                     # deg (MOTION)
SLIDE = 0.0                                    # mm (MOTION)


def design(d):
    d.param("TILT", "0 deg", comment="the cups tilted on their pins (MOTION)")
    d.param("SLIDE", "0 mm", comment="the cups slid down (MOTION)")
    # the band: an ellipse swept along a half-ellipse arc, its ends vertical; a sleeve at each end with the rod's bore
    arc = [(0.0, BAND[0] * math.cos(math.pi * k / 14), BAND[2] + BAND[1] * math.sin(math.pi * k / 14)) for k in range(15)]
    d.sweep("band", ("ellipse", 15.0, 4.5), arc, smooth=True)       # (15 across X, 4.5 thick)
    for sg in (-1, 1):
        d.fuse("band", d.rounded_rect(None, 22.0, 14.0, 5.0, SLEEVE_TOP - (BAND[2] - 14.0), center=(0.0, sg * CUP_Y),
                                      z0=BAND[2] - 14.0))
        d.cut("band", d.cylinder(None, ROD_R, SLEEVE_TOP - 3.0 - (BAND[2] - 20.0), (0.0, sg * CUP_Y, BAND[2] - 20.0)))
    # the pad under the band's top: an ellipse swept along the arc 7.5 mm in (1 mm into the band), cut to it
    pad = [(0.0, (BAND[0] - 7.5) * math.cos(math.radians(a)), BAND[2] + (BAND[1] - 7.5) * math.sin(math.radians(a)))
           for a in range(40, 141, 10)]
    d.sweep("pad", ("ellipse", 12.0, 4.0), pad, smooth=True)
    d.cut("pad", "band", keep_tools=True)
    for sg, s in ((1, "r"), (-1, "l")):
        xz = lambda y: {"origin": [0.0, y, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
        # the cup: domed outward; pin bores each side on the pivot axis
        d.loft(f"cup_{s}", [(xz(sg * y), ("ellipse", a, b)) for y, a, b in CUP])
        for sx in (-1, 1):
            d.cut(f"cup_{s}", d.cylinder(None, PIN_R, 12.0, (30.0 if sx > 0 else -42.0, sg * CUP_Y, 0.0), axis="X"))
        # the cushion: a puffy ring on the cup's face
        d.loft(f"cushion_{s}", [(xz(sg * y), ("ellipse", a, b)) for y, a, b in
                                ((CUSHION[1], 38.0, 48.0), (CUSHION[0] + 5.0, 40.0, 50.0), (CUSHION[0], 33.0, 43.0))])
        d.cut(f"cushion_{s}", d.loft(None, [(xz(sg * (CUSHION[0] - 2.0)), ("ellipse", 22.0, 32.0)),
                                            (xz(sg * (CUSHION[1] + 2.0)), ("ellipse", 22.0, 32.0))]))
        # the yoke: a tube round the cup's top in XZ, pins inward into the bores, the rod up into the sleeve
        ya = [(YOKE[0] * math.cos(math.pi * k / 12), sg * CUP_Y, YOKE[1] * math.sin(math.pi * k / 12)) for k in range(13)]
        d.pipe3d(f"yoke_{s}", ya, 2 * YOKE[2])
        for sx in (-1, 1):
            d.fuse(f"yoke_{s}", d.cylinder(None, PIN_R, YOKE[0] - 30.0 + 1.0, (31.0 if sx > 0 else -(YOKE[0] + 2.0),
                                                                              sg * CUP_Y, 0.0), axis="X"))
        d.fuse(f"yoke_{s}", d.cylinder(None, ROD_R, SLEEVE_TOP - 3.0 - YOKE[1], (0.0, sg * CUP_Y, YOKE[1])))
        # the motion: the cup and cushion tilt on the pins; the yoke with them slides down
        d.move([f"cup_{s}", f"cushion_{s}"], axis=(1, 0, 0), origin=(0.0, sg * CUP_Y, 0.0),
               angle="TILT" if sg > 0 else "-TILT")
        d.move([f"yoke_{s}", f"cup_{s}", f"cushion_{s}"], translate=(0.0, 0.0, "-SLIDE"))


SC = scdesign.build_once(design)
parts = scraft.parts(SC, TILT=f"{float(TILT)} deg", SLIDE=f"{float(SLIDE)} mm")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"cushion_gap_mm": 2 * CUSHION[0], "band_over_cups_mm": BAND[2] + BAND[1]}
REQUIRE = [{"output": "cushion_gap_mm", "min": 135.0, "max": 160.0, "why": "fits a head ~150 mm wide"}]
INTENT = "styled"
MOTION = [{"param": "TILT", "range": [-12.0, 12.0], "steps": 4, "unit": "deg"},
          {"param": "SLIDE", "range": [0.0, 20.0], "steps": 3, "unit": "mm"}]
JOINTS = [*[{"name": f"slide_{s}", "part": f"yoke_{s}", "type": "slide", "direction": [0, 0, -1], "range": [0, 20],
             "carry": [f"cup_{s}", f"cushion_{s}"]} for s in "rl"],
          *[{"name": f"tilt_{s}", "part": f"cup_{s}", "axis": [[0, sg * CUP_Y, 0], [sg, 0, 0]], "range": [-12, 12],
             "carry": [f"cushion_{s}"]} for s, sg in (("r", 1), ("l", -1))]]
MATERIALS = {"pad": "PU foam, protein leather", "band": "PA12", **{f"{p}_{s}": m for s in "rl" for p, m in (("cup", "ABS"), ("cushion", "PU foam, protein leather"),
                                                                       ("yoke", "PA12 on a steel rod"))}}
JOINS = [["pad", "band", "glued"], *[[f"cushion_{s}", f"cup_{s}", "clipped on"] for s in "rl"],
         *[[f"cup_{s}", f"yoke_{s}", "on its pins"] for s in "rl"],
         *[[f"yoke_{s}", "band", "its rod in the sleeve"] for s in "rl"]]
COLORS = {"pad": "#1a1a1a", "band": "#2b2b2b", **{f"cup_{s}": "#3a3f44" for s in "rl"}, **{f"cushion_{s}": "#1a1a1a" for s in "rl"},
          **{f"yoke_{s}": "#9a9a9a" for s in "rl"}}
result = Compound(children=list(parts.values()))
