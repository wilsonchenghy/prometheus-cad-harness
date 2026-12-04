# DESIGN SPEC: DESK_LAMP - an articulated desk lamp, sculpted natively in SolidCraft (freeform: a lofted cast-iron
# base, a spun aluminium shade - a hollow loft open below - on a bracket; flat-sided links stacked side by side so
# each pivot is a face that stays in contact through its turn; four joints: the turntable's yaw, the shoulder, the
# elbow and the head; the inline design below is built once into a .sc a person opens and edits; the harness checks
# it like any program).
# Must do:
#   - reach ~450 mm out and ~500 mm up; the shade 140 mm across;
#   - turn +-90 deg on the base, the shoulder +-20 deg, the elbow +-25, the head +-25, touching nothing;
#   - stand on its base at every pose (the centre of mass over the base with margin: a cast-iron base);
#   - aluminium links 12 mm thick, a 1.5 mm spun shade, a glass bulb in a socket.
# Build: the base a loft of 4 circles (a low puck), the turntable a disc on it with the riser plate; each link a
#   tapered capsule (a trapezoid, its corners rounded to the end radii) extruded 12 mm and laid in XZ at its own Y
#   layer (riser -18..-6, lower arm -6..6, upper arm 6..18, head bracket -6..6); the shade a hollow loft through 4
#   rings with a closed neck, the bracket fused to it, a socket and the bulb inside; the joints turned innermost first.
# World: Z up, X forward (the shade's side), the base's bottom at z = 0.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

BASE = [(0.0, 100.0), (7.0, 102.0), (22.0, 96.0), (30.0, 74.0)]   # z, radius (cast iron: it carries the reach)
TABLE = (32.0, 8.0)                            # turntable: radius, height (on the base's top)
S = (0.0, 0.0, 95.0)                           # the shoulder pivot
LOWER = (300.0, math.radians(18.0), 11.0, 8.0)  # length, lean from vertical (forward), end radii
UPPER = (320.0, math.radians(8.0), 8.0, 7.0)   # length, rise above horizontal, end radii
HEAD_DROP = math.radians(55.0)                 # the shade's axis below horizontal
T = 12.0                                       # link thickness (Y)
SHADE = [(0.0, 70.0), (35.0, 58.0), (75.0, 34.0), (95.0, 20.0)]  # along its axis from the mouth: z, radius
YAW = 0.0                                      # deg (MOTION)
SHOULDER = 0.0                                 # deg (MOTION)
ELBOW = 0.0                                    # deg (MOTION)
HEAD = 0.0                                     # deg (MOTION)


def _add(p, d, k):
    return tuple(p[i] + k * d[i] for i in range(3))


E = _add(S, (math.sin(LOWER[1]), 0.0, math.cos(LOWER[1])), LOWER[0])           # the elbow
W = _add(E, (math.cos(UPPER[1]), 0.0, math.sin(UPPER[1])), UPPER[0])           # the wrist (the head's pivot)
AX = (math.cos(HEAD_DROP), 0.0, -math.sin(HEAD_DROP))                          # the shade's axis (mouth-ward)
NECK = _add(W, AX, 45.0)                                                        # the shade's neck top


def link(d, name, a, b, r1, r2, y0):
    """a tapered capsule from pivot a to pivot b (end radii r1, r2) T thick from y0 up"""
    L = math.dist(a, b)
    pts = [(-r1, -r1), (L + r2, -r2), (L + r2, r2), (-r1, r1)]
    d.profile(name, pts, [0.9 * r1, 0.9 * r2, 0.9 * r2, 0.9 * r1], T)      # (a taper makes the wide corners < 90 deg)
    u = [(b[i] - a[i]) / L for i in range(3)]
    d.locate([name], (a[0], y0, a[2]), u, (0.0, 1.0, 0.0))
    return name


def design(d):
    for p in ("YAW", "SHOULDER", "ELBOW", "HEAD"):
        d.param(p, "0 deg", comment=f"{p.lower()} (MOTION)")
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("base", [(xy(z), r) for z, r in BASE])
    top = BASE[-1][0]
    d.cylinder("turntable", TABLE[0], TABLE[1], (0.0, 0.0, top))
    # the riser: a plate from the turntable up past the shoulder, at y -18 .. -6 (fused to the turntable)
    link(d, "_riser", (0.0, 0.0, top + 16.5), S, 16.0, 13.0, -18.0)          # (its foot clear of the base)
    d.fuse("turntable", "_riser")
    link(d, "lower_arm", S, E, LOWER[2], LOWER[3], -6.0)
    link(d, "upper_arm", E, W, UPPER[2], UPPER[3], 6.0)
    # the head: the bracket (-6 .. 6) from the wrist to the neck, the shade (a hollow loft open at its mouth)
    link(d, "head", W, NECK, 9.0, 9.0, -6.0)
    ring = lambda r: [(r * math.cos(2 * math.pi * k / 16), r * math.sin(2 * math.pi * k / 16)) for k in range(16)]
    d.hollow_loft("_shade", [(z, ring(r)) for z, r in SHADE], 1.5, open_end="bottom")
    d.fuse("_shade", d.cylinder(None, 14.0, 16.0, (0.0, 0.0, SHADE[-1][0] - 6.0)))   # the neck, closed
    d.fuse("_shade", d.cylinder(None, 9.0, 26.0, (0.0, 0.0, SHADE[-1][0] - 26.0)))   # the socket, down inside
    d.sphere("bulb", 27.0, (0.0, 0.0, SHADE[-1][0] - 26.0 - 27.0))
    mouth = _add(NECK, AX, SHADE[-1][0] + 10.0)                                      # (the neck top 10 above)
    zx = [-c for c in AX]                                                           # the shade's +z: back up its axis
    xx = [zx[2], 0.0, -zx[0]]
    d.locate(["_shade", "bulb"], mouth, xx, zx)
    d.fuse("head", "_shade")
    # the joints, innermost first (each about its axis where the parts were built)
    d.move(["head", "bulb"], axis=(0, 1, 0), origin=W, angle="HEAD")
    d.move(["upper_arm", "head", "bulb"], axis=(0, 1, 0), origin=E, angle="ELBOW")
    d.move(["lower_arm", "upper_arm", "head", "bulb"], axis=(0, 1, 0), origin=S, angle="SHOULDER")
    d.move(["turntable", "lower_arm", "upper_arm", "head", "bulb"], axis=(0, 0, 1), origin=(0.0, 0.0, 0.0), angle="YAW")


SC = scdesign.build_once(design)
parts = scraft.parts(SC, YAW=f"{float(YAW)} deg", SHOULDER=f"{float(SHOULDER)} deg", ELBOW=f"{float(ELBOW)} deg",
                     HEAD=f"{float(HEAD)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"reach_mm": round(W[0], 1), "height_mm": round(max(E[2], W[2]) + 15.0, 1), "shade_mm": 2 * SHADE[0][1]}
REQUIRE = [{"output": "reach_mm", "min": 400.0, "why": "reaches over a desk"}]
INTENT = "styled"
MOTION = [{"param": "YAW", "range": [-90.0, 90.0], "steps": 3, "unit": "deg"},
          {"param": "SHOULDER", "range": [-20.0, 20.0], "steps": 3, "unit": "deg"},
          {"param": "ELBOW", "range": [-25.0, 25.0], "steps": 3, "unit": "deg"},
          {"param": "HEAD", "range": [-25.0, 25.0], "steps": 3, "unit": "deg"}]
JOINTS = [{"name": "yaw", "part": "turntable", "axis": [[0, 0, 0], [0, 0, 1]], "range": [-90, 90],
           "carry": ["lower_arm", "upper_arm", "head", "bulb"]},
          {"name": "shoulder", "part": "lower_arm", "axis": [list(S), [0, 1, 0]], "range": [-20, 20],
           "carry": ["upper_arm", "head", "bulb"]},
          {"name": "elbow", "part": "upper_arm", "axis": [list(E), [0, 1, 0]], "range": [-25, 25], "carry": ["head", "bulb"]},
          {"name": "head", "part": "head", "axis": [list(W), [0, 1, 0]], "range": [-25, 25], "carry": ["bulb"]}]
MATERIALS = {"base": "cast iron", "turntable": "aluminium", "lower_arm": "aluminium, gloss powder coat",
             "upper_arm": "aluminium, gloss powder coat", "head": "aluminium, spun, gloss powder coat", "bulb": "glass"}
JOINS = [["turntable", "base", "on its bearing"], ["lower_arm", "turntable", "pivot (friction washer)"],
         ["upper_arm", "lower_arm", "pivot (friction washer)"], ["head", "upper_arm", "pivot (friction washer)"],
         ["bulb", "head", "screwed into the socket"]]
SUPPORT = {"feet": ["base"], "margin": 10}
MASSES = {"bulb": 30.0}                        # g: a thin glass bulb (the model's sphere is solid)
COLORS = {"base": "#2b2b2b", "turntable": "#c8c8c8", "lower_arm": "#d23c2c", "upper_arm": "#d23c2c", "head": "#d23c2c",
          "bulb": "#fff6d8"}
result = Compound(children=list(parts.values()))
