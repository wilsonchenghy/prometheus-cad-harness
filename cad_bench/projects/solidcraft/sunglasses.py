# DESIGN SPEC: SUNGLASSES - wrap-around sunglasses, sculpted natively in SolidCraft (freeform: the front the frame's
# outline (a closed spline, the lens openings cut) wrapped round a 150 mm cylinder - a prism cut to a cylindrical
# shell; smoked lenses the openings in a thinner shell inside it; temples swept along curves that bend down behind
# the ears; each folds on a hinge of two stacked knuckles whose axis leans 8 deg, so the folded arms pass one over
# the other; the inline design below is built once into a .sc a person opens and edits; the harness checks it like
# any program).
# Must do:
#   - a front ~146 mm wide, lenses ~56 x 46 mm, temples ~145 mm to the ear bend;
#   - both temples fold together to 85 deg (flat over the lenses, one over the other) without touching each other or
#     the front; one alone folds to 65 deg (past that its ear bend meets the other, still open: fold that one first);
#   - a nylon frame, polycarbonate lenses (smoked).
# Build: the outline lofted across Y and intersected with the shell between radii R-4 and R about a vertical axis
#   R behind the front; the openings (two closed splines) cut; each lens the opening in the shell R-2.8 .. R-1.2;
#   at each end an end piece and the hinge's upper knuckle; each temple a section swept back along a curve from its
#   lower knuckle, the two turning about the hinge's leaning axis.
# World: X across (the right temple at +X), Y back toward the face, Z up.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

R = 150.0                                      # the wrap: the front on a cylinder of this radius about a vertical axis
FRAME_T, KNUCKLE_R = 4.0, 3.0
HINGE = (70.0, 30.0, 10.0)                     # the right hinge (x, y, z); the left mirrored
TILT = math.radians(8.0)                       # each hinge axis leans this much (in XZ)
FOLD = 0.0                                     # deg (MOTION): both temples folded

OUTER = [(72.0, 22.0), (60.0, 26.0), (30.0, 27.0), (0.0, 25.0), (-30.0, 27.0), (-60.0, 26.0), (-72.0, 22.0), (-73.0, 5.0),
         (-66.0, -14.0), (-50.0, -23.0), (-30.0, -25.0), (-15.0, -18.0), (-8.0, -2.0), (0.0, 3.0), (8.0, -2.0),
         (15.0, -18.0), (30.0, -25.0), (50.0, -23.0), (66.0, -14.0), (73.0, 5.0)]
LENS = [(64.0, 17.0), (50.0, 21.0), (30.0, 21.0), (15.0, 16.0), (11.0, 3.0), (16.0, -12.0), (30.0, -19.0), (50.0, -17.0),
        (61.0, -8.0), (65.0, 5.0)]                # the right opening (x, z); the left mirrored


def axis(sg):
    """both hinges lean the same way (toward +X): folding inward, the right arm's tip rises and the left's drops, so
    they pass one over the other (leaning mirrored, they rose alike and met at 70 deg)"""
    return (math.sin(TILT), 0.0, math.cos(TILT))


def design(d):
    d.param("FOLD", "0 deg", comment="both temples folded (MOTION)")
    xz = lambda y: {"origin": [0.0, y, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    prism = lambda pts: d.loft(None, [(xz(-10.0), ("spline", pts)), (xz(45.0), ("spline", pts))])
    shell = lambda r0, r1: d.cut(d.cylinder(None, r1, 120.0, (0.0, R, -60.0)),
                                 d.cylinder(None, r0, 120.0, (0.0, R, -60.0)))
    # the front: the outline wrapped round the cylinder, the openings cut
    d.rename(prism(OUTER), "front")
    d.intersect("front", shell(R - FRAME_T, R))
    lenses = {"r": LENS, "l": [(-x, z) for x, z in LENS]}
    for s, pts in lenses.items():
        d.cut("front", prism(pts))
        d.rename(prism(pts), f"lens_{s}")
        d.intersect(f"lens_{s}", shell(R - 2.8, R - 1.2))
    # the end pieces and the hinges' upper knuckles; the temples from their lower knuckles
    for sg, s in ((1, "r"), (-1, "l")):
        hx, hy, hz = sg * HINGE[0], HINGE[1], HINGE[2]
        a = axis(sg)
        y0 = R - math.sqrt((R - FRAME_T) ** 2 - HINGE[0] ** 2) - 1.0     # (1 mm into the frame's back, not through it)
        d.fuse("front", d.box_corner(None, (8.0, hy - KNUCKLE_R - 0.3 - y0, 16.0),
                                     (hx - 8.0 if sg > 0 else hx, y0, 2.0)))                   # the end piece
        d.fuse("front", d.box_corner(None, (2 * KNUCKLE_R, KNUCKLE_R + 1.0, 4.0), (hx - KNUCKLE_R, hy - KNUCKLE_R - 1.0,
                                                                                    hz + 0.6)))   # (to the knuckle)
        d.fuse("front", d.cylinder(None, KNUCKLE_R, 4.0, (hx, hy, hz), axis=list(a)))          # upper knuckle
        t = f"temple_{s}"
        d.cylinder(t, KNUCKLE_R, 4.0, (hx - 4.0 * a[0], hy, hz - 4.0 * a[2]), axis=list(a))   # lower knuckle
        path = [(hx, hy, hz - 3.4), (hx, hy + 30.0, hz - 3.4), (hx, hy + 60.0, hz - 3.6), (hx, hy + 90.0, hz - 4.0),
                (hx, hy + 120.0, hz - 6.0), (hx, hy + 138.0, hz - 14.0), (hx, hy + 148.0, hz - 27.0),
                (hx, hy + 153.0, hz - 39.0)]     # (in one plane, as a sweep's path is; points close enough that the
        #   spline does not overshoot up into the hinge's upper knuckle)
        d.fuse(t, d.sweep(None, ("ellipse", 2.0, 3.0), path, smooth=True))
        d.move([t], axis=list(a), origin=(hx, hy, hz), angle="FOLD" if sg > 0 else "-FOLD")


SC = scdesign.build_once(design)
parts = scraft.parts(SC, FOLD=f"{float(FOLD)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"front_width_mm": 2 * max(x for x, _ in OUTER), "lens_w_mm": max(x for x, _ in LENS) - min(x for x, _ in LENS),
           "lens_h_mm": max(z for _, z in LENS) - min(z for _, z in LENS)}
REQUIRE = [{"output": "front_width_mm", "min": 135.0, "max": 150.0, "why": "fits an adult face"}]
INTENT = "styled"
MOTION = [{"param": "FOLD", "range": [0.0, 85.0], "steps": 4, "unit": "deg"}]
JOINTS = [{"name": f"hinge_{s}", "part": f"temple_{s}", "axis": [[sg * HINGE[0], HINGE[1], HINGE[2]], list(axis(sg))],
           "range": [0, 65] if sg > 0 else [-65, 0]} for sg, s in ((1, "r"), (-1, "l"))]
MATERIALS = {"front": "PA12, gloss black", "lens_r": "polycarbonate, smoked", "lens_l": "polycarbonate, smoked",
             "temple_r": "PA12, gloss black", "temple_l": "PA12, gloss black"}
JOINS = [["lens_r", "front", "snapped into the rim"], ["lens_l", "front", "snapped into the rim"],
         ["temple_r", "front", "hinge pin"], ["temple_l", "front", "hinge pin"]]
COLORS = {"front": "#141414", "lens_r": "#3a4a3a", "lens_l": "#3a4a3a", "temple_r": "#141414", "temple_l": "#141414"}
result = Compound(children=list(parts.values()))
