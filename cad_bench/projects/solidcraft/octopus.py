# DESIGN SPEC: OCTOPUS - a bronze octopus on a marble plinth, sculpted natively in SolidCraft (freeform: the mantle
# lofted through ellipses up a leaning axis; eight tentacles, each a scdesign.limb - ellipses square to a smooth 3D
# curve, tapering - reaching out over the plinth and curling up at the tip; the eyes; the plinth cut where the
# tentacles rest on it; the inline design below is built once into a .sc a person opens and edits; the harness checks
# it like any program).
# Must do:
#   - ~300 mm across the tentacles, the mantle ~150 mm tall;
#   - resting on the plinth on its tentacles (each touching it), stable;
#   - one bronze casting (the mantle, eyes and tentacles fused).
# Build: the mantle a loft of 6 ellipses up an axis leaning back; the eyes spheres fused on; each tentacle a limb
#   from inside the mantle's underside out along a meandering curve that dips onto the plinth and curls up at the end;
#   the plinth a rounded slab, cut to the tentacles.
# World: Z up, the plinth's top at z = 10.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

PLINTH = (175.0, 10.0)                         # radius, height
MANTLE = [(40.0, 34.0, 30.0, 0.0), (60.0, 46.0, 40.0, -4.0), (95.0, 54.0, 48.0, -12.0), (135.0, 48.0, 43.0, -22.0),
          (165.0, 32.0, 29.0, -30.0), (182.0, 10.0, 9.0, -34.0)]   # z, half x, half y, x offset (leaning back)


def tentacle(k):
    """the k-th tentacle's curve: out from under the mantle, meandering, down onto the plinth, curling up at its tip"""
    phi = 2 * math.pi * (k + 0.5) / 8
    wig = 0.18 if k % 2 else -0.18                # alternate meanders (+-10 deg: neighbours stay ~25 deg apart)
    pts = []
    for r, z, dphi in ((6.0, 52.0, 0.0), (40.0, 30.0, 0.05), (80.0, 15.0, wig * 0.6), (115.0, PLINTH[1] + 3.5, wig),
                       (140.0, PLINTH[1] + 4.0, wig * 0.6), (155.0, 22.0, wig * 0.3), (150.0, 34.0, wig * 0.1),
                       (140.0, 32.0, 0.0)):
        a = phi + dphi
        pts.append((r * math.cos(a), r * math.sin(a), z))
    return pts


def design(d):
    xy = lambda z, x0: {"origin": [x0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("octopus", [(xy(z, x0), ("ellipse", a, b)) for z, a, b, x0 in MANTLE])
    for sy in (-1, 1):                          # the eyes, low on the mantle's front
        d.fuse("octopus", d.sphere(None, 10.0, (36.0, sy * 32.0, 72.0)))
    for k in range(8):
        d.fuse("octopus", d.limb(None, tentacle(k), 13.0, 2.2, n=9, aspect=0.8))
    d.cylinder("plinth", PLINTH[0], PLINTH[1], (0.0, 0.0, 0.0))
    d.edge_break("plinth", 3.0)
    d.cut("plinth", "octopus", keep_tools=True)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"span_mm": 2 * 155.0, "mantle_mm": MANTLE[-1][0] - MANTLE[0][0]}
INTENT = "styled"
MATERIALS = {"octopus": "bronze", "plinth": "marble"}
PROCESS = {"octopus": "cast"}
JOINS = [["octopus", "plinth", "pinned through two tentacles"]]
SUPPORT = {"feet": ["plinth"], "margin": 10}
COLORS = {"octopus": "#8a5a32", "plinth": "#e6e2da"}
result = Compound(children=list(parts.values()))
