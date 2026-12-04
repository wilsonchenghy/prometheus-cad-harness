# DESIGN SPEC: SNOW_GLOBE - a snow globe, sculpted natively in SolidCraft (freeform: the base a turned profile, the
# globe a 2 mm glass shell cut flat where it sits on the base; inside, a snow mound lofted through irregular outlines,
# a pine tree of stacked lofted tiers on a trunk, a snowman of three spheres with a hat, a nose (a limb) and a scarf;
# the inline design below is built once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - a 100 mm globe on a 120 mm turned base;
#   - everything inside clear of the glass, standing on the mound; the mound on the base; stable;
# Build: the base a revolve; the globe a sphere less a sphere 2 mm in, cut flat at its seat; the mound a loft of 4
#   irregular outlines; the tree a trunk and 4 tiers (each a loft of a star-ish outline to a point); the snowman
#   three spheres, a hat (cylinders), a nose limb and a scarf (a ring); all cut to the mound where they stand.
# World: Z up from the table.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

R_GLOBE, GLASS_T = 50.0, 2.0
SEAT_Z = 40.0                                   # the base's top (the globe sits on it)
CENTRE_Z = SEAT_Z + 38.0                        # the globe's centre: its seat cut 38 mm below it


def design(d):
    d.revolve("base", [(0.0, 0.0), (60.0, 0.0), (61.0, 4.0), (56.0, 10.0), (50.0, 26.0), (47.0, 34.0), (44.0, SEAT_Z),
                       (0.0, SEAT_Z)])
    cut_r = math.sqrt(R_GLOBE ** 2 - (CENTRE_Z - SEAT_Z) ** 2)
    d.sphere("globe", R_GLOBE, (0.0, 0.0, CENTRE_Z))
    d.cut("globe", d.sphere(None, R_GLOBE - GLASS_T, (0.0, 0.0, CENTRE_Z)))
    d.cut("globe", d.box_corner(None, (200.0, 200.0, 100.0), (-100.0, -100.0, SEAT_Z - 100.0)))
    # the snow mound: irregular outlines inside the globe's seat, rising to a hump
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    blob = lambda r, k: [(r * (1 + 0.06 * math.sin(3 * a + k)) * math.cos(a), r * (1 + 0.06 * math.sin(3 * a + k)) * math.sin(a))
                         for a in [2 * math.pi * j / 12 for j in range(12)]]
    inner = math.sqrt((R_GLOBE - GLASS_T) ** 2 - (CENTRE_Z - SEAT_Z) ** 2) - 2.0
    d.loft("snow", [(xy(SEAT_Z), ("spline", blob(inner, 0.0))), (xy(SEAT_Z + 6.0), ("spline", blob(inner - 4.0, 1.0))),
                    (xy(SEAT_Z + 11.0), ("spline", blob(inner - 14.0, 2.0))), (xy(SEAT_Z + 14.0), ("spline", blob(inner - 26.0, 3.0)))])
    top = SEAT_Z + 11.0
    # the pine tree, left of centre
    tx, ty = -10.0, 6.0
    d.cylinder("tree", 2.2, 14.0, (tx, ty, top - 4.0))
    star = lambda r: [((r if j % 2 == 0 else r * 0.75) * math.cos(math.pi * j / 8), (r if j % 2 == 0 else r * 0.75)
                       * math.sin(math.pi * j / 8)) for j in range(16)]
    for k, (z, r) in enumerate(((top + 6.0, 13.0), (top + 15.0, 10.5), (top + 23.0, 8.0), (top + 30.0, 5.5))):
        at = lambda zz: {"origin": [tx, ty, zz], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
        d.fuse("tree", d.loft(None, [(at(z), ("spline", star(r))), (at(z + 10.0), ("spline", star(0.8)))]))
    # the snowman, right of centre
    sx, sy = 14.0, -8.0
    d.sphere("snowman", 7.5, (sx, sy, top + 4.0))
    d.fuse("snowman", d.sphere(None, 5.5, (sx, sy, top + 14.0)))
    d.fuse("snowman", d.sphere(None, 4.0, (sx, sy, top + 21.5)))
    d.fuse("snowman", d.limb(None, [(sx - 2.0, sy, top + 21.5), (sx - 6.0, sy - 0.5, top + 21.3), (sx - 8.5, sy - 0.8, top + 21.0)],
                             1.0, 0.3, n=3))                                         # the nose
    d.cylinder("hat", 3.2, 4.5, (sx, sy, top + 24.5))
    d.fuse("hat", d.cylinder(None, 5.0, 0.8, (sx, sy, top + 24.5)))
    d.cut("hat", "snowman", keep_tools=True)
    d.cut("snow", "tree", keep_tools=True)
    d.cut("snow", "snowman", keep_tools=True)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"globe_mm": 2 * R_GLOBE}
INTENT = "styled"
MATERIALS = {"base": "walnut, gloss lacquer", "globe": "glass", "snow": "resin, white", "tree": "resin, painted",
             "snowman": "resin, white", "hat": "resin, black paint"}
JOINS = [["globe", "base", "sealed on"], ["snow", "base", "glued"], ["tree", "snow", "set in"], ["snowman", "snow", "set in"],
         ["hat", "snowman", "glued"]]
SUPPORT = {"feet": ["base"], "margin": 10}
COLORS = {"base": "#5a3520", "globe": "#eef6fa", "snow": "#f6f8fa", "tree": "#2e6a3a", "snowman": "#fafafa", "hat": "#1a1a1a"}
result = Compound(children=list(parts.values()))
