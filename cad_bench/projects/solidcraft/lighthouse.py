# DESIGN SPEC: LIGHTHOUSE - a lighthouse on its rock, a 1:100 model, sculpted natively in SolidCraft (freeform: the
# rock a loft through irregular spline sections; the tower a revolved taper banded red and white (each band its own
# part); the gallery deck with a railing of 24 balusters and a ring; the lantern room glass on a sill, its domed roof
# and vent ball; the inline design below is built once into a .sc a person opens and edits; the harness checks it like
# any program).
# Must do:
#   - a 300 mm tower on a ~90 mm rock, five bands;
#   - every band seated on the one below, the gallery on the tower, the lantern on the gallery; stable on the rock.
# Build: the rock a loft of 5 irregular closed splines; the tower a revolve of its tapering profile, cut into five
#   bands by slabs; the gallery a disc with balusters (pattern) and a top ring (a tube); the lantern a sill, a glass
#   cylinder, a dome (a revolve) and a ball; the doorway and windows cut into the bands.
# World: Z up from the table.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

ROCK_TOP = 90.0
TOWER = [(48.0, 0.0), (44.0, 60.0), (38.0, 150.0), (33.0, 240.0), (31.0, 300.0)]   # (r, z above the rock's top)
BANDS = 5
GAL = (44.0, 6.0)                                # gallery radius, thickness
LANTERN = (20.0, 34.0)                           # glass radius, height


def rock_section(z, k):
    """an irregular closed outline for the rock at height z (k seeds the lumps)"""
    r = 120.0 - 0.55 * z
    pts = []
    for j in range(11):
        a = 2 * math.pi * j / 11
        bump = 1.0 + 0.12 * math.sin(3 * a + k) + 0.08 * math.cos(5 * a + 2 * k)
        pts.append((r * bump * math.cos(a), r * bump * 0.85 * math.sin(a)))
    return pts


def design(d):
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("rock", [(xy(z), ("spline", rock_section(z, k))) for k, z in enumerate((0.0, 25.0, 50.0, 75.0, ROCK_TOP))])
    d.cut("rock", d.cylinder(None, TOWER[0][0] + 6.0, 20.0, (0.0, 0.0, ROCK_TOP - 4.0)))     # (a flat seat)
    d.fuse("rock", d.cylinder(None, TOWER[0][0] + 6.0, 4.0, (0.0, 0.0, ROCK_TOP - 4.0)))
    z0 = ROCK_TOP
    prof = [(0.0, 0.0)] + list(TOWER) + [(0.0, TOWER[-1][1])]
    d.revolve("_tower", prof)
    d.move(["_tower"], translate=(0.0, 0.0, z0))
    h = TOWER[-1][1] / BANDS
    for k in range(BANDS):
        n = f"band_{k + 1}"
        d.copy("_tower", n)
        d.intersect(n, d.box_corner(None, (200.0, 200.0, h), (-100.0, -100.0, z0 + k * h)))
    d.remove("_tower")
    d.cut("band_1", d.box_corner(None, (30.0, 20.0, 34.0), (35.0, -10.0, z0)))                 # the doorway
    for k, (ang, zz) in enumerate(((90.0, 1.4), (200.0, 2.4), (320.0, 3.5))):              # windows
        a = math.radians(ang)
        d.cut(f"band_{int(zz) + 1}", d.cylinder(None, 6.0, 40.0, (20.0 * math.cos(a), 20.0 * math.sin(a), z0 + zz * h),
                                                 axis=[math.cos(a), math.sin(a), 0.0]))
    # the gallery: a deck, 24 balusters and a ring
    zt = z0 + TOWER[-1][1]
    d.cylinder("gallery", GAL[0], GAL[1], (0.0, 0.0, zt))
    for k in range(24):
        a = 2 * math.pi * k / 24
        d.fuse("gallery", d.cylinder(None, 1.2, 16.0, ((GAL[0] - 3.0) * math.cos(a), (GAL[0] - 3.0) * math.sin(a),
                                                        zt + GAL[1] - 0.5)))
    d.fuse("gallery", d.tube(None, 2 * (GAL[0] - 1.0), 2 * (GAL[0] - 5.0), 2.5, (0.0, 0.0, zt + GAL[1] + 15.0)))
    # the lantern: a sill, the glass, the dome and its ball
    zs = zt + GAL[1]
    d.cylinder("lantern", LANTERN[0] + 3.0, 5.0, (0.0, 0.0, zs))
    d.cylinder("glass", LANTERN[0], LANTERN[1], (0.0, 0.0, zs + 5.0))
    d.revolve("roof", [(0.0, 0.0), (LANTERN[0] + 4.0, 0.0), (LANTERN[0] + 3.0, 3.0), (15.0, 13.0), (6.0, 19.0), (0.0, 20.0)])
    d.move(["roof"], translate=(0.0, 0.0, zs + 5.0 + LANTERN[1]))
    d.fuse("roof", d.sphere(None, 4.0, (0.0, 0.0, zs + 5.0 + LANTERN[1] + 22.0)))


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"tower_mm": TOWER[-1][1], "total_mm": ROCK_TOP + TOWER[-1][1] + GAL[1] + 5.0 + LANTERN[1] + 26.0}
INTENT = "styled"
MATERIALS = {"rock": "resin, stone-painted", **{f"band_{k + 1}": "resin, gloss painted" for k in range(BANDS)},
             "gallery": "resin, black paint", "lantern": "resin, black paint", "glass": "glass", "roof": "resin, gloss painted"}
JOINS = [["band_1", "rock", "glued"], *[[f"band_{k + 2}", f"band_{k + 1}", "glued"] for k in range(BANDS - 1)],
         ["gallery", f"band_{BANDS}", "glued"], ["lantern", "gallery", "glued"], ["glass", "lantern", "glued"],
         ["roof", "glass", "glued"]]
SUPPORT = {"feet": ["rock"], "margin": 10}
COLORS = {"rock": "#5a5550", **{f"band_{k + 1}": ("#c8282c" if k % 2 else "#f2f0ea") for k in range(BANDS)},
          "gallery": "#1e1e1e", "lantern": "#1e1e1e", "glass": "#e8f4f8", "roof": "#c8282c"}
result = Compound(children=list(parts.values()))
