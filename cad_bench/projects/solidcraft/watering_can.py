# DESIGN SPEC: WATERING_CAN - a 1 L indoor watering can, designed natively in SolidCraft with its loft, sweep and
# shell features (the inline design below, built once into a .sc a person opens and edits; the harness checks it).
# Must do:
#   - hold at least 1.0 L below the fill opening;
#   - pour through a long spout whose tip sits above the fill line (it does not spill when full);
#   - carry it by a back handle the fingers fit behind (>= 20 mm clear of the body);
#   - print in PETG in one piece without supports inside, 2.4 mm walls; the rose a separate press-on part.
# Build: the body lofted from an octagon (stable on a shelf) to a round top, the spout swept along a spline from the
#   front wall, both hollowed by one Shell (the top and the spout's tip left open: the spout's bore is the shell);
#   a round handle swept along a spline on the back, trimmed to the outside of the wall; the rose a cap on the tip.
# World: Z up, the spout toward +X.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

R_BASE, R_TOP, H = 62.0, 48.0, 140.0       # body: octagon circumradius at the floor, round top radius, height
WALL = 2.4
SPOUT = [(42.0, 0.0, 22.0), (80.0, 0.0, 70.0), (122.0, 0.0, 150.0)]   # the spout's centre line (from inside the wall)
SPOUT_R = 7.0
HANDLE = [(-44.0, 0.0, 128.0), (-88.0, 0.0, 112.0), (-92.0, 0.0, 62.0), (-50.0, 0.0, 34.0)]
HANDLE_R = 7.0
ROSE_L, ROSE_R = 8.0, 10.0                  # the rose: a cap on the spout's tip


def octagon(r):
    return [(r * math.cos(math.radians(22.5 + 45 * k)), r * math.sin(math.radians(22.5 + 45 * k))) for k in range(8)]


def design(d):
    body = d.loft("can", [(0.0, octagon(R_BASE)), (H, R_TOP)])
    spout = d.sweep(None, SPOUT_R, SPOUT, smooth=True)
    d.fuse(body, spout)
    d.shell("can", [(0.0, 0.0, H), SPOUT[-1]], WALL)        # hollow: the top and the spout's tip open
    handle = d.sweep(None, HANDLE_R, HANDLE, smooth=True)
    inner = d.loft(None, [(WALL, octagon(R_BASE - WALL * 1.08)), (H, R_TOP - WALL)])   # the water's space: the
    d.cut(handle, inner)                                    # handle's ends stop at the wall's inside
    d.fuse("can", handle)
    tip = SPOUT[-1]
    sp = Spline(*SPOUT)
    t = sp.tangent_at(1)
    rose = d.shape("rose", Plane(origin=tip, z_dir=(t.X, t.Y, t.Z)) * Pos(0, 0, -2.0) *
                   (Cylinder(ROSE_R, ROSE_L, align=(Align.CENTER, Align.CENTER, Align.MIN))
                    - Pos(0, 0, -1) * Cylinder(SPOUT_R + 0.05, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
                    - [Pos(x, y, 1.5) * Cylinder(0.6, ROSE_L, align=(Align.CENTER, Align.CENTER, Align.MIN))
                       for x, y in [(0, 0)] + [(5.0 * math.cos(math.radians(a)), 5.0 * math.sin(math.radians(a)))
                                               for a in range(0, 360, 60)]]
                    - Pos(0, 0, 0.99) * Cylinder(SPOUT_R - WALL, 1.0, align=(Align.CENTER, Align.CENTER, Align.MIN))),
                   probe=False)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
_water = loft([Plane.XY.offset(WALL) * Polygon(*octagon(R_BASE - WALL * 1.08), align=None).faces()[0],
               Plane.XY.offset(H) * Circle(R_TOP - WALL).faces()[0]])
FILL_Z = H                                    # it fills to the opening's rim
CAPACITY_L = round(_water.volume / 1e6, 3)
# the handle's inside to the body, conservatively from the body's widest (the octagon's flats at the floor)
HANDLE_CLEAR_MM = round(abs(HANDLE[1][0]) - HANDLE_R - R_BASE * math.cos(math.radians(22.5)), 1)
OUTPUTS = {"capacity_L": CAPACITY_L, "spout_tip_above_fill_mm": round(SPOUT[-1][2] - FILL_Z, 1),
           "handle_clear_mm": HANDLE_CLEAR_MM}
REQUIRE = [{"output": "capacity_L", "min": 1.0, "why": "holds a litre"},
           {"output": "spout_tip_above_fill_mm", "min": 0.0, "why": "the full can does not spill from the spout"},
           {"output": "handle_clear_mm", "min": 20.0, "why": "fingers fit between the handle and the body"}]
INTENT = "styled"
MATERIALS = {"can": "PETG", "rose": "PETG"}
JOINS = [["rose", "can", "press fit"]]
COLORS = {"can": "#2e7d6b", "rose": "#e0a030"}
result = Compound(children=list(parts.values()))
