# DESIGN SPEC: GOOSENECK_KETTLE - a 1 L pour-over kettle (stoneware), sculpted natively in SolidCraft (freeform: a
# body lofted through spline rings, a gooseneck spout swept along a 3D S-curve, a handle swept along a spline, their
# joins to the body rounded; the inline design below is built once into a .sc a person opens and edits; the harness
# checks it like any program).
# Must do:
#   - hold 1.0 L below its fill line, the gooseneck's tip above that line (full, it does not run out);
#   - pour a thin, steady stream: a long gooseneck whose bore is 7 mm, leaving low from the body;
#   - carry it by a back handle the fingers fit through (>= 25 mm clear of the body);
#   - cast in stoneware, 4 mm walls, the lid seated in the opening on a ledge.
# Build: the body lofted through 7 spline rings (bulging low, narrowing to the opening), hollowed by a cavity lofted
#   the same way a wall in (open at the top, a thick floor); the gooseneck swept along a smooth 3D curve from low on
#   the front wall up and out, its bore swept along the same curve and cut through into the body; the handle an oval
#   swept along a spline on the back; every join fused and filleted; the lid a domed disc with a knob, on a ledge.
# World: Z up, the spout toward +X.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

RINGS = [(0.0, 66.0), (12.0, 76.0), (40.0, 84.0), (75.0, 78.0), (105.0, 64.0), (128.0, 52.0), (140.0, 47.0)]
WALL, FLOOR = 4.0, 6.0
OPEN_R = 47.0 - WALL                       # the opening (the cavity's top)
LEDGE = (OPEN_R - 3.0, 128.0)              # the lid's ledge: radius, height
SPOUT = [(70.0, 0.0, 22.0), (112.0, 0.0, 30.0), (132.0, 0.0, 75.0), (140.0, 0.0, 128.0), (165.0, 0.0, 150.0),
         (190.0, 0.0, 148.0)]              # the gooseneck's centre line (from inside the wall)
SPOUT_R, BORE_R = 6.0, 3.5
HANDLE = [(-48.0, 0.0, 122.0), (-120.0, 0.0, 118.0), (-142.0, 0.0, 74.0), (-122.0, 0.0, 30.0), (-74.0, 0.0, 16.0)]
HANDLE_SEC = (11.0, 7.0)                   # oval: half width (in the handle's plane), half thickness
JOIN_R = (4.0, 2.5, 1.5)                   # the joins' fillets: the largest SolidCraft makes


def ring(r, n=10):
    return [(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)) for k in range(n)]


def r_at(z):
    """the body's outer radius at height z (linear between the rings: for the clearances and the capacity)"""
    for (z0, r0), (z1, r1) in zip(RINGS, RINGS[1:]):
        if z0 <= z <= z1:
            return r0 + (r1 - r0) * (z - z0) / (z1 - z0)
    return RINGS[-1][1]


def design(d):
    plane = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("kettle", [(plane(z), ("spline", ring(r))) for z, r in RINGS])
    spout = d.sweep(None, SPOUT_R, SPOUT, smooth=True)
    d.fuse("kettle", spout)
    oval = [(HANDLE_SEC[0] * math.cos(2 * math.pi * k / 12), HANDLE_SEC[1] * math.sin(2 * math.pi * k / 12)) for k in range(12)]
    handle = d.sweep(None, ("ellipse", *HANDLE_SEC), HANDLE, smooth=True)   # an exact elliptical section
    d.fuse("kettle", handle)
    # the joins rounded: the edges where the spout and the handle meet the body (near their ends on its wall)
    ends = [SPOUT[0], HANDLE[0], HANDLE[-1]]
    def at_join(e):
        x, y, z = e["mid"]
        return any(math.dist((x, y, z), q) < 40.0 for q in ends) and abs(math.hypot(x, y) - r_at(z)) < 6.0
    for r in JOIN_R:
        try:
            d.fillet("kettle", [e["mid"] for e in d.edges("kettle") if at_join(e)], r)
            break
        except scraft.SolidCraftError as e:
            d.notes.append(f"joins at {r} mm: {str(e)[-120:]}")
    # the cavity: the rings a wall in, from the floor up past the opening; then the gooseneck's bore through
    cav = [(FLOOR, r_at(FLOOR) - WALL)] + [(z, r - WALL) for z, r in RINGS if z > FLOOR + 8] + [(RINGS[-1][0] + 2, OPEN_R)]
    cavity = d.loft(None, [(plane(z), ("spline", ring(r))) for z, r in cav])
    d.cut("kettle", cavity)
    d.cut("kettle", d.sweep(None, BORE_R, [(40.0, 0.0, 20.0)] + SPOUT[1:] + [(200.0, 0.0, 147.0)], smooth=True))
    # the lid's ledge: a ring inside the opening
    led = d.cylinder(None, r_at(LEDGE[1] - 3.0) - WALL + 1.0, 3.0, (0.0, 0.0, LEDGE[1] - 3.0))   # into the wall
    d.cut(led, d.cylinder(None, LEDGE[0], 5.0, (0.0, 0.0, LEDGE[1] - 4.0)))
    d.fuse("kettle", led)
    # the lid: a disc on the ledge, a dome and a knob
    lid = d.cylinder("lid", OPEN_R - 0.4, RINGS[-1][0] - LEDGE[1], (0.0, 0.0, LEDGE[1]))
    d.run("solid.dome", face=[0.0, 0.0, RINGS[-1][0]], height=10.0, body="lid")
    d.fuse("lid", d.loft(None, [(plane(RINGS[-1][0] + 8.0), ("spline", ring(9.0))),
                                (plane(RINGS[-1][0] + 18.0), ("spline", ring(12.0))),
                                (plane(RINGS[-1][0] + 24.0), ("spline", ring(7.0)))]))


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
FILL_Z = SPOUT[-1][2] - 8.0 if False else LEDGE[1] - 14.0      # filled to below the ledge
CAPACITY_L = round(sum(math.pi * (r_at(z) - WALL) ** 2 * 1.0 for z in [FLOOR + i for i in range(int(FILL_Z - FLOOR))]) / 1e6, 3)
TIP_Z = SPOUT[-1][2] - SPOUT_R
HANDLE_CLEAR = round(min(math.hypot(x, y) - r_at(z) for x, y, z in HANDLE[1:-1]) - HANDLE_SEC[0], 1)
OUTPUTS = {"capacity_L": CAPACITY_L, "tip_above_fill_mm": round(TIP_Z - FILL_Z, 1), "handle_clear_mm": HANDLE_CLEAR,
           "bore_mm": 2 * BORE_R}
REQUIRE = [{"output": "capacity_L", "min": 1.0, "why": "a litre"},
           {"output": "tip_above_fill_mm", "min": 5.0, "why": "full, it does not run out of the spout"},
           {"output": "handle_clear_mm", "min": 25.0, "why": "fingers fit through the handle"}]
INTENT = "styled"
MATERIALS = {"kettle": "stoneware, glazed", "lid": "stoneware, glazed"}
PROCESS = {"kettle": "cast", "lid": "cast"}
JOINS = [["lid", "kettle", "rests on the ledge"]]
COLORS = {"kettle": "#2f4f4f", "lid": "#2f4f4f"}
result = Compound(children=list(parts.values()))
