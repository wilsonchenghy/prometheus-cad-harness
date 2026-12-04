# DESIGN SPEC: TETSUBIN - a Japanese cast-iron kettle, sculpted natively in SolidCraft (freeform: the body a squat
# revolved profile studded with rows of hobnails (spheres patterned round it), the spout a scdesign.limb rising from
# low on the front, the lid a revolve with a knob, the bail handle a limb arching over it on pins in two lugs, swinging
# back to lie down; the inline design below is built once into a .sc a person opens and edits; the harness checks it
# like any program).
# Must do:
#   - ~1 L: a 170 mm body, 110 mm tall; the handle 120 mm over its pivot;
#   - the handle swings from upright back 70 deg without touching the body, lid or spout; the lid on its seat;
#   - stands on its base, stable; cast iron.
# Build: the body a revolve of its half section (open at the top on a seat), hollowed by a revolve a wall in; five
#   rows of hobnails, each one sphere patterned round and fused; the lugs blocks on the shoulders with the pins'
#   bores; the spout a limb fused low on the front; the lid a revolve on the seat, the knob a sphere; the handle a
#   limb in the XZ plane from pin to pin with the pins on its ends, turning about the pivot axis.
# World: Z up from the table, X toward the spout, the handle's pivot along Y.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

BODY = [(0.0, 0.0), (60.0, 0.0), (72.0, 8.0), (84.0, 40.0), (85.0, 60.0), (78.0, 84.0), (58.0, 102.0), (38.0, 110.0),
        (36.0, 112.0)]   # (r, z) outside: base to the opening
WALL = 5.0
PIVOT = (0.0, 66.0, 118.0)                     # the handle's pivot (y of the right lug), height
HANDLE = 0.0                                    # deg the handle has swung back (MOTION)


def design(d):
    d.param("HANDLE", "0 deg", comment="the handle swung back (MOTION)")
    d.revolve("kettle", [(0.0, 0.0)] + BODY[1:] + [(0.0, BODY[-1][1])])
    inner = [(0.0, WALL)] + [(max(r - WALL, 0.0), z + (WALL if z == 0.0 else 0.0)) for r, z in BODY[1:-1]] + [(BODY[-1][0] - WALL, 130.0), (0.0, 130.0)]
    d.cut("kettle", d.revolve(None, inner))
    # hobnails: rows of small domes on the shoulder and belly
    for k, (z, n) in enumerate(((50.0, 28), (62.0, 28), (74.0, 26), (85.0, 23), (95.0, 19))):
        r = next(r0 + (r1 - r0) * (z - z0) / (z1 - z0) for (r0, z0), (r1, z1) in zip(BODY, BODY[1:]) if z0 <= z <= z1)
        a0 = (math.pi / n) if k % 2 else 0.0
        s = d.sphere(None, 3.2, (r * math.cos(a0), r * math.sin(a0), z))
        copies = d.pattern_circular([s], n)
        d.fuse("kettle", s, *[c for c in copies if c != s])
    # the spout: rising from low on the front
    d.fuse("kettle", d.limb(None, [(70.0, 0.0, 36.0), (105.0, 0.0, 58.0), (122.0, 0.0, 88.0)], 13.0, 7.0, n=4))
    d.cut("kettle", d.limb(None, [(40.0, 0.0, 36.0), (105.0, 0.0, 58.0), (124.0, 0.0, 90.0)], 5.0, 3.5, n=4))  # its bore
    # the lugs on the shoulders, with the pins' bores
    for sy in (-1, 1):
        d.fuse("kettle", d.box(None, (16.0, 16.0, 20.0), (PIVOT[0], sy * (PIVOT[1] - 4.0), PIVOT[2] - 6.0)))
        d.cut("kettle", d.cylinder(None, 2.5, 12.0, (PIVOT[0], 60.0 if sy > 0 else -72.0, PIVOT[2]), axis="Y"))   # (y 60 .. 72)
    # the lid on the seat, its knob
    d.revolve("lid", [(0.0, 0.0), (BODY[-1][0] + 2.0, 0.0), (BODY[-1][0] + 2.0, 3.0), (20.0, 10.0), (0.0, 12.0)])
    d.move(["lid"], translate=(0.0, 0.0, BODY[-1][1]))
    d.fuse("lid", d.sphere(None, 7.0, (0.0, 0.0, BODY[-1][1] + 16.0)))
    # the handle: an arch in the YZ plane from pin to pin (clear outboard of the lugs), the pins on its ends
    top = PIVOT[2] + 120.0
    arch = [(0.0, -PIVOT[1] - 10.0, PIVOT[2]), (0.0, -PIVOT[1] - 8.0, PIVOT[2] + 60.0), (0.0, -40.0, top - 8.0), (0.0, 0.0, top),
            (0.0, 40.0, top - 8.0), (0.0, PIVOT[1] + 8.0, PIVOT[2] + 60.0), (0.0, PIVOT[1] + 10.0, PIVOT[2])]
    d.limb("handle", arch, 4.5, 4.5, n=9)
    for sy in (-1, 1):
        d.fuse("handle", d.cylinder(None, 2.5, 17.0, (0.0, 60.0 if sy > 0 else -77.0, PIVOT[2]), axis="Y"))   # (in the bore)
    d.move(["handle"], axis=(0, 1, 0), origin=(0.0, 0.0, PIVOT[2]), angle="-HANDLE")


SC = scdesign.build_once(design)
parts = scraft.parts(SC, HANDLE=f"{float(HANDLE)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
CAP_L = round(sum(math.pi * (r - WALL) ** 2 * 1.0 for r, z in [(next(r0 + (r1 - r0) * (zz - z0) / (z1 - z0)
              for (r0, z0), (r1, z1) in zip(BODY, BODY[1:]) if z0 <= zz <= z1), zz) for zz in range(5, 95)]) / 1e6, 2)
OUTPUTS = {"capacity_L": CAP_L, "body_mm": 2 * max(r for r, _ in BODY)}
REQUIRE = [{"output": "capacity_L", "min": 0.9, "why": "about a litre"}]
INTENT = "styled"
MOTION = [{"param": "HANDLE", "range": [0.0, 70.0], "steps": 3, "unit": "deg"}]
JOINTS = [{"name": "handle", "part": "handle", "axis": [[0, 0, PIVOT[2]], [0, -1, 0]], "range": [0, 70]}]
MATERIALS = {"kettle": "cast iron, black lacquer", "lid": "cast iron, black lacquer", "handle": "wrought iron, black paint"}
JOINS = [["lid", "kettle", "on its seat"], ["handle", "kettle", "pinned in the lugs"]]
SUPPORT = {"feet": ["kettle"], "margin": 10}
COLORS = {"kettle": "#26231f", "lid": "#26231f", "handle": "#1a1a1a"}
result = Compound(children=list(parts.values()))
