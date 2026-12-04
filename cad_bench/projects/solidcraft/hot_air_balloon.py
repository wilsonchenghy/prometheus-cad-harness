# DESIGN SPEC: HOT_AIR_BALLOON - a landed hot-air balloon model, built natively in SolidCraft (freeform: the envelope a
# hollow loft through rings on a teardrop profile, open at its mouth, split into twelve gores in two colours; the
# rigging four ropes swept along 3D curves through the burner frame from the basket to the mouth; the basket a
# hollow loft of rounded squares; the inline design below is built once into a .sc a person opens and edits; the
# harness checks it like any program).
# Must do:
#   - ~470 mm tall, the envelope ~200 mm across, its mouth 24 mm, the basket 50 mm square;
#   - every gore touching its neighbours, the ropes joining basket, frame and envelope; standing on the basket, stable.
# Build: the envelope hollow_loft (2 mm wall) through 9 rings, open below; each gore the envelope cut to a 30 deg
#   sector; the rigging a square frame with the burner, four ropes (pipe3d) from the basket's corners through the
#   frame's corners up into the mouth's wall; the basket a hollow_loft of rounded squares, cut to the ropes.
# World: Z up from the ground.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

ENVELOPE = [(180.0, 12.0), (200.0, 26.0), (240.0, 60.0), (290.0, 90.0), (340.0, 100.0), (390.0, 95.0), (430.0, 76.0),
            (458.0, 44.0), (470.0, 12.0)]   # z, radius
GORES = 12
FRAME_Z = 110.0
BASKET = (50.0, 40.0)                          # width, height


def design(d):
    ring = lambda r, n=24: [(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)) for k in range(n)]
    d.hollow_loft("_envelope", [(z, ring(r)) for z, r in ENVELOPE], 2.0, open_end="bottom")
    for g in range(GORES):
        a0, a1 = 2 * math.pi * g / GORES, 2 * math.pi * (g + 1) / GORES
        wedge = d.profile(None, [(0.0, 0.0), (300.0 * math.cos(a0), 300.0 * math.sin(a0)),
                                 (300.0 * math.cos((a0 + a1) / 2), 300.0 * math.sin((a0 + a1) / 2)),
                                 (300.0 * math.cos(a1), 300.0 * math.sin(a1))], 0.0, 400.0, z0=150.0)
        n = f"gore_{g + 1}"
        d.copy("_envelope", n)
        d.intersect(n, wedge)
    d.remove("_envelope")
    # the rigging: the burner frame, four ropes from the basket's corners through the frame into the mouth's wall
    h = 20.0                                   # (the ropes end in the basket's corner walls)
    d.box("rigging", (2 * 15.0 + 3.0, 3.0, 3.0), (0.0, 15.0, FRAME_Z))
    d.fuse("rigging", d.box(None, (2 * 15.0 + 3.0, 3.0, 3.0), (0.0, -15.0, FRAME_Z)))
    d.fuse("rigging", d.box(None, (3.0, 2 * 15.0 + 3.0, 3.0), (15.0, 0.0, FRAME_Z)))
    d.fuse("rigging", d.box(None, (3.0, 2 * 15.0 + 3.0, 3.0), (-15.0, 0.0, FRAME_Z)))
    d.fuse("rigging", d.box(None, (2 * 15.0, 3.0, 3.0), (0.0, 0.0, FRAME_Z)))
    d.fuse("rigging", d.cylinder(None, 7.0, 14.0, (0.0, 0.0, FRAME_Z - 4.0)))                   # the burner
    for sx in (-1, 1):
        for sy in (-1, 1):
            m = 15.2 / math.sqrt(2)                # (and in the envelope's wall, 6 mm above the mouth)
            d.fuse("rigging", d.pipe3d(None, [(sx * h, sy * h, BASKET[1] - 4.0), (sx * 15.0, sy * 15.0, FRAME_Z),
                                              (sx * m, sy * m, ENVELOPE[0][0] + 6.0)], 2.0))
    for g in range(GORES):
        d.cut(f"gore_{g + 1}", "rigging", keep_tools=True)
    # the basket
    sq = lambda w: [(w / 2 * math.copysign(abs(math.cos(t)) ** 0.5, math.cos(t)),
                     w / 2 * math.copysign(abs(math.sin(t)) ** 0.5, math.sin(t))) for t in [2 * math.pi * k / 20 for k in range(20)]]
    d.hollow_loft("basket", [(0.0, sq(BASKET[0] - 6.0)), (BASKET[1] * 0.5, sq(BASKET[0] - 2.0)), (BASKET[1], sq(BASKET[0]))],
                  3.0, open_end="top")
    d.cut("basket", "rigging", keep_tools=True)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"height_mm": ENVELOPE[-1][0], "envelope_mm": 2 * max(r for _, r in ENVELOPE), "gores": GORES}
INTENT = "styled"
MATERIALS = {**{f"gore_{g + 1}": "nylon fabric, coated" for g in range(GORES)}, "rigging": "steel", "basket": "wicker"}
JOINS = [*[[f"gore_{g + 1}", f"gore_{(g + 1) % GORES + 1}", "sewn"] for g in range(GORES)],
         *[[f"gore_{g + 1}", "rigging", "load tapes"] for g in range(GORES)], ["rigging", "basket", "tied"]]
SUPPORT = {"feet": ["basket"], "margin": 3}
MASSES = {**{f"gore_{g + 1}": 3.0 for g in range(GORES)}}   # g: thin fabric (the model's 2 mm wall)
COLORS = {**{f"gore_{g + 1}": ("#d8342c" if g % 2 else "#f2c12e") for g in range(GORES)}, "rigging": "#3a3a3a",
          "basket": "#a2783c"}
result = Compound(children=list(parts.values()))
