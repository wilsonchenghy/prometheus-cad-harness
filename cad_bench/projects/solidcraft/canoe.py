# DESIGN SPEC: CANOE - a cedar-strip canoe model (1:5) with its paddle, sculpted natively in SolidCraft (freeform: the
# hull lofted through 11 closed stations - fine ends rising to recurved stems, full in the middle - hollowed open on
# top by its stations a wall in; gunwales along the sheer, two thwarts and a seat across; the paddle a shaft limb with a
# lofted blade and grip laid across the gunwales; on two display cradles cut to the hull; the inline design below is
# built once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - 1:5 of a 5 m canoe: 1000 mm long, ~180 mm beam, 3 mm walls;
#   - the thwarts and seat on the gunwales, the paddle resting across them, the hull in its cradles, stable.
# Build: the hull a loft of 11 station curves (YZ) with the sheer rising at the ends; the cavity the stations 3 mm in
#   carried up past the sheer, cut; gunwales limbs along the sheer; thwarts and seat boxes cut to the hull; the paddle
#   a limb shaft, a blade lofted through 3 flattened ellipses, a grip; two cradles cut to the hull's outside.
# World: X along the canoe (bow +X), Y across, Z up from the table.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

L, B, D, WALL = 1000.0, 90.0, 60.0, 3.0         # length, half beam, depth at the middle, wall
CRADLE_Z = 40.0                                 # the hull's lowest point above the table


def half_beam(x):
    u = abs(x) / (L / 2)
    return max(4.0, B * (1 - u ** 2.4))


def sheer(x):
    u = abs(x) / (L / 2)
    return D + 28.0 * u ** 4                    # the sheer rising to the stems


def station(x, inset=0.0, extra=0.0):
    b = half_beam(x) - inset
    z0 = CRADLE_Z + inset + 18.0 * (abs(x) / (L / 2)) ** 3   # (the rocker: the ends lift)
    h = sheer(x) + extra - inset * 0.0
    right = [(b * math.sin(math.radians(p)), z0 + (D * 0.55) * (1 - math.cos(math.radians(p))) ** 1.2) for p in (20, 45, 70, 90)]
    right += [(b * 1.02, CRADLE_Z + h * 0.8), (b * 0.98, CRADLE_Z + h + extra)]
    pts = [(0.0, z0)] + right + [(-y, z) for y, z in reversed(right)]
    return pts


XS = [-497.0, -460.0, -380.0, -260.0, -120.0, 0.0, 120.0, 260.0, 380.0, 460.0, 497.0]


def design(d):
    yz = lambda x: {"origin": [x, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.loft("hull", [(yz(x), ("spline", station(x))) for x in XS])
    d.copy("hull", "_outer")                    # (the solid hull: what is inside it and what is outside)
    cav = [x for x in XS if abs(x) < 470.0]
    d.cut("hull", d.loft(None, [(yz(x), ("spline", station(x, WALL, 40.0))) for x in cav]))
    # the gunwales along the sheer, each side
    for sy in (-1, 1):
        g = [(x, sy * (half_beam(x) * 0.98 - 1.0), CRADLE_Z + sheer(x) - 2.0) for x in (-440.0, -300.0, -150.0, 0.0, 150.0, 300.0, 440.0)]
        d.fuse("hull", d.limb(None, g, 3.5, 3.5, n=7))
    # thwarts and the seat, across (cut to the hull)
    for n, x, w, z in (("thwart_1", 230.0, 10.0, -4.0), ("thwart_2", -230.0, 10.0, -4.0), ("seat", -320.0, 45.0, -14.0)):
        d.box(n, (w, 2 * half_beam(x) + 10.0, 5.0), (x, 0.0, CRADLE_Z + sheer(x) + z))
        d.intersect(n, d.copy("_outer", d.tmp("o")))              # (kept inside the hull's outline,
        d.cut(n, "hull", keep_tools=True)                          #  then cut to its walls)
    # the paddle laid across the gunwales near the middle (its shaft resting on them)
    zp = CRADLE_Z + sheer(64.0) - 2.0 + 3.5 + 6.0 - 0.5   # (the shaft 0.5 mm into the gunwales, then cut to them)
    d.limb("paddle", [(60.0, -200.0, zp), (64.0, 0.0, zp), (68.0, 170.0, zp)], 6.0, 5.0, n=3)
    pl = lambda yy: {"origin": [70.0, yy, zp], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.fuse("paddle", d.loft(None, [(pl(165.0), ("ellipse", 8.0, 4.0)), (pl(215.0), ("ellipse", 30.0, 3.0)),
                                   (pl(300.0), ("ellipse", 26.0, 2.0))]))
    d.fuse("paddle", d.sphere(None, 10.0, (60.0, -205.0, zp)))
    d.cut("paddle", "hull", keep_tools=True)
    # two cradles cut to the hull's outside
    for x in (-250.0, 250.0):
        c = d.box_corner(f"cradle_{'a' if x < 0 else 'b'}", (40.0, 2 * B + 40.0, CRADLE_Z + 40.0), (x - 20.0, -B - 20.0, 0.0))
        d.cut(c, "_outer", keep_tools=True)     # (to the hull's outside: cut to the shell, a piece stayed inside it)

    d.remove("_outer")


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"length_mm": L, "beam_mm": 2 * B, "scale": "1:5"}
INTENT = "styled"
MATERIALS = {"hull": "cedar strip, epoxy gloss", "thwart_1": "ash", "thwart_2": "ash", "seat": "ash, cane",
             "paddle": "cherry, oiled", "cradle_a": "walnut", "cradle_b": "walnut"}
JOINS = [["thwart_1", "hull", "bolted to the gunwales"], ["thwart_2", "hull", "bolted"], ["seat", "hull", "hung"],
         ["paddle", "hull", "rests across"], ["hull", "cradle_a", "rests in"], ["hull", "cradle_b", "rests in"]]
SUPPORT = {"feet": ["cradle_a", "cradle_b"], "margin": 10}
COLORS = {"hull": "#b8622e", "thwart_1": "#d8b88a", "thwart_2": "#d8b88a", "seat": "#d8b88a", "paddle": "#a0522d",
          "cradle_a": "#4a3020", "cradle_b": "#4a3020"}
result = Compound(children=list(parts.values()))
