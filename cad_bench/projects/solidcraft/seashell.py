# DESIGN SPEC: SEASHELL - a coiled shell sculpture in cast resin on a slate base, sculpted natively in SolidCraft
# (freeform: the shell a loft through circular sections on planes square to a logarithmic spiral, each section's
# radius in proportion to its distance from the coil's centre, so every whorl is the last one grown; the whorls kept
# apart; the opening a flared lip; the inline design below is built once into a .sc a person opens and edits; the
# harness checks it like any program).
# Must do:
#   - ~2.6 turns, ~120 mm across, the whorls never cutting into one another;
#   - standing upright on a slate base, the opening facing forward, stable;
# Build: the spiral r = A e^(B t) in XZ; at every 25 deg a circle of radius K r on the plane square to the spiral,
#   the last ones flaring; lofted; the base a rounded slab with a cradle cut to the shell.
# World: Z up, the coil in XZ, Y its thickness; the base's bottom at z = 0.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

A, B = 6.5, 0.135                              # the spiral r = A e^(B t)  (t in radians)
K = 0.3                                        # a section's radius over its distance from the centre
TURNS = 2.6
C = (0.0, 0.0, 70.0)                           # the coil's centre
BASE = (150.0, 90.0, 16.0)


def spiral(t):
    r = A * math.exp(B * t)
    return (C[0] + r * math.cos(t), 0.0, C[2] + r * math.sin(t)), r


def tangent(t, h=1e-4):
    (p, _), (q, _) = spiral(t - h), spiral(t + h)
    d = [b - a for a, b in zip(p, q)]
    m = math.sqrt(sum(c * c for c in d))
    return [c / m for c in d]


TS = [math.radians(25.0) * k for k in range(int(TURNS * 360 / 25) + 1)]


def design(d):
    secs = []
    for i, t in enumerate(TS):
        o, r = spiral(t)
        tv = tangent(t)
        flare = 1.0 + 0.35 * max(0, i - (len(TS) - 3)) / 2          # the lip flares over the last two sections
        n = [tv[2], 0.0, -tv[0]]                                    # in XZ, square to the spiral
        secs.append(({"origin": list(o), "x_dir": [0.0, 1.0, 0.0], "y_dir": n}, ("ellipse", K * r * flare * 0.85, K * r * flare)))
    d.loft("shell", secs)
    lo = min(spiral(t)[0][2] - K * spiral(t)[1] for t in TS)
    xs = [spiral(t)[0][0] + sg * K * spiral(t)[1] for t in TS for sg in (-1, 1)]
    d.rounded_rect("base", BASE[0], BASE[1], 20.0, lo + 6.0, center=((min(xs) + max(xs)) / 2, 0.0))   # (under the coil,
    #   its top 6 mm up the shell: the cradle)
    d.edge_break("base", 3.0)
    d.cut("base", "shell", keep_tools=True)                          # the cradle


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
GROWTH = math.exp(B * 2 * math.pi)             # a whorl's distance from the centre over the one inside it
GAP_RATIO = (GROWTH - 1) - K * (1 + GROWTH)    # the clearance between whorls over the inner whorl's r
OUTPUTS = {"turns": TURNS, "whorl_gap_ratio": round(GAP_RATIO, 3)}
REQUIRE = [{"output": "whorl_gap_ratio", "min": 0.0, "why": "the whorls do not cut into one another"}]
INTENT = "styled"
MATERIALS = {"shell": "cast resin, gloss", "base": "slate"}
JOINS = [["shell", "base", "in its cradle, bonded"]]
SUPPORT = {"feet": ["base"], "margin": 10}
COLORS = {"shell": "#e8c9a0", "base": "#2e3236"}
result = Compound(children=list(parts.values()))
