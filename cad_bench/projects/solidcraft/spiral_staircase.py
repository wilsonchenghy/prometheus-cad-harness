# DESIGN SPEC: SPIRAL_STAIRCASE - a 1:10 model of a spiral staircase, built natively in SolidCraft (freeform: sixteen
# wedge treads turned and raised round a column, a baluster on each, the handrail a tube swept along a helix through
# their tops, a landing at the top; the inline design below is built once into a .sc a person opens and edits; the
# harness checks it like any program).
# Must do:
#   - 16 treads over 300 deg, 18 mm rise each (180 mm at full scale), the stair 90 mm in radius (a 1.8 m stair);
#   - the handrail a continuous helix 90 mm over the treads' outer ends; everything one steel piece on a base, stable.
# Build: the column a cylinder; each tread a sector profile (12 .. 90 mm, 20 deg) extruded 5 mm, turned and raised; a
#   baluster cylinder up from each tread's outer end; the handrail pipe3d through points on the helix 90 mm above the
#   treads; the landing a quarter sector at the top; all fused; the base a disc.
# World: Z up from the base's top.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

N, STEP_DEG, RISE, R_IN, R_OUT, TREAD_T = 16, 20.0, 18.0, 12.0, 90.0, 5.0
RAIL_R, RAIL_H, BAL_R = 84.0, 90.0, 1.6
BASE = (115.0, 8.0)


def tread_z(k):
    return RISE * (k + 1) - TREAD_T


def design(d):
    top = tread_z(N) + TREAD_T + 20.0
    d.cylinder("stair", R_IN, top, (0.0, 0.0, 0.0))
    a = math.radians(STEP_DEG / 2 + 0.6)                     # (each tread overlaps the next a little)
    pts = [((R_IN - 1.0) * math.cos(t), (R_IN - 1.0) * math.sin(t)) for t in (-a, a)]
    pts = [pts[0]] + [(R_OUT * math.cos(t), R_OUT * math.sin(t)) for t in (-a, -a / 2, 0.0, a / 2, a)] + [pts[1]]
    for k in range(N):
        t = d.profile(None, pts, 0.0, TREAD_T, z0=tread_z(k))
        d.move([t], axis=(0, 0, 1), origin=(0.0, 0.0, 0.0), angle=k * STEP_DEG)
        d.fuse("stair", t)
        ang = math.radians(k * STEP_DEG)
        d.fuse("stair", d.cylinder(None, BAL_R, RAIL_H + 2.0, (RAIL_R * math.cos(ang), RAIL_R * math.sin(ang),
                                                                tread_z(k) + TREAD_T - 0.5)))
    # the landing: a quarter sector at the top, past the last tread
    land_z = tread_z(N)
    lp = [((R_IN - 1.0) * math.cos(t), (R_IN - 1.0) * math.sin(t)) for t in (math.radians(-10.0), math.radians(80.0))]
    land = [lp[0]] + [(R_OUT * math.cos(math.radians(t)), R_OUT * math.sin(math.radians(t))) for t in range(-10, 81, 15)] + [lp[1]]
    landing = d.profile(None, land, 0.0, TREAD_T, z0=land_z)
    d.move([landing], axis=(0, 0, 1), origin=(0.0, 0.0, 0.0), angle=N * STEP_DEG)
    d.fuse("stair", landing)
    # the handrail: a helix through the balusters' tops (and on over the landing's first baluster)
    helix = []
    for j in range(2 * N + 1):
        k = j / 2.0
        ang = math.radians(k * STEP_DEG)
        helix.append((RAIL_R * math.cos(ang), RAIL_R * math.sin(ang), tread_z(k) + TREAD_T + RAIL_H + 1.0))
    d.fuse("stair", d.pipe3d(None, helix, 2 * 3.0))
    d.cylinder("base", BASE[0], BASE[1], (0.0, 0.0, -BASE[1]))
    d.edge_break("base", 2.0)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"treads": N, "turn_deg": N * STEP_DEG, "rise_mm": RISE, "height_mm": round(tread_z(N) + TREAD_T, 1)}
INTENT = "styled"
MATERIALS = {"stair": "steel, black paint", "base": "oak"}
JOINS = [["stair", "base", "screwed"]]
SUPPORT = {"feet": ["base"], "margin": 10}
COLORS = {"stair": "#202224", "base": "#a07a50"}
result = Compound(children=list(parts.values()))
