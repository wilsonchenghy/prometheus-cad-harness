# DESIGN SPEC: SEA_SERPENT - a sea serpent rising from the water, a cast sculpture, sculpted natively in SolidCraft
# (freeform: the body two scdesign.limbs along a sine-wave spine - the tail thickening, the body narrowing to the
# neck - cut at the waterline so only its humps show; the head lofted through ellipses square to its gaze with two
# swept-back horns and eyes; spikes along each hump's crest; the water a rounded oval slab; the inline design below
# is built once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - ~420 mm long, the head ~130 mm over the water, two humps and the neck;
#   - the humps and the neck standing on the water (each touching it), stable;
#   - one bronze casting on a resin "water" base.
# Build: the spine a sine wave in x with a slight meander in y, rising into the neck; the tail limb 4 -> 18 mm, the
#   body limb 18 -> 13 mm overlapping it; the head a loft of 4 ellipses along the gaze; horns limbs; spikes short
#   limbs from inside each crest outward; everything below the waterline cut away; the water an oval slab.
# World: Z up, the water's top at z = 12, X along the serpent (the head toward +X).

import math

from build123d import *
from pcad import *
import scdesign
import scraft

WATER_Z = 12.0
WATER = (230.0, 120.0)                         # the slab's half length, half width


def spine(x):
    z = WATER_Z + 2.0 + 36.0 * math.sin(2 * math.pi * (x + 215.0) / 170.0 - math.pi / 2 + 0.5)   # (period 170, amplitude
    #   36: the crests' radius of curvature ~21 mm, more than the body's 15; at 120 / 42 it was 9 and the loft folded)
    return (x, 12.0 * math.sin(x / 70.0), z)


TAIL = [spine(x) for x in range(-215, -60, 15)]
BODY = [spine(x) for x in range(-75, 66, 15)] + [(90.0, 0.0, 40.0), (115.0, 0.0, 85.0), (132.0, 0.0, 122.0),
                                                 (140.0, 0.0, 145.0)]   # (the neck rising from the last trough)

def design(d):
    d.limb("serpent", TAIL, 4.0, 15.0, n=8, aspect=0.9)
    d.fuse("serpent", d.limb(None, BODY, 15.0, 12.0, n=12, aspect=0.9))
    # the head: along its gaze from the neck's end, forward and a little down
    N = BODY[-1]
    g = (0.85, 0.0, -0.3)
    m = math.sqrt(sum(c * c for c in g))
    g = [c / m for c in g]
    up = [-g[2], 0.0, g[0]]
    pl = lambda s: {"origin": [N[0] + s * g[0], 0.0, N[2] + s * g[2]], "x_dir": [0.0, 1.0, 0.0], "y_dir": up}
    d.fuse("serpent", d.loft(None, [(pl(-8.0), ("ellipse", 13.0, 13.0)), (pl(14.0), ("ellipse", 17.0, 18.0)),
                                    (pl(38.0), ("ellipse", 11.0, 10.0)), (pl(56.0), ("ellipse", 5.0, 4.5))]))
    for sy in (-1, 1):
        top = (N[0] + 6.0 * g[0] + 12.0 * up[0], sy * 8.0, N[2] + 6.0 * g[2] + 12.0 * up[2])
        d.fuse("serpent", d.limb(None, [top, (top[0] - 18.0, sy * 16.0, top[2] + 14.0), (top[0] - 40.0, sy * 20.0, top[2] + 18.0)],
                                 4.5, 1.2, n=4))
        d.fuse("serpent", d.sphere(None, 4.5, (N[0] + 22.0 * g[0] + 6.0 * up[0], sy * 13.0, N[2] + 22.0 * g[2] + 6.0 * up[2])))
    # spikes along each hump's crest (above the water)
    for x in range(-200, 130, 10):
        p = spine(float(x))
        if p[2] < WATER_Z + 30.0:
            continue
        d.fuse("serpent", d.limb(None, [(p[0], p[1], p[2] + 8.0), (p[0] - 4.0, p[1], p[2] + 20.0), (p[0] - 9.0, p[1], p[2] + 28.0)],
                                 5.0, 0.8, n=3))
    # the waterline: everything below it cut away; the water
    d.cut("serpent", d.box_corner(None, (700.0, 400.0, 200.0), (-350.0, -200.0, WATER_Z - 200.0)))
    for k, piece in enumerate(sorted(p for p in d.pieces("serpent") if p != "serpent")):
        d.rename(piece, "tail_hump" if k == 0 else f"hump_{k + 1}")   # (each hump above the water its own casting)
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("water", [(xy(0.0), ("ellipse", WATER[0], WATER[1])), (xy(WATER_Z), ("ellipse", WATER[0], WATER[1]))])


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"length_mm": round(BODY[-1][0] + 56.0 - TAIL[0][0], 1), "head_height_mm": round(BODY[-1][2] - WATER_Z, 1)}
INTENT = "styled"
MATERIALS = {"tail_hump": "bronze", "serpent": "bronze", "water": "resin, tinted gloss"}
PROCESS = {"serpent": "cast", "tail_hump": "cast"}
JOINS = [["serpent", "water", "set into it"], ["tail_hump", "water", "set into it"]]
SUPPORT = {"feet": ["water"], "margin": 10}
COLORS = {"tail_hump": "#4a6a3a", "serpent": "#4a6a3a", "water": "#2a6a8a"}
result = Compound(children=list(parts.values()))
