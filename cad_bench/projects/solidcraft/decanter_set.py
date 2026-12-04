# DESIGN SPEC: DECANTER_SET - a wine decanter with its stopper and two glasses on a tray, made natively in SolidCraft
# (freeform: every glass a thin-walled revolve of its profile - the decanter's wide belly narrowing to a long neck, the
# glasses' bowls on stems and feet; the stopper a revolve seated in the neck; red wine in the decanter's belly, its
# surface level, cut to the glass; a walnut tray; the inline design below is built once into a .sc a person opens and
# edits; the harness checks it like any program).
# Must do:
#   - a 1.5 L decanter, 300 mm tall; glasses ~210 mm tall; 2.5 mm glass;
#   - the stopper seated on the neck's lip, the wine resting in the belly, everything standing on the tray, stable.
# Build: each glass a revolve of a closed (r, z) profile (outside up, inside down); the stopper a revolve whose
#   shoulder rests on the lip; the wine a revolve of the belly's inside to its level; the tray a rounded slab.
# World: Z up from the tray's top.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

T = 2.5
DEC = [(0.0, 0.0), (60.0, 0.0), (95.0, 10.0), (110.0, 35.0), (105.0, 60.0), (70.0, 95.0), (30.0, 130.0), (19.0, 170.0),
       (17.0, 260.0), (21.0, 280.0)]       # the decanter's outside (r, z), foot to lip
WINE_Z = 70.0
GLASS = [(0.0, 0.0), (36.0, 0.0), (36.0, 3.0), (6.0, 6.0), (4.0, 12.0), (3.5, 100.0), (8.0, 112.0), (34.0, 135.0),
         (42.0, 170.0), (38.0, 210.0)]     # a glass's outside, foot to rim


def shell(outside, t, base_t):
    """a closed profile: the outside up, the inside (t in) back down to the floor base_t up (the stem / base solid)"""
    r_at = lambda z: next(r0 + (r1 - r0) * (z - z0) / (z1 - z0) for (r0, z0), (r1, z1) in zip(outside, outside[1:])
                          if z0 <= z <= z1)
    ins = [(r - t, z) for r, z in outside[::-1] if z > base_t]
    return outside + ins + [(r_at(base_t) - t, base_t), (0.0, base_t)]


def solid_profile(outside):
    return outside + [(0.0, outside[-1][1])]


def design(d):
    # the decanter: glass t thick, its base 8 mm
    d.revolve("decanter", shell(DEC, T, 8.0))
    # the stopper: a ball on a tapered plug, its shoulder on the lip
    lip = DEC[-1]
    d.revolve("stopper", [(0.0, lip[1] - 15.0), (lip[0] - T - 1.5, lip[1] - 15.0), (lip[0] - T, lip[1]),
                          (lip[0] + 3.0, lip[1]), (lip[0] + 3.0, lip[1] + 4.0), (8.0, lip[1] + 8.0), (0.0, lip[1] + 8.0)])
    d.fuse("stopper", d.sphere(None, 22.0, (0.0, 0.0, lip[1] + 26.0)))
    d.cut("stopper", "decanter", keep_tools=True)   # (the plug fitted to the neck's inside)
    # the wine: the belly's outline up to its level, cut to the glass (what is left is the inside)
    r_at = lambda z: next(r0 + (r1 - r0) * (z - z0) / (z1 - z0) for (r0, z0), (r1, z1) in zip(DEC, DEC[1:]) if z0 <= z <= z1)
    d.revolve("wine", [(0.0, 8.0), (r_at(8.0), 8.0)] + [(r, z) for r, z in DEC if 8.0 < z < WINE_Z] +
              [(r_at(WINE_Z), WINE_Z), (0.0, WINE_Z)])
    d.cut("wine", "decanter", keep_tools=True)
    # two glasses
    for k, (gx, gy) in enumerate(((190.0, 60.0), (170.0, -90.0))):
        n = f"glass_{k + 1}"
        d.revolve(n, shell(GLASS, 1.6, 112.0))
        d.move([n], translate=(gx, gy, 0.0))
    # the tray
    d.rounded_rect("tray", 560.0, 340.0, 40.0, 14.0, center=(60.0, -15.0), z0=-14.0)
    d.edge_break("tray", 3.0)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
INTENT = "styled"
OUTPUTS = {"decanter_mm": DEC[-1][1], "glass_mm": GLASS[-1][1]}
MATERIALS = {"decanter": "glass", "stopper": "glass", "wine": "wine, tinted", "glass_1": "glass", "glass_2": "glass",
             "tray": "walnut, gloss lacquer"}
JOINS = [["stopper", "decanter", "seated on the lip"], ["wine", "decanter", "in it"], ["decanter", "tray", "stands on"],
         ["glass_1", "tray", "stands on"], ["glass_2", "tray", "stands on"]]
SUPPORT = {"feet": ["tray"], "margin": 10}
COLORS = {"decanter": "#eef4f6", "stopper": "#eef4f6", "wine": "#6a0a1a", "glass_1": "#eef4f6", "glass_2": "#eef4f6",
          "tray": "#4a2a18"}
result = Compound(children=list(parts.values()))
