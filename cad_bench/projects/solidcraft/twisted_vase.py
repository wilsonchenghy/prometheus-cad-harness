# DESIGN SPEC: TWISTED_VASE - a 250 mm flower vase, sculpted natively in SolidCraft (freeform: a loft through
# rounded-triangle spline sections that turn and swell as they rise, hollowed by a cavity lofted the same way a wall
# in; the inline design below is built once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - hold at least 1.2 L of water, the opening 60 mm or more across for a bunch of stems;
#   - stand without tipping when full and knocked (its base wide enough for the centre of mass, a heavy floor);
#   - print in PETG in vase-like walls of 2.4 mm with no supports: no wall leans out more than 45 deg.
# Build: 9 sections, each a three-lobed rounded triangle (a spline through 12 points), turned TWIST / 8 degrees more
#   than the one below and scaled by the vase's profile (narrow foot, full belly, waist, flared lip); lofted; a cavity
#   lofted through the same sections a wall in, from the floor up past the lip; the floor 6 mm.
# World: Z up, the vase standing on XY.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

H = 250.0                                        # (fits a 256 mm print bed upright: at 300 it fit none, Nov 29)
TWIST = 120.0                                    # deg, the turn from the foot to the lip
PROFILE = [(round(z * 250 / 300, 2), r) for z, r in [(0.0, 52.0), (40.0, 66.0), (95.0, 78.0), (150.0, 70.0), (200.0, 50.0),
           (235.0, 42.0), (262.0, 44.0), (285.0, 52.0), (300.0, 58.0)]]          # (z, mean radius): foot, belly, waist, flared lip
LOBE = 0.16                                      # how three-lobed a section is (0: round)
WALL, FLOOR = 2.4, 6.0


def section(r, turn, n=12, grow=0.0):
    """a rounded triangle of mean radius r turned ``turn`` degrees (a spline through n points), grown by ``grow``"""
    pts = []
    for k in range(n):
        t = 2 * math.pi * k / n
        rr = r * (1 + LOBE * math.cos(3 * t)) + grow
        a = t + math.radians(turn)
        pts.append((rr * math.cos(a), rr * math.sin(a)))
    return pts


def r_at(z):
    for (z0, r0), (z1, r1) in zip(PROFILE, PROFILE[1:]):
        if z0 <= z <= z1:
            return r0 + (r1 - r0) * (z - z0) / (z1 - z0)
    return PROFILE[-1][1]


def design(d):
    pz = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("vase", [(pz(z), ("spline", section(r, TWIST * z / H))) for z, r in PROFILE])
    inner = [(FLOOR, r_at(FLOOR))] + [(z, r) for z, r in PROFILE if z > FLOOR + 10] + [(H + 2.0, PROFILE[-1][1] + 1.0)]
    cav = d.loft(None, [(pz(z), ("spline", section(r, TWIST * min(z, H) / H, grow=-WALL))) for z, r in inner])
    d.cut("vase", cav)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
_area = lambda r: 0.5 * sum(((r * (1 + LOBE * math.cos(3 * 2 * math.pi * k / 360)) - WALL) ** 2) * (2 * math.pi / 360)
                            for k in range(360))
FILL_Z = H - 25.0
CAPACITY_L = round(sum(_area(r_at(z)) for z in [FLOOR + i for i in range(int(FILL_Z - FLOOR))]) / 1e6, 3)
LIP_D = round(2 * (PROFILE[-1][1] * (1 - LOBE) - WALL), 1)                 # the opening's narrowest
OVERHANG_DEG = round(max(math.degrees(math.atan2(abs(r1 * (1 + LOBE) - r0 * (1 + LOBE)), z1 - z0))
                         for (z0, r0), (z1, r1) in zip(PROFILE, PROFILE[1:]) if r1 > r0), 1)
OUTPUTS = {"capacity_L": CAPACITY_L, "opening_mm": LIP_D, "overhang_deg": OVERHANG_DEG}
REQUIRE = [{"output": "capacity_L", "min": 1.2, "why": "a good bunch of flowers"},
           {"output": "opening_mm", "min": 60.0, "why": "room for the stems"},
           {"output": "overhang_deg", "max": 45.0, "why": "prints without supports"}]
INTENT = "styled"
MATERIALS = {"vase": "PETG"}
SUPPORT = {"feet": ["vase"], "margin": 20}
COLORS = {"vase": "#2a7f8f"}
result = Compound(children=list(parts.values()))
