# DESIGN SPEC: SADDLE_STOOL - a bar-height stool with a sculpted saddle seat, designed natively in SolidCraft
# (freeform: the seat is a surface lofted through five 3D curves and thickened; the legs are swept along curves; the
# inline design below is built once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - seat a person at 650 mm (a kitchen counter), the seat dished: the sides lower than the front and back ridge;
#   - carry a 1300 N sitter on the seat (EN 12520-style static load) without yielding, deflecting < 5 mm;
#   - stand without tipping on four splayed legs, feet wider than the seat;
#   - seat moulded in glass-filled nylon (PA6-GF30), 12 mm; legs 25 mm steel tube, bolted to the seat's bosses.
# Build: the seat's underside a smooth surface through five cross curves (x stations, each across the seat in y,
#   rising front and back, dipping at the sides, the planform rounded) thickened up 12 mm; four bosses under it; the
#   legs swept along splines from the bosses out to the floor; glides on the feet.
# World: Z up, the sitter facing +X.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

SEAT_Z = 650.0 - 12.0                     # the seat's underside at its centre
T = 12.0                                  # seat thickness
SX, SY = 190.0, 170.0                     # half length (x), half width (y)
LIFT, DIP = 30.0, 22.0                    # the saddle: front / back rise, side drop
LEG_R = 12.5                              # 25 mm tube
TOP = (110.0, 95.0)                       # leg tops (x, y) under the seat
FOOT = (250.0, 215.0)                     # feet on the floor
BOSS_H, BOSS_R = 14.0, 19.0
GLIDE_T, GLIDE_R = 8.0, 17.0


def surf_z(x, y):
    """the seat's underside: a saddle"""
    return SEAT_Z + LIFT * (x / SX) ** 2 - DIP * (y / SY) ** 2


def half_width(x):
    """the planform: rounded, a little narrower at the front"""
    return SY * math.sqrt(max(0.05, 1 - (abs(x) / (SX * 1.04)) ** 4)) * (1 - 0.06 * x / SX)


XS = [-SX + 2 * SX * k / 6 for k in range(7)]               # seven cross curves


def cross(x, n=11):
    w = half_width(x)
    xb = x * (1 - 0.05 * (1 - (0.0) ** 2))
    return [(x - (abs(x) / SX) * 14.0 * (1 - (k / (n - 1) * 2 - 1) ** 2) * (1 if x > 0 else -1) * 0,
             -w + 2 * w * k / (n - 1), surf_z(x, -w + 2 * w * k / (n - 1))) for k in range(n)]


RIM_R = (4.0, 2.0, 1.0)


def _top_rim(e):
    """an edge of the seat's top face's outline: on the top surface (a thickness above the underside), round its rim"""
    x, y, z = e["mid"]
    return abs(z - (surf_z(x, y) + T)) < 1.5 and math.hypot(x / SX, y / SY) > 0.6


def leg_path(sx, sy):
    """a leg from under its boss out and down to its foot (a gentle outward bow), in its own vertical plane"""
    top = (sx * TOP[0], sy * TOP[1], surf_z(sx * TOP[0], sy * TOP[1]) - BOSS_H)
    foot = (sx * FOOT[0], sy * FOOT[1], GLIDE_T)
    mid = tuple(0.5 * (a + b) for a, b in zip(top, foot))
    mid = (mid[0] + sx * 12.0 * TOP[0] / math.hypot(*TOP), mid[1] + sy * 12.0 * TOP[1] / math.hypot(*TOP), mid[2])
    return [top, mid, foot]


def design(d):
    d.surface_loft("seat_surface", [cross(x) for x in XS], closed=False)
    d.thicken("seat", "seat_surface", T)
    d.remove("seat_surface")                              # (thicken keeps the surface it grew from)
    rim = [e["mid"] for e in d.edges("seat") if _top_rim(e)]
    for r in RIM_R:                                       # the seat's top rim rounded: the largest SolidCraft can
        try:                                              # (its fillet solver fails at 2 mm and more on this
            d.fillet("seat", rim, r)                      #  thickened freeform edge, Nov 29)
            break
        except scraft.SolidCraftError as e:
            d.notes.append(f"seat rim at {r} mm: {str(e)[-120:]}")
    for sx in (-1, 1):
        for sy in (-1, 1):
            x, y = sx * TOP[0], sy * TOP[1]
            z0 = surf_z(x, y)
            boss = d.cylinder(None, BOSS_R, BOSS_H + 3.0, (x, y, z0 - BOSS_H))      # up into the seat
            d.fuse("seat", boss)
            n = f"leg_{'f' if sx > 0 else 'r'}{'l' if sy > 0 else 'r'}"
            d.sweep(n, LEG_R, leg_path(sx, sy), smooth=True)
            fx, fy = sx * FOOT[0], sy * FOOT[1]
            g = d.cylinder(f"glide_{n[4:]}", GLIDE_R, GLIDE_T, (fx, fy, 0.0))
            d.cut(g, n, keep_tools=True)                  # its socket: the tube's slanted end


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
SEAT_TOP = round(surf_z(0, 0) + T, 1)
OUTPUTS = {"seat_height_mm": SEAT_TOP, "saddle_mm": LIFT + DIP}
REQUIRE = [{"output": "seat_height_mm", "min": 630, "max": 670, "why": "a kitchen-counter stool"}]
INTENT = "styled"
LEGS = [f"leg_{a}{b}" for a in "fr" for b in "lr"]
MATERIALS = {"seat": "PA6-GF30", **{n: "steel" for n in LEGS}, **{f"glide_{n[4:]}": "TPU" for n in LEGS}}
JOINS = [*[[n, "seat", "bolted (M8 into the boss's insert)"] for n in LEGS],
         *[[f"glide_{n[4:]}", n, "pressed into the tube"] for n in LEGS]]
PURCHASED = [f"glide_{n[4:]}" for n in LEGS]
SUPPORT = {"feet": [f"glide_{n[4:]}" for n in LEGS], "margin": 30}
STRUCTURE = [{"part": "seat", "material": {"E": 9000, "yield": 120}, "safety": 2.0,
              "fixed": [{"box": [[sx * TOP[0] - BOSS_R, sy * TOP[1] - BOSS_R, surf_z(sx * TOP[0], sy * TOP[1]) - BOSS_H - 1],
                                 [sx * TOP[0] + BOSS_R, sy * TOP[1] + BOSS_R, surf_z(sx * TOP[0], sy * TOP[1]) - BOSS_H + 2]]}
                        for sx in (-1, 1) for sy in (-1, 1)],
              "loads": [{"at": [0.0, 0.0, surf_z(0, 0) + T], "r": 90, "force": [0, 0, -1300]}],
              "max_deflection_mm": 5.0, "name": "seat 1300 N"}]
COLORS = {"seat": "#c0392b", **{n: "#2b2b2b" for n in LEGS}, **{f"glide_{n[4:]}": "#555555" for n in LEGS}}
result = Compound(children=list(parts.values()))
