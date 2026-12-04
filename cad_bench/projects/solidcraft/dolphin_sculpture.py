# DESIGN SPEC: DOLPHIN_SCULPTURE - a leaping dolphin in bronze on a walnut plinth, sculpted natively in SolidCraft
# (freeform: the body lofted through sections on planes square to a curved spine - the beak, the melon, the girth,
# the tail stock - the dorsal fin, the flippers and the flukes lofted through NACA sections and fused on; eyes set
# in; a rod from the plinth into the belly; the inline design below is built once into a .sc a person opens and
# edits; the harness checks it like any program).
# Must do:
#   - a 320 mm dolphin arcing out of the water, its body ~ 20 % of its length thick;
#   - stand on its plinth without tipping (the bronze's centre of mass inside the plinth, with margin);
#   - the rod (12 mm bronze) carries the dolphin; the plinth walnut.
# Build: a spine (a smooth arc in XZ); at 11 stations along it an ellipse section on the plane square to the spine,
#   raised over the melon; lofted; the dorsal fin a loft of NACA 0012 sections from inside the back up, swept back;
#   the flippers the same, down and out; the flukes NACA sections spanning Y; all fused; the eyes small spheres cut;
#   the plinth a rounded block, the rod a cylinder up into the belly cut to the body.
# World: X along the dolphin (the beak toward +X), Z up, the plinth's bottom at z = 0.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

LEN = 320.0
BASE = (260.0, 120.0, 40.0)                    # plinth: length, width, height
ROD_R = 6.0
LIFT = 150.0                                   # the spine's lowest point above the plinth's top


def spine(s):
    """a point on the spine, s from 0 (the beak) to 1 (the tail stock): an arc leaping out (beak up and forward)"""
    a = math.radians(-58.0 + 118.0 * s)        # the arc's angle: rising at the beak, falling at the tail
    r = LEN / math.radians(118.0)
    return (r * math.sin(-a) * 0.95 + 20.0, 0.0, BASE[2] + LIFT + r * (math.cos(a) - math.cos(math.radians(2.0))) * 0.9)


def tangent(s, h=1e-3):
    p, q = spine(max(0.0, s - h)), spine(min(1.0, s + h))
    d = [b - a for a, b in zip(p, q)]
    m = math.sqrt(sum(c * c for c in d))
    return [c / m for c in d]


# body stations: s, half width (Y), half height (in the arc's plane), raise over the spine (dorsal)
BODY = [(0.0, 2.5, 2.5, 0.0), (0.035, 5.0, 4.5, 0.0), (0.075, 7.0, 6.5, -0.5), (0.1, 11.0, 12.0, 4.0),
        (0.15, 18.0, 21.0, 6.5), (0.24, 26.0, 30.0, 5.0), (0.38, 31.0, 35.0, 3.0), (0.52, 28.0, 32.0, 1.0),
        (0.66, 20.0, 25.0, 0.0), (0.8, 10.0, 17.0, 0.0), (0.92, 5.0, 9.0, 0.0), (1.0, 3.5, 5.0, 0.0)]   # (a short
#   rostrum, then the melon rising over it)


def half_width(s):
    for (s0, a0, _, _), (s1, a1, _, _) in zip(BODY, BODY[1:]):
        if s0 <= s <= s1:
            return a0 + (a1 - a0) * (s - s0) / (s1 - s0)
    return BODY[-1][1]


def frame(s):
    """origin, lateral, and the up direction in the arc's plane (square to the spine) at s"""
    t = tangent(s)
    up = [-t[2], 0.0, t[0]]                    # the tangent turned 90 deg in XZ (toward the back)
    if up[2] < 0:
        up = [-c for c in up]
    return spine(s), [0.0, 1.0, 0.0], up


def at(s, dy=0.0, dup=0.0):
    o, lat, up = frame(s)
    return tuple(o[i] + dy * lat[i] + dup * up[i] for i in range(3))


def design(d):
    secs = []
    for s, a, b, raise_ in BODY:
        o, lat, up = frame(s)
        origin = [o[i] + raise_ * up[i] for i in range(3)]
        secs.append(({"origin": origin, "x_dir": lat, "y_dir": up}, ("ellipse", a, b)))
    d.loft("dolphin", secs)
    # the dorsal fin: NACA sections on planes square to "up", from inside the back up, swept back and leaning aft
    s0 = 0.46
    o, lat, up = frame(s0)
    t = tangent(s0)
    fwd = t                                    # the chord's direction: toward the tail (the spine runs beak -> tail)
    fin = []
    for h, chord, back in ((26.0, 70.0, 0.0), (46.0, 50.0, 20.0), (60.0, 26.0, 40.0), (70.0, 8.0, 58.0)):   # (falcate)
        org = [o[i] + h * up[i] + back * fwd[i] for i in range(3)]
        fin.append(({"origin": org, "x_dir": fwd, "y_dir": lat}, ("airfoil", "0012", chord, 0.0)))
    d.fuse("dolphin", d.loft(None, fin))
    # the flippers: down and out from the chest, swept back
    s1 = 0.27
    o, lat, up = frame(s1)
    t = tangent(s1)
    for sg in (-1, 1):
        fl = []
        for out, down, chord, back in ((14.0, -14.0, 40.0, 0.0), (36.0, -26.0, 26.0, 16.0), (52.0, -34.0, 10.0, 34.0)):
            org = [o[i] + sg * out * lat[i] + down * up[i] + back * t[i] for i in range(3)]
            # the section's plane: the chord along the spine, the thickness square to it and to the span
            n = [sg * 0.8 * lat[i] - 0.6 * up[i] for i in range(3)]          # (the span: out and down)
            yd = [n[1] * t[2] - n[2] * t[1], n[2] * t[0] - n[0] * t[2], n[0] * t[1] - n[1] * t[0]]
            fl.append(({"origin": org, "x_dir": list(t), "y_dir": yd}, ("airfoil", "0012", chord, 0.0)))
        d.fuse("dolphin", d.loft(None, fl))
    # the flukes: NACA sections across Y at the tail stock, swept back
    o, lat, up = frame(0.985)
    t = tangent(0.985)
    xz = lambda org: {"origin": list(org), "x_dir": list(t), "y_dir": list(up)}
    fk = []
    for y, chord, back in ((-58.0, 16.0, 44.0), (-30.0, 40.0, 20.0), (0.0, 52.0, 0.0), (30.0, 40.0, 20.0), (58.0, 16.0, 44.0)):
        org = [o[i] + y * lat[i] + (back - 14.0) * t[i] for i in range(3)]
        fk.append((xz(org), ("airfoil", "0012", chord, 0.0)))
    d.fuse("dolphin", d.loft(None, fk))
    # the eyes: small dimples each side behind the beak
    for sg in (-1, 1):
        d.cut("dolphin", d.sphere(None, 2.8, at(0.13, sg * 0.97 * half_width(0.13), -3.0)))
    # the plinth and the rod into the belly
    d.rounded_rect("plinth", BASE[0], BASE[1], 18.0, BASE[2], center=(ROD_AT[0], 0.0))
    d.edge_break("plinth", 4.0)
    rod = d.cylinder("rod", ROD_R, ROD_AT[1] - BASE[2], (ROD_AT[0], 0.0, BASE[2]))
    d.cut("rod", "dolphin", keep_tools=True)


def _belly(s):
    """the belly's lowest point at s (the spine less the half height, along "up")"""
    _, a, b, r = min(BODY, key=lambda q: abs(q[0] - s))
    o, lat, up = frame(s)
    return [o[i] + (r - b) * up[i] for i in range(3)]


_b = _belly(0.52)
ROD_AT = (_b[0], _b[2] + 14.0)                 # (x, the rod's top: 14 mm up into the body)

SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"length_mm": LEN, "girth_ratio": round(2 * max(b for _, a, b, r in BODY) / LEN, 3)}
REQUIRE = [{"output": "girth_ratio", "min": 0.18, "max": 0.26, "why": "a dolphin's proportions"}]
INTENT = "styled"
MATERIALS = {"dolphin": "bronze", "rod": "bronze", "plinth": "walnut"}
PROCESS = {"dolphin": "cast"}
JOINS = [["rod", "dolphin", "brazed into the belly"], ["rod", "plinth", "set in a bore, epoxied"]]
SUPPORT = {"feet": ["plinth"], "margin": 10}
COLORS = {"dolphin": "#8c6a3f", "rod": "#7a5c36", "plinth": "#4a3020"}
result = Compound(children=list(parts.values()))
