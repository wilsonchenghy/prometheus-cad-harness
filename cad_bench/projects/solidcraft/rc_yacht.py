# DESIGN SPEC: RC_YACHT - a 650 mm radio-sailing yacht, sculpted natively in SolidCraft (freeform: the hull lofted
# along X through 12 closed spline stations - a fine bow, the beam carried aft to a transom, rocker in the keel line -
# and hollowed; a NACA fin keel with a lead bulb; a balanced NACA rudder turning on its stock; the sails cambered
# surfaces thickened; the inline design below is built once into a .sc a person opens and edits; the harness checks
# it like any program).
# Must do:
#   - 650 mm long, ~160 mm beam, a fin keel ~270 mm deep with a lead bulb low down (righting moment);
#   - the rudder turns +-30 deg on its stock without touching the hull; the boom (with the mainsail) swings +-45 deg;
#   - a hull with 3 mm walls open under a deck with a hatch, the mast stepped through the deck;
#   - sails with camber (~8 % of the chord), the jib set on a forestay.
# Build: the hull a loft through closed station curves (a U below the waterline, topsides up past the deck line),
#   the fin keel lofted through NACA 0010 sections and fused to it, a cavity lofted a wall in and cut (open above),
#   then split at the deck line: below the hull, above the deck (a hatch cut in it); a rudder tube fused inside; the
#   bulb a revolved teardrop the fin's tip is cut to; the rudder lofted through NACA 0012 sections on a stock; mast,
#   boom and forestay tubes; each sail a surface through horizontal cambered curves, thickened 1 mm.
# World: X from the bow (x = 0) aft, Y to port, Z up from the waterline.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

L, B_MAX, D_MAX = 650.0, 80.0, 44.0            # length, half beam, canoe-body depth below the waterline
DECK_Z = 34.0                                  # the deck line (the split between hull and deck)
WALL = 3.0
KEEL = {"x": 250.0, "root": 92.0, "tip": 70.0, "depth": 270.0, "sweep": 22.0}
BULB = {"len": 175.0, "r": 24.5}
RUDDER = {"x": 590.0, "root": 56.0, "tip": 42.0, "depth": 115.0, "stock_r": 3.0}
MAST = {"x": 235.0, "r": 6.0, "h": 900.0}
BOOM_Z, BOOM_LEN = DECK_Z + 50.0, 255.0
STAND_Z, STAND_X = -330.0, (150.0, 470.0)       # the stand's base (its bottom) and posts
RUDDER_DEG = 0.0                               # MOTION
BOOM_DEG = 0.0                                 # MOTION


def half_beam(x):
    u = x / L
    if u < 0.55:
        return max(2.5, B_MAX * math.sin(0.5 * math.pi * u / 0.55) ** 0.75)
    return B_MAX * (1 - 0.32 * ((u - 0.55) / 0.45) ** 2)


def depth(x):
    u = x / L
    return 6.0 + (D_MAX - 6.0) * math.sin(math.pi * min(1.0, u ** 0.85)) ** 0.9 if u < 0.98 else 8.0


def station(x, inset=0.0, top=DECK_Z + 9.0):
    """a closed station curve in (y, z): a U below the waterline, the topsides up to ``top``"""
    b, dz = half_beam(x) - inset, depth(x) - inset
    lower = [(b * math.sin(math.radians(p)), -dz * math.cos(math.radians(p)) ** 0.55) for p in (0, 25, 50, 70, 90)]
    right = lower + [(b * 0.985, 0.55 * DECK_Z), (b * 0.96, top), (b * 0.45, top + 2.0)]
    pts = right + [(0.0, top + 2.3)] + [(-y, z) for y, z in reversed(right[1:])]
    return pts


XS = [3.0, 25.0, 60.0, 110.0, 170.0, 240.0, 310.0, 380.0, 450.0, 520.0, 590.0, 647.0]


def keel_section(z):
    t = min(1.0, max(0.0, -z / KEEL["depth"]))
    chord = KEEL["root"] + (KEEL["tip"] - KEEL["root"]) * t
    return KEEL["x"] + KEEL["sweep"] * t, chord


def bulb_axis():
    return (KEEL["x"] + KEEL["sweep"] - 40.0, -KEEL["depth"] - BULB["r"] + 6.0)


def bulb_r(t):
    """the bulb's radius at t (0 nose .. 1 tail): a teardrop"""
    return BULB["r"] * math.sin(math.pi * min(max(t, 0.0), 1.0) ** 0.7) * (1 - 0.25 * t)


def sail_curve(x0, x1, z, camber=0.08, n=7, luff_y=0.0):
    """a horizontal cambered curve from the luff (x0) to the leech (x1) at height z"""
    c = x1 - x0
    return [(x0 + c * k / (n - 1), luff_y + camber * c * 4 * (k / (n - 1)) * (1 - k / (n - 1)) * (1.15 - 0.3 * k / (n - 1)), z)
            for k in range(n)]


def design(d):
    d.param("RUDDER", "0 deg", comment="the rudder turned (MOTION)")
    d.param("BOOM", "0 deg", comment="the boom and mainsail swung (MOTION)")
    yz = lambda x: {"origin": [x, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    xy = lambda x, z: {"origin": [x, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("hull", [(yz(x), ("spline", station(x))) for x in XS])
    d.copy("hull", "_outer")                   # (the stand's cradles are cut to it)
    # the fin keel: NACA 0010 sections from inside the hull's bottom down (the leading edge swept back)
    zs = [-depth(KEEL["x"]) + 12.0, -120.0, -KEEL["depth"]]
    fin = d.loft(None, [(xy(keel_section(z)[0], z), ("airfoil", "0010", keel_section(z)[1], 0.0)) for z in zs])
    d.fuse("hull", fin)
    d.cut("hull", d.box_corner(None, (L + 20.0, 300.0, 40.0), (-10.0, -150.0, DECK_Z)))   # (split at the deck line)
    # the cavity: the stations a wall in, closed under a sheer plate at the deck line (open above, the hull's rim at
    #   the deck line - a ring - did not tessellate closed, and every check of it fell back to exact geometry)
    cx = [x for x in XS if half_beam(x) > WALL + 6.0 and depth(x) > WALL + 6.0 and x < XS[-1] - WALL - 1.0]
    cav = d.loft(None, [(yz(x), ("spline", station(x, WALL, DECK_Z - 6.0))) for x in cx[:-1]] +
                 [(yz(XS[-1] - WALL), ("spline", station(XS[-1] - WALL, WALL, DECK_Z - 6.0)))])
    d.cut("hull", cav)
    # split at the deck line: the deck the loft's top above it (crowned), the hull below
    deck = d.loft("deck", [(yz(x), ("spline", station(x))) for x in XS])
    d.intersect("deck", d.box_corner(None, (L + 20.0, 300.0, 40.0), (-10.0, -150.0, DECK_Z)))
    d.cut("deck", d.rounded_rect(None, 130.0, 56.0, 14.0, 20.0, center=(400.0, 0.0), z0=DECK_Z - 5.0))   # the hatch
    # the rudder tube inside the hull, from the bottom up to the deck; the stock's bore through both
    xr = RUDDER["x"]
    d.fuse("hull", d.cylinder(None, 6.0, DECK_Z + depth(xr), (xr, 0.0, -depth(xr))))
    d.cut("hull", d.cylinder(None, RUDDER["stock_r"], DECK_Z + depth(xr) + 20.0, (xr, 0.0, -depth(xr) - 10.0)))
    # the bulb: a revolved teardrop along X; the fin's tip cut to its surface
    bx, bz = bulb_axis()
    yzp = lambda x: {"origin": [x, 0.0, bz], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.loft("bulb", [(yzp(bx + BULB["len"] * k / 10), max(1.2, bulb_r(k / 10))) for k in range(11)])   # (a loft of
    #   circles with small tips: revolved, the profile's points on the axis left a seam that did not tessellate closed)
    d.cut("hull", "bulb", keep_tools=True)
    # the rudder: NACA 0012 sections (balanced: turning about 25 % of its chord) on a stock up through the tube
    top = min(-depth(x) for x in (xr - 20.0, xr, xr + 40.0)) - 3.0
    d.loft("rudder", [(xy(xr, z), ("airfoil", "0012", c, 0.25)) for z, c in
                      ((top, RUDDER["root"]), (top - RUDDER["depth"], RUDDER["tip"]))])
    d.fuse("rudder", d.cylinder(None, RUDDER["stock_r"], DECK_Z - top, (xr, 0.0, top - 1.0)))
    d.move(["rudder"], axis=(0, 0, 1), origin=(xr, 0.0, 0.0), angle="RUDDER")
    # the mast stepped in the deck; the boom; the forestay
    mx = MAST["x"]
    d.cut("deck", d.cylinder(None, MAST["r"], 30.0, (mx, 0.0, DECK_Z - 5.0)))
    d.cylinder("mast", MAST["r"], MAST["h"], (mx, 0.0, DECK_Z))
    d.cylinder("boom", 4.0, BOOM_LEN, (mx + MAST["r"], 0.0, BOOM_Z), axis="X")
    head = (mx - MAST["r"] - 1.0, 0.0, DECK_Z + 660.0)
    tack = (32.0, 0.0, DECK_Z + 12.5)
    d.pipe3d("forestay", [tack, tuple((a + b) / 2 for a, b in zip(tack, head)), head], 2.0)
    # the mainsail: horizontal cambered curves from the mast to the leech (a little roach), thickened 1 mm
    zs = [BOOM_Z + 4.3 + (MAST["h"] - 70.0 - BOOM_Z) * k / 6 for k in range(7)]
    curves = [sail_curve(mx + MAST["r"] + 0.3, mx + MAST["r"] + 0.3 + (BOOM_LEN - 12.0) * (1 - k / 6.6) ** 0.9 + 4.0, z)
              for k, z in enumerate(zs)]
    d.surface_loft("main_srf", curves, closed=False)
    d.thicken("mainsail", "main_srf", 1.0)        # (one side: SolidCraft 0.52 refuses the symmetric
    #   thicken of this surface - "the approximation is 3.7e-4 from the surface, above the tolerance 2e-4")
    d.remove("main_srf")
    d.move(["boom", "mainsail"], axis=(0, 0, 1), origin=(mx, 0.0, 0.0), angle="BOOM")
    # the jib: from the forestay aft, its foot clear of the deck
    def luff(t):
        return tuple(a + (b - a) * t for a, b in zip(tack, head))
    js = []
    for k in range(6):
        t = 0.04 + 0.86 * k / 5
        x0, _, z = luff(t)
        x0 += 1.35                             # (the stay's radius clear, 0.3 mm)
        clew = 205.0 - 25.0 * t
        js.append(sail_curve(x0, max(x0 + 12.0, x0 + (clew - x0) * (1 - t) ** 0.6), z, camber=0.07))
    d.surface_loft("jib_srf", js, closed=False)
    d.thicken("jib", "jib_srf", 1.0)
    d.remove("jib_srf")
    # the display stand: a base board, two posts whose cradles are cut to the hull's outside
    d.rounded_rect("stand", 340.0, 130.0, 20.0, 12.0, center=(310.0, 0.0), z0=STAND_Z)
    for x in STAND_X:
        post = d.box_corner(None, (28.0, 84.0, -12.0 - STAND_Z - 12.0), (x - 14.0, -42.0, STAND_Z + 12.0))
        d.cut(post, "_outer", keep_tools=True)
        d.fuse("stand", post)
    d.remove("_outer")


SC = scdesign.build_once(design)
parts = scraft.parts(SC, RUDDER=f"{float(RUDDER_DEG)} deg", BOOM=f"{float(BOOM_DEG)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
BULB_VOL = sum(math.pi * bulb_r(k / 100) ** 2 * BULB["len"] / 100 for k in range(100))
OUTPUTS = {"length_mm": L, "beam_mm": 2 * B_MAX, "draft_mm": KEEL["depth"] + 2 * BULB["r"] - 6.0,
           "bulb_g": round(BULB_VOL * 11.34e-3), "sail_height_mm": MAST["h"]}
REQUIRE = [{"output": "bulb_g", "min": 1500.0, "why": "a righting moment for a 650 mm boat"}]
INTENT = "styled"
MOTION = [{"param": "RUDDER_DEG", "range": [-30.0, 30.0], "steps": 4, "unit": "deg"},
          {"param": "BOOM_DEG", "range": [-45.0, 45.0], "steps": 4, "unit": "deg"}]
JOINTS = [{"name": "rudder", "part": "rudder", "axis": [[RUDDER["x"], 0, 0], [0, 0, 1]], "range": [-30, 30]},
          {"name": "boom", "part": "boom", "axis": [[MAST["x"], 0, 0], [0, 0, 1]], "range": [-45, 45],
           "carry": ["mainsail"]}]
MATERIALS = {"stand": "walnut", "hull": "epoxy composite, white gelcoat", "deck": "plywood, 1.5 mm", "bulb": "lead", "rudder": "epoxy composite",
             "mast": "carbon tube", "boom": "carbon tube", "forestay": "steel wire", "mainsail": "polyester film",
             "jib": "polyester film"}
SUPPORT = {"feet": ["stand"], "margin": 10}
JOINS = [["hull", "stand", "rests in its cradles"], ["deck", "hull", "glued on the sheer"], ["bulb", "hull", "bolted to the fin"],
         ["rudder", "hull", "its stock in the tube"], ["mast", "deck", "stepped through the deck"],
         ["boom", "mast", "gooseneck"], ["mainsail", "mast", "luff on the mast"], ["mainsail", "boom", "foot on the boom"],
         ["forestay", "mast", "at the hounds"], ["forestay", "deck", "at the bow"], ["jib", "forestay", "hanked on"]]
COLORS = {"stand": "#5a3d2b", "hull": "#f2f2f2", "deck": "#c49a6c", "bulb": "#3a3a3a", "rudder": "#f2f2f2", "mast": "#222222",
          "boom": "#222222", "forestay": "#999999", "mainsail": "#e8e8e0", "jib": "#e8e8e0"}
result = Compound(children=list(parts.values()))
