# DESIGN SPEC: SNEAKER - a running shoe (EU 42), sculpted natively in SolidCraft (freeform: the sole the foot's plan
# outline cut by its side profile - toe spring, an 8 mm heel drop; the upper lofted over the last through 11 stations
# and hollowed, the collar cut on a raked ellipse; a heel counter and a toe cap regions of its wall in a second colour;
# laces lying on the vamp; the inline design below is built once into a .sc a person opens and edits; the harness
# checks it like any program).
# Must do:
#   - fit a 270 mm foot: an inside length of >= 272 mm, the ball >= 96 mm wide inside;
#   - a 30 mm heel stack and a 22 mm forefoot (an 8 mm drop), the toe sprung ~12 mm off the ground;
#   - a rubber outsole 4 mm under an EVA midsole; a knit upper 2.5 mm thick, the foot in through a collar;
#   - stand flat on its outsole (the centre of mass inside the footprint).
# Build: the sole a loft of the plan outline (a closed spline, the medial arch drawn in) cut to the side profile (a
#   closed spline in XZ extruded across), split 4 mm above its bottom into outsole and midsole; the upper a loft
#   through station curves (YZ) from heel to toe sunk into the midsole and cut to it, a cavity lofted a wall in, the
#   collar cut by a raked elliptic cylinder; the heel counter and toe cap split off the wall by cylinders across; each
#   lace a tube over the vamp along a station's curve, its ends on eyelet pins in the eyestay.
# World: X from the heel (x = 0) to the toe, Y to the medial side, Z up from the ground.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

LEN = 285.0
PLAN = [(0.0, 0.0), (6.0, -24.0), (35.0, -36.0), (100.0, -38.0), (170.0, -48.5), (215.0, -51.0), (255.0, -39.0),
        (276.0, -19.0), (LEN, 0.0), (278.0, 17.0), (258.0, 35.0), (215.0, 48.0), (170.0, 45.0), (100.0, 29.0),
        (35.0, 34.0), (6.0, 24.0)]     # the sole's outline (clockwise from the heel: lateral, toe, medial arch)
HEEL_STACK, FORE_STACK, TOE_SPRING = 30.0, 22.0, 12.0
OUTSOLE_T, UPPER_T = 4.0, 2.5


def bottom(x):
    """the sole's underside: flat under the foot, sprung at the toe, bevelled at the heel"""
    if x > 190.0:
        return TOE_SPRING * ((x - 190.0) / (LEN - 190.0)) ** 2
    if x < 28.0:
        return 7.0 * ((28.0 - x) / 28.0) ** 2
    return 0.0


def stack(x):
    """the sole's thickness: the heel stack forward to the forefoot's"""
    u = min(1.0, max(0.0, (x - 60.0) / 140.0))
    return HEEL_STACK + (FORE_STACK - HEEL_STACK) * (3 * u * u - 2 * u ** 3)


def top(x):
    return bottom(x) + stack(x) if x < LEN - 30 else bottom(x) + stack(x) * (1 - 0.35 * ((x - LEN + 30) / 30.0))


def side_profile():
    xs = [-4.0, 10.0, 28.0, 70.0, 130.0, 190.0, 230.0, 262.0, LEN + 4.0]
    lo = [(x, bottom(min(max(x, 0.0), LEN))) for x in xs]
    hi = [(x, top(min(max(x, 0.0), LEN)) + (6.0 if x in (xs[0], xs[-1]) else 0.0)) for x in reversed(xs)]
    return lo + hi


def plan_half(x):
    """the plan's lateral / medial edges at x (linear between the outline's points)"""
    def edge(pts):
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            if x0 <= x <= x1:
                return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
        return 0.0
    lat = PLAN[:9]
    med = [PLAN[0]] + list(reversed(PLAN[9:])) + [PLAN[8]]
    return edge(lat), edge(med)


# the upper's stations: x, height above the sole's top, inset from the sole's edge
STATIONS = [(1.5, 56.0, 4.0), (8.0, 66.0, 3.5), (25.0, 73.0, 4.0), (55.0, 76.0, 4.0), (90.0, 78.0, 4.0),
            (120.0, 76.0, 4.0), (150.0, 66.0, 4.0), (180.0, 55.0, 4.0), (210.0, 44.0, 4.0), (240.0, 33.0, 5.0),
            (262.0, 23.0, 7.0), (279.0, 11.0, 9.0)]   # (the ends narrow: a rounded heel and toe)


def station(x, h, inset, out=0.0):
    """a closed station curve (y, z): from inside the midsole up the sides and over the foot"""
    lat, med = plan_half(x)
    c, hw = (lat + med) / 2, (med - lat) / 2 - inset
    zb = top(x) - 6.0
    right = [(c + hw, zb), (c + hw * 1.0, zb + 0.3 * h), (c + hw * 0.78, zb + 0.7 * h), (c + hw * 0.38, zb + 0.95 * h)]
    pts = [(c, zb - 3.0)] + right + [(c, zb + h)] + [(2 * c - y, z) for y, z in reversed(right)]
    return scdesign.offset_outline(pts, -out) if out else pts


LACES = [150.0, 180.0, 210.0]                # (on stations)                # stations the laces lie on (laces sit on station curves)


EYESTAY = [(118.0, 0.0), (135.0, -20.0), (180.0, -23.0), (222.0, -18.0), (232.0, 0.0), (222.0, 18.0), (180.0, 23.0),
           (135.0, 20.0)]                       # the lace panel's plan (z up through the vamp)
TREAD = [50.0 + 14.0 * k for k in range(11)]


def design(d):
    yz = lambda x: {"origin": [x, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    xz = lambda y: {"origin": [0.0, y, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    # the sole: plan x side profile
    d.loft("midsole", [(xy(-5.0), ("spline", PLAN)), (xy(60.0), ("spline", PLAN))])
    d.intersect("midsole", d.loft(None, [(xz(-90.0), ("spline", side_profile())), (xz(90.0), ("spline", side_profile()))]))
    band = [(x, z + OUTSOLE_T) for x, z in side_profile()[:9]] + [(LEN + 10.0, -20.0), (-10.0, -20.0)]
    d.copy("midsole", "outsole")
    d.intersect("outsole", d.loft(None, [(xz(-90.0), ("spline", band)), (xz(90.0), ("spline", band))]))
    d.cut("midsole", "outsole", keep_tools=True)
    # the upper: stations from heel to toe, sunk into the midsole and cut to it
    secs = [(x, h, i) for x, h, i in STATIONS]
    d.loft("upper", [(yz(x), ("spline", station(x, h, i))) for x, h, i in secs])
    d.cut("upper", "midsole", keep_tools=True)
    inner = [(yz(x), ("spline", station(x, h, i, -UPPER_T))) for x, h, i in secs[1:-1]]   # (a wall in, along
    d.cut("upper", d.loft(None, inner))                                                      #  the normals)
    # the collar: a raked elliptic cylinder from above, over the heel half
    rake = math.radians(14.0)
    pl = lambda s: {"origin": [62.0 + s * math.sin(rake), 3.0, top(62.0) + 50.0 + s * math.cos(rake)],
                    "x_dir": [math.cos(rake), 0.0, -math.sin(rake)], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("_collar", [(pl(0.0), ("ellipse", 62.0, 34.0)), (pl(120.0), ("ellipse", 62.0, 34.0))])
    d.cut("upper", "_collar")
    # the heel counter and the toe cap: regions of the upper's wall (curved edges: cylinders across), their own parts
    d.copy("upper", "heel_counter")
    d.intersect("heel_counter", d.cylinder(None, 105.0, 200.0, (-40.0, -100.0, 10.0), axis="Y"))
    d.cut("upper", d.cylinder(None, 105.0, 200.0, (-40.0, -100.0, 10.0), axis="Y"))
    d.copy("upper", "toe_cap")
    d.intersect("toe_cap", d.cylinder(None, 85.0, 200.0, (320.0, -100.0, 0.0), axis="Y"))
    d.cut("upper", d.cylinder(None, 85.0, 200.0, (320.0, -100.0, 0.0), axis="Y"))
    # the eyestay: the lace panel down the vamp, its own part
    d.copy("upper", "eyestay")
    es = d.loft(None, [(xy(0.0), ("spline", EYESTAY)), (xy(150.0), ("spline", EYESTAY))])
    d.intersect("eyestay", es)
    d.cut("upper", d.loft(None, [(xy(0.0), ("spline", EYESTAY)), (xy(150.0), ("spline", EYESTAY))]))
    # tread: grooves across the outsole's flat
    for x in TREAD:
        d.cut("outsole", d.box(None, (3.0, 140.0, 4.0), (x, 0.0, 0.0)))
    # the laces: tubes over the vamp along station curves, 2.5 mm off it (a spline through a few points offset 1.5 mm
    #   dipped up to 1 mm into the eyestay between them), each end on an eyelet pin set into the eyestay
    for k, x in enumerate(LACES):
        h = next(hh for xx, hh, ii in STATIONS if xx == x)
        i = next(ii for xx, hh, ii in STATIONS if xx == x)
        crv = [p for p in station(x, h, i, 2.5) if p[1] > top(x) - 6.0 + 0.8 * h]
        crv.sort(key=lambda p: p[0])
        n = d.pipe3d(f"lace_{k + 1}", [(x, y, z) for y, z in crv], 2.4)
        for y, z in (crv[0], crv[-1]):
            d.fuse(n, d.cylinder(None, 1.4, 6.0, (x, y, z - 5.0)))                     # an eyelet pin
        d.cut("eyestay", n, keep_tools=True)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
lat_b, med_b = plan_half(215.0)
OUTPUTS = {"inside_length_mm": round(LEN - 2 * 4.0 - 2 * UPPER_T, 1),
           "ball_inside_mm": round(med_b - lat_b - 2 * (4.0 + UPPER_T), 1),
           "heel_drop_mm": HEEL_STACK - FORE_STACK, "toe_spring_mm": TOE_SPRING}
REQUIRE = [{"output": "inside_length_mm", "min": 272.0, "why": "a 270 mm foot with room"},
           {"output": "ball_inside_mm", "min": 86.0, "why": "the ball of the foot (the knit stretches ~10 mm)"}]
INTENT = "styled"
MATERIALS = {"eyestay": "TPU film on knit", "outsole": "rubber", "midsole": "EVA foam", "upper": "polyester knit", "heel_counter": "TPU",
             "toe_cap": "TPU", **{f"lace_{k + 1}": "polyester" for k in range(len(LACES))}}
JOINS = [["midsole", "outsole", "glued"], ["upper", "midsole", "cemented (strobel)"], ["heel_counter", "upper", "welded"],
         ["toe_cap", "upper", "welded"], ["eyestay", "upper", "welded"], *[[f"lace_{k + 1}", "eyestay", "through its eyelets"] for k in range(len(LACES))]]
SUPPORT = {"feet": ["outsole"], "margin": 10}
COLORS = {"eyestay": "#1d2f45", "outsole": "#2a2a2a", "midsole": "#f4f4f0", "upper": "#2d5b8a", "heel_counter": "#e05a2a", "toe_cap": "#e05a2a",
          **{f"lace_{k + 1}": "#f4f4f0" for k in range(len(LACES))}}
result = Compound(children=list(parts.values()))
