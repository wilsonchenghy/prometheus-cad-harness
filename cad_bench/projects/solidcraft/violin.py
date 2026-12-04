# DESIGN SPEC: VIOLIN - a full-size (4/4) violin, sculpted natively in SolidCraft (freeform: the body the outline (a
# closed spline: lower bout, C-bouts, upper bout) through its ribs, its top and back arched - each plate the outline
# cut under a surface through cross curves - and hollowed; f-holes cut through the top; a neck and fingerboard lofted
# through tapering sections; the scroll an elliptic section swept along a spiral; pegs, a bridge cut to the arching, a
# tailpiece and four strings; the inline design below is built once into a .sc a person opens and edits; the harness
# checks it like any program).
# Must do:
#   - a 356 mm body: lower bout ~206 mm, C-bouts ~110, upper bout ~168; ribs ~31 mm; each plate arched ~15 mm;
#   - a string length (nut to bridge) of ~328 mm, the strings clear of the fingerboard;
#   - a maple body (varnished), an ebony fingerboard, pegs and tailpiece, a maple bridge, steel strings.
# Build: the ribs the outline lofted between z = 0 and the ribs' height; each plate a slab under (over) an arched
#   surface through 13 cross curves, cut to the outline and fused on; the inside the outline 3 mm in, cut; the f-holes
#   closed splines cut through the top; the neck lofted from the body's top block, the fingerboard over it, the
#   pegbox a rounded block and the scroll swept along a spiral; the bridge a profile on the top cut to it; strings
#   tubes from the tailpiece over the bridge to the pegbox, each cut into what it rests on.
# World: X along the instrument (the tail end at x = 0, the scroll toward +X), Y across, Z up (the back's rim at z = 0).

import math

from build123d import *
from pcad import *
import scdesign
import scraft

BODY_L, RIB_H, ARCH, EDGE = 356.0, 31.0, 15.5, 3.5
HALF = [(0.0, 0.0), (6.0, 48.0), (25.0, 84.0), (60.0, 101.0), (95.0, 102.0), (125.0, 88.0), (150.0, 63.0), (175.0, 55.0),
        (200.0, 62.0), (228.0, 77.0), (262.0, 84.0), (300.0, 78.0), (332.0, 58.0), (350.0, 30.0), (BODY_L, 0.0)]
NUT_X = BODY_L + 130.0                           # the neck's length to the nut
BRIDGE_X = NUT_X - 328.0                         # (the string length)
STRING_Y = [-11.5, -3.8, 3.8, 11.5]


def outline(inset=0.0):
    pts = [(x, -y) for x, y in HALF[1:-1]] + [(BODY_L, 0.0)] + [(x, y) for x, y in reversed(HALF[1:-1])] + [(0.0, 0.0)]
    return scdesign.offset_outline(pts, inset) if inset else pts


def half_width(x):
    for (x0, y0), (x1, y1) in zip(HALF, HALF[1:]):
        if x0 <= x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return 0.0


def arch_z(x, y):
    """a plate's height above its rim at (x, y): the long arch times a cross arch, a flat edge band"""
    w = max(half_width(min(max(x, 0.0), BODY_L)), 1.0)
    t = min(1.0, abs(y) / w)
    long = math.sin(math.pi * min(max(x, 0.0), BODY_L) / BODY_L) ** 0.7
    return EDGE + ARCH * long * max(0.0, 1 - t * t) ** 1.6


def plate_curves(top: bool):
    xs = [-6.0, 10.0, 35.0, 70.0, 105.0, 140.0, 175.0, 210.0, 245.0, 280.0, 315.0, 345.0, BODY_L + 6.0]
    out = []
    for x in xs:
        w = max(half_width(min(max(x, 0.0), BODY_L)), 8.0) + 8.0
        z0 = RIB_H if top else 0.0
        sg = 1.0 if top else -1.0
        out.append([(x, y, z0 + sg * arch_z(x, y)) for y in [w * (-1 + 2 * k / 10) for k in range(11)]])
    return out


def top_z(x, y):
    return RIB_H + arch_z(x, y)


def bridge_top(y):
    """the bridge's top: an arc 33 mm over the top's centre (the strings' heights at the bridge)"""
    return top_z(BRIDGE_X, 0.0) + 33.0 - y * y / 120.0


NUT_Z = RIB_H + 25.0 + 3.2 + 1.3                 # the strings at the nut: 1.3 mm over the fingerboard's crown


F_HOLE = [(0.0, 0.0), (6.0, 3.0), (20.0, 6.5), (40.0, 7.0), (58.0, 4.0), (70.0, 2.5), (72.0, 5.5), (68.0, 7.5),
          (56.0, 6.8), (38.0, 10.0), (18.0, 10.5), (5.0, 7.0), (-1.0, 4.0)]


def design(d):
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    yz = lambda x, z=0.0: {"origin": [x, 0.0, z], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    # the ribs: the outline through their height
    d.loft("body", [(xy(0.0), ("spline", outline())), (xy(RIB_H), ("spline", outline()))])
    # the plates: slabs under / over arched surfaces, cut to the outline, fused on
    for top in (True, False):
        srf = d.tmp("arch")
        d.surface_loft(srf, plate_curves(top), closed=False)
        slab = d.thicken(None, srf, -10.0 if top else 10.0)   # (12.4 mm is the most this arch takes)
        d.remove(srf)
        z0 = RIB_H - 2.0 if top else -40.0
        d.intersect(slab, d.loft(None, [(xy(z0), ("spline", outline())), (xy(z0 + 42.0), ("spline", outline()))]))
        d.fuse("body", slab)
    # the inside: the outline 3 mm in, from the back's inside to the top's
    d.cut("body", d.loft(None, [(xy(2.5), ("spline", outline(3.0))), (xy(RIB_H + 2.5), ("spline", outline(3.0)))]))
    # the f-holes: through the top, each side of the bridge, mirrored
    for sg in (-1, 1):
        pts = [(BRIDGE_X - 40.0 + x, sg * (40.0 + y - 2.0 * x / 72.0)) for x, y in F_HOLE]
        d.cut("body", d.loft(None, [(xy(RIB_H - 1.0), ("spline", pts)), (xy(RIB_H + ARCH + EDGE + 2.0), ("spline", pts))]))
    # the neck: from the body's top block out to the nut, under the fingerboard
    d.loft("neck", [(yz(x, z), ("ellipse", a, b)) for x, z, a, b in
                    ((BODY_L - 2.0, RIB_H + 10.0, 16.5, 14.0), (BODY_L + 20.0, RIB_H + 12.0, 15.5, 13.0),
                     (NUT_X, RIB_H + 16.0, 12.5, 10.0))])
    d.cut("neck", "body", keep_tools=True)                     # (seated on the body)
    # the fingerboard: over the top and the neck, rising toward the bridge
    fb = lambda x: (BODY_L - 60.0 + (NUT_X - (BODY_L - 60.0)) * x)
    d.loft("fingerboard", [(yz(fb(t), z), ("spline", [(-w, -2.5), (w, -2.5), (w * 0.96, 2.0), (0.0, 3.2), (-w * 0.96, 2.0)]))
                           for t, z, w in ((0.0, RIB_H + 33.0, 21.0), (0.5, RIB_H + 29.0, 18.0), (1.0, RIB_H + 25.0, 12.0))])
    d.cut("neck", "fingerboard", keep_tools=True)
    # the pegbox and the scroll: a rounded block on, the scroll swept along a spiral in XZ
    d.loft("pegbox", [(yz(NUT_X - 2.0, RIB_H + 20.0), ("ellipse", 12.0, 12.0)),
                      (yz(NUT_X + 40.0, RIB_H + 12.0), ("ellipse", 11.0, 13.0)),
                      (yz(NUT_X + 72.0, RIB_H + 4.0), ("ellipse", 10.5, 15.0))])
    # (the scroll its own part, from 0.3 mm off the pegbox's end: fused on, SolidCraft's boolean left the seam's
    #   intersection loop open, with or without a lead-in)
    c, r0 = (NUT_X + 92.0, RIB_H + 4.0 + 17.0), 17.0
    spiral = [(c[0] + (r0 - 10.0 * k / 16) * math.cos(a), 0.0, c[1] + (r0 - 10.0 * k / 16) * math.sin(a))
              for k, a in [(k, -math.pi / 2 + 2 * math.pi * 1.35 * k / 16) for k in range(17)]]
    d.sweep("scroll", ("ellipse", 10.0, 5.0), [(NUT_X + 72.3, 0.0, RIB_H + 4.0), (NUT_X + 82.0, 0.0, RIB_H + 4.0)] + spiral,
            smooth=True)
    d.cut("pegbox", "neck", keep_tools=True)
    d.cut("pegbox", "fingerboard", keep_tools=True)
    for k, (px, sg) in enumerate(((NUT_X + 18.0, -1), (NUT_X + 30.0, 1), (NUT_X + 42.0, -1), (NUT_X + 54.0, 1))):
        n = f"peg_{k + 1}"
        d.cylinder(n, 3.5, 40.0, (px, -20.0 * sg, RIB_H + 14.0 - (px - NUT_X) * 0.18),
                   axis=[0.0, float(sg), 0.0])
        d.fuse(n, d.loft(None, [(({"origin": [px, sg * 20.0, RIB_H + 14.0 - (px - NUT_X) * 0.18], "x_dir": [1.0, 0.0, 0.0],
                                    "y_dir": [0.0, 0.0, 1.0]}), ("ellipse", 4.0, 4.0)),
                                  (({"origin": [px, sg * 36.0, RIB_H + 14.0 - (px - NUT_X) * 0.18], "x_dir": [1.0, 0.0, 0.0],
                                     "y_dir": [0.0, 0.0, 1.0]}), ("ellipse", 10.0, 6.5))]))
        d.cut("pegbox", n, keep_tools=True)
    # the bridge: a maple profile across the strings, its feet cut to the arching
    bz = top_z(BRIDGE_X, 0.0)
    arc = [(y, bridge_top(y)) for y in [21.0 - 42.0 * k / 8 for k in range(9)]]
    d.profile("bridge", [(-21.0, bz - 4.0), (21.0, bz - 4.0)] + arc[1:-1], 0.0, 4.0,
              plane={"origin": [BRIDGE_X + 2.0, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]})
    d.cut("bridge", "body", keep_tools=True)
    # the tailpiece: an ebony wedge over the lower bout
    tz = top_z(70.0, 0.0)
    tp = lambda w0, w1, inset: [(26.0 + inset, 0.0), (30.0 + inset, -w0), (70.0, -(w0 + w1) / 2), (108.0 - inset, -w1),
                                (112.0 - inset, -w1 * 0.5), (113.0 - inset, 0.0), (112.0 - inset, w1 * 0.5),
                                (108.0 - inset, w1), (70.0, (w0 + w1) / 2), (30.0 + inset, w0)]
    d.loft("tailpiece", [(xy(tz + 6.0), ("spline", tp(5.0, 19.0, 0.0))), (xy(tz + 12.0), ("spline", tp(4.0, 17.0, 1.5)))])
    # the strings: from the tailpiece over the bridge to the nut and into the pegbox, cut into each
    for k, y in enumerate(STRING_Y):
        n = f"string_{k + 1}"
        zb = bridge_top(y) + 0.15                              # (0.3 mm into the bridge: its groove)
        sz = lambda x: zb + (x - BRIDGE_X) * (NUT_Z - zb) / (NUT_X - BRIDGE_X)
        d.pipe3d(n, [(100.0, y * 1.15, top_z(70.0, 0.0) + 10.0), (BRIDGE_X, y, zb),
                     ((BRIDGE_X + NUT_X) / 2, y * 0.8, sz((BRIDGE_X + NUT_X) / 2)), (NUT_X, y * 0.6, NUT_Z),
                     (NUT_X + 6.0, y * 0.55, NUT_Z - 3.0)], 0.9)
        for t in ("bridge", "tailpiece", "pegbox"):
            d.cut(t, n, keep_tools=True)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"body_mm": BODY_L, "lower_bout_mm": 2 * max(y for x, y in HALF if x < 150),
           "upper_bout_mm": 2 * max(y for x, y in HALF if x > 200), "string_length_mm": NUT_X - BRIDGE_X}
REQUIRE = [{"output": "string_length_mm", "min": 325.0, "max": 330.0, "why": "a 4/4 violin's string length"}]
INTENT = "styled"
MATERIALS = {"scroll": "maple, gloss varnish", "body": "maple, gloss varnish", "neck": "maple, gloss varnish", "pegbox": "maple, gloss varnish",
             "fingerboard": "ebony", "tailpiece": "ebony", "bridge": "maple", **{f"peg_{k + 1}": "ebony" for k in range(4)},
             **{f"string_{k + 1}": "steel" for k in range(4)}}
JOINS = [["scroll", "pegbox", "carved from one piece"], ["neck", "body", "glued into the top block"], ["fingerboard", "neck", "glued"], ["pegbox", "neck", "carved from it"],
         *[[f"peg_{k + 1}", "pegbox", "in its tapered hole"] for k in range(4)], ["bridge", "body", "stands on the top"],
         *[[f"string_{k + 1}", t, "rests on / held by"] for k in range(4) for t in ("bridge", "tailpiece", "pegbox")]]
COLORS = {"scroll": "#6e2a0e", "body": "#6e2a0e", "neck": "#6e2a0e", "pegbox": "#6e2a0e", "fingerboard": "#151515", "tailpiece": "#151515",
          "bridge": "#e8d4a8", **{f"peg_{k + 1}": "#151515" for k in range(4)},
          **{f"string_{k + 1}": "#d8d8d8" for k in range(4)}}
result = Compound(children=list(parts.values()))
