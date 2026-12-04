# DESIGN SPEC: ELECTRIC_GUITAR - a solid-body electric guitar (25.5 in scale), sculpted natively in SolidCraft
# (freeform: the body an offset-waist outline as one closed spline, carved with a forearm contour and a belly cut by
# lofted cutters; the neck lofted through C-shaped sections from the nut to the heel; the inline design below is built
# once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - a 648 mm (25.5 in) scale: the nut to the bridge saddles;
#   - hang level on a strap, not dive at the neck: the centre of mass between the two strap pins' line and the body;
#   - an alder body 44 mm thick, a maple neck bolted into its pocket, 22 frets' worth of fingerboard.
# Build: the body outline a spline through 26 points (two horns, an offset waist), extruded 44 mm; the forearm contour
#   a lofted wedge cut off the top's upper bass edge, the belly cut the same off the back; the neck pocket a box cut;
#   the neck lofted through 5 C-shaped sections (the profile deepening from nut to heel) and a heel block, into the
#   pocket; a headstock plate angled back; a bridge plate and two pickups on the body; two strap pins.
# World: X along the strings toward the headstock (the bridge at x = 0), Y toward the treble side, Z up (the top face
#   at z = 44); the body's back on z = 0.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

SCALE_MM = 648.0
T = 44.0
# the body outline (x, y): a spline through these, clockwise from the tail
BODY = [(-130.0, 0.0), (-128.0, 60.0), (-110.0, 140.0), (-60.0, 168.0), (0.0, 160.0), (50.0, 135.0), (85.0, 128.0),
        (125.0, 150.0), (175.0, 165.0), (205.0, 150.0), (200.0, 110.0), (170.0, 60.0), (165.0, 30.0),
        (190.0, -20.0), (215.0, -55.0), (205.0, -88.0), (170.0, -96.0), (120.0, -112.0), (75.0, -125.0),
        (30.0, -150.0), (-20.0, -168.0), (-80.0, -160.0), (-118.0, -120.0), (-130.0, -60.0)]
NUT_X = SCALE_MM                              # the nut (strings from the saddles at x = 0)
NECK_W = (42.0, 56.0)                         # width at the nut, at the heel
NECK_D = (15.0, 18.0)                         # depth (without the fingerboard) at the nut, at the heel
FB_T = 5.5                                    # fingerboard thickness (its top at T + 6)
HEEL_X = 175.0                                # where the neck enters the body (the pocket's front)
POCKET = (55.0, 2 * 28.5, 16.0)               # pocket: length (into the body from HEEL_X), width, depth
HEAD_ANGLE = 8.0                              # headstock tilt back
PIN_TAIL = (-130.0, 0.0, T / 2)
PIN_HORN = (200.0, 145.0, T / 2)
RHO = {"body": 0.45, "neck": 0.70, "headstock": 0.70, "bridge": 7.8, "pickup_neck": 3.0, "pickup_bridge": 3.0,
       "nut": 1.9, "fingerboard": 0.85, **{f"string_{k}": 7.8 for k in range(1, 7)}}


def neck_section(x):
    """the neck's C profile at x (its sketch in the YZ plane at x: y across, z up), the fingerboard's top at z = T + 6"""
    u = (x - HEEL_X) / (NUT_X - HEEL_X)        # 0 at the heel .. 1 at the nut
    w = NECK_W[1] + (NECK_W[0] - NECK_W[1]) * u
    dp = NECK_D[1] + (NECK_D[0] - NECK_D[1]) * u
    top = T + 0.5                              # the neck's top (trimmed flat to T + 0.3 after the loft)
    r = 2.5                                    # the fingerboard's edges rounded (sharp, the spline kinked there and
    q = r * (1 - math.sqrt(0.5))               #  SolidCraft's check refused a cut on the neck: "CurveCusp")
    pts = [(w / 2 - r, top), (-w / 2 + r, top), (-w / 2 + q, top - q), (-w / 2, top - r)]
    for k in range(1, 12):                     # the back: a C, deepest in the middle
        a = math.pi * k / 12
        pts.append((-(w / 2) * math.cos(a), top - r - (dp - r) * math.sin(a) ** 0.85))
    pts += [(w / 2, top - r), (w / 2 - q, top - q)]
    return pts


def design(d):
    pz = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    yz = lambda x: {"origin": [x, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.loft("body", [(pz(0.0), ("spline", BODY)), (pz(T), ("spline", BODY))])
    # the forearm contour (top, bass side) and the belly cut (back, treble side): lofted wedges cut off the edges
    arm = d.loft(None, [(yz(-140.0), ("spline", [(130.0, T + 2), (190.0, T + 2), (190.0, T - 22.0)])),
                        (yz(20.0), ("spline", [(140.0, T + 2), (190.0, T + 2), (190.0, T - 16.0)])),
                        (yz(90.0), ("spline", [(150.0, T + 2), (190.0, T + 2), (190.0, T - 4.0)]))])
    d.cut("body", arm)
    belly = d.loft(None, [(yz(-150.0), ("spline", [(-120.0, -2.0), (-185.0, -2.0), (-185.0, 20.0)])),
                          (yz(10.0), ("spline", [(-135.0, -2.0), (-185.0, -2.0), (-185.0, 15.0)])),
                          (yz(80.0), ("spline", [(-150.0, -2.0), (-185.0, -2.0), (-185.0, 4.0)]))])
    d.cut("body", belly)
    # the body's edges rounded over, top and back (the outline's own edges; before the pocket goes in)
    rim = [e["mid"] for e in d.edges("body") if (abs(e["mid"][2] - T) < 1e-6 or abs(e["mid"][2]) < 1e-6)
           and abs(e["start"][2] - e["mid"][2]) < 1e-6 and e["length"] > 5.0]
    for r in (6.0, 4.0, 2.5):
        try:
            d.fillet("body", rim, r)
            break
        except scraft.SolidCraftError as e:
            d.notes.append(f"body roundover at {r} mm: {str(e)[-100:]}")
    d.cut("body", d.box_corner(None, (POCKET[0] + 1.0, POCKET[1], POCKET[2] + 1.0),
                               (HEEL_X - POCKET[0], -POCKET[1] / 2, T - POCKET[2])))           # the neck pocket
    # the neck: C sections from the heel to the nut, a heel block down into the pocket
    xs = [HEEL_X, HEEL_X + 120.0, HEEL_X + 260.0, HEEL_X + 380.0, NUT_X]
    d.loft("neck", [(yz(x), ("spline", neck_section(x))) for x in xs])
    d.fuse("neck", d.box_corner(None, (POCKET[0], POCKET[1] - 0.2, POCKET[2] + 6.0),
                                (HEEL_X - POCKET[0], -(POCKET[1] - 0.2) / 2, T - POCKET[2])))
    d.cut("neck", d.box_corner(None, (NUT_X + 50.0, 200.0, 40.0), (HEEL_X - POCKET[0] - 10.0, -100.0, T + 0.3)))
    #   (the loft's top, a spline through the C's points, bulged 3 mm up between them: trimmed flat, 0.2 under the
    #    fingerboard; the heel block's top goes too)
    # the fingerboard: straight-sided, flat on the neck (a separate rosewood part), its 21 frets fused on at the
    # equal-tempered places from the nut (fused onto the lofted neck's top they left curves SolidCraft refused)
    fbw = lambda x: NECK_W[1] + (NECK_W[0] - NECK_W[1]) * (x - HEEL_X) / (NUT_X - HEEL_X) - 1.0
    fb = d.loft("fingerboard", [({"origin": [0.0, 0.0, T + 0.5], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]},
                                 [(HEEL_X, -fbw(HEEL_X) / 2), (NUT_X - 4.0, -fbw(NUT_X) / 2), (NUT_X - 4.0, fbw(NUT_X) / 2),
                                  (HEEL_X, fbw(HEEL_X) / 2)]),
                                ({"origin": [0.0, 0.0, T + 0.5 + FB_T], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]},
                                 [(HEEL_X, -fbw(HEEL_X) / 2), (NUT_X - 4.0, -fbw(NUT_X) / 2), (NUT_X - 4.0, fbw(NUT_X) / 2),
                                  (HEEL_X, fbw(HEEL_X) / 2)])])
    for n in range(1, 22):
        xf = NUT_X - SCALE_MM * (1 - 2 ** (-n / 12))
        d.fuse(fb, d.box_corner(None, (2.2, fbw(xf) - 1.0, 1.2), (xf - 1.1, -(fbw(xf) - 1.0) / 2, T + 6.0 - 0.1)))
    # headstock: a six-in-line outline, tilted back from the nut, with its tuners
    head = [(0.0, -21.0), (40.0, -24.0), (120.0, -26.0), (175.0, -18.0), (188.0, 0.0), (182.0, 30.0),
            (150.0, 52.0), (110.0, 58.0), (60.0, 46.0), (20.0, 30.0), (0.0, 21.0)]
    hp = {"origin": [NUT_X + 2.0, 0.0, T - 8.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    hp2 = {"origin": [NUT_X + 2.0, 0.0, T + 6.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    hs = d.loft("headstock", [(hp, ("spline", head)), (hp2, ("spline", head))])
    d.cut(hs, d.box_corner(None, (30.0, 200.0, 40.0), (NUT_X + 2.0 - 30.0, -100.0, T - 20.0)))   # (its spline
    #   outline bulged 7 mm back past its first points, into the neck: cut square at the scarf)
    for k in range(6):                                  # tuner posts, in a line up the bass side
        d.fuse(hs, d.cylinder(None, 3.0, 10.0, (NUT_X + 2.0 + 30.0 + 26.0 * k, 35.0 - 2.5 * k, T + 5.9)))
    d.move([hs], axis=(0, 1, 0), origin=(NUT_X, 0.0, T + 6.0), angle=HEAD_ANGLE)
    d.box_corner("nut", (4.0, NECK_W[0] - 1.0, 4.0), (NUT_X - 4.0, -(NECK_W[0] - 1.0) / 2, T + 5.9))
    d.cut("body", "neck", keep_tools=True)             # the neck's own seat in the body round the pocket
    # hardware on the top
    br = d.rounded_rect("bridge", 36.0, 72.0, 4.0, 3.0, center=(0.0, 0.0), z0=T)            # a plate, 6 saddles
    for k in range(6):
        d.fuse(br, d.box_corner(None, (10.0, 8.0, 7.0), (-4.0 + 1.2 * k, -27.5 + 11.0 * k - 4.0, T + 2.5)))
    for n, x0 in (("pickup_bridge", 40.0), ("pickup_neck", HEEL_X - POCKET[0] - 14.0)):
        pu = d.rounded_rect(n, 18.0, 70.0, 8.0, 7.0, center=(x0, 0.0), z0=T)                 # a cover, 6 poles
        for k in range(6):
            d.fuse(pu, d.cylinder(None, 2.4, 1.5, (x0, -26.5 + 10.6 * k, T + 6.5)))
    for k in range(6):                                  # strings: saddle top to the nut's top
        y0, y1 = -27.5 + 11.0 * k, -17.5 + 7.0 * k
        d.sweep(f"string_{k + 1}", 0.45, [(-4.0 + 1.2 * k + 5.0, y0, T + 9.5 + 0.45), (NUT_X - 2.0, y1, T + 9.9 + 0.45)])
    for n, (x, y, z) in (("pin_tail", PIN_TAIL), ("pin_horn", PIN_HORN)):
        d.sphere(n, 5.0, (x, y, z))
        d.cut("body", d.sphere(None, 5.05, (x, y, z)))     # its seat 0.05 mm over (a seat of its own radius put
        #   the two surfaces on each other, and the overlap check read the whole pin as inside)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
def _cg():
    m, c = 0.0, [0.0, 0.0, 0.0]
    for n, rho in RHO.items():
        s = parts[n]
        w = s.volume * rho / 1000.0
        p = s.center()
        m += w
        c = [c[0] + w * p.X, c[1] + w * p.Y, c[2] + w * p.Z]
    return m, [x / m for x in c]


MASS_G, CG = _cg()
# hung from the strap at its two pins the guitar settles with its CG under the pin line; the neck dives when the CG
# lies on the headstock's side of the horn pin (its x past the horn pin's)
DIVE_MM = round(CG[0] - PIN_HORN[0], 1)
OUTPUTS = {"scale_mm": SCALE_MM, "mass_g": round(MASS_G, 0), "cg_x_mm": round(CG[0], 1), "neck_dive_mm": DIVE_MM}
REQUIRE = [{"output": "neck_dive_mm", "max": -20.0, "why": "the centre of mass 20 mm or more behind the horn pin: no dive"},
           {"output": "scale_mm", "min": 647.0, "max": 649.0, "why": "a 25.5 in scale"}]
INTENT = "styled"
MATERIALS = {"body": "alder", "neck": "maple", "headstock": "maple", "bridge": "steel", "pickup_neck": "ABS", "nut": "bone",
             "fingerboard": "rosewood", **{f"string_{k}": "steel" for k in range(1, 7)},
             "pickup_bridge": "ABS", "pin_tail": "steel", "pin_horn": "steel"}
DENSITY = {k: v for k, v in RHO.items()}
JOINS = [["neck", "body", "bolted (4 wood screws into the pocket)"], ["headstock", "neck", "scarf joint, glued"],
         ["fingerboard", "neck", "glued"], ["nut", "fingerboard", "glued against its end"], *[[f"string_{k}", "bridge", "through its saddle"] for k in range(1, 7)],
         *[[f"string_{k}", "nut", "in its slot"] for k in range(1, 7)],
         ["bridge", "body", "screwed"], ["pickup_neck", "body", "screwed"], ["pickup_bridge", "body", "screwed"],
         ["pin_tail", "body", "screwed"], ["pin_horn", "body", "screwed"]]
PURCHASED = ["bridge", "pickup_neck", "pickup_bridge", "pin_tail", "pin_horn"]
COLORS = {"body": "#b01e2f", "neck": "#e3c08c", "headstock": "#e3c08c", "nut": "#f4efe1", "fingerboard": "#3b2416", **{f"string_{k}": "#d0d0d0" for k in range(1, 7)}, "bridge": "#c0c0c0", "pickup_neck": "#f2f2f2",
          "pickup_bridge": "#f2f2f2", "pin_tail": "#c0c0c0", "pin_horn": "#c0c0c0"}
result = Compound(children=list(parts.values()))
