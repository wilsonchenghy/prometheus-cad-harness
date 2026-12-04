# DESIGN SPEC: OFFICE_CHAIR - a task chair, sculpted natively in SolidCraft (freeform: a five-star base of legs
# lofted through tapering sections, a dished cushion lofted through superellipse outlines, a backrest that is a
# surface through curves wrapping the back - a lumbar bulge, the top leaning back - thickened, on a hinged frame of
# tubes swept along 3D curves; armrests swept the same way; the inline design below is built once into a .sc a person
# opens and edits; the harness checks it like any program).
# Must do:
#   - a seat 420 .. 500 mm high (a gas lift, 80 mm of travel), turning on it, the back reclining 15 deg;
#   - stand on its five casters at every pose (the centre of mass inside the star with margin);
#   - nothing touching through any height, swivel or recline;
#   - an aluminium base and back frame, a steel lift and mechanism, a moulded backrest, a foam cushion.
# Build: the hub a cylinder with five legs lofted out through 4 rounded sections each, a caster (stem, fork, wheel)
#   at each tip in a bore; the lift body on the hub with the piston in its bore, the mechanism plate on the piston
#   (its bore); the cushion a loft of 4 outlines with a dish cut by a big sphere; the back frame a hinge pin in the
#   plate's rear bore with two tubes swept back and up, cut to the backrest; the backrest a surface through 7
#   horizontal curves thickened 14 mm; the armrests tubes swept from the plate's sides to pads.
# World: Z up from the floor, X forward, the lift's axis at x = y = 0.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

LEGS, LEG_R = 5, 310.0                        # legs, the casters' stems' radius from the axis
WHEEL_R = 25.0
HUB = (38.0, 80.0, 130.0)                     # radius, bottom, top
LIFT = (25.0, 14.0, 330.0, 180.0)             # body radius, piston radius, body top, bore bottom
PLATE = (200.0, 180.0, 360.0, 390.0)          # mechanism plate: x, y, bottom, top
PIN = (-88.0, 375.0, 8.0)                     # the recline hinge: x, z, radius (along Y)
HEIGHT = 0.0                                  # mm (MOTION)
SWIVEL = 0.0                                  # deg (MOTION)
RECLINE = 0.0                                 # deg (MOTION)


def super_rect(a, b, n=20, p=3.5):
    out = []
    for k in range(n):
        t = 2 * math.pi * k / n
        c, s = math.cos(t), math.sin(t)
        out.append((a * math.copysign(abs(c) ** (2 / p), c), b * math.copysign(abs(s) ** (2 / p), s)))
    return out


def back_x(y, z):
    """the backrest's front surface: x at (y, z) - wrapping forward at the sides, a lumbar bulge, leaning back"""
    return -250.0 + 12.0 * math.exp(-((z - 570.0) / 70.0) ** 2) - 0.06 * (z - 480.0) + 0.0016 * y * y


def back_half(z):
    return 205.0 + 12.0 * math.sin(math.pi * (z - 480.0) / 420.0)


BACK_Z = [480.0, 540.0, 600.0, 680.0, 760.0, 840.0, 900.0]
FRAME = lambda sg: [(PIN[0], sg * 96.0, PIN[1]), (-160.0, sg * 96.0, 373.0), (-232.0, sg * 96.0, 375.0),
                    (-262.0, sg * 96.0, 405.0), (-262.0, sg * 96.0, 470.0),
                    (back_x(96.0, 530.0) - 8.0, sg * 96.0, 530.0)]   # (under the cushion, up behind it, into the
#   backrest from behind)
ARM = lambda sg: [(0.0, sg * (PLATE[1] / 2 + 0.3), 372.0), (0.0, sg * 140.0, 372.0), (0.0, sg * 200.0, 371.0),
                  (0.0, sg * 262.0, 374.0),
                  (0.0, sg * 268.0, 430.0), (0.0, sg * 268.0, 566.0)]


def design(d):
    for p, v in (("HEIGHT", "0 mm"), ("SWIVEL", "0 deg"), ("RECLINE", "0 deg")):
        d.param(p, v, comment=f"{p.lower()} (MOTION)")
    # the base: the hub and five lofted legs, a caster at each tip
    d.cylinder("base", HUB[0], HUB[2] - HUB[1], (0.0, 0.0, HUB[1]))
    for k in range(LEGS):
        ph = 2 * math.pi * k / LEGS
        u, v = (math.cos(ph), math.sin(ph), 0.0), (-math.sin(ph), math.cos(ph), 0.0)
        pl = lambda r, z: {"origin": [r * u[0], r * u[1], z], "x_dir": list(v), "y_dir": [0.0, 0.0, 1.0]}
        d.fuse("base", d.loft(None, [(pl(r, z), ("spline", super_rect(a, b))) for r, z, a, b in
                                     ((20.0, 102.0, 22.0, 26.0), (130.0, 99.0, 19.0, 21.0), (250.0, 91.0, 17.0, 15.0),
                                      (LEG_R + 14.0, 86.0, 16.0, 13.0))]))
        tip = (LEG_R * u[0], LEG_R * u[1])
        c = f"caster_{k + 1}"
        d.cylinder(c, 5.0, 92.0 - 60.0, (tip[0], tip[1], 60.0))                       # the stem, up into the leg
        d.fuse(c, d.box(None, (30.0, 30.0, 14.0), (tip[0] - 8.0 * u[0], tip[1] - 8.0 * u[1], 55.0)))   # the fork
        d.fuse(c, d.cylinder(None, WHEEL_R, 22.0, (tip[0] - 14.0 * u[0] - 11.0 * v[0], tip[1] - 14.0 * u[1] - 11.0 * v[1],
                                                    WHEEL_R), axis=list(v)))            # the wheel, trailing
        d.cut("base", c, keep_tools=True)                                               # the stem's bore
    # the lift: its body on the hub, the piston in its bore; the mechanism plate on the piston
    d.cylinder("lift", LIFT[0], LIFT[2] - HUB[2], (0.0, 0.0, HUB[2]))
    d.cylinder("piston", LIFT[1], PLATE[2] + 15.0 - LIFT[3], (0.0, 0.0, LIFT[3]))
    d.cut("lift", "piston", keep_tools=True)
    d.box("mechanism", (PLATE[0], PLATE[1], PLATE[3] - PLATE[2]), (0.0, 0.0, (PLATE[2] + PLATE[3]) / 2))
    d.cut("mechanism", "piston", keep_tools=True)
    d.cut("mechanism", d.cylinder(None, PIN[2], PLATE[1] + 20.0, (PIN[0], -PLATE[1] / 2 - 10.0, PIN[1]), axis="Y"))
    # the cushion: puffy outlines, dished
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("cushion", [(xy(z), ("spline", super_rect(a, b))) for z, a, b in
                       ((PLATE[3], 230.0, 225.0), (PLATE[3] + 8.0, 240.0, 235.0), (PLATE[3] + 50.0, 236.0, 232.0),
                        (PLATE[3] + 68.0, 220.0, 215.0))])
    d.cut("cushion", d.sphere(None, 1500.0, (0.0, 0.0, PLATE[3] + 68.0 + 1500.0 - 12.0)))
    # the backrest: a surface through horizontal curves wrapping the back, thickened 14 mm back
    curves = [[(back_x(y, z), y, z) for y in [back_half(z) * (-1 + 2 * k / 8) for k in range(9)]] for z in BACK_Z]
    d.surface_loft("_back_srf", curves, closed=False)
    d.thicken("backrest", "_back_srf", BACK_T)                    # (back from the front surface: this surface's
    #   normal points back)
    d.remove("_back_srf")
    # the back frame: the hinge pin through the plate's rear bore, two tubes back and up into the backrest
    d.cylinder("back_frame", PIN[2], PLATE[1] + 14.0, (PIN[0], -PLATE[1] / 2 - 7.0, PIN[1]), axis="Y")
    for sg in (-1, 1):
        d.fuse("back_frame", d.pipe3d(None, FRAME(sg), 12.0))
    d.cut("back_frame", "backrest", keep_tools=True)
    # the armrests: tubes from the plate's sides out under the cushion and up, a pad on each
    for sg, s in ((1, "l"), (-1, "r")):
        d.pipe3d(f"arm_{s}", ARM(sg), 24.0)
        d.fuse(f"arm_{s}", d.rounded_rect(None, 240.0, 70.0, 20.0, 24.0, center=(-20.0, sg * 268.0), z0=561.0))
    # the motion, innermost first: recline about the hinge, swivel about the lift, height up the lift
    d.move(["back_frame", "backrest"], axis=(0, -1, 0), origin=(PIN[0], 0.0, PIN[1]), angle="RECLINE")
    seat = ["mechanism", "cushion", "back_frame", "backrest", "arm_l", "arm_r"]
    d.move(seat, axis=(0, 0, 1), origin=(0.0, 0.0, 0.0), angle="SWIVEL")
    d.move(seat + ["piston"], translate=(0.0, 0.0, "HEIGHT"))


BACK_T = 14.0

SC = scdesign.build_once(design)
parts = scraft.parts(SC, HEIGHT=f"{float(HEIGHT)} mm", SWIVEL=f"{float(SWIVEL)} deg", RECLINE=f"{float(RECLINE)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
SEAT_LOW = PLATE[3] + 68.0 - 12.0             # the dish's bottom at the lowest height
OUTPUTS = {"seat_low_mm": SEAT_LOW, "seat_high_mm": SEAT_LOW + 80.0, "star_mm": 2 * (LEG_R + 14.0)}
REQUIRE = [{"output": "seat_low_mm", "max": 450.0, "why": "a short person's feet reach the floor"},
           {"output": "seat_high_mm", "min": 500.0, "why": "a tall person's knees clear the desk"}]
INTENT = "styled"
MOTION = [{"param": "HEIGHT", "range": [0.0, 80.0], "steps": 3, "unit": "mm"},
          {"param": "SWIVEL", "range": [-60.0, 60.0], "steps": 3, "unit": "deg"},
          {"param": "RECLINE", "range": [0.0, 15.0], "steps": 3, "unit": "deg"}]
SEAT = ["mechanism", "cushion", "back_frame", "backrest", "arm_l", "arm_r"]
JOINTS = [{"name": "height", "part": "piston", "type": "slide", "direction": [0, 0, 1], "range": [0, 80], "carry": SEAT},
          {"name": "swivel", "part": "mechanism", "axis": [[0, 0, 0], [0, 0, 1]], "range": [-60, 60], "carry": SEAT[1:]},
          {"name": "recline", "part": "back_frame", "axis": [[PIN[0], 0, PIN[1]], [0, -1, 0]], "range": [0, 15],
           "carry": ["backrest"]}]
MATERIALS = {"base": "aluminium", **{f"caster_{k + 1}": "PA6" for k in range(LEGS)}, "lift": "steel, black paint",
             "piston": "steel, chrome", "mechanism": "steel, black paint", "cushion": "PU foam, fabric",
             "backrest": "PA6-GF30", "back_frame": "aluminium", "arm_l": "PA6-GF30", "arm_r": "PA6-GF30"}
JOINS = [*[[f"caster_{k + 1}", "base", "stem in its socket"] for k in range(LEGS)], ["lift", "base", "taper fit"],
         ["piston", "lift", "in its bore"], ["mechanism", "piston", "taper fit, turning"], ["cushion", "mechanism", "screwed"],
         ["back_frame", "mechanism", "hinge pin"], ["backrest", "back_frame", "screwed"],
         ["arm_l", "mechanism", "bolted"], ["arm_r", "mechanism", "bolted"]]
SUPPORT = {"feet": [f"caster_{k + 1}" for k in range(LEGS)], "margin": 20}
COLORS = {"base": "#c0c4c8", **{f"caster_{k + 1}": "#1c1c1c" for k in range(LEGS)}, "lift": "#202020",
          "piston": "#d0d0d0", "mechanism": "#202020", "cushion": "#3b4250", "backrest": "#1e1e1e",
          "back_frame": "#c0c4c8", "arm_l": "#1e1e1e", "arm_r": "#1e1e1e"}
result = Compound(children=list(parts.values()))
