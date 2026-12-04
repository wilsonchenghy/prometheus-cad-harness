# DESIGN SPEC: CORDLESS_DRILL - an 18 V drill / driver, sculpted natively in SolidCraft (freeform: the motor barrel
# lofted along X through spline sections swelling over the motor and narrowing to the gearbox nose, the pistol grip
# lofted down a raked axis through finger-shaped sections, the two fused and the join rounded; the battery a rounded
# pack under it; a working trigger and a turning chuck; the inline design below is built once into a .sc a person
# opens and edits; the harness checks it like any program).
# Must do:
#   - fit a hand: the grip ~42 x 32 mm (a 110 mm circumference), raked ~16 deg back, the trigger under the index finger;
#   - stand on its battery (the centre of mass over the pack's footprint, with margin);
#   - the trigger travels 6 mm into the grip without touching it; the chuck turns freely in the nose;
#   - a glass-filled nylon housing with an overmoulded grip, a steel keyless chuck with a 6 mm bit.
# Build: the barrel a loft along X through 7 rounded-rectangle splines (a bulge over the motor, a waist at the
#   gearbox, a round nose); the grip a loft through 5 sections on planes square to the raked axis from inside the
#   barrel down to the pack's top; fused and the join filleted; a trigger slot cut, the trigger a small loft in it;
#   the battery a rounded block on the grip's foot; the chuck a revolved profile, the bit a cylinder.
# World: X forward (the chuck toward +X), Z up, the pack's bottom at z = 0.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

AX_Z = 175.0                                   # the motor / chuck axis height
RAKE = math.radians(16.0)                      # the grip leans back this much from vertical
GRIP_TOP = (-20.0, AX_Z - 14.0)                # the grip's axis at the top (inside the barrel) ...
GRIP_LEN = 112.0                               # ... and its length down to the pack
PACK = (118.0, 82.0, 56.0)                     # battery: length (X), width, height
TRIGGER_TRAVEL = 6.0
TRIGGER = 0.0                                  # mm the trigger is pulled in (MOTION)
CHUCK = 0.0                                    # deg the chuck has turned (MOTION)


def rrect(a, b, n=14, p=3.2):
    """a rounded-rectangle-ish closed curve (a superellipse) of half sizes a, b"""
    out = []
    for k in range(n):
        t = 2 * math.pi * k / n
        c, s = math.cos(t), math.sin(t)
        out.append((a * math.copysign(abs(c) ** (2 / p), c), b * math.copysign(abs(s) ** (2 / p), s)))
    return out


# barrel sections: x, half width (Y), half height (Z), z offset of the centre
BARREL = [(-78.0, 16.0, 18.0, 4.0), (-70.0, 27.0, 31.0, 2.0), (-40.0, 30.0, 34.0, 1.0), (-5.0, 29.0, 32.0, 0.0),
          (25.0, 25.0, 26.0, 0.0), (50.0, 23.0, 23.0, 0.0), (62.0, 18.0, 18.0, 0.0)]
NOSE_X = BARREL[-1][0]
COLLAR = (NOSE_X + 1.0, 11.0, 25.0)              # the torque collar: from x, length, outer radius
CHUCK_X = COLLAR[0] + COLLAR[1] + 1.0
BUTTON = (-5.0, AX_Z - 20.0, 5.0)                # the forward / reverse button: x, z, radius


def grip_axis(t):
    """a point on the grip's axis, t from 0 (top) to 1 (bottom)"""
    return (GRIP_TOP[0] - t * GRIP_LEN * math.sin(RAKE), 0.0, GRIP_TOP[1] - t * GRIP_LEN * math.cos(RAKE))


# grip sections: t, half depth (along the rake, fore-aft), half width; the front a little flatter (fingers)
GRIP = [(0.0, 26.0, 19.0), (0.28, 21.5, 16.5), (0.55, 20.5, 15.5), (0.8, 22.0, 16.5), (1.0, 27.0, 20.0)]
FOOT = grip_axis(1.0)
PACK_X = FOOT[0] + 12.0                        # the pack's centre (a little forward of the foot: it balances)


def design(d):
    d.param("TRIGGER", "0 mm", comment="the trigger pulled in (MOTION)")
    d.param("CHUCK", "0 deg", comment="the chuck turned (MOTION)")
    yz = lambda x, z: {"origin": [x, 0.0, z], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.loft("housing", [(yz(x, AX_Z + dz), ("spline", rrect(a, b))) for x, a, b, dz in BARREL])
    # the grip: sections square to the raked axis (x_dir along the fore-aft direction, y_dir across)
    fa = [math.cos(RAKE), 0.0, -math.sin(RAKE)]
    gs = []
    for t, a, b in GRIP:
        o = list(grip_axis(t))
        if t == 1.0:                           # the foot: flat on the pack's top (no cut across the raked loft)
            o, ax = [o[0], 0.0, PACK[2]], [1.0, 0.0, 0.0]
            a = a / math.cos(RAKE)
        else:
            ax = fa
        gs.append(({"origin": o, "x_dir": ax, "y_dir": [0.0, 1.0, 0.0]}, ("spline", rrect(a, b, p=2.6))))
    grip = d.loft(None, gs)
    d.fuse("housing", grip)
    # (the join is left sharp: SolidCraft 0.52 refuses a fillet on it at every radius down to 0.5 mm - the join
    #   loop crosses the barrel's loft seams; "failed to calculate intersection of fillet surface with side face")
    # the trigger's slot in the front of the grip, under the barrel
    tz = AX_Z - 42.0
    tx = grip_axis(0.3)[0] + 18.0
    slot = d.box(None, (36.0, 16.0, 26.0), (tx + 3.0, 0.0, tz))     # (its back 3 mm past the pulled trigger)
    d.cut("housing", slot)
    # the trigger: a finger-shaped loft standing out of the slot
    d.loft("trigger", [(yz(tx - 6.0, tz), ("spline", rrect(6.5, 10.5))), (yz(tx + 4.0, tz), ("spline", rrect(7.0, 11.5))),
                       (yz(tx + 12.0, tz - 1.0), ("spline", rrect(6.0, 10.0)))])
    stem = d.box(None, (16.0, 6.0, 6.0), (tx - 13.0, 0.0, tz))          # its stem, sliding in a square guide
    d.fuse("trigger", stem)
    d.cut("housing", d.box(None, (14.0, 6.0, 6.0), (tx - 22.0, 0.0, tz)))   # the guide: back from the slot
    d.move(["trigger"], translate=("-TRIGGER", 0.0, 0.0))
    # the battery pack: a rounded block, its top under the grip's foot (the foot lofted into it)
    d.rounded_rect("battery", PACK[0], PACK[1], 14.0, PACK[2], center=(PACK_X, 0.0))
    for r in (6.0, 4.0):
        try:
            d.edge_break("battery", r)
            break
        except scraft.SolidCraftError as e:
            d.notes.append(f"pack edges at {r} mm: {str(e)[-120:]}")
    # motor vents: slots in both sides over the motor
    for sg in (-1, 1):
        for k in range(6):
            d.cut("housing", d.box(None, (3.0, 12.0, 20.0), (-64.0 + 5.5 * k, sg * 31.0, AX_Z + 6.0)))
    # the forward / reverse button: through the body above the trigger, standing 2 mm proud each side
    d.cut("housing", d.cylinder(None, BUTTON[2] + 0.3, 70.0, (BUTTON[0], -35.0, BUTTON[1]), axis="Y"))
    d.cylinder("button", BUTTON[2], 58.0, (BUTTON[0], -29.0, BUTTON[1]), axis="Y")
    # the torque collar: a ribbed ring on the nose (its numbers round it)
    d.revolve("collar", [(9.3, 0.0), (COLLAR[2], 0.0), (COLLAR[2], COLLAR[1]), (9.3, COLLAR[1])])
    for k in range(16):
        a = 2 * math.pi * k / 16
        d.cut("collar", d.box(None, (3.0, 3.0, COLLAR[1] + 2.0), (COLLAR[2] * math.cos(a), COLLAR[2] * math.sin(a), COLLAR[1] / 2)))
    d.locate(["collar"], (COLLAR[0], 0.0, AX_Z), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))
    d.cylinder("spindle", 9.0, CHUCK_X - NOSE_X, (NOSE_X, 0.0, AX_Z), axis="X")
    d.fuse("housing", "spindle")
    # the chuck: a revolved profile with two grip grooves about the motor axis; the bit in its jaws
    prof = [(0.0, 0.0), (21.0, 0.0), (22.0, 6.0), (22.0, 12.0), (20.5, 13.5), (22.0, 15.0), (22.0, 21.0), (20.5, 22.5),
            (22.0, 24.0), (22.0, 30.0), (19.0, 38.0), (12.0, 54.0), (6.0, 58.0), (0.0, 58.0)]
    d.revolve("chuck", prof)                   # (about Z through the origin; laid on the axis below)
    d.locate(["chuck"], (CHUCK_X, 0.0, AX_Z), (0.0, 1.0, 0.0), (1.0, 0.0, 0.0))
    d.cut("chuck", d.cylinder(None, 3.0, 30.0, (CHUCK_X + 40.0, 0.0, AX_Z), axis="X"))     # the jaws' bore
    d.cylinder("bit", 3.0, 80.0, (CHUCK_X + 40.0, 0.0, AX_Z), axis="X")
    d.move(["chuck", "bit"], axis=(1, 0, 0), origin=(CHUCK_X, 0.0, AX_Z), angle="CHUCK")

SC = scdesign.build_once(design)
parts = scraft.parts(SC, TRIGGER=f"{float(TRIGGER)} mm", CHUCK=f"{float(CHUCK)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
GRIP_CIRC = round(min(math.pi * (3 * (a + b) - math.sqrt((3 * a + b) * (a + 3 * b))) for t, a, b in GRIP), 1)
OUTPUTS = {"grip_circumference_mm": GRIP_CIRC, "rake_deg": round(math.degrees(RAKE), 1), "trigger_travel_mm": TRIGGER_TRAVEL}
REQUIRE = [{"output": "grip_circumference_mm", "min": 100.0, "max": 140.0, "why": "fits a hand"}]
INTENT = "styled"
MOTION = [{"param": "TRIGGER", "range": [0.0, TRIGGER_TRAVEL], "steps": 3, "unit": "mm"},
          {"param": "CHUCK", "range": [0.0, 120.0], "steps": 3, "unit": "deg"}]
JOINTS = [{"name": "trigger", "part": "trigger", "type": "slide", "direction": [-1, 0, 0],
           "range": [0, TRIGGER_TRAVEL]},
          {"name": "chuck", "part": "chuck", "axis": [[CHUCK_X, 0, AX_Z], [1, 0, 0]], "range": [0, 120], "carry": ["bit"]}]
MATERIALS = {"collar": "PA6", "button": "PA6", "housing": "PA6-GF30", "trigger": "PA6", "battery": "PC-ABS", "chuck": "steel", "bit": "HSS steel"}
JOINS = [["battery", "housing", "slides onto its rails, latched"], ["chuck", "housing", "on the gearbox spindle"],
         ["bit", "chuck", "gripped by the jaws"], ["collar", "housing", "detented on the gearbox nose"],
         ["button", "housing", "in its bore, on the switch"], ["trigger", "housing", "on its switch"]]
SUPPORT = {"feet": ["battery"], "margin": 10}
COLORS = {"collar": "#1e1e1e", "button": "#c03020", "housing": "#d9a400", "trigger": "#1e1e1e", "battery": "#1e1e1e", "chuck": "#2b2b2b", "bit": "#c8c8c8"}
result = Compound(children=list(parts.values()))
