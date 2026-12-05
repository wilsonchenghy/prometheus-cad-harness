# DESIGN SPEC: PHONE_STAND - an adjustable desk stand for any phone up to a 6.9" in a case, portrait or landscape.
# Must do:
#   - hold a phone up to 166 x 80 x 12 mm (with case) leaning back at 55, 63, 71 or 79 deg, portrait or landscape;
#   - let a USB-C plug in while it stands in portrait (slot in the ledge, room for the plug body and the cable bend
#     below it), the cable running under the hinge and out of the back of the base;
#   - not tip over when the top of the screen is tapped (>= 3 N at the top edge, at every angle) and not slide;
#   - stay put: the kickstand sits in a notch, the cradle's weight keeps it there.
# Build: PETG base (12 mm, two steel ballast plates in pockets underneath, at the front, where they resist tipping
#   backward), PETG cradle (plate + ledge + lip), PETG kickstand. Two hinges, each an M4 x 70 bolt running in 4 mm
#   bores with a nyloc nut. Four silicone feet. Angle set by moving the kickstand's foot to another notch.
# World: x toward the user, y left, z up, desk z = 0; the cradle hinge axis runs along y at x = 0.

import math
from build123d import *
from pcad import *

NOTCH = 0                         # which notch the kickstand sits in (0..3): the MOTION input
ORIENT = 0.0                      # deg: 0 = portrait, 90 = landscape (the phone turned on the cradle)
ANGLES = [55.0, 63.0, 71.0, 79.0]            # deg from the desk at notches 0..3
TILT = ANGLES[int(round(NOTCH))]

FOOT_H, BASE_T = 3.0, 12.0
BASE_Z0, BASE_Z1 = FOOT_H, FOOT_H + BASE_T   # 3 .. 15
HZ = BASE_Z1 + 6.0                           # hinge axis height (knuckles R6 sit on the base)
BASE_X0, BASE_X1, BASE_W = -142.0, 14.0, 96.0     # front 14: a 5 mm wall ahead of the cable slot (was 1 mm)
PIN_D = 4.0                                  # M4 bolt shank: the hinges run on it
CR_W, CR_L, CR_T = 84.0, 150.0, 5.0          # cradle plate width, length up the slope, thickness
CR_R_TOP, CR_R_LOW = 8.0, 6.0                # cradle plate corner radii: top, and the hinge end (outside the knuckles)
LX, LEDGE_D, LIP = 36.0, 15.0, 8.0           # ledge top 36 mm up the plate (room for the plug), depth, lip height
PHONE = (166.0, 80.0, 12.0, 280.0)           # largest phone in a case: L, W, T (mm), mass (g)
KICK_A, KICK_Z, KICK_L, KICK_W = 70.0, -11.0, 90.0, 47.0   # kickstand pivot up the plate / behind it, length, width
FOOT_R = 3.0                                 # kickstand foot radius = notch radius


def frames(tilt):
    t = math.radians(tilt)
    u, n = Vector(-math.cos(t), 0, math.sin(t)), Vector(math.sin(t), 0, math.cos(t))
    return u, n


def pivot(tilt):
    u, n = frames(tilt)
    return Vector(0, 0, HZ) + u * KICK_A + n * KICK_Z


def foot_x(tilt):
    p = pivot(tilt)
    return p.X - math.sqrt(KICK_L ** 2 - (p.Z - BASE_Z1) ** 2)


NOTCH_X = [foot_x(a) for a in ANGLES]        # -118.8, -105.5, -91.4, -77.3
U, N = frames(TILT)
cradle_at = Location(Plane(origin=(0, 0, HZ), x_dir=tuple(U), z_dir=tuple(N)))
along_y = lambda r, y0, y1, x=0.0, z=0.0: Pos(x, (y0 + y1) / 2, z) * Rot(90, 0, 0) * Cylinder(r, y1 - y0)


def kickstand(tilt, fx, finished=False):
    p, f = pivot(tilt), Vector(fx, 0, BASE_Z1)
    kx = (f - p).normalized()
    at = Location(Plane(origin=tuple(p), x_dir=tuple(kx), z_dir=(-kx.Z, 0, kx.X)))
    ks = Pos(KICK_L / 2, 0, 0) * Box(KICK_L, KICK_W, 2 * FOOT_R) + along_y(6.0, -KICK_W / 2, KICK_W / 2) + \
        along_y(FOOT_R, -KICK_W / 2, KICK_W / 2, x=KICK_L)
    ks = ks - along_y(PIN_D / 2, -30, 30)
    return at * (edge_break(ks, 1.0) if finished else ks)     # its own frame: the same shape at every notch (cached)

parts = {}

# ---- base -----------------------------------------------------------------------------------------------------------
base = Pos(0, 0, BASE_Z0) * rounded_profile([(BASE_X0, -BASE_W / 2), (BASE_X1, -BASE_W / 2), (BASE_X1, BASE_W / 2),
                                             (BASE_X0, BASE_W / 2)], 12.0, BASE_T)
for s in (1, -1):                                          # hinge knuckles |y| 22..34 on a web down to the base
    base += along_y(6.0, *sorted((s * 22.0, s * 34.0)), z=HZ) + \
        Pos(0, s * 28.0, (BASE_Z1 - 2 + HZ) / 2) * Box(12.0, 12.0, HZ - BASE_Z1 + 2)
base -= along_y(PIN_D / 2, -40, 40, z=HZ)
for a, x in zip(ANGLES, NOTCH_X):                           # half-round notch the foot drops into, relieved
    base -= along_y(FOOT_R, -26.0, 26.0, x=x, z=BASE_Z1)      # ahead of it where the bar comes in at its angle
    base -= kickstand(a, x)
# cable: down in front of the hinge bolt (between the cradle knuckles), through a slot, then along a channel under
# the base and out of the back
base -= Pos(5.0, 0, BASE_Z0 + BASE_T / 2) * Box(8.0, 9.0, BASE_T + 2)
base -= Pos((BASE_X0 + 9.0) / 2, 0, BASE_Z0 + 2.0) * Box(9.0 - BASE_X0 + 2.0, 9.0, 4.0 + 0.01)
FEET = [(-2.0, 38.0), (-2.0, -38.0), (-132.0, 38.0), (-132.0, -38.0)]   # silicone pads, 12 mm
BALLAST = [(-70.0, -8.0, 7.0, 43.0), (-70.0, -8.0, -43.0, -7.0)]       # x0, x1, y0, y1: pockets 8 deep from below
PLATE_R, PLATE_FIT = 3.0, 0.25               # laser-cut plate corners; the pocket's clearance a side (it drops in)
for x0, x1, y0, y1 in BALLAST:
    base -= Pos(0, 0, BASE_Z0 - 0.01) * extrude(Pos((x0 + x1) / 2, (y0 + y1) / 2) * RectangleRounded(
        x1 - x0 + 2 * PLATE_FIT, y1 - y0 + 2 * PLATE_FIT, PLATE_R + PLATE_FIT), 8.01)
parts["base"] = edge_break(base, 2.0, keep=lambda e: e.center().Z < BASE_Z0 + 0.05)   # the bed face's border stays sharp
for k, (x0, x1, y0, y1) in enumerate(BALLAST):
    plate_ = Pos(0, 0, BASE_Z0) * extrude(Pos((x0 + x1) / 2, (y0 + y1) / 2) * RectangleRounded(x1 - x0, y1 - y0, PLATE_R), 8.0)
    plate_ = edge_break(plate_, 0.5, chamfer=True)         # a cut steel plate: deburred, 0.5 x 45 all round
    for dx in (-18.0, 18.0):                                # counterbores: the heads stay above the desk
        c = Vector((x0 + x1) / 2 + dx, (y0 + y1) / 2, BASE_Z0)
        plate_ -= Pos(c.X, c.Y, c.Z - 0.01) * Cylinder(3.2, 3.21, align=(Align.CENTER, Align.CENTER, Align.MIN))
    parts[f"ballast_{k}"] = plate_
for k, (x, y) in enumerate(FEET):
    parts[f"foot_{k}"] = Pos(x, y, 0) * Cylinder(6.0, FOOT_H, align=(Align.CENTER, Align.CENTER, Align.MIN))

# ---- cradle (built in its own frame: X' up the plate, Z' out of the front face, origin on the hinge axis) ---------
cr = Pos(0, 0, -CR_T) * rounded_profile([(6.0, -CR_W / 2), (CR_L, -CR_W / 2), (CR_L, CR_W / 2), (6.0, CR_W / 2)],
                                        [CR_R_LOW, CR_R_TOP, CR_R_TOP, CR_R_LOW], CR_T)
for s in (1, -1):                                                           # necks to the knuckles, the
    cr += Pos(3.0, s * 14.5, -CR_T / 2) * Box(6.0, 13.0, CR_T)                 # centre left open for the cable
for s in (1, -1):
    cr += along_y(5.5, *sorted((s * 8.0, s * 21.0)))                        # knuckles |y| 8..21 (cable between)
cr -= along_y(6.6, 21.4, 34.6) + along_y(6.6, -34.6, -21.4)                # room for the base's knuckles
cr -= along_y(PIN_D / 2, -40, 40)
cr += Pos(LX - 2.0, 0, LEDGE_D / 2) * Box(4.0, CR_W, LEDGE_D)                # ledge
cr += Pos(LX + (LIP - 4.0) / 2, 0, LEDGE_D - 1.5) * Box(LIP + 4.0, CR_W, 3.0)   # lip
cr -= Pos(LX - 2.0, 0, (LEDGE_D - 3.0 - 2.0) / 2) * Box(4.2, 14.0, LEDGE_D - 3.0 + 2.0)   # USB-C slot
cr -= Pos((10.0 + LX) / 2, 0, -1.0) * Box(LX - 10.0, 14.0, 2.01)            # recess under it: room for the plug
for s in (1, -1):                                                           # kickstand lugs |y| 24..32
    cr += along_y(6.0, *sorted((s * 24.0, s * 32.0)), x=KICK_A, z=KICK_Z) + \
        Pos(KICK_A, s * 28.0, (KICK_Z - CR_T) / 2 + 0.5) * Box(12.0, 8.0, -KICK_Z - CR_T + 1)
cr -= along_y(PIN_D / 2, -40, 40, x=KICK_A, z=KICK_Z)
parts["cradle"] = cradle_at * edge_break(cr, 1.0, keep=lambda e: e.center().X < 7.0)   # the hinge knuckles stay crisp

# ---- kickstand: pivot on the cradle, foot in the notch ---------------------------------------------------------------
P = pivot(TILT)
parts["kickstand"] = kickstand(TILT, NOTCH_X[int(round(NOTCH))], finished=True)

# ---- hinge bolts: M4 x 70 running in 4 mm bores, nyloc nut on the far side ------------------------------------------
for nm, c, half in (("hinge", Vector(0, 0, HZ), 34.0), ("kick", P, 32.0)):
    parts[f"screw_{nm}"] = Pos(c.X, -half, c.Z) * Rot(90, 0, 0) * socket_head_screw("M4", 70, thread="cosmetic")
    parts[f"nut_{nm}"] = Pos(c.X, half, c.Z) * Rot(-90, 0, 0) * hex_nut("M4")
for k, (x0, x1, y0, y1) in enumerate(BALLAST):            # ballast screws: up through the steel into the base
    for j, dx in enumerate((-18.0, 18.0)):
        at = Pos((x0 + x1) / 2 + dx, (y0 + y1) / 2, BASE_Z0 + 3.2) * Rot(180, 0, 0)
        parts[f"screw_ballast_{k}{j}"] = at * socket_head_screw("M3", 8, thread="pilot")
        parts["base"] = parts["base"] - at * Pos(0, 0, -8) * Cylinder(tap_drill_d("M3") / 2, 8,
                                                                       align=(Align.CENTER, Align.CENTER, Align.MIN))
        parts[f"ballast_{k}"] = parts[f"ballast_{k}"] - at * Pos(0, 0, -8) * Cylinder(
            clearance_hole_d("M3") / 2, 8, align=(Align.CENTER, Align.CENTER, Align.MIN))

# ---- the phone (largest case: 166 x 80 x 12, 280 g), on the ledge against the plate ---------------------------------
PL, PW, PT, PM = PHONE
_phone = extrude(RectangleRounded(PL, PW, 9.0), PT)
tall = PW if abs(ORIENT - 90) < 1e-6 else PL
phone_loc = cradle_at * Pos(LX + tall / 2, 0, 0) * Rot(0, 0, ORIENT)
parts["phone"] = phone_loc * _phone
port = (phone_loc * Pos(-PL / 2, 0, PT / 2)).position                       # USB-C on the phone's bottom edge
port_dir = (phone_loc * Pos(-1, 0, 0)).position - (phone_loc * Pos(0, 0, 0)).position

# ---- declarations ---------------------------------------------------------------------------------------------------
MATERIALS = {"base": "PETG", "cradle": "PETG", "kickstand": "PETG", "ballast_0": "steel", "ballast_1": "steel",
             **{f"foot_{k}": "silicone" for k in range(4)}, "phone": "phone (glass / aluminium)",
             **{n: "steel" for n in parts if n.startswith(("screw_", "nut_"))}}
PURCHASED = [n for n in parts if n.startswith(("screw_", "nut_", "foot_", "ballast_"))] + ["phone"]
MASSES = {"phone": PM}
DENSITY = {"ballast_0": 7.85, "ballast_1": 7.85, **{f"foot_{k}": 1.1 for k in range(4)}}
COLORS = {"base": "#37474f", "cradle": "#ff7043", "kickstand": "#ff7043", "phone": "#212121",
          "ballast_0": "#90a4ae", "ballast_1": "#90a4ae", **{f"foot_{k}": "#263238" for k in range(4)}}
JOINS = [["phone", "cradle", "rests on the ledge, leaning on the plate"],
         ["kickstand", "base", "foot seated in a notch (held by the cradle's weight)"]] + \
        [[f"foot_{k}", "base", "self-adhesive pad"] for k in range(4)]
ROOT = "base"
FLEX = []
CONNECTORS = [{"part": "phone", "at": tuple(port), "dir": tuple(port_dir.normalized()), "d": 11, "length": 24,
               "name": "USB-C plug and cable bend"}]
FEATURE_PURPOSE = {"base": [{"at": [x, 0.0, BASE_Z1], "for": f"kickstand notch for {a:g} deg (the foot moves here)"}
                   for a, x in zip(ANGLES, NOTCH_X)] + \
    [{"at": [5.0, 0.0, BASE_Z1], "for": "charging cable down through the base"},
     {"at": [(BASE_X0 + 9.0) / 2, 0.0, BASE_Z0], "for": "charging cable channel out of the back"}]}
SUPPORT = {"feet": [f"foot_{k}" for k in range(4)], "margin": 10}
ASSEMBLY = ["base", "ballast_0", "ballast_1"] + [n for n in parts if n.startswith("screw_ballast")] + \
    [f"foot_{k}" for k in range(4)] + ["cradle", "screw_hinge", "nut_hinge", "kickstand", "screw_kick", "nut_kick", "phone"]

# tip-over: a finger tap of T newtons at the top edge of the screen, square to the glass, tips the stand backward about
# its rear feet when T x (its moment arm about that edge) passes the weight's restoring moment. Masses from the
# parts' volumes (PETG printed 0.62 g/cm3, steel 7.85, silicone 1.1) plus the phone and the bolts.
_dens = {"base": 0.62, "cradle": 0.62, "kickstand": 0.62, **DENSITY}
_m, _mx = 0.0, 0.0
for n, p in parts.items():
    g = PM if n == "phone" else p.volume / 1000.0 * _dens.get(n, 7.85)
    _m += g
    _mx += g * p.center(CenterOf.MASS).X
CG_X = _mx / _m
# the cradle + phone must lean back onto the kickstand (their weight behind the hinge), or it folds forward
LEAN_NMM = sum((PM if n == "phone" else parts[n].volume / 1000.0 * 0.62) * 9.81e-3 * -parts[n].center(CenterOf.MASS).X
               for n in ("phone", "cradle"))
X_REAR = FEET[2][0] - 6.0                                 # rear edge of the rear feet
top = (cradle_at * Pos(LX + tall, 0, PT)).position              # top edge of the screen
_t = math.radians(TILT)
TIP_N = (_m / 1000.0 * 9.81) * (CG_X - X_REAR) / ((top.Z * math.sin(_t) + (X_REAR - top.X) * math.cos(_t)))
SLIDE_OK = 0.8 * (_m / 1000.0 * 9.81 + 3.0 * math.cos(_t)) > 3.0 * math.sin(_t)   # silicone on a desk, mu ~0.8
OUTPUTS = {"tilt_deg": TILT, "orient_deg": ORIENT, "tip_force_N": round(TIP_N, 2), "mass_g": round(_m),
           "cg_x_mm": round(CG_X, 1), "phone_thickness_max_mm": LEDGE_D - 3.0, "plug_room_mm": round(LX - 6.0 - 6.0, 1),
           "slides_under_3N_tap": 0 if SLIDE_OK else 1, "lean_on_kickstand_Nmm": round(LEAN_NMM, 1),
           "notch_pitch_mm": round(min(abs(a - b) for a, b in zip(NOTCH_X, NOTCH_X[1:])), 1)}
REQUIRE = [{"output": "tip_force_N", "min": 3.5, "why": "a firm tap at the top of the screen does not tip it backward"},
           {"output": "lean_on_kickstand_Nmm", "min": 20.0, "why": "the weight holds the kickstand in its notch"},
           {"output": "slides_under_3N_tap", "max": 0, "why": "the feet hold it on the desk"},
           {"output": "phone_thickness_max_mm", "min": 12.0, "why": "a phone in a thick case fits the ledge"},
           {"output": "plug_room_mm", "min": 24.0, "why": "a USB-C plug and its cable bend fit under the ledge"},
           {"output": "notch_pitch_mm", "min": 10.0, "why": "notches far enough apart to stay separate, solid ridges"},
           {"output": "tilt_deg", "min": 55.0, "max": 79.0, "why": "reading to video-call angles"}]
MOTION = [{"param": "NOTCH", "range": [0, 3], "steps": 3, "unit": "notch"},
          {"param": "ORIENT", "range": [0, 90], "steps": 1, "unit": "deg"}]
# the base's footprint (the height follows the notch). Until Nov 11 this read [140, 96, None] while the base was 152
# long: the None made the size check crash and the crash was swallowed, so the stale 140 was never caught
SPEC = {"size": [BASE_X1 - BASE_X0, BASE_W, None]}
result = Compound(children=list(parts.values()))
