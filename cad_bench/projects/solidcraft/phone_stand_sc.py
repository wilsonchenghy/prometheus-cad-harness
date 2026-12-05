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
# CAD: SolidCraft (phone_stand.sc, written by phone_stand_build.py; open and edit it in SolidCraft). This program holds
#   the function: declarations, outputs, requirements; it reads every dimension from the design.
# World: x toward the user, y left, z up, desk z = 0; the cradle hinge axis runs along y at x = 0.

import math
import os
from build123d import *
from pcad import *

NOTCH = 0                         # which notch the kickstand sits in (0..3): the MOTION input
ORIENT = 0.0                      # deg: 0 = portrait, 90 = landscape (the phone turned on the cradle)

# ---- every dimension lives in the SolidCraft design (edit it there: the parts and these values follow) --------------
import scraft
import scdesign
_SC_DIR = os.path.join(os.path.dirname(scraft.__file__), "..", "cad_bench", "projects", "solidcraft")
SC_DESIGN = scdesign.from_script(os.path.join(_SC_DIR, "phone_stand_build.py"))   # rebuilt when the script changed
V = scraft.values(SC_DESIGN, NOTCH=NOTCH, ORIENT=f"{float(ORIENT)} deg")
ANGLES = [V["TILT0"] + k * V["TILT_STEP"] for k in range(4)]   # deg from the desk at notches 0..3 (55, 63, 71, 79)
TILT = V["TILT"]
FOOT_H, BASE_T = V["FOOT_H"], V["BASE_T"]
BASE_Z0, BASE_Z1 = V["BASE_Z0"], V["BASE_Z1"]
HZ = V["HZ"]                                 # hinge axis height (knuckles R6 sit on the base)
BASE_X0, BASE_X1, BASE_W = V["BASE_X0"], V["BASE_X1"], V["BASE_W"]
PIN_D = V["PIN_D"]
CR_W, CR_L, CR_T = V["CR_W"], V["CR_L"], V["CR_T"]
CR_R_TOP, CR_R_LOW = V["CR_R_TOP"], V["CR_R_LOW"]
LX, LEDGE_D, LIP = V["LX"], V["LEDGE_D"], V["LIP"]
PHONE = (V["PL"], V["PW"], V["PT"], 280.0)   # largest phone in a case: L, W, T (mm), mass (g)
KICK_A, KICK_Z, KICK_L, KICK_W = V["KICK_A"], V["KICK_Z"], V["KICK_L"], V["KICK_W"]
FOOT_R = V["FOOT_R"]
FEET = [(V["FEET_XF"], V["FEET_Y"]), (V["FEET_XF"], -V["FEET_Y"]), (V["FEET_XR"], V["FEET_Y"]), (V["FEET_XR"], -V["FEET_Y"])]
BALLAST = [(V["BAL_X0"], V["BAL_X1"], V["BAL_YI"], V["BAL_YO"]), (V["BAL_X0"], V["BAL_X1"], -V["BAL_YO"], -V["BAL_YI"])]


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


# ---- geometry: every part is a body of the SolidCraft design, posed by its NOTCH / ORIENT parameters ----------------
parts = scraft.parts(SC_DESIGN, NOTCH=NOTCH, ORIENT=f"{float(ORIENT)} deg")
P = pivot(TILT)

# ---- the phone (largest case: 166 x 80 x 12, 280 g), on the ledge against the plate ---------------------------------
PL, PW, PT, PM = PHONE
tall = PW if abs(ORIENT - 90) < 1e-6 else PL
phone_loc = cradle_at * Pos(LX + tall / 2, 0, 0) * Rot(0, 0, ORIENT)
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
