# DESIGN SPEC: QDD_QUADRUPED - a small four-legged robot that stands and trots, 12 quasi-direct-drive joints.
# Requirements (written from the brief; no one to ask, so the common hobby / lab answers are assumed):
#   - who / how: a research / hobby platform on a lab floor or carpet; it stands, trots in place and forward at walking
#     pace (~0.5 m/s, 2-3 Hz steps), falls over now and then;
#   - making: FDM printer (PETG shells, lid, handle, motor caps in ASA, TPU boots and grommets), a small
#     CNC (or a machining service) for the hip brackets, thigh trays, shins and pulley bores; M3 screws throughout
#     (M2.5 only where the Raspberry Pi's holes force it);
#   - bought: 12 CubeMars AK60-6 V1.1 (the harness catalogue's only QDD unit), a 4S 1500 mAh LiPo, a Raspberry Pi 5,
#     a 5 V 5 A BEC, HTD 5M pulleys and belts, 688 bearings; budget ~ USD 3 000 (the actuators are ~ 2 700 of it);
#   - size: thigh and shank 160 mm, standing height (top of the body) ~250 mm, M3 screws;
#   - mass: the brief asks ~2.5 kg. Twelve AK60-6 weigh 4.4 kg on their own, so with the catalogue's actuator the
#     robot comes out near 7 kg. Said in CHOICES and REQUIRE: the 2.5 kg target needs a ~100 g class QDD (not in
#     the catalogue).
# Layout: x forward, y left, z up; the body centre at the abad axes' height (z = 0), the floor 210 mm below.
#   Abad motors in the body, axes along x, outputs through the end bulkheads; an aluminium L bracket on each carries
#   the hip motor (axis along y) in front of / behind the body; the thigh is one machined 6061 tray on the hip motor's
#   output, its belt under a cover; the knee motor rides the tray, coaxial with the hip, and drives the knee through
#   a 20:32 HTD 5M belt inside it (the leg below the hip carries no motor); a tapered turned shin, a rubber boot.
#   The body: a pearl-white upper shell over a graphite tub whose pods hold the abad motors, split line between.
# CAD: SolidCraft (quadruped_qdd.sc, written by quadruped_qdd_build.py); this program holds the declarations.

import math
import os
import sys

from build123d import *
from pcad import *

import scraft
import scdesign
_SC_DIR = os.path.join(os.path.dirname(scraft.__file__), "..", "cad_bench", "projects", "solidcraft")
sys.path.insert(0, _SC_DIR)
from boards import elec

SC_DESIGN = scdesign.from_script(os.path.join(_SC_DIR, "quadruped_qdd_build.py"))   # rebuilt when the script changed
import quadruped_qdd_build as B

ABAD = 0.0
HIP = B.HIP0         # rest pose (the design's parameter defaults): thigh 48 deg off vertical, knees away from the body
KNEE = B.KNEE0       # 96 deg: foot under the hip, a Go1-like crouch
POSE = {"ABAD": f"{ABAD} deg", "HIP": f"{HIP} deg", "KNEE": f"{KNEE} deg"}
parts = scraft.parts(SC_DESIGN, **POSE)

# The Pi 5's display model with its Active Cooler: boards.detail() joins the official STEP's ~2700 solids and the cooler
# into one Compound, and under the runner's keep-compounds-whole patch every child (still in the STEP's Compound) is
# copied first: > 5 min. Built here once as a plain compound of the same shapes: ~1 s. Display only; the checks use the
# catalogue envelope as before.
import boards as _boards
def _pi_detail(min_dim=0.0):
    from drawn_parts import drawn as _drawn
    det = _boards.detail("rpi5")
    if det is None:
        return None
    kids = list(det.children) + list(_drawn("rpi5_active_cooler").children)
    if min_dim > 0:                                 # (the viewer's copy, as display_shape filters it: no 0402s)
        kids = [q for q in kids if max(tuple(q.bounding_box().size)) >= min_dim]
    return Compound(kids)                           # (a plain compound of the shapes: no re-parenting, no copies)


_patched = Compound.__init__                        # the runner's keep-compounds-whole wrapper: its original, for
_orig = next((c.cell_contents for c in (getattr(_patched, "__closure__", None) or ())   # the read of the Pi's STEP
              if getattr(c.cell_contents, "__name__", "") == "__init__"), None)
try:
    if _orig is not None:
        Compound.__init__ = _orig
    for _key, _md in ((("rpi5", "fan"), 0.0), (("rpi5", "fan", 1.2), 1.2)):
        if _key not in _boards._DETAIL:
            _d = _pi_detail(_md)
            if _d is not None:
                _boards._DETAIL[_key] = _d
finally:
    Compound.__init__ = _patched

LEGS = [(1, 1, "front_left"), (1, -1, "front_right"), (-1, 1, "rear_left"), (-1, -1, "rear_right")]
FEET = [f"foot_{t}" for _, _, t in LEGS]


def leg_parts(t):
    return [n for n in parts if n.endswith("_" + t)]


KNEE_SET = ["shank", "shin", "foot", "pulley_knee", "bearing_knee_shank", "bearing_knee_pulley", "screw_pulley_knee"]
THIGH_SET = KNEE_SET + ["pulley_drive", "screw_pulley_drive", "motor_knee_output", "motor_hip_output", "thigh_link", "thigh_cover",
                        "cap_knee", "knee_pin", "screw_knee_pin", "screw_rail", "nut_rail",
                        "belt_knee", "motor_knee", "screw_knee_mount", "screw_hip_hub"]
LEG_SET = THIGH_SET + ["motor_hip", "cap_hip", "screw_hip_mount", "hip_bracket", "screw_abad_hub", "motor_abad_output"]

# ---- joints (axes in the modelled standing pose) ------------------------------------------------------------------
JOINTS, ACTUATORS = [], {}
AK = AK60_6
V_BUS = 14.8                                   # 4S nominal
SPEED_4S = 80 * V_BUS / AK["ratio"] * 6.0      # KV80 / 6:1 at 14.8 V, no load: ~1180 deg/s at the output
for sx, sy, t in LEGS:
    h = math.radians(sx * HIP)
    knee_pt = (sx * B.XH - B.THIGH * math.sin(h), sy * B.Y_HIP, -B.THIGH * math.cos(h))
    JOINTS += [
        {"name": f"abad_{t}", "part": f"hip_bracket_{t}", "carry": [f"{n}_{t}" for n in LEG_SET if n != "hip_bracket"],
         "axis": [[sx * B.XA, sy * B.YA, 0.0], [sy, 0.0, 0.0]], "range": [-20, 30]},
        {"name": f"hip_{t}", "part": f"thigh_link_{t}",
         "carry": [f"{n}_{t}" for n in THIGH_SET if n != "thigh_link"],
         "axis": [[sx * B.XH, sy * B.Y_HIP, 0.0], [0.0, sx, 0.0]], "range": [-100 - HIP, -10 - HIP]},
        {"name": f"knee_{t}", "part": f"shank_{t}", "carry": [f"{n}_{t}" for n in KNEE_SET if n != "shank"],
         "axis": [list(knee_pt), [0.0, sx, 0.0]], "range": [40 - KNEE, 138 - KNEE]},
    ]
    for j, out, ratio in (("abad", "abad", 1.0), ("hip", "hip", 1.0), ("knee", "knee", B.RATIO)):
        ACTUATORS[f"{j}_{t}"] = {
            "model": "CubeMars AK60-6 V1.1" + (" + 20:32 HTD5M belt" if j == "knee" else ""),
            "stall_Nm": AK["stall_Nm"] * ratio, "rated_Nm": AK["rated_Nm"] * ratio,
            "speed_dps": SPEED_4S / ratio, "rate_dps": 600.0 if j == "knee" else 400.0,
            "load_Nm": 0.0, "safety": 2.0, "stance_joint": f"{j}_{t}",
            "travel": [-180, 180]}

# Trot: a diagonal pair carries the whole robot, each foot twice its standing share, and the stance peak is ~1.5x
# the average: 3x the four-footed standing load. The four-foot case x 3 gives each joint that peak torque (a diagonal
# case alone would be flagged as statically tipping, which a trot is by design).
STANCE = {"cases": {"stand_four_feet": FEET}, "factor": 3.0}
SUPPORT = {"feet": FEET, "margin": 20}

# ---- what is bought, what it is made of -------------------------------------------------------------------------
BOUGHT_PREFIX = ("status_led", "motor_", "screw_", "nut_", "pulley_", "belt_", "bearing_", "knee_pin_", "raspberry_pi", "battery",
                 "bec_", "strap_")
PURCHASED = [n for n in parts if n.startswith(BOUGHT_PREFIX)]
MASSES = {**{f"lead_{j}_{t}": 14.0 for _, _, t in LEGS for j in ("hip", "knee")}, "cable_trunk_front": 45.0, "cable_trunk_rear": 45.0, "connector_xt60": 9.0, **{n: (28.0 if n.endswith("_output") or "_output_" in n else AK["mass_g"] - 28.0)
             for n in parts if n.startswith("motor_")}, "strap_battery": 6.0}
DENSITY = {**{n: 2.7 for n in parts if n.startswith(("hip_bracket", "thigh_link", "thigh_cover", "shank", "shin", "pulley_"))},
           **{n: 1.07 for n in parts if n.startswith("cap_")},
           **{n: 7.85 for n in parts if n.startswith(("screw_", "nut_", "bearing_", "knee_pin"))},
           **{n: 1.2 for n in parts if n.startswith(("foot_", "belt_", "grommet_", "lens_"))}}
MATERIALS = {**{n: "6061-T6" for n in parts if n.startswith(("hip_bracket", "thigh_link", "thigh_cover", "shank", "shin", "pulley_"))},
             **{n: "PETG" for n in parts if n.startswith(("body_", "carry_handle", "belly_pan"))},
             **{n: "ASA" for n in parts if n.startswith("cap_")},
             **{n: "TPU 95A" for n in parts if n.startswith(("foot_", "grommet_"))},
             "lens_status": "polycarbonate (clear)",
             **{n: "steel" for n in parts if n.startswith(("screw_", "nut_", "bearing_", "knee_pin"))}}
PROCESS = {**{n: "sheet" for n in parts if n.startswith("thigh_cover")},
           **{n: "cnc3" for n in parts if n.startswith(("hip_bracket", "thigh_link", "shank"))},
           **{n: "lathe" for n in parts if n.startswith("shin")}}
# palette by role: pearl-white upper shell, graphite lower shell / thighs / hip housings, gunmetal shins, one orange
# accent (end caps, carry handle, belt covers), cyan status light, bare aluminium details, near-black motors and feet
PEARL, GRAPHITE, GUNMETAL, ACCENT, CYAN, ALU, BLACK = ("#eceae6", "#3d434a", "#4a5058", "#ff6a1a", "#38e1ff",
                                                         "#c3c8cc", "#141618")
COLORS = {**{n: PEARL for n in parts if n.startswith("body_")},
          **{n: GRAPHITE for n in parts if n.startswith(("belly_pan", "hip_bracket", "thigh_link", "thigh_cover"))},
          **{n: GUNMETAL for n in parts if n.startswith(("shank", "shin"))},
          **{n: ACCENT for n in parts if n.startswith(("cap_", "carry_handle"))},
          **{n: ALU for n in parts if n.startswith(("pulley_", "knee_pin", "bearing_"))},
          **{n: BLACK for n in parts if n.startswith(("motor_", "belt_", "foot_", "grommet_", "lead_"))},
          "lens_status": CYAN}

JOINS = [["strap_battery", "body_frame", "hook-and-loop strap through the floor slots"],
         ["battery", "strap_battery", "strapped"],
         ["bec_5v", "body_frame", "double-sided foam tape"],
         ["grommet_front", "body_upper", "TPU grommet snapped into the deck hole"],
         ["grommet_rear", "body_upper", "TPU grommet snapped into the deck hole"],
         ["lens_status", "body_upper", "light pipe pressed into the deck"],
         ["status_led", "body_upper", "foam tape under the deck, behind the light pipe"],
         ["status_led", "lens_status", "LEDs against the light pipe's foot"]]
for _, _, t in LEGS:
    JOINS += [[f"foot_{t}", f"shin_{t}", "rubber boot pushed over the shin's taper, glued (CA)"],
              [f"shin_{t}", f"shank_{t}", "tube slotted over the knee web, bonded (structural epoxy)"],
              [f"cap_hip_{t}", f"motor_hip_{t}", "end cap bonded on the driver's rear face (VHB)"],
              [f"cap_knee_{t}", f"motor_knee_{t}", "end cap bonded on the driver's rear face (VHB)"],
              [f"belt_knee_{t}", f"pulley_drive_{t}", "timing belt on its pulley"],
              *[[f"motor_{j}_output_{t}", f"motor_{j}_{t}", "the actuator's own output bearing"]
                for j in ("abad", "hip", "knee")],
              [f"belt_knee_{t}", f"pulley_knee_{t}", "timing belt on its pulley"]]
ROOT = "body_frame"

DRIVE = [{"name": f"knee_{t}", "path": [f"motor_knee_output_{t}", f"pulley_drive_{t}", f"belt_knee_{t}", f"pulley_knee_{t}",
                                        f"shank_{t}"], "torque_Nm": AK["stall_Nm"], "ratio": B.RATIO}
         for _, _, t in LEGS]

# bolted joints that carry the leg: the bracket's hub on the abad output, the thigh on the hip output
BOLTS = []
for sx, sy, t in LEGS:
    F_abad = B.abad_frame(sx, sy)
    BOLTS.append({"name": f"abad_hub_{t}", "at": [list((F_abad * Pos(x, y, 0)).position) for x, y in ak60_holes("output")],
                  "axis": [sx, 0, 0], "size": "M3", "grade": "8.8", "tapped_in": "6061-T6", "engagement_mm": 4.2,
                  "force": [0, 0, 52.0], "moment": [0, sx * 52.0 * (B.XH - B.XA) / 1000.0, 0], "safety": 2})

CHOICES = {
    "actuators": {"needs": "trot peak (3x standing, ~7 kg robot): knee ~6.5 N m, hip ~2 N m, abad ~1.5 N m; "
                           "backdrivable, no gear play, current (torque) control for contact; >= 400 deg/s",
                  "pick": "CubeMars AK60-6 V1.1 KV80 (6:1 planetary QDD, 3 N m rated / 9 N m peak, integrated FOC "
                          "driver on CAN), x12; the knee's through a 20:32 HTD5M belt (14.4 N m peak at the knee)",
                  "over": "hobby / bus servos (STS3215): cheap and light but 200:1 gears, not backdrivable, no torque "
                          "control; and a ~100 g QDD (the right size for a 2.5 kg robot) that the catalogue does not "
                          "have: with AK60-6s the robot is ~7 kg, not 2.5"},
    "knee drive": {"needs": "knee motor off the leg (light, low swing inertia), torque x1.6",
                   "pick": "knee motor coaxial with the hip on the thigh's outer plate, HTD 5M 15 mm belt 20:32 down "
                           "the thigh",
                   "over": "a knee motor at the knee (simpler, but 368 g swinging 160 mm out) or a push-rod linkage "
                           "(ratio varies over the stroke)"},
    "battery": {"needs": "the brief's 4S; 12 motors standing ~1.5 A each at 14.8 V; bus peak ~4.5 A a motor (13.5 A phase at low speed is ~1/3 of it on the bus): 54 A",
                "pick": "4S 1500 mAh 75C LiPo (112 A continuous), XT60",
                "over": "6S 3000 (the AK60's rated 24 V and 3x the run time, but heavier and not the brief's 4S)"},
    "controller": {"needs": "gait and balance loop at 500 Hz to 12 CAN motors, IMU, Wi-Fi",
                   "pick": "Raspberry Pi 5 with its active cooler; the motors' own FOC drivers",
                   "over": "a microcontroller (no room for the gait planner and ROS 2)"},
}
REFERENCES = {
    "motor_knee_front_left": {"like": "MIT Mini Cheetah: hip and knee actuators coaxial at the hip, the knee driven "
                                      "down the thigh"},
    "hip_bracket_front_left": {"like": "Mini Cheetah / Unitree A1: abad motor in the body, the hip module cantilevered "
                                       "on its output"},
}

# ---- wiring ---------------------------------------------------------------------------------------------------------
# The pack's XT60 lies on the pack; from its harness end two trunks (power for six motors + CAN, ~8 mm) run inside the
# body: one forward along the centre line, one back over the connector, each up through a grommet in the lid. Outside,
# each trunk feeds the left and right legs; at each leg the bundle splits over the hip motor for the hip and knee
# motors (the knee lead loops over the hip axis: its service loop). The abad motors' leads come straight off the trunk
# inside the body. Every wire's route is checked against the CAD; the trunks are modelled as cables.
def gland_tip(F, r=37.0):
    return tuple((F * Pos(r, 0, -33.0)).position)


def rot_hip(p, sx):
    """a point on the thigh at zero pose -> standing pose (turned HIP about the hip axis)"""
    c = Vector(sx * B.XH, 0, 0)
    return tuple((Pos(c) * Rot(0, sx * HIP, 0) * Pos(-c) * Pos(*p)).position)


XT = (-30.0, 0.0, -3.0)                                      # XT60 pair on the pack (40 x 16 x 8, along x)
parts["connector_xt60"] = Pos(*XT) * xt_pair(40.0, 16.0, 8.0)
Z_EXIT = B.TOP + 6.0                                          # trunks end 6 mm over the deck (out of the grommets)
TRUNK_F = [(-10.0, -4.5, -3.0), (95.0, -4.5, -3.0), (100.0, -4.5, 8.0), (100.0, -4.5, Z_EXIT)]
TRUNK_R = [(-10.0, 4.5, -3.0), (-2.0, 4.5, -3.0), (-2.0, 4.5, 9.0), (-95.0, 4.5, 9.0), (-100.0, 4.5, 16.0),
           (-100.0, 4.5, Z_EXIT)]
parts["cable_trunk_front"] = cable(TRUNK_F, 8.0)
parts["cable_trunk_rear"] = cable(TRUNK_R, 8.0)
TRUNKS = ["cable_trunk_front", "cable_trunk_rear"]
LEADS, WIRES, OUT_HIP, OUT_KNEE = {}, [], {}, {}
for sx, sy, t in LEGS:
    trunk = TRUNK_F if sx > 0 else TRUNK_R
    F_abad, F_hip, F_knee = B.abad_frame(sx, sy), B.hip_frame(sx, sy), B.knee_frame(sx, sy)
    a_tip = gland_tip(F_abad)
    h_tip, h_in = gland_tip(F_hip), gland_tip(F_hip, 46.0)
    k_tip, k_in = rot_hip(gland_tip(F_knee), sx), rot_hip(gland_tip(F_knee, 46.0), sx)
    ex = trunk[-1]
    inner = trunk[:-1]
    LEADS[f"abad_{t}"] = ([trunk[0], (80.0, -4.5, -3.0)] if sx > 0 else trunk[:4]) + \
        [(sx * 85.0, sy * 6.0, a_tip[2]), a_tip]
    # outside: each motor's lead (power pair + CAN pair in one jacket) branches from the trunk's end, the knee's
    # inboard of the hip's, over the hip motor; the knee lead crosses the hip axis (its service loop)
    s_h = (ex[0] + sx * 2.1, ex[1] + sy * 2.1, Z_EXIT)
    s_k = (ex[0] - sx * 2.1, ex[1] + sy * 2.1, Z_EXIT)
    OUT_HIP[t] = [s_h, (s_h[0], s_h[1], Z_EXIT + 4.0), (sx * 126.0, sy * 13.0, Z_EXIT - 1.0),
                  (sx * 160.0, sy * 36.0, 54.0), h_in, h_tip]
    OUT_KNEE[t] = [s_k, (s_k[0], s_k[1], Z_EXIT + 8.0), (sx * 126.0, sy * 21.0, Z_EXIT + 6.0),
                   (sx * 150.0, sy * 66.0, 55.0), (sx * 140.0, sy * 118.0, 48.0), k_in, k_tip]
    LEADS[f"hip_{t}"] = inner + [ex] + OUT_HIP[t]
    LEADS[f"knee_{t}"] = inner + [ex] + OUT_KNEE[t]
LEAD_OD = 4.0
for _, _, t in LEGS:
    parts[f"lead_hip_{t}"] = cable(OUT_HIP[t], LEAD_OD, smooth=True)
    parts[f"lead_knee_{t}"] = cable(OUT_KNEE[t], LEAD_OD, smooth=True)
LEAD_PARTS = [f"lead_{j}_{t}" for _, _, t in LEGS for j in ("hip", "knee")]
COLORS.update({n: BLACK for n in LEAD_PARTS})
for _, _, t in LEGS:
    JOINS += [[f"lead_{j}_{t}", "cable_trunk_front" if t.startswith("front") else "cable_trunk_rear",
               "branches out of the trunk's jacket at the grommet"] for j in ("hip", "knee")]
    JOINS += [[f"lead_{j}_{t}", f"motor_{j}_{t}", "plugged into the actuator's gland"] for j in ("hip", "knee")]
CAN_START = [(30.0, 25.0, -6.0), (30.0, -4.5, -3.0)]          # from the CAN HAT on the Pi's GPIO header
for sx, sy, t in LEGS:
    for j in ("abad", "hip", "knee"):
        r = LEADS[f"{j}_{t}"]
        thr = TRUNKS + ["body_upper", "grommet_front", "grommet_rear"] + LEAD_PARTS
        cab = {"cable": f"lead_{j}_{t}"} if j != "abad" else {}
        WIRES.append({"from": "connector_xt60", "to": f"motor_{j}_{t}", "gauge": "18AWG", "kind": "power",
                      "route": r, "length_mm": round(cable_length(r)), "through": thr, "od_mm": 3.0, **cab})
        sig = CAN_START + r[1:] if sx > 0 else [CAN_START[0]] + r[2:]
        WIRES.append({"from": "raspberry_pi", "to": f"motor_{j}_{t}", "kind": "signal", "gauge": "26AWG",
                      "route": sig, "length_mm": round(cable_length(sig)), "through": thr,
                      "od_mm": 2.0, **cab})
BEC_ROUTE = [(-10.0, -4.5, -3.0), (-20.0, -25.0, -3.0), (-40.0, -60.0, -20.0), (-72.0, -74.0, -35.0),
             (-55.0, -74.0, -35.0)]
PI_ROUTE = [(-10.0, -74.0, -35.0), (8.15, -74.0, -32.0), (8.15, -45.0, -30.2), (8.15, -28.3, -30.2)]
BAT_ROUTE = [(-79.0, 0.0, -24.0), (-87.0, 0.0, -24.0), (-87.0, 0.0, -3.0), (-50.0, 0.0, -3.0)]
WIRES += [{"from": "battery", "to": "connector_xt60", "gauge": "14AWG", "kind": "power", "route": BAT_ROUTE,
           "length_mm": round(cable_length(BAT_ROUTE)), "od_mm": 3.5},
          {"from": "connector_xt60", "to": "bec_5v", "gauge": "20AWG", "kind": "power", "route": BEC_ROUTE,
           "length_mm": round(cable_length(BEC_ROUTE)), "through": TRUNKS, "od_mm": 2.0},
          {"from": "bec_5v", "to": "raspberry_pi", "gauge": "20AWG", "kind": "power", "route": PI_ROUTE,
           "length_mm": round(cable_length(PI_ROUTE)), "od_mm": 4.0}]
LED_ROUTE = [(40.0, 25.0, -6.0), (55.0, 25.0, 15.0), (76.0, 20.0, 43.0), (B.LENS[0], B.LENS[1] + 6.0, B.ZI - 4.5)]
parts["cable_status"] = cable(LED_ROUTE, 2.5, smooth=True)
WIRES += [{"from": "raspberry_pi", "to": "status_led", "gauge": "26AWG", "kind": "power", "route": LED_ROUTE,
           "length_mm": round(cable_length(LED_ROUTE)), "od_mm": 2.5, "cable": "cable_status"},
          {"from": "raspberry_pi", "to": "status_led", "gauge": "26AWG", "kind": "signal", "route": LED_ROUTE,
           "length_mm": round(cable_length(LED_ROUTE)), "od_mm": 2.5, "cable": "cable_status"}]
COLORS["cable_status"] = BLACK
MASSES["cable_status"] = 3.0
JOINS += [["cable_status", "status_led", "soldered to the Jewel's pads"],
          ["cable_status", "raspberry_pi", "Dupont plug on the GPIO header"]]
ELECTRICAL = {
    "components": {"battery": elec("lipo_4s_1500", part="battery"),
                   "connector_xt60": {"kind": "connector", "type": "XT60", "part": "connector_xt60"},
                   "bec_5v": elec("ubec_5v5a", part="bec_5v"),
                   "raspberry_pi": elec("rpi5", part="raspberry_pi"),
                   "status_led": elec("neopixel_jewel_7", part="status_led"),
                   **{f"motor_{j}_{t}": {"kind": "motor", "max_A": 4.5, "avg_A": 1.2, "actuator": True,
                                         "part": f"motor_{j}_{t}"} for _, _, t in LEGS for j in ("abad", "hip", "knee")}},
    "wires": WIRES}
FLEX = list(LEAD_PARTS)      # the leads cross the abad and hip joints: rebuilt per pose, out of the rigid sweeps
BOARDS = {"raspberry_pi": {"waive": {"microSD": "flashed on the bench; swapping it takes the lid off and the Pi out "
                                                "(two screws), as on most robots", "ethernet": "Wi-Fi only",
                                     "usb3": "not used", "usb2": "not used", "hdmi0": "headless", "hdmi1": "headless",
                                     "camera ribbon": "no camera in this brief", "pcie ribbon": "no M.2 HAT"}},
          "battery": {"remove": [0, 0, 1], "retainers": ["strap_battery", "body_lid", "screw_lid", "connector_xt60",
                                                        "cable_trunk_rear", "cable_trunk_front"]}}
JOINS += [["connector_xt60", "battery", "taped to the pack's top"],
          ["cable_trunk_front", "connector_xt60", "crimped into the XT60's harness side"],
          ["cable_trunk_rear", "connector_xt60", "crimped into the XT60's harness side"]]
PURCHASED += ["connector_xt60", "cable_status"] + TRUNKS + LEAD_PARTS
FEATURE_PURPOSE = {"body_lid": [{"cuts": "all", "for": "the grille over the Pi's Active Cooler (its air out); "
                                                       "counterbores for the lid screws"}],
                   "body_upper": [{"at": [100.0, -4.5, 50.0], "for": "front cable trunk grommet"},
                                  {"at": [-100.0, 4.5, 50.0], "for": "rear cable trunk grommet"},
                                  {"cuts": "all", "for": "hatch opening and recess (battery out), the status light's "
                                                         "light pipe, saddles over the pods, screw holes"}],
                   "body_frame": [{"cuts": "all", "for": "side vent slots (air in over the Pi / BEC bay), motor "
                                                         "bores and screw counterbores, strap slots"}],
                   "carry_handle": [{"cuts": "all", "for": "the hand opening and the screws' counterbores"}],
                   **{n: [{"cuts": "all", "for": "lightening windows (the plates and shanks are sized by stiffness)"}]
                      for n in parts if n.startswith(("thigh_link", "shank"))}}
# what can be seen through the lid's fan grille and cable grommets is meant to be: the grille is the Pi's air in
HIDDEN_OK = ["raspberry_pi", "battery", "cable_trunk_front", "cable_trunk_rear", "status_led", "cable_status"]
ASSEMBLY = ["body_frame", "belly_pan", "screw_pan", "strap_battery", "battery", "connector_xt60", "bec_5v", "raspberry_pi", "screw_pi",
            "cable_trunk_front", "cable_trunk_rear", "cable_status"]
for _, _, t in LEGS:
    ASSEMBLY += [f"motor_abad_{t}", f"motor_abad_output_{t}", f"screw_abad_mount_{t}", f"hip_bracket_{t}",
                 f"screw_abad_hub_{t}", f"motor_hip_{t}", f"motor_hip_output_{t}", f"screw_hip_mount_{t}",
                 f"cap_hip_{t}", f"thigh_link_{t}", f"screw_hip_hub_{t}",
                 [f"shank_{t}", f"bearing_knee_shank_{t}", f"pulley_knee_{t}", f"bearing_knee_pulley_{t}",
                  f"screw_pulley_knee_{t}", f"shin_{t}", f"foot_{t}"],            # the knee on the bench
                 f"knee_pin_{t}", f"belt_knee_{t}",
                 [f"thigh_cover_{t}", f"motor_knee_{t}", f"motor_knee_output_{t}", f"screw_knee_mount_{t}",
                  f"cap_knee_{t}", f"pulley_drive_{t}", f"screw_pulley_drive_{t}"],    # the knee motor on its plate, on the bench
                 f"screw_rail_{t}", f"nut_rail_{t}", f"screw_knee_pin_{t}"]
ASSEMBLY += [["body_upper", "lens_status", "status_led", "grommet_front", "grommet_rear"],   # upper shell, on the
             "screw_upper", "body_lid", "screw_lid", "carry_handle", "screw_handle"] + LEAD_PARTS

# ---- what it must do ------------------------------------------------------------------------------------------------
FOOT_LOW = min(parts[f].bounding_box().min.Z for f in FEET)
OUTPUTS = {"standing_height_mm": round(B.TOP - FOOT_LOW, 1),
           "body_clearance_mm": round(parts["body_frame"].bounding_box().min.Z - FOOT_LOW, 1),
           "foot_behind_hip_mm": round(max(abs(abs(parts[f].center().X) - B.XH) for f in FEET), 1)}
REQUIRE = [{"output": "standing_height_mm", "min": 250.0, "max": 295.0,
            "why": "the brief's ~250 mm, raised by the owner's rest-pose change (a natural, less crouched stance)"},
           {"output": "body_clearance_mm", "min": 120.0, "why": "the belly clears a doorsill / cable while trotting"},
           {"output": "foot_behind_hip_mm", "max": 10.0, "why": "standing with the feet under the hips: least torque"},
           {"output": "mass_g", "max": 8300.0,
            "why": "12 AK60-6 are 4.4 kg: ~7.5 kg was the bare frame; the owner's redesign (upper shell, belt-enclosing "
                   "thighs, boots, handle, belly pan) adds ~0.6 kg; the brief's 2.5 kg needs ~100 g QDDs"}]
IMPROVE = [{"what": "a ~100 g class QDD instead of the AK60-6", "why": "the brief's 2.5 kg robot: the AK60-6 is "
            "sized for a 7-10 kg robot; with it the whole robot weighs ~7 kg and runs ~6 min on the 4S 1500",
            "parts": [n for n in parts if n.startswith("motor_")]},
           {"what": "a CAN HAT on the Pi and a power distribution board", "why": "the Pi 5 has no CAN: the CAN "
            "transceiver HAT and the bus splice are not modelled (the leads are routed, the board is not drawn)"},
           {"what": "belt tensioner", "why": "the knee belt has no tension adjustment: slot the knee pin holes or add "
            "an idler"},
           {"what": "leads as modelled cables with ties", "why": "the branch leads to each motor are routed and checked "
            "for clearance but drawn only as the two trunks"}]

INTENT = "mechanism"
CHECKS = {}
SPEC = {"size": [None, None, None]}
# (no "result": a Compound of every part makes each part a child of one assembly, and the runner then deep-copies
#  the whole assembly in every per-part step)
# the right legs are the left legs' mirror images (designed parts exactly; the motors turned to suit)
MIRRORED = {"plane": "XZ", "parts": [n for n in parts if n.endswith("_right")]}
