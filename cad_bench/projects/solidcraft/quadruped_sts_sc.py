# DESIGN SPEC: QUADRUPED_STS - a 12-DOF robot dog on 12 Feetech STS3215 (12 V) serial-bus servos, ~1.7 kg.
# World: X forward, Y left, Z up, ground z = 0; standing pose: every foot under its hip, hips 172 mm up.
# ---- architecture (per leg: abad, hip, knee; the four legs share one builder, mirrored by their joint frames) ----
#   abad : servo lying flat in the chassis corner, case toward the body's middle (output axis along X, horn facing
#          out of the body's end), in a U-channel holder moulded into the chassis. Its fork is bolted to the horn 90 deg
#          round from the case and hangs down as the shoulder bracket (the square horn pattern allows any quarter turn;
#          over the -8 .. 20 deg abad travel it never comes near the case), so the body stays low.
#   hip  : servo under the shoulder bracket (output axis along Y, horn outboard, case lying toward the body's middle)
#          in a holder fused to the bracket: the leg plane sits right under the abad axis, so abad loads stay small.
#   thigh: the hip fork + web + the knee servo's holder (hip axis -> knee axis L1 = 80).
#   shank: the knee fork + a tapered blade to a TPU foot (knee axis -> foot centre L2 = 100).
#   "X" stance (ANYmal style): front knees point forward, rear knees back; thighs swing away from the hip servo case.
# ---- joint angles (deg; one MOTION parameter per joint drives all four legs, mirrored) ----
#   ABAD  0 = leg vertical, + = foot outward          HIP 0 = thigh horizontal (away from the body's middle),
#   + = thigh down                                     KNEE 0 = shank straight on from the thigh, + = folds back
#   standing: HIP 59.2, KNEE 54.9 -> foot 160 below the hip, under it (law of cosines on 80 / 100): a tall stance
#   keeps the knee's lever short (41 mm), which the knee servo's margin needs.
# ---- actuators: STS3215 12 V (Feetech datasheet): 30 kg cm = 2.94 N m stall at 12 V, 0.222 s / 60 deg = 270 deg/s
#   no load; 3S LiPo (11.1 - 12.6 V) feeds them straight. Sized by the harness from STANCE (trot: a diagonal pair
#   carries 2.5 x the weight) through ACTUATORS (stance_joint), safety 1.5.
# ---- CAD: SolidCraft (quadruped_sts.sc, written by quadruped_sts_build.py; open and edit it in SolidCraft):
#   the chassis, lid, links and feet with their history; ABAD / HIP / KNEE are the design's parameters. This program
#   adds the bus cables (routed from the pose) and holds the function and the checks' declarations.
# ---- print: PETG for the chassis and brackets (40 % gyroid, ~0.75 g/cm3 as printed), TPU 95A feet.

import math
from build123d import *
from pcad import *
from boards import board, elec
from vendor_parts import kicad

C = (Align.CENTER, Align.CENTER, Align.MIN)

# ---- layout --------------------------------------------------------------------------------------------------------
XA, YA, ZA = 115.0, 48.0, 220.1            # abad axis: horn face at x = +-XA, axis line y = +-YA, height ZA
RA, RH, RK = 30.0, 30.0, 30.0              # fork reaches (abad bracket, thigh, shank)
FORK_FACE = 3.0                            # fork bridge outer face beyond its reach (sts3215_fork bridge_t / 2)
ZH = ZA - RA - FORK_FACE - 15.6 + 0.5      # hip axis: the hip holder's top wall meets the bracket's flat face
XH = XA - 5.0                              # hip axis x (front); the hip holder sits under the abad bracket post
YH = YA + 18.5                             # hip horn plane: the leg's middle plane falls under the abad axis
L1, L2 = 80.0, 100.0                       # hip -> knee, knee -> foot centre
FOOT_R = 12.0
LEG_MID = -18.7                            # fork middle plane in a joint frame (posts span z -42.6 .. 5.2)
ABAD = 0.0                                 # modelled pose: standing
HIP = 59.2
KNEE = 54.9
LEGS = {"fl": (1, 1), "fr": (-1, 1), "rl": (1, -1), "rr": (-1, -1)}   # name: (s = side +left, e = end +front)

# ---- chassis -------------------------------------------------------------------------------------------------------
DECK_Z = ZA + 22.0                         # lid underside: over the flat abad holders (ZA + 15.6) and the bay
DECK_T = 6.0
BAY_X = 71.0                               # electronics bay ends (|x|): clear of the abad brackets' rear arms
BAY_Y = 62.0                               # bay side walls' outer face (|y|)
BELLY_Z = ZA - 12.0                        # bay floor underside: above the thighs' swept arms (ZH + 37)
WALL = 2.4

def servo_ab_frame(s, e):
    """the abad servo's own frame: lying flat, case toward the middle (its fork uses frames()' A0, a quarter turn
    round the same axis, hanging down)"""
    return joint_frame((e * XA, s * YA, ZA), (e, 0, 0), (0, -s, 0))


def frames(s, e, abad=ABAD, hip=HIP, knee=KNEE):
    """joint frames of one leg: abad servo (fixed), abad rotation, hip servo, thigh, knee servo / shank"""
    A0 = joint_frame((e * XA, s * YA, ZA), (e, 0, 0), (0, 0, 1))
    A = Pos(e * XA, s * YA, ZA) * Rot(s * abad, 0, 0) * Pos(-e * XA, -s * YA, -ZA)
    H0 = joint_frame((e * XH, s * YH, ZH), (0, s, 0), (-e, 0, 0))
    H = A * H0 * Rot(0, 0, s * e * hip)
    K0 = A * H0 * Rot(0, 0, s * e * hip) * Pos(L1, 0, 0)
    K = K0 * Rot(0, 0, s * e * knee)
    return A0, A, H0, H, K0, K


Z_FLOOR = BELLY_Z + WALL                   # bay floor top
PCB_Z, PCB_T = Z_FLOOR + 8.0, 1.6          # main board (my PCB): 110 x 66 at y -56 .. 10, on 4 posts
PCB_TOP = PCB_Z + PCB_T
PCB_Y = -23.0                              # board centre y
POSTS = [(x, y) for x in (-36.0, 36.0) for y in (-52.0, 6.0)]
BAT_Y = 37.0                               # battery centre y (y 20 .. 54), on the floor
BAT_X0 = -45.0                             # its lead end: 15 mm of lead room clear of the rear hip cables
HDR = {leg: (e * 48.0, 2.0 if s > 0 else -48.0) for leg, (s, e) in LEGS.items()}   # 3-pin bus headers + plugs
HDR_H = 10.2                               # JST-XH 3-pin header + mated plug height above the board
XT30 = (-47.0, -20.0)
SW_X = 30.0                                # power switch (x): C&K PCM12 slide switch on the board's right edge (it
                                           # only switches the MOSFET latch's gate), a printed slider through the wall
WIN = (68.0, 17.0, Z_FLOOR + 7.5)          # |x|, |y|, z of the grommet hole low in each bay end wall
LID_SCREWS = [(e * x, 0.0) for e in (1, -1) for x in (86.0, 106.0)]     # into the end blocks' centre ribs
# ---- geometry: every part but the cables is a body of the SolidCraft design, posed by its ABAD / HIP / KNEE ----------
import os
import scraft
import scdesign
_SC_DIR = os.path.join(os.path.dirname(scraft.__file__), "..", "cad_bench", "projects", "solidcraft")
SC_DESIGN = scdesign.from_script(os.path.join(_SC_DIR, "quadruped_sts_build.py"),          # rebuilt when the script, or
                                 inputs=[os.path.join(_SC_DIR, "..", "quadruped_sts.py")])   # the program it reads, changed
parts = scraft.parts(SC_DESIGN, ABAD=f"{float(ABAD)} deg", HIP=f"{float(HIP)} deg", KNEE=f"{float(KNEE)} deg")
BAT_XC = BAT_X0 + 53.0
SW_Y = PCB_Y - 33.0 + 1.6

# ---- wiring: the battery lead and three bus cables per leg (board -> abad -> hip -> knee), all modelled --------------
BUS_OD, LEAD_OD = 3.0, 2.8


def at(loc, p):
    q = (loc * Location(p)).position
    return (q.X, q.Y, q.Z)


def bus_routes(leg, s, e, abad=ABAD, hip=HIP, knee=KNEE):
    A0, A, H0, H, K0, K = frames(s, e, abad, hip, knee)
    hx, hy = HDR[leg]
    AS = servo_ab_frame(s, e)
    p_up = at(AS, (-14.1, 3.0 * e * s, -45.0))           # the abad plug's two cable ends (z = ZA + 3 / ZA - 3)
    p_dn = at(AS, (-14.1, -3.0 * e * s, -45.0))
    # r1 (to the board) leaves the upper port and climbs under the lid; r2 (to the hip) leaves the lower port and runs
    # low along the end wall to its grommet, so they never cross
    r1 = [p_up, (e * 67.0, p_up[1], p_up[2]), (e * 67.0, p_up[1], DECK_Z - 3.5), (hx, hy, DECK_Z - 3.5),
          (hx, hy, PCB_TOP + HDR_H)]
    r2 = [p_dn, (e * 63.5, p_dn[1], p_dn[2]), (e * 63.5, s * WIN[1], WIN[2]),
          (e * (WIN[0] + 5.0), s * WIN[1], WIN[2]), (e * 78.0, s * WIN[1], WIN[2] - 12.0),
          at(A, (e * 88.0, s * 16.0, ZH + 20.0)), at(A * H0, (-14.1, 3.0, -50.0)), at(A * H0, (-14.1, 3.0, -45.0))]
    r3 = [at(A * H0, (-14.1, -3.0, -45.0)), at(A * H0, (-14.1, -3.0, -48.0)), at(A * H0, (-6.0, 0.0, -48.0)),
          at(H, (8.0, 0.0, -48.0)), at(H, (L1 - 22.0, 0.0, -48.0)), at(H, (L1 - 14.1, 0.0, -48.0)),
          at(H, (L1 - 14.1, 0.0, -45.0))]
    return r1, r2, r3


ROUTES = {}
for leg, (s, e) in LEGS.items():
    for k, r in enumerate(bus_routes(leg, s, e), start=1):
        ROUTES[f"bus_{leg}_{k}"] = r
        parts[f"bus_{leg}_{k}"] = cable(r, BUS_OD)
ROUTES["lead_batt"] = [(BAT_X0, BAT_Y, Z_FLOOR + 12.0), (BAT_X0 - 8.0, BAT_Y, Z_FLOOR + 12.0), (-58.0, 28.0, Z_FLOOR + 18.0),
                       (-58.0, XT30[1], PCB_TOP + 2.7), (XT30[0] - 8.0, XT30[1], PCB_TOP + 2.7)]
parts["lead_batt"] = cable(ROUTES["lead_batt"], LEAD_OD)

# ---- function ------------------------------------------------------------------------------------------------------
OUTPUTS = {"abad_deg": ABAD, "hip_deg": HIP, "knee_deg": KNEE}
STALL, SPEED = 2.94, 270.0                  # STS3215 12 V datasheet
# horizontal foot forces in a trot (push-off / braking / side load ~0.2 x the vertical foot force) at the hip height:
# the stance check counts vertical forces only, so these enter as the abad / hip load
_F_FOOT = 2.5 * 1.6 * 9.81 / 2                                      # N, a diagonal pair at 2.5 g, ~1.6 kg robot
HORIZ_NM = round(0.2 * _F_FOOT * (ZH - FOOT_R) / 1000.0, 3)
ACTUATORS = {
    "ABAD": {"output": "abad_deg", "model": "STS3215 12 V", "stall_Nm": STALL, "speed_dps": SPEED,
             "travel": [-150, 150], "load_Nm": HORIZ_NM, "stance_joint": "abad_fl", "rate_dps": 180, "safety": 1.5},
    "HIP": {"output": "hip_deg", "model": "STS3215 12 V", "stall_Nm": STALL, "speed_dps": SPEED,
            "travel": [-150, 150], "load_Nm": HORIZ_NM, "stance_joint": "hip_fl", "rate_dps": 180, "safety": 1.5},
    "KNEE": {"output": "knee_deg", "model": "STS3215 12 V", "stall_Nm": STALL, "speed_dps": SPEED,
             "travel": [-150, 150], "load_Nm": 0.3, "stance_joint": "knee_fl", "rate_dps": 180, "safety": 1.5}}
MOTION = [{"param": "ABAD", "range": [-8.0, 20.0], "steps": 4, "unit": "deg"},
          {"param": "HIP", "range": [20.0, 80.0], "steps": 4, "unit": "deg"},
          {"param": "KNEE", "range": [40.0, 95.0], "steps": 4, "unit": "deg"}]
_pt = lambda loc: [round(v, 3) for v in (loc.position.X, loc.position.Y, loc.position.Z)]
JOINTS = []
for _l, (_s, _e) in LEGS.items():                      # all 12: the MuJoCo export builds its body tree from them
    _A0, _A, _H0, _H, _K0, _K = frames(_s, _e)
    JOINTS += [{"name": f"abad_{_l}", "part": f"shoulder_{_l}", "axis": [[_e * XA, _s * YA, ZA], [_s, 0, 0]],
                "range": [-8 - ABAD, 20 - ABAD],
                "carry": [f"servo_hip_{_l}", f"cap_hip_{_l}", f"thigh_{_l}", f"servo_knee_{_l}", f"cap_knee_{_l}",
                          f"shank_{_l}", f"foot_{_l}"]},
               {"name": f"hip_{_l}", "part": f"thigh_{_l}", "axis": [[_e * XH, _s * YH, ZH], [0, _e, 0]],
                "range": [20 - HIP, 80 - HIP], "carry": [f"servo_knee_{_l}", f"cap_knee_{_l}", f"shank_{_l}", f"foot_{_l}"]},
               {"name": f"knee_{_l}", "part": f"shank_{_l}", "axis": [_pt(_K0), [0, _e, 0]],
                "range": [40 - KNEE, 95 - KNEE], "carry": [f"foot_{_l}"]}]
STANCE = {"cases": {"stand": [f"foot_{l}" for l in LEGS], "trot_a": ["foot_fl", "foot_rr"],
                    "trot_b": ["foot_fr", "foot_rl"]}, "factor": 2.5}
SUPPORT = {"feet": [f"foot_{l}" for l in LEGS], "margin": 10}
# ---- declarations added Nov 11 (the check matrix found these checks never ran on the dog) ----
# every joint against the servo: STANCE's worst torque per joint (already x2.5) must stay under stall / 1.5
TORQUE_LIMIT = {f"{j}_{l}": round(STALL / 1.5, 3) for l in LEGS for j in ("abad", "hip", "knee")}
# the torque path of each leg servo: the horn into the printed fork (4 horn screws per horn, not modelled)
DRIVE = [{"name": "hip_fl", "path": ["servo_hip_fl", "thigh_fl"], "torque_Nm": STALL},
         {"name": "knee_fl", "path": ["servo_knee_fl", "shank_fl"], "torque_Nm": STALL}]
# the thigh (PETG) in the trot: the foot force (_F_FOOT, 2.5 g on a diagonal pair) and the knee servo's stance torque
# enter through the knee holder round the knee servo's case; it is held by the hip fork on the horn and the idler horn
_A0, _A, _H0, _H, _K0, _K = frames(1, 1)
_KNEE_NM = 0.76                                   # STANCE worst for knee_fl (trot_a), N m, already x2.5
STRUCTURE = [{"part": "thigh_fl", "material": "PETG",
              "fixed": [{"at": _pt(_H * Pos(0, 0, 2.0)), "r": 9}, {"at": _pt(_H * Pos(0, 0, -39.0)), "r": 9}],
              "loads": [{"at": _pt(_H * Pos(L1 - 12.5, 0, -18.0)), "r": 20, "force": [0.0, 0.0, _F_FOOT],
                         "moment": [0.0, _KNEE_NM, 0.0]}],
              "safety": 2, "max_deflection_mm": 1.5}]   # 1.5 mm at the knee: ASSUMED stiffness target
JOINS = [["chassis", f"servo_ab_{l}", "snap-fit (holder lips)"] for l in LEGS] + \
        [[f"cap_{a}_{l}", h, "screwed (4 x M2)"] for l in LEGS
         for a, h in (("ab", "chassis"), ("hip", f"shoulder_{l}"), ("knee", f"thigh_{l}"))] + \
        [["power_switch", "main_pcb", "weld (soldered)"], ["switch_slider", "power_switch", "press fit (on the lever)"]] + \
        [["main_pcb", "chassis", "screwed (4 x M2.5 into the posts)"], ["esp32", "main_pcb", "press fit (headers)"],
         ["xt30", "main_pcb", "weld (soldered)"], ["battery", "chassis", "strap"], ["strap_battery", "chassis", "strap"],
         ["lead_batt", "battery", "weld (soldered pack lead)"],
         ["lead_batt", "xt30", "press fit (XT30 plug)"]] + \
        [["pcb_chips", "main_pcb", "weld (soldered)"], ["hdr_bus", "main_pcb", "weld (soldered)"]] + \
        [[f"bus_{l}_1", "hdr_bus", "press fit (bus plug)"] for l in LEGS] + \
        [[f"bus_{l}_{k}", f"servo_{a}_{l}", "press fit (bus plug)"] for l in LEGS
         for k, a in ((1, "ab"), (2, "ab"), (2, "hip"), (3, "hip"), (3, "knee"))] + \
        [[f"shoulder_{l}", f"servo_ab_{l}", "screwed (4 x M3 into the horn + 4 into the idler)"] for l in LEGS] + \
        [[f"shoulder_{l}", f"servo_hip_{l}", "snap-fit (holder lips)"] for l in LEGS] + \
        [[f"thigh_{l}", f"servo_hip_{l}", "screwed (4 x M3 into the horn + 4 into the idler)"] for l in LEGS] + \
        [[f"thigh_{l}", f"servo_knee_{l}", "snap-fit (holder lips)"] for l in LEGS] + \
        [[f"shank_{l}", f"servo_knee_{l}", "screwed (4 x M3 into the horn + 4 into the idler)"] for l in LEGS] + \
        [[f"foot_{l}", f"shank_{l}", "press fit + glued"] for l in LEGS]
PURCHASED = [n for n in parts if n.startswith(("servo_", "bus_", "screw_"))] + ["main_pcb", "pcb_chips", "hdr_bus", "xt30", "power_switch",
                                                                     "lead_batt", "strap_battery"]
MASSES = {n: 55.0 for n in parts if n.startswith("servo_")}     # STS3215, Feetech datasheet
PRINTED = [n for n in parts if n.startswith(("chassis", "lid", "cap_", "shoulder_", "thigh_", "shank_", "foot_",
                                             "switch_slider"))]
DENSITY = {**{n: 0.75 for n in PRINTED}, **{f"foot_{l}": 1.2 for l in LEGS},
           **{n: 1.7 for n in parts if n.startswith(("bus_", "lead_"))}, "main_pcb": 2.2, "xt30": 2.0,
           "power_switch": 2.0, "strap_battery": 1.0, "pcb_chips": 2.0, "hdr_bus": 1.4}
MATERIALS = {**{n: "PETG" for n in PRINTED if not n.startswith("foot_")}, "main_pcb": "FR4",
             **{n: "silicone-jacketed copper" for n in parts if n.startswith(("bus_", "lead_"))},
             **{f"foot_{l}": "TPU 95A" for l in LEGS}}
COLORS = {"chassis": "#ececea", "lid": "#ececea", **{n: "#2b2e33" for n in parts if n.startswith("cap_")}, **{f"shoulder_{l}": "#2b2e33" for l in LEGS}, **{f"thigh_{l}": "#ececea" for l in LEGS},
          **{f"shank_{l}": "#2b2e33" for l in LEGS}, **{f"foot_{l}": "#e8742c" for l in LEGS},
          **{n: "#3d4147" for n in PURCHASED if n.startswith("servo_")}, "main_pcb": "#1d6b3a",
          **{n: "#1f1f1f" for n in parts if n.startswith("bus_")}, "lead_batt": "#c62828", "power_switch": "#2d2f33",
          "pcb_chips": "#1c1c1e", "hdr_bus": "#efe9d8", "xt30": "#d8b23a"}
# build order: the chassis; each abad servo slid into its cradle and capped; each leg built on the bench (bracket,
# hip servo + cap, thigh, knee servo + cap, shank, foot, its knee cable) and fitted as a unit, its bracket screwed to
# the abad horns (idler screws through the end-wall access holes); then the electronics, the cables and the lid
ASSEMBLY = ["chassis", *[f"servo_ab_{l}" for l in LEGS], *[f"cap_ab_{l}" for l in LEGS],
            *[[f"shoulder_{l}", f"servo_hip_{l}", f"cap_hip_{l}", f"thigh_{l}", f"servo_knee_{l}", f"cap_knee_{l}",
               f"shank_{l}", f"foot_{l}", f"bus_{l}_3"] for l in LEGS],
            "main_pcb", "pcb_chips", "hdr_bus", "esp32", "xt30", "power_switch", "battery", "strap_battery", "lead_batt", "switch_slider",
            *[f"bus_{l}_{k}" for l in LEGS for k in (1, 2)], "lid", *[f"screw_lid_{i + 1}" for i in range(4)]]
FLEX = [f"bus_{l}_{k}" for l in LEGS for k in (2, 3)]
PASS_THROUGH = [["switch_slider", "chassis", "the power switch's slider stands 0.6 mm proud of the side wall"]]
FEATURE_PURPOSE = {"chassis": [{"d": 6.0, "for": "driver access through the end wall to the abad brackets' idler "
                                                  "screws (4 x M3 into the passive horn)"},
                               {"d": 7.0, "for": "grommet hole: the hip bus cable leaves the bay"},
                               {"at": [SW_X - 0.58, -BAY_Y, PCB_TOP + 1.0], "for": "power switch slider slot (1.5 mm travel)"},
                               {"d": 2.5, "for": "M3 pilots for the lid screws"}]}         # they bend across the abad and hip joints
SERVO_A, SERVO_MAX_A = 0.35, 1.2                               # per servo: average in a trot, peak (stall 2.7 A)
_comps = {"battery": {**elec("lipo_3s_2200"), "part": "battery"}, "xt30": {"kind": "connector", "type": "XT30", "part": "xt30"},
          "switch": {"kind": "connector", "cont_A": 20.0, "burst_A": 40.0, "part": "main_pcb"},       # MOSFET latch
          "buck_5v": {"kind": "regulator", "part": "main_pcb", "v_in": [6.0, 17.0], "v_out": 5.0, "max_A": 2.0, "eff": 0.9},
          "esp32": {**elec("esp32_devkit"), "part": "esp32"}}
_wires = [{"from": "battery", "to": "xt30", "gauge": "16AWG", "length_mm": cable_length(ROUTES["lead_batt"]),
           "route": ROUTES["lead_batt"], "cable": "lead_batt", "od_mm": LEAD_OD, "through": ["chassis"]},
          {"from": "xt30", "to": "switch", "gauge": "16AWG", "length_mm": 15},
          {"from": "switch", "to": "buck_5v", "gauge": "24AWG", "length_mm": 10},
          {"from": "buck_5v", "to": "esp32", "gauge": "24AWG", "length_mm": 10}]
for l in LEGS:
    prev = "switch"
    for k, a in ((1, "ab"), (2, "hip"), (3, "knee")):
        n = f"servo_{a}_{l}"
        _comps[n] = {"kind": "load", "part": n, "v_in": [6.0, 12.6], "A": SERVO_A, "max_A": SERVO_MAX_A, "actuator": True}
        _wires.append({"from": prev, "to": n, "gauge": "24AWG", "length_mm": cable_length(ROUTES[f"bus_{l}_{k}"]),
                       "route": ROUTES[f"bus_{l}_{k}"], "cable": f"bus_{l}_{k}", "od_mm": BUS_OD,
                       "through": ["chassis", f"shoulder_{l}", f"thigh_{l}", "hdr_bus"]})
        _wires.append({"from": "esp32", "to": n, "kind": "signal"})     # half-duplex data on the same bus cable
        prev = n
ELECTRICAL = {"components": _comps, "wires": _wires}
BOARDS = {"battery": {"allow": {"leads": ["lead_batt"]}},
          "esp32": {"waive": {"micro-usb": "flashed over Wi-Fi (OTA); the port is reached with the deck off"}}}
THERMAL = {"ambient_c": 35, "zones": [{"name": "bay", "walls": ["chassis"], "vent_mm2": 0}],
           "heat_w": {"main_pcb": 0.6}}
result = Compound(children=list(parts.values()))

# ---- system requirements -> parts (CHOICES) ----
CHOICES = {"leg actuators": {"needs": "trot with a diagonal pair carrying 2.5 x 1.7 kg: knee torque at its lever with 1.5 safety, position feedback, one bus for 12 joints",
                             "pick": "Feetech STS3215 12 V serial-bus servos (2.94 N m stall, encoder, daisy-chained)",
                             "over": "MG996R PWM servos: cheaper but no feedback, sloppy gears; quasi-direct-drive BLDC: better but 5-10x the cost"},
           "battery": {"needs": "12 V for the STS3215 straight off the pack, ~20 A peak for 12 servos, ~15 min",
                       "pick": "3S LiPo 2200 mAh", "over": "2S: under-volts the servos (less torque); Li-ion 18650s: lower burst current"}}
