# DESIGN SPEC: FPV_QUAD_5IN - a 5 inch freestyle FPV quadcopter on a carbon plate frame of its own.
# World: X forward, Y left, Z up; z = 0 is the underside of the bottom plate; the stack's axis is near the origin.
#
# Requirements (no person to ask: written here, every number ASSUMED where the brief is silent, to be corrected):
#   maker    : carbon plates ordered as 2D-routed parts (PROCESS cnc2, inside corners R >= 1.5), everything else bought;
#              a hobby budget (~USD 250 of parts), a pilot who already has goggles, radio and a charger.
#   use      : freestyle flying outdoors, 4S; crashes expected: a 4 mm unibody bottom plate (no arm joints to loosen),
#              the camera between two side plates, the stack and the battery between the plates.
#   power    : 4 x 2207 (1750 KV class) on 4S with 5 x 3 tri-blades: ~9 N static thrust each (ASSUMED), ~28 A static
#              peak each; thrust : weight >= 4 : 1 with the pack on; 4S 1500 mAh 75C pack, XT60, 14 AWG pigtail with
#              Betaflight's current limiter at 60 A (the XT60's burst rating; the pack takes 112 A continuous).
#   layout   : true X, 225 mm motor-to-motor diagonal (R 112.5): props 127 mm leave 32 mm between neighbouring tips.
#              Betaflight motor order: 1 rear right, 2 front right, 3 rear left, 4 front left; props out.
#   stack    : 30.5 x 30.5 mm M3: 4-in-1 ESC on 5 mm spacers over the bottom plate, the F405 FC 8 mm over it, four
#              M3 x 25 screws up from under the plate, nylon nuts on top; USB-C out of the right side.
#   camera   : 19 mm micro camera on an M2 screw each side at 30 deg uptilt between two 2 mm carbon side plates
#              keyed into both plates; its lens clears both plates, nothing of the frame in its view.
#   battery  : on top on a 2 mm TPU anti-slip pad, one 20 mm strap through two slots in the top plate; its lead reaches
#              the XT60 pigtail behind the frame, which is tied to the bottom plate.
#   props    : every prop clears the frame, the camera and its neighbours in every blade position (JOINTS sweep),
#              and the camera's field of view (50 deg half angle, the vertical FOV) sees no frame part.
# CAD: SolidCraft (fpv_quad.sc, written by fpv_quad_build.py; open and edit it in SolidCraft). This program holds the
#   function: the leads and ties routed from the design's values, the declarations, outputs and requirements.

import math
import os
from build123d import *
from pcad import *
from boards import elec
import scraft

SC_DESIGN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fpv_quad.sc")
V = scraft.values(SC_DESIGN)
parts = scraft.parts(SC_DESIGN)

C = (Align.CENTER, Align.CENTER, Align.CENTER)
MOTOR = FPV_MOTORS["2207"]
PROP_IN, PITCH_IN = 5.0, 3.0
PROP_R = PROP_IN * 25.4 / 2
HUB_D, HUB_H = 13.0, 7.0
THRUST_N = 9.0                              # per motor, static, 4S 5 x 3 (ASSUMED: typical 2207 1750 KV bench data)
MOTOR_PEAK_A, MOTOR_AVG_A = 28.0, 4.5       # static peak, cruise average (ASSUMED: ~160 g of thrust per motor at ~65 W)
BAT_L, BAT_W, BAT_H = V["BAT_L"], V["BAT_W"], V["BAT_H"]
T_BOT, T_TOP, T_SIDE, H_SO = V["T_BOT"], V["T_TOP"], V["T_SIDE"], V["H_SO"]
Z_TOP0 = T_BOT + H_SO
R_MOTOR = V["R_MOTOR"]
MOTORS = {1: -135.0, 2: -45.0, 3: 135.0, 4: 45.0}
SPIN = {1: 1, 2: -1, 3: -1, 4: 1}
SO_PTS = [(V["SO_XF"], V["SO_Y"]), (V["SO_XF"], -V["SO_Y"]), (V["SO_XR"], V["SO_Y"]), (V["SO_XR"], -V["SO_Y"])]
SX, STACK = V["SX"], V["STACK"]
Z_ESC = T_BOT + V["Z_ESC_UP"]
Z_FC = Z_ESC + V["PCB_T"] + V["Z_FC_UP"]
CAM_X, CAM_Z, CAM_TILT = V["CAM_X"], V["CAM_Z"], V["CAM_TILT"]
SIDE_Y = V["SIDE_Y"]
BX, PAD_T = V["BX"], V["PAD_T"]
Z_BAT0 = Z_TOP0 + T_TOP + PAD_T
STRAP_T = V["STRAP_T"]
XT_C = (V["XT_X"], 0.0, 4.0)
XT_L, XT_W, XT_H = 40.0, 16.0, 8.0
TIE_X = V["TIE_X"]


def polar(r, a, x0=0.0, y0=0.0):
    return x0 + r * math.cos(math.radians(a)), y0 + r * math.sin(math.radians(a))


def motor_xy(k):
    return polar(R_MOTOR, MOTORS[k])


_t = math.radians(CAM_TILT)
U_CAM = Vector(math.cos(_t), 0, math.sin(_t))

# ---- WIRING: every lead routed and modelled here, from the design's values ------------------------------------------
M_OD, LP = 1.9, 2.1                                     # 20 AWG silicone motor leads, three abreast
Z_LEAD = T_BOT + M_OD / 2 + 0.05                        # lying on the plate
PAD_Z = Z_ESC + V["PCB_T"] + M_OD / 2                   # on the ESC's pads
P_OD = 3.3                                              # 14 AWG battery / pigtail leads
XT_PIN_Y = {"pos": 4.0, "neg": -4.0}                    # the XT60's two contacts (ASSUMED: + on the +Y side)
XT_Z = XT_C[2] - 0.05 * XT_H                            # the solder cups' axis (xt_pair)
TIE_IN = 30.0                                           # the arm tie, this far inboard of the motor (at the neck)


def esc_pads(k):
    """motor k's three pads on the ESC, sorted by x, and the outward (+-y) side they are on"""
    a = MOTORS[k]
    sx, sy = (1 if math.cos(math.radians(a)) > 0 else -1), (1 if math.sin(math.radians(a)) > 0 else -1)
    return sorted((SX + sx * 10.0 + 3.5 * j, sy * 19.0) for j in (-1, 0, 1)), sy


def motor_leads(k):
    """motor k's three leads: out of the base onto the arm, three abreast (offset_route lanes of one centre line)
    under the tie, across the plate to 14 mm outside the ESC's edge, square to it, then each peels up over the edge
    onto its pad (the lane nearest each pad takes it: none cross)"""
    a = math.radians(MOTORS[k])
    mx, my = motor_xy(k)
    u = (-math.cos(a), -math.sin(a))                    # inward along the arm
    pads, sy = esc_pads(k)
    px0 = pads[1][0]
    centre = [(mx + u[0] * 14.5, my + u[1] * 14.5, Z_LEAD), (mx + u[0] * 46.0, my + u[1] * 46.0, Z_LEAD),
              (px0, pads[1][1] + sy * 14.0, Z_LEAD), (px0, pads[1][1] + sy * 6.0, Z_LEAD)]
    lanes = {j: offset_route(centre, j * LP) for j in (-1, 0, 1)}     # j = +1: the left lane (the tie plane's +x)
    order = sorted(lanes, key=lambda j: lanes[j][-1][0])             # by x at the edge, as the pads are
    routes = {}
    for (px, py), j in zip(pads, order):
        routes[j] = lanes[j] + [(px, py + sy * 1.4, PAD_Z + 1.3), (px, py, PAD_Z)]
    return routes


LEADS = {}
bottom_plate = parts["bottom_plate"]
for k in MOTORS:
    for j, rt in motor_leads(k).items():
        LEADS[(k, j)] = rt
        parts[f"lead_motor_{k}_{'abc'[j + 1]}"] = cable(rt, od=M_OD, bend_r=3.0)
    a = math.radians(MOTORS[k])
    mx, my = motor_xy(k)
    c = (mx - math.cos(a) * TIE_IN, my - math.sin(a) * TIE_IN)
    pl = Plane(origin=(c[0], c[1], 0.0), x_dir=(math.sin(a), -math.cos(a), 0.0), z_dir=(-math.cos(a), -math.sin(a), 0.0))
    sec = bottom_plate & (pl * Box(80.0, 40.0, 2.6, align=C))               # (the arm widens under the tie's width)
    hw = max(abs(pl.to_local_coords(v_).X) for v_ in sec.vertices()) + 0.05
    parts[f"tie_motor_{k}"] = zip_tie(pl, [("rect", (-hw, -0.05), (hw, T_BOT + 0.05))] +
                                      [("circle", (j * LP, Z_LEAD), M_OD / 2 + 0.06) for j in (-1, 0, 1)],
                                      head_at=(0.0, -3.0))
# the XT60 pigtail connector is tied to the bottom plate through a slot pair
_tp = Plane(origin=(TIE_X, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
parts["tie_xt60"] = zip_tie(_tp, [("rect", (-XT_W / 2, XT_C[2]), (XT_W / 2, XT_C[2] + XT_H)),
                                   ("rect", (-9.0, 0.0), (9.0, T_BOT))], head_at=(0.0, -3.0))
XT_Z = XT_C[2] + XT_H / 2 - 0.05 * XT_H
# the ESC's battery pigtail: off its rear pads, down onto the plate into the XT60's ESC half
PIG = {}
for nm, py in XT_PIN_Y.items():
    PIG[nm] = [(SX - 19.0, py, Z_ESC + 1.6 + P_OD / 2), (SX - 28.0, py, Z_ESC + 1.6 + P_OD / 2 - 0.4),
               (XT_C[0] + XT_L / 2 + 6.0, py, XT_Z), (XT_C[0] + XT_L / 2 - 1.0, py, XT_Z)]
    parts[f"pigtail_{nm}"] = cable(PIG[nm], od=P_OD, bend_r=5.0)
# the pack's lead: out of its rear face, down behind the frame, into the XT60's battery half
BAT_EXIT = (BX - BAT_L / 2, 0.0, Z_BAT0 + 17.0)
BLEAD = {}
for nm, py in XT_PIN_Y.items():
    BLEAD[nm] = [(BAT_EXIT[0], py * 0.75, BAT_EXIT[2]), (BAT_EXIT[0] - 14.0, py * 0.75, BAT_EXIT[2] - 1.0),
                 (XT_C[0] - XT_L / 2 - 10.0, py, XT_Z + 22.0), (XT_C[0] - XT_L / 2 - 10.0, py, XT_Z),
                 (XT_C[0] - XT_L / 2 + 1.0, py, XT_Z)]
    parts[f"battery_lead_{nm}"] = cable(BLEAD[nm], od=P_OD, bend_r=6.0)
# the FC <-> ESC harness (8 x 28 AWG in one sleeve): out of the ESC's +Y plug, an S up into the FC's
HARNESS = [(SX, 20.5, Z_ESC + 1.6 + 2.0), (SX, 25.5, Z_ESC + 1.6 + 4.0), (SX, 25.5, Z_FC + 1.0), (SX, 18.5, Z_FC + 2.4)]
parts["harness_fc_esc"] = cable(HARNESS, od=4.0, bend_r=5.0)
# the camera lead: out of the camera's back to the FC's camera pads
_cb = Vector(CAM_X, 0, CAM_Z) - U_CAM * 7.5
CAM_LEAD = [(_cb.X, 0.0, _cb.Z), (_cb.X - 6.0, 0.0, _cb.Z - 3.0), (SX + 20.0, 0.0, Z_FC + 1.6 + 6.0),
            (SX + 16.5, 0.0, Z_FC + 1.6 + 2.0)]
parts["cable_camera"] = cable(CAM_LEAD, od=3.0, bend_r=5.0)

# ---- declarations -----------------------------------------------------------------------------------------------------
INTENT = "mechanism"
CARBON = ("bottom_plate", "top_plate", "camera_plate_left", "camera_plate_right")
PROCESS = {n: "cnc2" for n in CARBON}
PROCESS.update({"battery_pad": "print", "strap": "sheet"})
MATERIALS = {**{n: "3K carbon fibre plate" for n in CARBON}, "battery_pad": "TPU 95A", "strap": "nylon webbing",
             **{n: "aluminium" for n in parts if n.startswith("standoff_")},
             **{n: "nylon" for n in parts if n.startswith(("spacer_", "nut_stack_"))},
             **{n: "steel" for n in parts if n.startswith(("screw_", "nut_prop_"))},
             **{n: "polycarbonate" for n in parts if n.startswith("prop_")}, "xt60": "nylon / brass",
             **{n: "silicone wire" for n in parts if n.startswith(("lead_", "pigtail_", "battery_lead_", "harness_", "cable_"))},
             **{n: "nylon" for n in parts if n.startswith("tie_")}}
PURCHASED = [n for n in parts if n.startswith(("motor_", "prop_", "nut_", "screw_", "standoff_", "spacer_", "xt60",
                                               "tie_", "lead_", "pigtail_", "battery_lead_", "harness_", "cable_",
                                               "strap"))]
DENSITY = {**{n: 1.55 for n in CARBON}, "battery_pad": 1.2, "strap": 1.1, **{n: 2.7 for n in parts if n.startswith("standoff_")},
           **{n: 1.15 for n in parts if n.startswith(("spacer_", "nut_stack_"))}, **{n: 1.2 for n in parts if n.startswith("prop_")}}
MASSES = {**{f"motor_{k}": 33.0 for k in MOTORS}, **{f"prop_{k}": 4.5 for k in MOTORS}, "xt60": 6.0}
COLORS = {**{n: "#1c1e21" for n in CARBON}, "battery_pad": "#263238", "strap": "#ff7043",
          **{n: "#8d9298" for n in parts if n.startswith("standoff_")},
          **{n: "#2b2d33" for n in parts if n.startswith("prop_")}, "xt60": "#f4d03f",
          **{n: "#1a1a1a" for n in parts if n.startswith(("lead_", "pigtail_", "battery_lead_"))},
          "harness_fc_esc": "#263238", "cable_camera": "#263238"}
ROOT = "bottom_plate"
JOINS = [["camera_plate_left", "bottom_plate", "tabs keyed in the slots, clamped by the top plate on the standoffs"],
         ["camera_plate_right", "bottom_plate", "tabs keyed in the slots, clamped by the top plate on the standoffs"],
         ["camera_plate_left", "top_plate", "tab keyed in the slot"], ["camera_plate_right", "top_plate", "tab keyed in the slot"],
         ["battery_pad", "top_plate", "self-adhesive"], ["battery", "battery_pad", "sits on the anti-slip pad, strapped"]] + \
        [[f"pigtail_{n}", "esc", "soldered to the pads"] for n in XT_PIN_Y] + \
        [[f"pigtail_{n}", "xt60", "soldered in the cup"] for n in XT_PIN_Y] + \
        [[f"battery_lead_{n}", "xt60", "soldered in the cup"] for n in XT_PIN_Y] + \
        [[f"battery_lead_{n}", "battery", "the pack's own lead"] for n in XT_PIN_Y] + \
        [[f"lead_motor_{k}_{c}", "esc", "soldered to the pad"] for k in MOTORS for c in "abc"] + \
        [[f"lead_motor_{k}_{c}", f"motor_{k}", "the motor's own lead"] for k in MOTORS for c in "abc"] + \
        [["harness_fc_esc", "esc", "8-pin SH plug"], ["harness_fc_esc", "fc", "8-pin SH plug"],
         ["cable_camera", "camera", "the camera's own lead"], ["cable_camera", "fc", "soldered to the pads"]]
FLEX = [n for n in parts if n.startswith(("lead_", "pigtail_", "battery_lead_", "harness_", "cable_"))]
# the camera: every 5 inch quad has its front prop tips in the top corners of a 160 deg picture: the spinning props
# are a translucent disc on the video, not a frame part in the way. The ESC: 6 W is its heavy-load figure; at the
# 4 x 4.5 A cruise average its FETs dissipate ~2.5 W, in the prop wash.
BOARDS = {"battery": {"remove": [0, 0, 1], "retainers": ["strap"]}, "esc": {"heat_w": 2.5}, "fc": {},
          "camera": {"see_through": [f"prop_{k}" for k in MOTORS]}}
CONNECTORS = []
# an open frame: a freestyle quad shows its stack, camera, pack and leads between the plates by design
HIDDEN_OK = ["battery", "camera", "fc", "esc", "cable_camera", "harness_fc_esc", "xt60"] + \
    [n for n in parts if n.startswith(("lead_", "pigtail_", "battery_lead_"))]
PASS_THROUGH = [["tie_xt60", "bottom_plate", "the tie threads down through the slot pair and back up round the XT60"]]
FEATURE_PURPOSE = {"bottom_plate": [{"at": [mx, my, T_BOT / 2], "for": "the motor shaft's C-clip under the base"}
                                    for mx, my in (motor_xy(k) for k in MOTORS)]}
ASSEMBLY = ["bottom_plate"] + [f"motor_{k}" for k in MOTORS] + [n for n in parts if n.startswith("screw_motor_")] + \
    [n for n in parts if n.startswith("lead_motor_")] + [n for n in parts if n.startswith("tie_motor_")] + \
    [n for n in parts if n.startswith("screw_stack_")] + [n for n in parts if n.startswith("spacer_esc_")] + ["esc"] + \
    [n for n in parts if n.startswith("spacer_fc_")] + ["fc"] + [n for n in parts if n.startswith("nut_stack_")] + \
    ["harness_fc_esc", "pigtail_pos", "pigtail_neg", "xt60", "tie_xt60"] + \
    [n for n in parts if n.startswith("standoff_")] + [n for n in parts if n.startswith("screw_standoff_bottom_")] + \
    [["camera_plate_left", "camera_plate_right", "camera", "screw_camera_left", "screw_camera_right"], "cable_camera",
     "top_plate"] + [n for n in parts if n.startswith("screw_standoff_top_")] + \
    ["battery_pad", "battery", "strap", "battery_lead_pos", "battery_lead_neg"] + \
    [f"prop_{k}" for k in MOTORS] + [f"nut_prop_{k}" for k in MOTORS]
JOINTS = [{"part": f"prop_{k}", "axis": [[*motor_xy(k), T_BOT], [0, 0, 1]], "range": [0, 120], "carry": [f"nut_prop_{k}"]}
          for k in MOTORS]
JOINS += [[f"prop_{k}", f"motor_{k}", "clamped on the shaft's shoulder by the M5 nyloc nut"] for k in MOTORS]
DRIVE = [{"name": f"prop_{k}", "path": [f"motor_{k}", f"prop_{k}"], "torque_Nm": 0.25} for k in MOTORS]
# the bottom plate under a punch-out (every motor at 2.5 x its static thrust) and one arm hit sideways in a crash
CARBON_PLATE = {"E": 60000.0, "yield": 500.0}        # quasi-isotropic 3K twill plate (ASSUMED typical values)
STRUCTURE = [{"part": "bottom_plate", "material": CARBON_PLATE, "fixed": [{"at": [SX, 0.0, T_BOT / 2], "r": 20.0}],
              "loads": [{"at": [mx, my, T_BOT], "r": 14.0, "force": [0.0, 0.0, 2.5 * THRUST_N]} for mx, my in (motor_xy(k) for k in MOTORS)],
              "safety": 2.0, "max_deflection_mm": 1.5, "name": "punch-out"},
             {"part": "bottom_plate", "material": CARBON_PLATE, "fixed": [{"at": [SX, 0.0, T_BOT / 2], "r": 20.0}],
              "loads": [{"at": [*motor_xy(2), T_BOT], "r": 14.0, "force": [-40.0, 40.0, 0.0]}],
              "safety": 2.0, "max_deflection_mm": 3.0, "name": "arm hit"}]

# the electrical system: every lead declared with its route (checked against the CAD)
ELECTRICAL = {
    "components": {
        "battery": elec("lipo_4s_1500", part="battery", limit_A=60.0),
        "xt60": {"kind": "connector", "type": "XT60", "part": "xt60"},
        "esc": elec("esc_4in1_30x30", part="esc"),
        **{f"motor_{k}": {"kind": "motor", "part": f"motor_{k}", "v_in": [11.0, 25.2], "avg_A": MOTOR_AVG_A,
                          "max_A": MOTOR_PEAK_A} for k in MOTORS},
        "fc": elec("fc_f405_30x30", part="fc"),
        "camera": elec("fpv_cam_19", part="camera"),
    },
    "wires": [{"from": "battery", "to": "xt60", "gauge": "14AWG", "length_mm": cable_length(BLEAD[n]), "route": BLEAD[n],
               "cable": f"battery_lead_{n}", "od_mm": P_OD} for n in XT_PIN_Y] +
             [{"from": "xt60", "to": "esc", "gauge": "14AWG", "length_mm": cable_length(PIG[n]), "route": PIG[n],
               "cable": f"pigtail_{n}", "od_mm": P_OD} for n in XT_PIN_Y] +
             [{"from": "esc", "to": f"motor_{k}", "gauge": "20AWG", "kind": "phase", "length_mm": cable_length(LEADS[(k, j)]),
               "route": LEADS[(k, j)], "cable": f"lead_motor_{k}_{'abc'[j + 1]}", "od_mm": M_OD, "through": [f"tie_motor_{k}"]}
              for k in MOTORS for j in (-1, 0, 1)] +
             [{"from": "esc", "to": "fc", "gauge": "28AWG", "length_mm": cable_length(HARNESS), "route": HARNESS,
               "cable": "harness_fc_esc", "od_mm": 4.0},
              {"from": "fc", "to": "esc", "kind": "signal"},
              {"from": "fc", "to": "camera", "gauge": "28AWG", "length_mm": cable_length(CAM_LEAD), "route": CAM_LEAD,
               "cable": "cable_camera", "od_mm": 3.0}],
    "flight": {"avg_fraction": 0.3},
}

# ---- outputs and requirements -----------------------------------------------------------------------------------------
_d_pair = 2 * R_MOTOR * math.sin(math.radians(45))                           # neighbouring motors
_cam_tip = Vector(CAM_X, 0, CAM_Z) + U_CAM * 15.5                            # the lens's front
_cam_clear = min(math.hypot(_cam_tip.X - mx, _cam_tip.Y - my) for mx, my in (motor_xy(2), motor_xy(4))) - PROP_R - 7.0
OUTPUTS = {"prop_tip_gap_mm": round(_d_pair - 2 * PROP_R, 1),
           "prop_to_camera_mm": round(_cam_clear, 1),
           "camera_uptilt_deg": CAM_TILT,
           "thrust_to_weight": round(4 * THRUST_N / (9.81e-3 * 640.0), 2),  # against a 640 g all-up weight budget
           "hover_minutes": round(1.5 * 0.85 * 60 / (4 * MOTOR_AVG_A), 1),     # 85 % of the pack at the cruise average
           "stack_room_mm": round(Z_TOP0 - (Z_FC + 1.6 + 3.3), 1),
           "battery_clear_of_props_mm": round(Z_BAT0 - (T_BOT + MOTOR["h"] + HUB_H), 1)}
REQUIRE = [{"output": "prop_tip_gap_mm", "min": 20.0, "why": "neighbouring props never touch, even flexing in a punch-out"},
           {"output": "prop_to_camera_mm", "min": 5.0, "why": "the front props clear the camera lens"},
           {"output": "camera_uptilt_deg", "min": 30.0, "max": 30.0, "why": "the brief's 30 deg uptilt"},
           {"output": "thrust_to_weight", "min": 4.0, "why": "freestyle: 4 : 1 with the pack on"},
           {"output": "hover_minutes", "min": 4.0, "why": "a freestyle pack lasts a 4-5 minute flight"},
           {"output": "stack_room_mm", "min": 3.0, "why": "the FC's USB-C and plugs clear the top plate"},
           {"output": "mass_g", "max": 650.0, "why": "all-up weight under 650 g: the 4 : 1 thrust budget"}]
CHOICES = {
    "motors": {"needs": "4 : 1 thrust to weight at ~640 g all-up on 4S with 5 inch props: >= 6.3 N each, ~9 N static",
               "pick": "4 x 2207 1750 KV, 16 mm M3 mount (pcad fpv_motor 2207, ASSUMED outline)",
               "over": "2306: lighter and cheaper, less torque for tri-blades in a punch-out"},
    "props": {"needs": "5 inch, tri-blade, smooth on 2207s, 32 mm tip gap on a 225 mm X", "pick": "5 x 3 tri-blade (pcad propeller)",
              "over": "5 x 4.3: more thrust, hotter motors and 2 A more current on 4S"},
    "battery": {"needs": "4-5 min freestyle, >= 100 A continuous, under 180 g", "pick": "4S 1500 mAh 75C (board lipo_4s_1500)",
                "over": "4S 1300: lighter and snappier, a minute shorter"},
    "connector": {"needs": "the pack's peak through one plug", "pick": "XT60 with Betaflight's current limit at 60 A (its burst rating)",
                  "over": "XT90: 90 A, but heavier and no 4S pack comes with one"},
    "esc / fc": {"needs": "4 x 28 A static, 30.5 mm stack, UART for the camera and OSD", "pick": "45 A 4-in-1 + F405 FC (catalogue, ASSUMED outlines)",
                 "over": "an AIO board: lighter, but one crash takes the ESC with the FC"},
    "frame": {"needs": "survive crashes, 225 mm X, room for a 30.5 stack and a 1500 pack", "pick": "4 mm unibody carbon bottom plate, 2 mm top and side plates",
              "over": "bolted replaceable arms: cheaper to repair, loosen in crashes"},
}
REFERENCES = {"bottom_plate": {"like": "a 5 inch freestyle unibody (Armattan Marmotte / Source One class): one 4 mm plate for body and arms"},
              "camera_plate_left": {"like": "the Source One V5's camera side plates keyed into the top and bottom plates"},
              "strap": {"like": "a top-mounted pack under one 20 mm strap through the top plate, as every freestyle frame"}}
IMPROVE = [{"what": "A VTX and a receiver with their antenna mounts", "why": "the camera has nowhere to send its picture yet", "parts": ["fc"]},
           {"what": "TPU arm guards and landing feet under the motors", "why": "the first crash scuffs the carbon and the motor bells",
            "parts": ["bottom_plate"]},
           {"what": "Verify the 2207, prop and board outlines against the makers' drawings", "why": "every bought part here is a typical "
            "outline (ASSUMED), not a measured one", "parts": ["motor_1", "esc", "fc", "camera"]}]
BOM = {"motor_*": "2207 1750 KV brushless motor (4)", "prop_*": "5 x 3 tri-blade propeller, 2 CW + 2 CCW",
       "nut_prop_*": "M5 nyloc prop nut (comes with the motors)", "screw_motor_*": "M3 x 6 button head (16)",
       "standoff_*": "M3 x 30 aluminium standoff, 5 mm round (4)", "screw_standoff_*": "M3 x 10 / M3 x 8 button head (8)",
       "screw_stack_*": "M3 x 25 socket head (4)", "spacer_*": "M3 nylon spacer 5 mm / 8 mm (8)", "nut_stack_*": "M3 nylon nut (4)",
       "esc": "4-in-1 ESC 45 A 30.5 mm", "fc": "F405 flight controller 30.5 mm", "camera": "19 mm micro FPV camera",
       "battery": "4S 1500 mAh 75C LiPo, XT60", "xt60": "XT60 pair (the pigtail's male half)", "strap": "20 mm battery strap",
       "tie_*": "2.5 mm zip tie (5)", "bottom_plate": "4 mm 3K carbon, routed", "top_plate": "2 mm 3K carbon, routed",
       "camera_plate_*": "2 mm 3K carbon, routed (2)", "battery_pad": "TPU anti-slip pad, printed"}
SPEC = {"size": [None, None, round(Z_BAT0 + BAT_H + STRAP_T + 6.6, 2)]}    # strap top to the tie heads under the arms
result = Compound(children=list(parts.values()))
