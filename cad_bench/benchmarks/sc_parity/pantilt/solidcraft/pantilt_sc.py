# DESIGN SPEC: PANTILT - a desk pan-tilt head for a Raspberry Pi Camera Module 2 on two SG90 micro servos.
# Brief: pan +-90 deg, tilt -30 (down) .. +60 (up) deg, PLA, stands on a desk without screws.
# Requirements (no person to ask: the common hobby answers, ASSUMED, written here so they can be corrected):
#   - made on a hobby FDM printer in PLA (no supports needed: every part prints on a flat face);
#   - for a maker's desk: the Pi sits behind the head, its leads and the camera ribbon run to it; indoors, hand-set;
#   - budget for bought parts ~$20: two SG90s (given), one thin-section bearing, the camera (owned), screws, feet;
#   - stays put when the ribbon is tugged or the head is knocked: tip-over force at the lens >= 1.5 N, the centre of
#     gravity >= 25 mm inside the feet in every pose, so the base is printed solid (100 % infill) as its own ballast.
# Layout (world: x forward = where the camera looks at pan 0 / tilt 0, y left, z up, desk z = 0): see pantilt_build.py.
# CAD: SolidCraft (pantilt.sc, written by pantilt_build.py; open and edit it in SolidCraft). This program holds the
#   function: declarations, outputs, requirements, the cables routed from the pose; it reads every dimension from the
#   design and takes every part from it.

import math
import os
from build123d import *
from pcad import *
from boards import board, elec

PAN = 0.0                                # deg, + turns left (toward +y): the MOTION input of the pan servo
TILT = 0.0                               # deg, + looks up: the MOTION input of the tilt servo

# ---- every dimension lives in the SolidCraft design (edit it there: the parts and these values follow) --------------
import scraft
SC_DESIGN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pantilt.sc")
V = scraft.values(SC_DESIGN, PAN=f"{float(PAN)} deg", TILT=f"{float(TILT)} deg")
SV = SG90
BRG = "6808"
BRG_ID, BRG_OD, BRG_W = BEARINGS[BRG][:3]
BASE_R, DECK_R, ZP = V["BASE_R"], V["DECK_R"], V["ZP"]
DECK_Z1 = V["DECK_Z1"]
DECK_Z0 = DECK_Z1 - BRG_W
PLATE_Z0, PLATE_T, PLATE_R = V["PLATE_Z0"], V["PLATE_T"], V["PLATE_R"]
XT, YT, ZT = V["XT"], V["YT"], V["ZT"]
PILLAR_T, PILLAR_W = V["PILLAR_T"], V["PILLAR_W"]
PILLAR_X1 = XT + SG90_HOLDER_FACE + 0.5
PILLAR_X0 = PILLAR_X1 - PILLAR_T
X_BIGHT1, X_PCB = V["X_BIGHT1"], V["X_PCB"]
FEET_R, FOOT_D, FOOT_H = V["FEET_R"], V["FOOT_D"], V["FOOT_H"]
FEET = [(FEET_R * math.cos(math.radians(a)), FEET_R * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]
CAM_INFO = {"pcb": (25.0, 23.86, 1.0), "holes": [(2.0, 2.0), (23.0, 2.0), (2.0, 14.5), (23.0, 14.5)], "lens": (12.5, 14.4)}
LEAD_OD = 2.6                            # an SG90's flat 3-wire lead as a round envelope
RIB_W, RIB_T = 16.0, 0.3                 # the Camera Module 2's 15-way 1 mm FFC

# ---- frames (the same as the design's moves: the cables are routed from the pose) -----------------------------------
L_PAN = Pos(0, 0, ZP)
R_PAN = Rot(0, 0, PAN)
L_TILT = Location(Plane(origin=(XT, YT, ZT), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))
R_TILT = Rot(0, 0, TILT)
YOKE_AT = R_PAN
FORK_AT = R_PAN * L_TILT * R_TILT
CAM_LOCAL = Location(Plane(origin=(X_PCB, CAM_INFO["lens"][1], SG90_MID_Z - CAM_INFO["lens"][0]), x_dir=(0, 0, 1), z_dir=(1, 0, 0)))

# ---- geometry: every part is a body of the SolidCraft design, posed by its PAN / TILT parameters ---------------------
parts = scraft.parts(SC_DESIGN, PAN=f"{float(PAN)} deg", TILT=f"{float(TILT)} deg")


def wpt(loc, x, y, z):
    v = (loc * Pos(x, y, z)).position
    return (round(v.X, 3), round(v.Y, 3), round(v.Z, 3))


# ---- cables: the pan lead out of the base's back; the tilt lead and the ribbon down the pillar's back ---------------------
ch_z = ZP + SV["body_z"][0] + 3.0
ROUTE_PAN = [(SV["body_x"][0] - 0.01, 0.0, ch_z), (SV["body_x"][0] - 6.0, 0.0, ch_z), (-BASE_R - 2.0, 0.0, ch_z),
             (-BASE_R - 14.0, 0.0, ch_z - 2.0), (-BASE_R - 22.0, 0.0, ch_z - 6.0)]
parts["cable_pan_lead"] = cable(ROUTE_PAN, LEAD_OD, smooth=True)
# the tilt lead leaves the case's -x end low down, out of the holder's bottom slot, round the pillar's left side,
# down its back beside the ribbon and out of the head
tl0 = wpt(YOKE_AT * L_TILT, SV["body_x"][0] - 0.01, 0.0, SV["body_z"][0] + 3.0)
tl0b = wpt(YOKE_AT * L_TILT, SV["body_x"][0] - 2.7, 0.0, SV["body_z"][0] + 3.0)                 # out of the case end
tl1 = wpt(YOKE_AT * L_TILT, SV["body_x"][0] - 2.7, -(SV["body_half_y"] + SG90_HOLDER_WALL + 2.0), SV["body_z"][0] + 3.0)   # down the slot
tl2 = wpt(YOKE_AT, PILLAR_X1 + 3.0, PILLAR_W / 2 + 3.5, ZT - 15.0)                               # round the pillar's left side
tl3 = wpt(YOKE_AT, PILLAR_X0 - 3.0, PILLAR_W / 2 + 3.5, ZT - 21.0)
tl4 = wpt(YOKE_AT, PILLAR_X0 - 10.0, 10.5, ZT - 27.0)                                             # beside the ribbon, out
tl5 = wpt(YOKE_AT, PILLAR_X0 - 22.0, 10.5, ZT - 36.0)
ROUTE_TILT = [tl0, tl0b, tl1, tl2, tl3, tl4, tl5]
parts["cable_tilt_lead"] = cable(ROUTE_TILT, LEAD_OD, smooth=True)
# the camera ribbon: out of the FPC connector (on the PCB's back, at its lower edge), straight down below the fork,
# back under the holder, over the plate's edge behind the pillar and out beside the tilt lead
rb0 = wpt(FORK_AT * CAM_LOCAL, 12.5, CAM_INFO["pcb"][1] + 0.5, -1.25)
rb0b = wpt(FORK_AT * CAM_LOCAL, 12.5, CAM_INFO["pcb"][1] + 8.0, -1.25)       # leaves along the board, then folds back
RIB_Z = PLATE_Z0 + PLATE_T + 4.5                                      # the run back to the pillar's window, over the plate
RIB_PATH = [(8.0, 0.0, RIB_Z), (-PLATE_R - 4.0, 0.0, RIB_Z), (-DECK_R - 9.0, 0.0, DECK_Z1), (-BASE_R, 0.0, DECK_Z1 - 11.0)]
ROUTE_RIBBON = [rb0, rb0b] + [wpt(YOKE_AT, *q) for q in RIB_PATH]
rib_flat = (FORK_AT * CAM_LOCAL * Pos(0, 0, 1)).position - (FORK_AT * CAM_LOCAL * Pos(0, 0, 0)).position
parts["cable_camera_ribbon"] = ribbon(ROUTE_RIBBON, RIB_W, RIB_T, bend_r=3.0, flat_dir=tuple(rib_flat))

# ---- declarations ---------------------------------------------------------------------------------------------------------
INTENT = "mechanism"
ROOT = "base"
PURCHASED = ["servo_pan", "servo_tilt", "horn_pan", "horn_tilt", "bearing_pan", "camera", "screws_servo_pan",
             "screws_servo_tilt", "pivot_tilt", "cable_pan_lead", "cable_tilt_lead", "cable_camera_ribbon"] + \
            [n for n in parts if n.startswith(("foot_", "screw_camera_"))]
MATERIALS = {"base": "PLA (printed solid, 100 % infill: its own ballast)", "yoke": "PLA", "camera_fork": "PLA",
             **{n: "silicone" for n in parts if n.startswith("foot_")},
             **{n: "steel" for n in parts if n.startswith(("screw", "pivot_", "bearing_"))},
             "servo_pan": "SG90 micro servo (bought)", "servo_tilt": "SG90 micro servo (bought)",
             "horn_pan": "nylon (servo horn)", "horn_tilt": "nylon (servo horn)",
             "cable_pan_lead": "the servo's own lead", "cable_tilt_lead": "the servo's own lead",
             "cable_camera_ribbon": "15-way 1 mm FFC (the camera's ribbon)"}
DENSITY = {"base": 1.24, **{n: 1.1 for n in parts if n.startswith("foot_")}}
MASSES = {"servo_pan": 9.0, "servo_tilt": 9.0, "horn_pan": 0.8, "horn_tilt": 0.8, "bearing_pan": 32.0,
          "cable_pan_lead": 1.0, "cable_tilt_lead": 1.0, "cable_camera_ribbon": 1.5}
COLORS = {"base": "#37474f", "yoke": "#eceff1", "camera_fork": "#eceff1", "servo_pan": "#1565c0", "servo_tilt": "#1565c0",
          "horn_pan": "#f5f5f5", "horn_tilt": "#f5f5f5", "bearing_pan": "#b0bec5",
          **{n: "#263238" for n in parts if n.startswith("foot_")},
          "cable_pan_lead": "#6d4c41", "cable_tilt_lead": "#6d4c41", "cable_camera_ribbon": "#f1e3c8"}
PAN_GROUP = ["horn_pan", "yoke", "servo_tilt", "screws_servo_tilt", "pivot_tilt", "horn_tilt", "camera_fork", "camera",
             *[n for n in parts if n.startswith("screw_camera_")], "cable_tilt_lead", "cable_camera_ribbon"]
TILT_GROUP = ["horn_tilt", "camera_fork", "camera", *[n for n in parts if n.startswith("screw_camera_")], "cable_camera_ribbon"]
JOINTS = [{"name": "pan", "part": "yoke", "carry": [n for n in PAN_GROUP if n != "yoke"], "axis": [[0, 0, ZP], [0, 0, 1]],
           "range": [-90, 90], "rating": {"radial_N": 2000, "axial_N": 600, "moment_Nm": 5.0}},
          {"name": "tilt", "part": "camera_fork", "carry": [n for n in TILT_GROUP if n != "camera_fork"],
           "axis": [[XT, YT, ZT], [0, -1, 0]], "range": [-30, 60]}]
MOTION = [{"param": "PAN", "range": [-90, 90], "steps": 4, "unit": "deg"},
          {"param": "TILT", "range": [-30, 60], "steps": 3, "unit": "deg"}]
FLEX = ["cable_tilt_lead", "cable_camera_ribbon"]
JOINS = [["horn_pan", "servo_pan", "spline (horn on the output shaft, horn screw)"],
         ["yoke", "horn_pan", "screwed (2 x M2 self-tappers through the plate into the horn's 8 and 12 mm holes)"],
         ["bearing_pan", "base", "press fit (outer race in the deck's seat)"],
         ["yoke", "bearing_pan", "press fit (spigot in the inner race)"],
         ["horn_tilt", "servo_tilt", "spline (horn on the output shaft, horn screw)"],
         ["camera_fork", "horn_tilt", "screwed (2 x M2 self-tappers through the horn arm into the horn)"],
         ["cable_pan_lead", "servo_pan", "weld (the servo's own lead)"],
         ["cable_tilt_lead", "servo_tilt", "weld (the servo's own lead)"],
         ["cable_camera_ribbon", "camera", "press fit (FFC in the camera's connector)"],
         *[[f"foot_{k + 1}", "base", "self-adhesive pad"] for k in range(len(FEET))]]
ASSEMBLY = ["base", *[f"foot_{k + 1}" for k in range(len(FEET))], "servo_pan", "screws_servo_pan", "cable_pan_lead",
            "bearing_pan", "horn_pan", "yoke", "servo_tilt", "screws_servo_tilt", "cable_tilt_lead", "horn_tilt",
            "camera_fork", "pivot_tilt", "camera", *[n for n in parts if n.startswith("screw_camera_")], "cable_camera_ribbon"]
FEATURE_PURPOSE = {"yoke": [{"d": 1.6, "for": "2 x M2 self-tappers through the plate into the pan horn's 8 and 12 mm holes"},
                            {"d": 5.2, "for": "driver access to the pan servo's horn screw"}],
                   "camera_fork": [{"d": 5.2, "for": "driver access to the tilt servo's horn screw"},
                                   {"d": 1.6, "for": "2 x M2 self-tappers through the horn arm into the tilt horn's holes"}]}
BOARDS = {"camera": {"allow": {"ribbon": ["cable_camera_ribbon"]}}}
HIDDEN_OK = ["camera", "cable_camera_ribbon", "cable_tilt_lead", "cable_pan_lead"]   # a camera on a fork shows; the leads leave the head
PASS_THROUGH = [["cable_camera_ribbon", "yoke", "the camera's ribbon leaves the head through the pillar's window, to the Pi"]]
SUPPORT = {"feet": [f"foot_{k + 1}" for k in range(len(FEET))], "margin": 25}
ACTUATORS = {"PAN": {"output": "pan_deg", "model": "SG90", "stall_Nm": SV["stall_Nm"], "speed_dps": SV["speed_dps"],
                     "travel": [-90, 90], "load_Nm": 0.02, "rate_dps": 120, "safety": 2,
                     "why": "the bearing carries the head; the servo sees bearing friction and the leads' drag"},
             "TILT": {"output": "tilt_deg", "model": "SG90", "stall_Nm": SV["stall_Nm"], "speed_dps": SV["speed_dps"],
                      "travel": [-30, 60], "load_Nm": 0.01, "rate_dps": 120, "safety": 2,
                      "why": "camera, fork and screws (~15 g) a few mm off the axis, plus the ribbon's drag"}}
PLAY = [{"param": "TILT", "limit": 2.0, "unit": "deg",
         "sources": [{"name": "SG90 gear backlash", "actuator": 1.0}, {"name": "pivot screw in its clearance hole", "clearance_mm": 0.3, "span_mm": 38.0}]},
        {"param": "PAN", "limit": 2.0, "unit": "deg",
         "sources": [{"name": "SG90 gear backlash", "actuator": 1.0}, {"name": "spigot in the bearing bore", "clearance_mm": 0.1, "span_mm": 40.0}]}]
STRUCTURE = [{"part": "yoke", "material": "PLA", "build_dir": [0, 0, 1],
              "fixed": [{"at": [0, 0, PLATE_Z0], "r": 20.0}],
              "loads": [{"at": [XT + 2.0, 5.0, ZT - SV["body_half_y"] - SG90_HOLDER_WALL], "r": 6.0, "force": [5.0, 0.0, -3.0]}],
              "safety": 2, "max_deflection_mm": 0.5, "why": "a hand knocks the camera forward and down"}]
CHOICES = {"servos": {"needs": "pan +-90 and tilt -30..+60 at a few deg/s; tilt load ~0.005 N m (a 15 g camera stage), pan load a bearing's friction",
                      "pick": "2 x SG90 (given by the brief): 0.176 N m, 180 deg travel, 9 g",
                      "over": "MG90S: metal gears for the same case, not needed at this load; a 25 kg bus servo: 10x the price"},
           "pan bearing": {"needs": "the pan stage held against knocks and the leads' pull, not hung on the servo's output spline",
                           "pick": "6808 thin-section ball bearing (40 x 52 x 7) in the deck, the yoke's spigot in its bore, the horn only drives",
                           "over": "the kit's U bracket with an idler screw under the holder: needs a hollow base the bight swings through; a printed bush: PLA on PLA, wears and sticks"},
           "stability": {"needs": "tip-over force at the lens >= 1.5 N, CG >= 25 mm inside the feet in every pose, no screws into the desk",
                         "pick": "a R56 drum base printed solid (100 % infill, 1.24 g/cm3): about 270 g of ballast for the price of filament, silicone feet",
                         "over": "a steel disc in a pocket: a part to source and glue; a wider thin base: slides and looks like a tray"},
           "controller and power supply": {"needs": "two 50 Hz PWM channels, 5 V at up to 1.4 A (both servos stalled), the camera on the CSI port",
                                    "pick": "the Raspberry Pi the camera plugs into: GPIO PWM (pigpio) and its 5.1 V supply rail; nothing on the head",
                                    "over": "a PCA9685 servo board: 16 channels for 2 servos, a board to mount and power"}}
ELECTRICAL = {
    "components": {
        "pi_5v": {"kind": "supply", "v_out": 5.1, "max_A": 1.5},   # the official Pi PSU: 5.1 V
        "servo_pan": {"kind": "load", "part": "servo_pan", "v_in": [4.8, 6.0], "A": 0.15, "max_A": 0.7, "actuator": True},
        "servo_tilt": {"kind": "load", "part": "servo_tilt", "v_in": [4.8, 6.0], "A": 0.15, "max_A": 0.7, "actuator": True},
    },
    "wires": [
        {"from": "pi_5v", "to": "servo_pan", "gauge": "26AWG", "length_mm": 250, "route": ROUTE_PAN, "cable": "cable_pan_lead", "od_mm": LEAD_OD},
        {"from": "pi_5v", "to": "servo_tilt", "gauge": "26AWG", "length_mm": 250, "route": ROUTE_TILT, "cable": "cable_tilt_lead", "od_mm": LEAD_OD},
        {"from": "pi_5v", "to": "servo_pan", "kind": "signal"}, {"from": "pi_5v", "to": "servo_tilt", "kind": "signal"},
    ],
}
BOM = {"servo_*": ("SG90 micro servo (x2, with horn)", "$3 each"), "horn_*": ("comes with the servo", ""),
       "bearing_pan": ("6808 thin-section ball bearing 40 x 52 x 7", "$6"),
       "camera": ("Raspberry Pi Camera Module 2 (owned) with a 300 mm 15-way ribbon", "$25"),
       "screws_servo_*": ("M2 x 5 self-tapping screws (x4)", "$1"), "pivot_tilt": ("M3 x 5 socket screw", "$0.10"),
       "screw_camera_*": ("M2 x 6 self-tapping screws (x4)", "$1"), "foot_*": ("self-adhesive silicone bumpers 12 x 3 (x4)", "$1"),
       "cable_*": ("the servos' own leads and the camera ribbon", "")}
REFERENCES = {"yoke": {"like": "Pimoroni Pan-Tilt HAT / Adafruit mini pan-tilt kit: the tilt servo lying across the pan stage, the camera on a U bracket in front"},
              "base": {"like": "security-camera and webcam bases: a weighted drum with the pan stage on a bearing"}}
IMPROVE = ["a hub for the ribbon and the tilt lead across the pan joint, so every cable leaves the base at one exit",
           "a cover over the fork's horn arm and pivot screw heads (they show)",
           "a dial of the pan angle on the deck's rim"]

# ---- what it does ---------------------------------------------------------------------------------------------------------
_dens = {"base": 1.24, "yoke": 0.62, "camera_fork": 0.62, **{n: 1.1 for n in parts if n.startswith("foot_")}}
_m, _mx, _mz = 0.0, 0.0, 0.0
for n, p in parts.items():
    g = MASSES.get(n, 3.0 if n == "camera" else 0.3 if n.startswith(("screw", "pivot")) else p.volume / 1000.0 * _dens.get(n, 7.85))
    c = p.center(CenterOf.BOUNDING_BOX)
    _m, _mx, _mz = _m + g, _mx + g * c.X, _mz + g * c.Z
CG_X, CG_Z = _mx / _m, _mz / _m
LENS = (FORK_AT * CAM_LOCAL * Pos(CAM_INFO["lens"][0], CAM_INFO["lens"][1], 5.2)).position
FEET_X = min(fx for fx, fy in FEET)                                         # the rear feet's centres: it tips about there
TIP_N = (_m / 1000.0 * 9.81) * (CG_X - FEET_X) / LENS.Z                   # a push along -x at the lens
OUTPUTS = {"pan_deg": PAN, "tilt_deg": TILT, "lens_height_mm": round(LENS.Z, 1), "tip_force_N": round(TIP_N, 2),
           "pan_sweep_deg": MOTION[0]["range"][1] - MOTION[0]["range"][0], "tilt_up_deg": MOTION[1]["range"][1],
           "tilt_down_deg": -MOTION[1]["range"][0], "cg_height_mm": round(CG_Z, 1)}
REQUIRE = [{"output": "tip_force_N", "min": 1.5, "when": {"TILT": 0}, "why": "a knock at the lens does not tip it (level camera)"},
           {"output": "tip_force_N", "min": 1.2, "why": "a tug on the ribbon (under 1 N) does not tip it in any pose, pushed at the lens at its highest"},
           {"output": "lens_height_mm", "min": 60.0, "why": "sees over a keyboard and the desk clutter"},
           {"output": "pan_sweep_deg", "min": 180.0, "why": "the brief: pan +-90 deg"},
           {"output": "tilt_up_deg", "min": 60.0, "why": "the brief: tilt up to +60 deg"},
           {"output": "tilt_down_deg", "min": 30.0, "why": "the brief: tilt down to -30 deg"},
           {"output": "mass_g", "max": 500.0, "why": "a desk gadget, not a paperweight"}]
SPEC = {"size": [2 * BASE_R + 22.0, 2 * BASE_R, ZT + CAM_INFO["lens"][1] + 1.0 + FOOT_H], "tol": 0.03}   # x: the pan lead's tail
result = Compound(children=list(parts.values()))
