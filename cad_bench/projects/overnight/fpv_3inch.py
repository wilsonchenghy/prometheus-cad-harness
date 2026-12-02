# DESIGN SPEC: FPV_3INCH - a 3-inch freestyle FPV quadcopter, built at home from parts ordered online (the owner is
# asleep: common hobby choices, ASSUMED where marked).
# Requirements first (REQUIRE below): thrust-to-weight >= 5, hover throttle <= 40 %, all-up mass <= 200 g with the
# battery. NOT the brief's 160 g: the 4S 650 pack is ~80 g and four 1404s ~34 g; with a lightened frame this build is
# ~197 g. 160 g needs a 4S 450 (-25 g) or 1303-class motors (-12 g) as well: the owner's call, so it is reported, not hidden, props clear the frame, the camera, the battery and each other by >= 2 mm in plan, the arm survives a crash
# landing on one motor (FEA), the 4S pack and XT30 stay inside their ratings under a 30 A firmware current limit.
# World: x forward, y left, z up; the bottom plate's underside at z = 0; motors on the diagonals of a 140 mm wheelbase.
#   frame   : one 3 mm carbon-fibre bottom plate with its four arms (cut from sheet by a service: cnc2), a 2 mm carbon
#             top plate on four 25 mm M3 aluminium standoffs. No other structure.
#   motors  : four 1404 4600 KV (envelope, ASSUMED: 18 mm bell, 14 mm tall, 9 x 9 M2 base pattern), M2 x 5 screws from
#             under the arm; 3" tri-blade props drawn as their swept disc (76.2 mm) on a T-mount hub.
#   stack   : 20 x 20 four-in-one 20 A ESC under a 20 x 20 F4 flight controller, soft-mounted on nylon spacers on
#             four M2 bolts, nylon nuts on top; the VTX is the stack's third board.
#   fpv     : 19 mm micro camera in a printed TPU cradle tilted 20 deg up ahead of the stack, the 20 x 20 VTX on top of the
#             stack, its antenna in a printed TPU holder pointing up and back between the rear props.
#   power   : 4S 650 mAh 95C LiPo on the top plate under a hook-and-loop strap through two slots; XT30 pigtail out of
#             the back; 18 AWG pack leads, 24 AWG motor leads along the arms.
#   not modelled: the receiver (an ELRS nano, taped in the stack), solder joints, conformal coat.

import math
from build123d import *
from pcad import *

WB = 140.0                                   # mm motor to motor across the diagonal
MX = WB / 2 / math.sqrt(2)                   # 49.5: motor centre |x| = |y|
PROP_R = 3.0 * 25.4 / 2                      # 38.1
PLATE_B, PLATE_T, STANDOFF_H = 3.0, 2.0, 25.0
TOP_Z0 = PLATE_B + STANDOFF_H                # 28: top plate underside
TOP_Z1 = TOP_Z0 + PLATE_T                    # 30
MOTOR_H, BELL_D = 14.0, 18.0
PROP_Z0 = PLATE_B + MOTOR_H                  # 17: hub on the bell
MOTORS = [(MX, MX, -1), (MX, -MX, +1), (-MX, MX, +1), (-MX, -MX, -1)]   # (x, y, spin): props-in, +1 = CCW from above

parts = {}


def slab(pts, z0, t, r=2.0):
    return Pos(0, 0, z0) * rounded_profile(pts, r, t)


def rect(x0, x1, y0, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


# ---- bottom plate with arms (3 mm carbon): one outline, inside corners R1.5 (the router's bit) -----------------------------
BODY_X0, BODY_X1, BODY_Y = -46.0, 32.0, 14.5
STANDOFFS = [(8.0, 17.0), (8.0, -17.0), (-34.0, 9.0), (-34.0, -9.0)]   # clear of the stack, the camera and the props
outline = Pos((BODY_X0 + BODY_X1) / 2, 0) * RectangleRounded(BODY_X1 - BODY_X0, 2 * BODY_Y, 4.0)
for x, y in STANDOFFS[:2]:                                                 # ears for the front standoffs
    outline = outline + Pos(x, y) * Circle(4.5)
for x, y, _ in MOTORS:
    a = math.degrees(math.atan2(y, x))
    L = MX * math.sqrt(2)                                                  # tapered: 16 mm at the root (where a crash
    arm = Polygon((0, -8.0), (14.0, -8.0), (L, -4.5), (L, 4.5), (14.0, 8.0), (0, 8.0), align=None)   # bends it), 9 at the motor
    outline = outline + Rot(0, 0, a) * arm + Pos(x, y) * Circle(9.0)
for x0, x1, y0, y1 in ((-6.5, 6.5, -6.5, 6.5), (-30.0, -16.0, -7.5, 7.5)):     # windows: under the stack, behind it
    outline = outline - Pos((x0 + x1) / 2, (y0 + y1) / 2) * RectangleRounded(x1 - x0, y1 - y0, 2.0)
outline = offset(offset(outline, 3.0), -3.0)                               # closing: concave corners -> R3 (the arm roots)
bottom = extrude(outline, PLATE_B)
for x, y, _ in MOTORS:
    bottom = bottom - Pos(x, y, 0) * Cylinder(2.6, 10)                     # motor shaft / clip clearance
for x, y, _ in MOTORS:                                                     # 9 x 9 M2 motor pattern
    for dx, dy in ((4.5, 4.5), (4.5, -4.5), (-4.5, 4.5), (-4.5, -4.5)):
        bottom = bottom - Pos(x + dx, y + dy, 0) * Cylinder(1.2, 10)
STACK = [(10.0, 10.0), (10.0, -10.0), (-10.0, 10.0), (-10.0, -10.0)]       # 20 x 20 M2
CAM_SCREWS = [(24.0, 7.0), (24.0, -7.0)]
ANT_SCREWS = [(-43.0, 0.0)]
for x, y in STACK + CAM_SCREWS + ANT_SCREWS:
    bottom = bottom - Pos(x, y, 0) * Cylinder(1.2, 10)
for x, y in STANDOFFS:
    bottom = bottom - Pos(x, y, 0) * Cylinder(1.7, 10)
parts["frame_bottom"] = bottom

# ---- top plate (2 mm carbon) with the battery-strap slots -------------------------------------------------------------
top = Pos(0, 0, TOP_Z0) * extrude(offset(offset(Pos(-10.0, 0) * RectangleRounded(68.0, 31.0, 4.0) + Pos(8.0, 17.0) * Circle(4.5)
                                              + Pos(8.0, -17.0) * Circle(4.5), 1.5), -1.5), PLATE_T)
for x, y in STANDOFFS:
    top = top - Pos(x, y, TOP_Z0) * Cylinder(1.7, 10)
SLOT_Y, STRAP_X = 12.0, -22.0                                              # strap behind the stack's nuts
for s in (1, -1):                                                          # strap slots, ends round (the bit)
    top = top - Pos(0, 0, TOP_Z0 - 1) * rounded_profile(rect(STRAP_X - 8.0, STRAP_X + 8.0, s * SLOT_Y - 1.3, s * SLOT_Y + 1.3), 1.25, PLATE_T + 2)
for x0, x1 in ((-10.0, 5.0), (11.0, 21.0), (-41.0, -30.0)):             # lightening windows
    top = top - Pos(0, 0, TOP_Z0 - 1) * rounded_profile(rect(x0, x1, -6.0, 6.0), 2.0, PLATE_T + 2)
parts["frame_top"] = top

for k, (x, y) in enumerate(STANDOFFS):
    parts[f"standoff_{k}"] = Pos(x, y, PLATE_B) * (Cylinder(2.5, STANDOFF_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
                                                   - Cylinder(1.25, 3 * STANDOFF_H))      # M3 tapped through

# ---- motors and props ---------------------------------------------------------------------------------------------------
MOTOR, PROP = fpv_motor("1404"), {s: propeller(3.0, 3.0, 3, spin=s) for s in (1, -1)}   # the library's 1404 and a
for i, (x, y, s) in enumerate(MOTORS, 1):                                  # 3 x 3 tri-blade, each prop turned its
    parts[f"motor_{i}"] = Pos(x, y, PLATE_B) * MOTOR                       # motor's way (props-in)
    parts[f"prop_{i}"] = Pos(x, y, PROP_Z0) * Rot(0, 0, 40.0 * i) * PROP[s]

# ---- stack: 4-in-1 ESC under the flight controller, soft-mounted ----------------------------------------------------------
ESC_Z0, ESC_T = PLATE_B + 3.0, 4.5
FC_Z0, FC_T = ESC_Z0 + ESC_T + 3.5, 5.0
VTX_Z0, VTX_T = FC_Z0 + FC_T + 2.5, 4.0


def board(z0, t, h=13.5):
    b = Pos(0, 0, z0) * rounded_profile(rect(-h, h, -h, h), 2.0, t)
    for x, y in STACK:
        b = b - Pos(x, y, 0) * Cylinder(1.5, 60)                            # grommet holes (3 mm)
    return b


parts["esc"] = board(ESC_Z0, ESC_T)
parts["fc"] = board(FC_Z0, FC_T)
parts["vtx"] = board(VTX_Z0, VTX_T, 11.5)
for k, (x, y) in enumerate(STACK):
    parts[f"spacer_lo_{k}"] = Pos(x, y, PLATE_B) * (Cylinder(2.25, ESC_Z0 - PLATE_B, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Cylinder(1.1, 20))
    parts[f"spacer_hi_{k}"] = Pos(x, y, ESC_Z0 + ESC_T) * (Cylinder(2.25, FC_Z0 - ESC_Z0 - ESC_T, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Cylinder(1.1, 20))
    parts[f"spacer_top_{k}"] = Pos(x, y, FC_Z0 + FC_T) * (Cylinder(2.25, VTX_Z0 - FC_Z0 - FC_T, align=(Align.CENTER, Align.CENTER, Align.MIN)) - Cylinder(1.1, 20))
    parts[f"bolt_stack_{k}"] = Pos(x, y, 0) * Rot(180, 0, 0) * socket_head_screw("M2", 26, thread="cosmetic")
    parts[f"nut_stack_{k}"] = Pos(x, y, VTX_Z0 + VTX_T) * hex_nut("M2")

# ---- camera in its TPU cradle ahead of the stack, antenna holder at the back ---------------------------------------------
CAM_X, CAM_Z, CAM_TILT, CAM_W = 28.0, 18.5, 20.0, 19.0
cam_at = Pos(CAM_X, 0, CAM_Z) * Rot(0, -CAM_TILT, 0)
cam = Box(19.0, CAM_W, 19.0) + Pos(9.5, 0, 0) * Rot(0, 90, 0) * Cylinder(7.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
for s in (1, -1):                                                          # M2 tapped holes in its sides
    cam = cam - Pos(0, s * CAM_W / 2, 0) * Rot(90, 0, 0) * Cylinder(0.8, 5.0)
parts["camera"] = cam_at * cam
cr = Pos(26.0, 0, PLATE_B) * Box(12.0, CAM_W + 5.0, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
for s in (1, -1):
    cr += Pos(CAM_X, s * (CAM_W / 2 + 1.25), PLATE_B) * Box(12.0, 2.5, CAM_Z - PLATE_B + 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["camera_mount"] = cr - parts["camera"]                               # the cradle hugs the camera
ANT_O, ANT_D = Vector(-40.0, 0, PLATE_B + 3.0), Vector(-1, 0, 1).normalized()   # up and back at 45 deg
ant_at = Location(Plane(origin=ANT_O, z_dir=ANT_D))
holder = Pos(-40.0, 0, PLATE_B) * Box(10.0, 10.0, 9.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["antenna"] = ant_at * Cylinder(2.0, 50.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["antenna_mount"] = holder - ant_at * Cylinder(2.0, 60.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

# ---- battery, strap, XT30 -------------------------------------------------------------------------------------------------
BAT = (57.0, 31.0, 28.0)                                                    # 4S 650 mAh (ASSUMED envelope)
BAT_X, PAD_T = -5.0, 3.0
BAT_Z0 = TOP_Z1 + PAD_T                                                    # on a TPU pad over the standoff screw heads
for s_, t_ in ((1, "l"), (-1, "r")):                                       # two 6 mm rails under the pack's edges
    pad = Pos(BAT_X, s_ * (BAT[1] / 2 - 3.0), TOP_Z1) * Box(BAT[0], 6.0, PAD_T, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for x, y in STANDOFFS:
        pad = pad - Pos(x, y, TOP_Z1) * Cylinder(3.3, 10)
    parts[f"battery_pad_{t_}"] = pad
parts["battery"] = Pos(BAT_X, 0, BAT_Z0) * Box(*BAT, align=(Align.CENTER, Align.CENTER, Align.MIN))
SW, ST = 15.0, 1.2                                                          # strap width, thickness
strap = Pos(STRAP_X, 0, BAT_Z0 + BAT[2]) * Box(SW, BAT[1] + 2 * ST, ST, align=(Align.CENTER, Align.CENTER, Align.MIN))
for s in (1, -1):                                                          # down the pack's sides, in through the slots
    strap += Pos(STRAP_X, s * (BAT[1] / 2 + ST / 2), TOP_Z1) * Box(SW, ST, BAT[2] + PAD_T + ST, align=(Align.CENTER, Align.CENTER, Align.MIN))
    strap += Pos(STRAP_X, s * SLOT_Y, TOP_Z0 - ST) * Box(SW, 2.0, PLATE_T + ST, align=(Align.CENTER, Align.CENTER, Align.MIN))
strap += Pos(STRAP_X, 0, TOP_Z0 - ST) * Box(SW, 2 * SLOT_Y + 2.0, ST, align=(Align.CENTER, Align.CENTER, Align.MIN))
strap += Pos(STRAP_X, 0, BAT_Z0 + BAT[2] + ST) * (Box(SW + 3.0, 9.0, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN))   # (its
          - Box(SW - 1.0, 4.0, 4.0))                                                    #  cam buckle)
parts["battery_strap"] = edge_break(strap, 0.4)
XT_L, XT_W, XT_H = 32.0, 10.0, 5.0
XT_Y = 11.0                                                                 # beside the antenna (y = 0), not across it
XT_C = (BAT_X - BAT[0] / 2 - 3.0 - XT_L / 2, XT_Y, BAT_Z0 + 6.0)               # the mated pair right behind the pack, at
                                                                            # its lead's height: the lead runs straight in
parts["xt30"] = Pos(*XT_C) * xt_pair(XT_L, XT_W, XT_H)

# ---- fasteners (screws touch both parts: head on one, thread in the other) -----------------------------------------------
UP = Rot(180, 0, 0)
for k, (x, y) in enumerate(STANDOFFS):
    parts[f"screw_so_lo_{k}"] = Pos(x, y, 0) * UP * socket_head_screw("M3", 6, thread="pilot")
    parts[f"screw_so_hi_{k}"] = Pos(x, y, TOP_Z1) * socket_head_screw("M3", 6, thread="pilot")
for i, (mx, my, _) in enumerate(MOTORS, 1):
    for j, (dx, dy) in enumerate(((4.5, 4.5), (4.5, -4.5), (-4.5, 4.5), (-4.5, -4.5))):
        parts[f"screw_m{i}_{j}"] = Pos(mx + dx, my + dy, 0) * UP * socket_head_screw("M2", 5, thread="pilot")
for k, (x, y) in enumerate(CAM_SCREWS):
    parts[f"screw_cam_{k}"] = Pos(x, y, 0) * UP * socket_head_screw("M2", 5, thread="pilot")
parts["screw_ant"] = Pos(-43.0, 0, 0) * UP * socket_head_screw("M2", 5, thread="pilot")
for k, (x, y) in enumerate(CAM_SCREWS):                                     # pilot holes in the TPU
    parts["camera_mount"] = parts["camera_mount"] - Pos(x, y, PLATE_B) * Cylinder(0.8, 6, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["antenna_mount"] = parts["antenna_mount"] - Pos(-43.0, 0, PLATE_B) * Cylinder(0.8, 4, align=(Align.CENTER, Align.CENTER, Align.MIN))
for s in (1, -1):                                                           # the camera's side screws through the cradle
    parts[f"screw_camside_{'l' if s > 0 else 'r'}"] = cam_at * Pos(0, s * (CAM_W / 2 + 2.5), 0) * Rot(-90 * s, 0, 0) * \
        socket_head_screw("M2", 4, thread="pilot")
    parts["camera_mount"] = parts["camera_mount"] - cam_at * Pos(0, s * (CAM_W / 2 + 1.25), 0) * Rot(90, 0, 0) * Cylinder(1.2, 3.0)

# ---- wiring ---------------------------------------------------------------------------------------------------------------
LEAD_Z = PLATE_B + 1.4                                                     # a lead lying on the arm
WIRE_ROUTES = {}
for i, (x, y, _) in enumerate(MOTORS, 1):
    u = (x / abs(x), y / abs(y))
    r0 = MX - BELL_D / 2 - 0.1                                             # out of the motor's side, along the arm
    WIRE_ROUTES[f"cable_m{i}"] = [(u[0] * r0, u[1] * r0, LEAD_Z), (u[0] * 16.0, u[1] * 16.0, LEAD_Z),
                                  (u[0] * 14.2, u[1] * 14.2, ESC_Z0 + 1.5)]
XT_F, XT_R = XT_C[0] + XT_L / 2, XT_C[0] - XT_L / 2
CUP_Z, CUP_IN = XT_C[2] - 0.05 * XT_H, 2.05                              # solder-cup axis (xt_pair), wire depth in it
BX = BAT_X - BAT[0] / 2 - 0.1                                              # the pack's back face
RUN_Z = TOP_Z0 - 2.5                                                       # under the top plate, above the props' tips
for tag, dy in (("pos", 2.5), ("neg", -2.5)):                              # + and -: each wire into its own cup
    y = XT_Y + dy
    yr = 16.6 if dy > 0 else 14.2                                          # under the top plate: outboard of the
                                                                            # standoff at (-34, 9)
    y2 = 4.2 if dy > 0 else -4.2                                           # at the ESC's pads
    # the pack's own short lead: straight out of its back face into the XT30
    WIRE_ROUTES[f"cable_bat_xt30_{tag}"] = [(BX, y, CUP_Z), (XT_F - CUP_IN, y, CUP_Z)]
    # the frame's pigtail: out of the XT30's back, bent down behind the top plate, forward under it to the ESC
    WIRE_ROUTES[f"cable_xt30_esc_{tag}"] = [(XT_R + CUP_IN, y, CUP_Z), (XT_R - 4.0, y, CUP_Z), (XT_R - 9.0, y, CUP_Z - 6.0), (XT_R - 4.0, yr, RUN_Z),
                                            (-40.0, yr, RUN_Z), (-28.0, yr, RUN_Z), (-18.0, y2 * 1.5, ESC_Z0 + 2.0),
                                            (-13.6, y2, ESC_Z0 + 2.0)]
WIRE_OD = {**{f"cable_m{i}": 2.6 for i in range(1, 5)}, **{n: 2.3 for n in WIRE_ROUTES if "xt30" in n}}
for n, r in WIRE_ROUTES.items():                                           # leads lie in easy curves, never boxes
    parts[n] = cable(r, od=WIRE_OD[n], smooth=True)

# ---- numbers --------------------------------------------------------------------------------------------------------------
MASSES = {**{f"motor_{i}": 8.5 for i in range(1, 5)}, **{f"prop_{i}": 1.8 for i in range(1, 5)}, "esc": 6.0, "fc": 5.0,
          "vtx": 3.5, "camera": 6.0, "antenna": 2.0, "battery": 80.0, "xt30": 2.0, "battery_strap": 1.5}
CF_DENSITY = 1.6
plate_g = (parts["frame_bottom"].volume + parts["frame_top"].volume) / 1000.0 * CF_DENSITY
RHO = (("standoff_", 2.8), ("screw_", 7.85), ("bolt_", 7.85), ("nut_", 1.14), ("spacer_", 1.14), ("cable_", 1.5), ("camera_mount", 0.62),
       ("antenna_mount", 0.62), ("battery_pad_", 0.62))                    # g/cm3, as the harness weighs them
small_g = sum(parts[n].volume / 1000.0 * r for n in parts for k, r in RHO if n.startswith(k))
MASS_G = sum(MASSES.values()) + plate_g + small_g                          # (the harness's own mass check reports too)
THRUST_MAX_N = 3.9                                                         # per motor, 1404 4600 KV, 3" tri-blade, 4S (ASSUMED)
TW = 4 * THRUST_MAX_N / (MASS_G / 1000.0 * 9.81)
HOVER = math.sqrt(MASS_G / 1000.0 * 9.81 / 4 / THRUST_MAX_N)                # thrust ~ throttle^2
AVG_A = 4 * 2.8 + 0.65                                                     # freestyle average: motors + electronics (ASSUMED)
FLIGHT_MIN = 0.8 * 0.65 / AVG_A * 60.0


def plan_gap():
    """smallest plan-view gap from a prop disc to anything above or below it that the disc would hit, and between props"""
    g = [math.hypot(MX * 2, 0) - 2 * PROP_R]                               # neighbours, side by side
    for x, y, _ in MOTORS:
        for n in ("camera", "antenna", "xt30", *[f"standoff_{k}" for k in range(4)]):
            b = parts[n].bounding_box()
            cx, cy = min(max(x, b.min.X), b.max.X), min(max(y, b.min.Y), b.max.Y)
            if b.min.Z < PROP_Z0 + 5 and b.max.Z > PROP_Z0:
                g.append(math.hypot(x - cx, y - cy) - PROP_R)
    return min(g)


OUTPUTS = {"mass_g": round(MASS_G, 1), "thrust_to_weight": round(TW, 2), "hover_throttle": round(HOVER, 3),
           "prop_gap_mm": round(plan_gap(), 1), "flight_min": round(FLIGHT_MIN, 1)}
REQUIRE = [{"output": "thrust_to_weight", "min": 5.0, "why": "freestyle: punch-outs and flips"},
           {"output": "hover_throttle", "max": 0.40, "why": "headroom to recover from a dive"},
           {"output": "mass_g", "max": 200.0, "why": "a 3-inch on 4S 650 stays nimble (the brief's 160 g is not reachable with these parts: see the spec)"},
           {"output": "prop_gap_mm", "min": 2.0, "why": "the props clear each other, the camera, antenna and XT30"},
           {"output": "flight_min", "min": 2.5, "why": "a freestyle pack lasts a few minutes"}]

FLIGHT = {"motors": [{"part": f"motor_{i}", "pos": [x, y, PROP_Z0 + 2.5], "spin": s} for i, (x, y, s) in enumerate(MOTORS, 1)],
          "props": [[f"prop_{i}"] for i in range(1, 5)],
          "prop_d_in": 3.0, "thrust_max_N": THRUST_MAX_N, "k_torque": 0.010, "motor_tau_s": 0.02, "idle": 0.05,
          "cell_count": 4, "drag_coef": [0.006, 0.006, 0.015]}

# crash landing on one motor: 160 g stopped from 6 m/s in ~10 ms = ~100 N up through the motor, the body held
# (ASSUMED impact; carbon quasi-isotropic laminate E 50 GPa, 450 MPa)
STRUCTURE = [{"part": "frame_bottom", "material": {"E": 50000, "yield": 450},
              "fixed": [{"at": [x, y, PLATE_B / 2], "r": 3.0} for x, y in STANDOFFS + STACK],   # where the mass is bolted on
              "loads": [{"at": [MX, MX, PLATE_B / 2], "r": 8, "force": [0, 0, 100.0]}],
              "safety": 1.5}]                                          # (a crash: the arm may flex, it must not break)

ELECTRICAL = {
    "components": {
        "battery": {"kind": "battery", "part": "battery", "cells": 4, "chem": "lipo", "capacity_mAh": 650,
                    "c_cont": 95, "c_burst": 190, "limit_A": 30},      # Betaflight motor output / current limit
        "xt30": {"kind": "connector", "type": "XT30", "part": "xt30"},
        "esc": {"kind": "esc", "part": "esc", "v_in": [6.0, 17.4], "channels": 4, "cont_A": 20, "burst_A": 25},
        **{f"motor_{i}": {"kind": "motor", "part": f"motor_{i}", "v_in": [6.0, 17.4], "max_A": 13, "avg_A": 2.8}
           for i in range(1, 5)},
        "fc": {"kind": "load", "part": "fc", "v_in": [6.0, 26.0], "A": 0.15},
        "vtx": {"kind": "load", "part": "vtx", "v_in": [6.0, 26.0], "A": 0.35},
        "camera": {"kind": "load", "part": "camera", "v_in": [4.5, 20.0], "A": 0.15},
    },
    "wires": [
        {"from": "battery", "to": "xt30", "gauge": "18AWG", "length_mm": cable_length(WIRE_ROUTES["cable_bat_xt30_pos"]),
         "route": WIRE_ROUTES["cable_bat_xt30_pos"], "cable": "cable_bat_xt30_pos", "od_mm": 2.3},   # (the - runs beside it)
        {"from": "xt30", "to": "esc", "gauge": "18AWG", "length_mm": cable_length(WIRE_ROUTES["cable_xt30_esc_pos"]),
         "route": WIRE_ROUTES["cable_xt30_esc_pos"], "cable": "cable_xt30_esc_pos", "od_mm": 2.3},
        *[{"from": "esc", "to": f"motor_{i}", "gauge": "24AWG", "kind": "phase", "length_mm": cable_length(WIRE_ROUTES[f"cable_m{i}"]),
           "route": WIRE_ROUTES[f"cable_m{i}"], "cable": f"cable_m{i}", "od_mm": 2.6} for i in range(1, 5)],
        {"from": "esc", "to": "fc", "gauge": "26AWG", "length_mm": 20},         # the stack's 8-pin harness
        {"from": "fc", "to": "vtx", "gauge": "26AWG", "length_mm": 30},
        {"from": "fc", "to": "camera", "gauge": "28AWG", "length_mm": 35},
        {"from": "fc", "to": "esc", "kind": "signal"},                          # DShot600
    ],
}

PURCHASED = [n for n in parts if n.startswith(("screw_", "bolt_", "nut_", "spacer_", "standoff_", "motor_", "prop_",
                                                "cable_"))] + ["esc", "fc", "vtx", "camera", "antenna", "battery",
                                                              "battery_strap", "xt30"]
PLACEHOLDER = {**{f"motor_{i}": "pcad.fpv_motor('1404'): a typical outline, check the maker's drawing" for i in range(1, 5)},
               "esc": "20x20 4-in-1 ESC envelope", "fc": "20x20 F4 flight controller envelope",
               "vtx": "20x20 VTX envelope", "camera": "19 mm micro FPV camera envelope", "battery": "4S 650 mAh envelope"}
MATERIALS = {"frame_bottom": "carbon fibre plate 3 mm", "frame_top": "carbon fibre plate 2 mm",
             "camera_mount": "TPU 95A", "antenna_mount": "TPU 95A", "battery_pad_l": "TPU 95A", "battery_pad_r": "TPU 95A", "antenna": "PTFE tube + coax",
             "battery_strap": "nylon hook-and-loop", **{f"standoff_{k}": "aluminium 7075" for k in range(4)},
             **{n: "steel" for n in parts if n.startswith(("screw_", "bolt_"))},
             **{n: "nylon" for n in parts if n.startswith(("nut_", "spacer_"))},
             **{n: "polycarbonate" for n in parts if n.startswith("prop_")}}
PROCESS = {"frame_bottom": "cnc2", "frame_top": "cnc2"}
FEATURE_PURPOSE = {"frame_bottom": [{"d": 5.2, "for": "the motor shaft's circlip, which stands proud under the base"},
                                    {"cuts": "all", "for": "lightening windows"},
                                    ],
                   "frame_top": [{"cuts": "all", "for": "lightening windows and the strap slots"}]}
JOINS = [["antenna", "antenna_mount", "press fit"], ["vtx", "spacer_top_0", "press fit (soft-mount grommet)"],
         ["camera", "camera_mount", "screw thread"],
         *[[f"prop_{i}", f"motor_{i}", "screw thread (T-mount, 2 x M2 into the bell)"] for i in range(1, 5)],
         ["esc", "spacer_lo_0", "press fit (soft-mount grommet)"], ["fc", "spacer_hi_0", "press fit (soft-mount grommet)"],
         ["battery", "battery_strap", "strap"], ["battery_pad_l", "frame_top", "glue"], ["battery_pad_r", "frame_top", "glue"],
         *[j for t in ("pos", "neg") for j in ([f"cable_bat_xt30_{t}", "battery", "weld (the pack's lead)"],
                                               [f"cable_bat_xt30_{t}", "xt30", "weld (soldered into its cup)"],
                                               [f"cable_xt30_esc_{t}", "xt30", "weld (soldered into its cup)"],
                                               [f"cable_xt30_esc_{t}", "esc", "weld (soldered to the pads)"])],
         *[[f"cable_m{i}", f"motor_{i}", "weld (the motor's leads)"] for i in range(1, 5)],
         *[[f"cable_m{i}", "esc", "weld (soldered to the pads)"] for i in range(1, 5)]]
ROOT = "frame_bottom"
COLORS = {"frame_bottom": "#26292d", "frame_top": "#26292d", "camera_mount": "#e65100", "antenna_mount": "#e65100",
          "battery": "#37474f", "battery_strap": "#212121", "xt30": "#fbc02d", "esc": "#1b5e20", "fc": "#0d47a1",
          "vtx": "#4a148c", "camera": "#212121", "antenna": "#424242",
          **{f"prop_{i}": "#90caf9" for i in range(1, 5)}, **{f"motor_{i}": "#b0bec5" for i in range(1, 5)},
          **{f"cable_m{i}": "#212121" for i in range(1, 5)}, **{n: ("#c62828" if n.endswith("pos") else "#212121") for n in WIRE_ROUTES if "xt30" in n}}
CHOICES = {"motors": {"needs": "lift ~3x the 190 g all-up weight on 3 inch props, 4S, punchy enough for freestyle",
                      "pick": "4 x 1404 4600 KV brushless (props-in), 3 inch tri-blades",
                      "over": "1303.5 (lighter, short of thrust at this weight) or 1505 (heavier, needs bigger props)"},
           "power": {"needs": "~13 A per motor bursts, ~4 min hover, under 90 g",
                     "pick": "4S 650 mAh 75C LiPo on an XT30, strapped on top",
                     "over": "3S (less punch at 4600 KV) or 850 mAh (heavier, flies worse)"},
           "controller": {"needs": "4 ESC channels, a VTX, a camera, a receiver on a 20 x 20 stack",
                          "pick": "an F4 flight controller over a 20 A 4-in-1 ESC", "over": "AIO boards: one burnt FET bins it all"}}
BOM = {"motor_*": ("1404 4600 KV brushless motor (4)", "$40"), "prop_*": ("3\" tri-blade props, 2 sets", "$5"),
       "esc": ("20x20 4-in-1 20 A BLHeli_S ESC", "$30"), "fc": ("20x20 F4 flight controller", "$30"),
       "vtx": ("20x20 5.8 GHz VTX 400 mW", "$20"), "camera": ("19 mm micro FPV camera", "$20"),
       "antenna": ("5.8 GHz dipole, UFL", "$4"), "battery": ("4S 650 mAh 95C LiPo, XT30", "$15"),
       "battery_strap": ("15 mm battery strap", "$1"), "xt30": ("XT30 pair", "$1"),
       "standoff_*": ("M3 x 25 aluminium standoffs (4)", "$3"), "screw_*": ("M2 / M3 screws kit", "$4"),
       "bolt_*": ("M2 x 20 stack bolts (4)", "$1"), "nut_*": ("M2 nylon nuts", "$1"), "spacer_*": ("M2 nylon spacers", "$1"),
       "cable_*": ("18 / 24 AWG silicone wire", "$3"), "frame_*": ("carbon plates cut by a service", "$15")}
# bought total ~ $194 (frame cut by a service included); ASSUMED prices
REFERENCES = {"frame_bottom": {"like": "3-inch freestyle frames: unibody 3 mm carbon bottom + 2 mm top plate on 25 mm standoffs, 20x20 stack"},
              "camera_mount": {"like": "printed TPU micro-camera cradles with side screws"}}
ASSEMBLY = ["frame_bottom", *[f"standoff_{k}" for k in range(4)], *[f"screw_so_lo_{k}" for k in range(4)],
            *[f"motor_{i}" for i in range(1, 5)], *[f"screw_m{i}_{j}" for i in range(1, 5) for j in range(4)],
            *[f"spacer_lo_{k}" for k in range(4)], "esc", *[f"spacer_hi_{k}" for k in range(4)], "fc",
            *[f"spacer_top_{k}" for k in range(4)], "vtx", *[f"bolt_stack_{k}" for k in range(4)], *[f"nut_stack_{k}" for k in range(4)],
            "camera_mount", "screw_cam_0", "screw_cam_1", "camera", "screw_camside_l", "screw_camside_r",
            "antenna_mount", "screw_ant", "antenna", "frame_top", *[f"screw_so_hi_{k}" for k in range(4)],
            "battery_pad_l", "battery_pad_r", "battery_strap", "battery", "xt30", *[f"prop_{i}" for i in range(1, 5)]]
FINISH = {"camera_mount": (0.6, False), "antenna_mount": (0.6, False)}   # (the carbon plates: router-cut, edges sanded)
for _n, (_r, _ch) in FINISH.items():
    parts[_n] = edge_break(parts[_n], _r, chamfer=_ch)
result = Compound(children=list(parts.values()))
