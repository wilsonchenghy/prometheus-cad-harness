# DESIGN SPEC: BALANCE_BOT - a two-wheeled self-balancing robot (an inverted pendulum on wheels), ~260 mm tall.
# The owner was asleep, so these are common hobby assumptions (agent_instructions step 00):
#   builder: 3D printer (PETG / TPU) + laser cutter (3 mm birch plywood); bought electronics and fasteners.
#   use: indoors on a desk or a hard floor; balances in place, driven around over Bluetooth.
# Requirements (REQUIRE and BALANCE below), written first:
#   - no backlash between motor and wheel (a balancer's controller hunts in a gearbox's 1-3 deg of play: the jitter
#     every N20 / TT-motor balance bot has); catches a 15 deg lean released at rest, takes a shove;
#   - CG well above the axle (>= 60 mm: a slow fall, easy to catch), the IMU within 20 mm of the axle height;
#   - >= 45 min on a battery; under 700 g; >= 20 mm under the motors to the floor.
# Why direct-drive BLDC (CHOICES below): a gimbal motor on FOC has no gearbox (no backlash, no gear noise), a smooth
#   torque the controller sets directly, and its own encoder; the catch needs ~0.01 N m a wheel, the GL30 gives 0.28.
# World: x forward, y left, z up, ground z = 0; the wheel axle along y at x = 0, z = R_WHEEL.
#   drive  : two CubeMars GL30 gimbal motors (pcad.gl30: stator + rotor, the magnetic encoder in its base), each
#            bolted by its 3 base holes to a printed PETG L-bracket on the bench (the screws from the bracket's inner
#            side), then the bracket screwed up under the bottom deck; the lead leaves through a slot in the bracket.
#   wheels : 80 x 22 mm printed PETG rims with printed TPU treaded tyres (pcad.rc_wheel), bolted straight to the
#            rotor face by 4 M3 x 6 on its PCD 20, the heads down counterbores from the outside (direct drive).
#   decks  : three 3 mm laser-cut birch plywood decks on M3 aluminium F-F standoffs (80 mm): bottom deck = the two
#            brackets under it, the IMU hung under it near the axle, two SimpleFOC Mini drivers on header sockets;
#            middle = ESP32 DevKit; top = 3S 650 LiPo under a hook-and-loop strap, the XT30, the 5 V regulator.
#   power  : 3S LiPo -> XT30 -> SimpleFOC Mini right -> left (VM daisy-chained); XT30 -> 5 V regulator -> ESP32, IMU.
#   not modelled: a power switch (unplug the XT30), signal wires (declared as signals), the firmware.

import math
import numpy as np
from build123d import *
from pcad import *
from boards import board, elec, info

R_WHEEL, W_WHEEL = 40.0, 22.0
Y_PLATE, PLATE_T = 10.0, 4.0                    # bracket plates: inner face at |y| = 10, 4 thick
Y_BASE = Y_PLATE + PLATE_T                      # GL30 base face, each side
Y_ROT = Y_BASE + GL30["length"]                 # rotor face = the wheel's inner face
DECK_T, DECK_X, DECK_Y = 3.0, 50.0, 32.0        # decks: x -50..50, y -32..32
Z1 = 60.0                                       # bottom deck underside (clear of the motors' tops, 57.3)
Z2 = Z1 + DECK_T + 80.0                         # middle deck underside (80 mm standoffs)
Z3 = Z2 + DECK_T + 80.0                         # top deck underside
LOW_POSTS = [(sx * 40.0, sy * 24.0) for sx in (1, -1) for sy in (1, -1)]
UP_POSTS = [(sx * 46.0, sy * 26.0) for sx in (1, -1) for sy in (1, -1)]
SIDES = (("l", 1), ("r", -1))
C_MIN_ = (Align.CENTER, Align.CENTER, Align.MIN)

parts = {}


def deck(z0, holes=(), slots=()):
    d = fillet_vertical_edges(Pos(0, 0, z0 + DECK_T / 2) * Box(2 * DECK_X, 2 * DECK_Y, DECK_T), 6.0)
    for x, y, r in holes:
        d -= Pos(x, y, z0) * Cylinder(r, 3 * DECK_T)
    for x, y, lx, ly in slots:
        d -= Pos(x, y, z0) * Box(lx, ly, 3 * DECK_T)
    return d


def fasten(name, at, up, size, length, clear=(), tap=()):
    """a socket screw at ``at`` (head bearing face), shank up (from below) or down (from above); clearance holes in
    ``clear``, pilot holes in ``tap``"""
    loc = Pos(*at) * (Rot(180, 0, 0) if up else Rot(0, 0, 0))
    parts[name] = loc * socket_head_screw(size, length, thread="pilot")
    for c in clear:
        parts[c] = parts[c] - loc * Pos(0, 0, -length) * Cylinder(clearance_hole_d(size) / 2, length, align=C_MIN_)
    for t in tap:
        parts[t] = parts[t] - loc * Pos(0, 0, -length) * Cylinder(tap_drill_d(size) / 2, length, align=C_MIN_)


# ---- drive: two GL30s, direct drive -----------------------------------------------------------------------------
def motor_at(s):
    """the GL30's joint frame (axis +Z, rotor face z = 0) -> the robot: axis outboard along s*y, rotor face at s*Y_ROT"""
    return Pos(0, s * Y_ROT, R_WHEEL) * Rot(-90 * s, 0, 0)


_lx, _ly, _llx, _lly = GL30["lead"]                       # (the lead block on the GL30's base, as pcad draws it)
LEAD_AT = (_lx, _ly + _lly / 2 - 0.5)
LEAD_CUT = Pos(*LEAD_AT, -GL30["length"] - PLATE_T - 0.5) * Box(_llx + 1.0, _lly + 1.0, PLATE_T + 1.0, align=C_MIN_)
for t, s in SIDES:
    parts[f"motor_{t}"] = motor_at(s) * gl30("stator")
    parts[f"rotor_{t}"] = motor_at(s) * gl30("rotor")
    br = Pos(0, s * (Y_PLATE + PLATE_T / 2), (25.0 + Z1) / 2) * Box(40.0, PLATE_T, Z1 - 25.0)       # the plate
    br += Pos(0, s * (Y_PLATE - 3.0), Z1 - 2.0) * Box(40.0, 6.0, 4.0)        # the flange (4: the lead passes under it)
    br -= motor_at(s) * LEAD_CUT                                                                    # the lead's slot
    parts[f"bracket_{t}"] = br
    for k, (hx, hy) in enumerate(gl30_holes("base")):                  # 3 x M3 x 6 from the gap into the base
        loc = motor_at(s) * Pos(hx, hy, -GL30["length"] - PLATE_T) * Rot(180, 0, 0)
        parts[f"screw_mot_{t}{k}"] = loc * socket_head_screw("M3", 6, thread="pilot")
        parts[f"bracket_{t}"] -= loc * Pos(0, 0, -PLATE_T - 0.1) * Cylinder(clearance_hole_d("M3") / 2, PLATE_T + 0.2, align=C_MIN_)

# ---- wheels: bolted to the rotor ---------------------------------------------------------------------------------
HEX_AF = 22.0                                   # (only sizes rc_wheel's hub boss: 30.4 dia; the socket is filled)
WHEEL = rc_wheel(od=2 * R_WHEEL, width=W_WHEEL, rim_d=64.0, drive="hex", hex_af=HEX_AF, hex_depth=1.0,
                 axle_d=6.0, spokes=5, tread_n=24)
HUB_D = HEX_AF / math.cos(math.radians(30)) + 5.0
FLANGE = 4.0                                    # rim clamped under the screw heads: 4 mm
rim = WHEEL["rim"] + Cylinder(HUB_D / 2 - 0.5, 1.0, align=C_MIN_) - Cylinder(3.1, 3 * W_WHEEL, align=(Align.CENTER,) * 3)
for hx, hy in gl30_holes("rotor"):
    rim -= Pos(hx, hy, -0.1) * Cylinder(clearance_hole_d("M3") / 2, W_WHEEL + 0.2, align=C_MIN_)
    rim -= Pos(hx, hy, FLANGE) * Cylinder(3.25, W_WHEEL, align=C_MIN_)               # counterbore for the head
for t, s in SIDES:
    parts[f"rim_{t}"] = motor_at(s) * rim
    parts[f"tire_{t}"] = motor_at(s) * WHEEL["tire"]
    for k, (hx, hy) in enumerate(gl30_holes("rotor")):
        parts[f"screw_whl_{t}{k}"] = motor_at(s) * Pos(hx, hy, FLANGE) * socket_head_screw("M3", 6, thread="pilot")

# ---- decks and posts --------------------------------------------------------------------------------------------
CHAN = (20.0, -24.0, 3.5)                       # wiring hole through the upper two decks
LEAD_HOLE = (3.5, 0.0, 4.5)                     # the motor leads up through the bottom deck, between the flanges
DRV_Z = Z1 + DECK_T + 11.0                      # driver boards on 8.5 sockets + 2.5 header spacers
DRV_LOC = {"l": Pos(-36.0, 4.0, DRV_Z), "r": Pos(-11.0, -4.0, DRV_Z) * Rot(0, 0, 180)}   # motor pads toward y = 0
SOCKETS = {"hdr": ((7.67, 19.16), 6, 2), "pads": ((12.75, 1.38), 3, 1)}               # under its pin rows
slots = []
for t, L in DRV_LOC.items():
    for (bx, by), n, rows in SOCKETS.values():
        c = (L * Pos(bx + (n - 1) * 1.27, by + (rows - 1) * 1.27, 0)).position
        slots.append((c.X, c.Y, n * 2.54 - 1.0, rows * 2.54 - 1.0) if t == "l" else
                     (c.X, c.Y, n * 2.54 - 1.0, rows * 2.54 - 1.0))                  # (the tails through the deck)
parts["deck_bottom"] = deck(Z1, holes=[LEAD_HOLE, (30.0, -15.0, 2.0)], slots=slots)
parts["deck_mid"] = deck(Z2, holes=[CHAN])
parts["deck_top"] = deck(Z3, holes=[CHAN], slots=[(-18.0, 17.0, 16.0, 3.0), (-18.0, -17.0, 16.0, 3.0)])
for k, (x, y) in enumerate(LOW_POSTS):
    parts[f"standoff_lo_{k}"] = Pos(x, y, Z1 + DECK_T) * Cylinder(3.0, Z2 - Z1 - DECK_T, align=C_MIN_)
for k, (x, y) in enumerate(UP_POSTS):
    parts[f"standoff_up_{k}"] = Pos(x, y, Z2 + DECK_T) * Cylinder(3.0, Z3 - Z2 - DECK_T, align=C_MIN_)

# ---- electronics --------------------------------------------------------------------------------------------------
IMU_TOP = Z1 - 8.0                              # GY-521 hung under the bottom deck on two 8 mm nylon standoffs
IMU_X0, IMU_Y0 = 25.0, -8.2                     # (forward of the brackets: its board top 14 mm over the axle)
parts["imu"] = Pos(IMU_X0, IMU_Y0, IMU_TOP - 1.6) * board("gy521_mpu6050")
IMU_HOLES = [(IMU_X0 + hx, IMU_Y0 + hy) for hx, hy in info("gy521_mpu6050")["holes"]]
for k, (x, y) in enumerate(IMU_HOLES):
    parts[f"standoff_imu_{k}"] = Pos(x, y, IMU_TOP) * Cylinder(2.5, Z1 - IMU_TOP, align=C_MIN_)
for t, L in DRV_LOC.items():
    parts[f"driver_{t}"] = L * board("simplefoc_mini_v23")
    for nm, ((bx, by), n, rows) in SOCKETS.items():
        parts[f"socket_{nm}_{t}"] = L * Pos(bx, by, -2.5 - 8.5) * header_socket(n, rows)
ESP_X1, ESP_Y1 = 41.5, 14.15                    # turned 180 deg: its origin corner at (41.5, 14.15), antenna to -x
RAIL_H = 8.5
esp_at = Pos(ESP_X1, ESP_Y1, Z2 + DECK_T + RAIL_H) * Rot(0, 0, 180)
parts["esp32"] = esp_at * board("esp32_devkit")
BAT_X1 = 28.0                                   # turned 180 deg: the lead at x = 28, toward +x
parts["battery"] = Pos(BAT_X1, 15.5, Z3 + DECK_T) * Rot(0, 0, 180) * board("lipo_3s_650")
BAT_TOP = Z3 + DECK_T + 22.0
# a 15 mm hook-and-loop strap: one loop over the pack, down through the deck's slots and back under the deck (a
# band 1.5 thick, its corners rounded as a tensioned strap lies)
_s_h, _s_w = BAT_TOP + 1.5 - (Z3 - 1.5), 35.5
strap = Plane.YZ * (RectangleRounded(_s_w, _s_h, 4.0) - Rectangle(_s_w - 3.0, _s_h - 3.0))   # (inside: tight round the deck edge)
strap = Pos(-18.0 - 7.5, 0, (Z3 - 1.5 + BAT_TOP + 1.5) / 2) * extrude(strap, 15.0)
parts["battery_strap"] = strap
XT_Z = Z3 + DECK_T + 2.5
XT_X = 34.0                                     # along y: battery side at y = +16, robot side at y = -16
parts["xt30"] = Pos(XT_X, 0, XT_Z) * Rot(0, 0, 90) * xt_pair(32.0, 10.0, 5.0, wires=2.2)
REG_X0, REG_Y0 = 25.0, -31.0
REG = board("pololu_d24v10f5")
parts["regulator"] = Pos(REG_X0, REG_Y0, Z3 + DECK_T - REG.bounding_box().min.Z) * REG    # standing on its pins

# ---- fasteners ----------------------------------------------------------------------------------------------------
for k, (x, y) in enumerate(LOW_POSTS):
    fasten(f"screw_lo_bot_{k}", (x, y, Z1), True, "M3", 8, ["deck_bottom"], [f"standoff_lo_{k}"])
    fasten(f"screw_lo_top_{k}", (x, y, Z2 + DECK_T), False, "M3", 8, ["deck_mid"], [f"standoff_lo_{k}"])
for k, (x, y) in enumerate(UP_POSTS):
    fasten(f"screw_up_bot_{k}", (x, y, Z2), True, "M3", 8, ["deck_mid"], [f"standoff_up_{k}"])
    fasten(f"screw_up_top_{k}", (x, y, Z3 + DECK_T), False, "M3", 8, ["deck_top"], [f"standoff_up_{k}"])
for k, (x, y) in enumerate(IMU_HOLES):
    fasten(f"screw_imu_top_{k}", (x, y, Z1 + DECK_T), False, "M3", 6, ["deck_bottom"], [f"standoff_imu_{k}"])
    fasten(f"screw_imu_bot_{k}", (x, y, IMU_TOP - 1.6), True, "M3", 6, [], [f"standoff_imu_{k}"])
for t, s in SIDES:                                                                # brackets: down from the deck
    for k, x in enumerate((-14.0, 14.0)):
        fasten(f"screw_br_{t}{k}", (x, s * (Y_PLATE - 3.0), Z1 + DECK_T), False, "M3", 6, ["deck_bottom"], [f"bracket_{t}"])

# ---- wiring -------------------------------------------------------------------------------------------------------
BAT_LEAD = (BAT_X1, 0.0, Z3 + DECK_T + 11.0)
XT_N, XT_S = (XT_X, 16.0, XT_Z), (XT_X, -16.0, XT_Z)                             # battery side (+y), robot side (-y)
PIN_TOP = DRV_Z + 1.6 + 0.8                                                       # a lead soldered on a board's top
pin = lambda t, p: (DRV_LOC[t] * Pos(*info("simplefoc_mini_v23")["pins"][p], 0)).position
VM = {t: (pin(t, "VM+").X, pin(t, "VM+").Y, PIN_TOP) for t in DRV_LOC}
VMN = {t: (pin(t, "VM-").X, pin(t, "VM-").Y, PIN_TOP - 0.6) for t in DRV_LOC}           # (the daisy pair lands on VM-)
PAD = {t: (pin(t, "M2").X, pin(t, "M2").Y, PIN_TOP) for t in DRV_LOC}
REG_TOP = parts["regulator"].bounding_box().max.Z + 0.8
REG_IN = (REG_X0 + 1.0, REG_Y0 + 6.35, REG_TOP)
REG_OUT = (REG_X0 + 16.8, REG_Y0 + 6.35, REG_TOP)
ESP_VIN = tuple((esp_at * Pos(2.0, 1.27, 3.0)).position)
IMU_VCC = (IMU_X0 + 1.71, IMU_Y0 + 1.5, IMU_TOP - 1.6 - 2.5 - 0.8)                # its pin tips, under the hung board
IMU_HOLE = (30.0, -15.0, 2.0)                                                     # the IMU lead down through the deck
cx, cy = CHAN[:2]
C_DRV, C_ESP, C_IMU = (cx - 1.8, cy), (cx + 1.8, cy), (cx, cy - 1.8)              # three leads through one hole
ZP, ZM = Z1 + DECK_T + 19.0, Z1 + DECK_T + 22.0                                  # over the drivers: power, motor leads
WIRE_ROUTES = {
    "cable_bat": [BAT_LEAD, (31.0, 0.0, BAT_LEAD[2]), (31.0, 20.0, BAT_LEAD[2]), (XT_X, 20.0, XT_Z), XT_N],
    "cable_drv": [XT_S, (XT_X, -17.0, XT_Z), (24.0, -17.0, XT_Z), (C_DRV[0], C_DRV[1], XT_Z),
                  (C_DRV[0], C_DRV[1], ZP), (VM["r"][0], VM["r"][1], ZP), VM["r"]],
    "cable_vm": [VMN["r"], (VMN["r"][0], VMN["r"][1], ZM + 3.0), (VMN["l"][0], VMN["l"][1], ZM + 3.0), VMN["l"]],
    "cable_reg": [(XT_X + 2.0, -16.0, XT_Z), (XT_X + 2.0, -17.2, XT_Z), (XT_X + 2.0, -17.2, REG_OUT[2] + 4.0),
                  (REG_OUT[0], REG_OUT[1], REG_OUT[2] + 4.0), REG_OUT],
    "cable_esp": [REG_IN, (REG_IN[0] - 3.0, REG_IN[1], REG_IN[2]), (REG_IN[0] - 3.0, C_ESP[1], REG_IN[2] + 4.0),
                  (C_ESP[0], C_ESP[1], REG_IN[2] + 4.0), (C_ESP[0], C_ESP[1], ESP_VIN[2] + 4.0),
                  (ESP_VIN[0], ESP_VIN[1], ESP_VIN[2] + 4.0), ESP_VIN],
    "cable_imu": [(REG_IN[0], REG_IN[1] + 2.0, REG_IN[2]), (REG_IN[0], REG_IN[1] + 2.0, REG_IN[2] + 6.5),
                  (C_IMU[0], C_IMU[1], REG_IN[2] + 6.5), (C_IMU[0], C_IMU[1], Z1 + DECK_T + 6.0),
                  (IMU_HOLE[0], IMU_HOLE[1], Z1 + DECK_T + 6.0), (IMU_HOLE[0], IMU_HOLE[1], IMU_VCC[2]), IMU_VCC],
}
for t, s in SIDES:                                     # each GL30's lead: out of its slot, in, up through the deck
    lead = (motor_at(s) * Pos(*LEAD_AT, -GL30["length"] - PLATE_T)).position
    x = 5.0 if s > 0 else 2.0
    zl = min(lead.Z, Z1 - 12.0)                       # (under the bracket's flange)
    WIRE_ROUTES[f"cable_mot_{t}"] = [(lead.X, lead.Y, lead.Z), (lead.X, s * (Y_PLATE - 1.5), lead.Z),
                                     (lead.X, s * (Y_PLATE - 2.5), zl), (x, s * 1.3, zl), (x, s * 1.3, ZM),
                                     (PAD[t][0], PAD[t][1], ZM), PAD[t]]
WIRE_OD = {**{n: 1.6 for n in WIRE_ROUTES}, "cable_mot_l": 2.5, "cable_mot_r": 2.5, "cable_drv": 2.2, "cable_vm": 1.9}
for n, r in WIRE_ROUTES.items():
    parts[n] = cable(r, od=WIRE_OD[n], smooth=True)

# ---- masses: the static numbers REQUIRE reads (the catch is BALANCE, below) ----------------------------------------
DENS = {"plywood": 0.68, "printed": 0.62, "aluminium": 2.7, "steel": 7.85, "nylon": 1.14}   # g/cm3 (as the harness)
MATERIALS = {**{n: "birch plywood" for n in ("deck_bottom", "deck_mid", "deck_top")},
             **{n: "aluminium 6061" for n in parts if n.startswith("standoff_lo") or n.startswith("standoff_up")},
             **{n: "nylon" for n in parts if n.startswith("standoff_imu")},
             **{n: "steel" for n in parts if n.startswith("screw_")},
             "bracket_l": "PETG", "bracket_r": "PETG", "rim_l": "PETG", "rim_r": "PETG",
             "tire_l": "TPU 95A", "tire_r": "TPU 95A", "battery_strap": "nylon hook-and-loop",
             **{n: "silicone wire" for n in WIRE_ROUTES}}
# GL30 with encoder 50 g (pcad.GL30); split ASSUMED 30 g stator + encoder, 20 g rotor can
MASSES = {"motor_l": 30.0, "motor_r": 30.0, "rotor_l": 20.0, "rotor_r": 20.0, "xt30": 2.0,
          **{n: 1.0 for n in parts if n.startswith("socket_")},
          **{n: 0.03 * cable_length(r) for n, r in WIRE_ROUTES.items()}}      # 22 AWG silicone ~0.03 g/mm
CATALOGUE = {"imu": "gy521_mpu6050", "esp32": "esp32_devkit", "battery": "lipo_3s_650", "regulator": "pololu_d24v10f5",
             "driver_l": "simplefoc_mini_v23", "driver_r": "simplefoc_mini_v23"}
PURCHASED = [n for n in parts if n.startswith(("screw_", "standoff_", "motor_", "rotor_", "cable_", "socket_"))] + \
    ["xt30", "battery_strap"]
PROCESS = {"deck_bottom": "laser", "deck_mid": "laser", "deck_top": "laser"}


def grams(n):
    if n in MASSES:
        return MASSES[n]
    if n in CATALOGUE:
        return info(CATALOGUE[n])["mass_g"]
    m = str(MATERIALS.get(n, "")).lower()
    rho = DENS["printed"] if PROCESS.get(n, "print") == "print" and n not in PURCHASED else \
        next((v for k, v in DENS.items() if k in m), DENS["printed"])
    return parts[n].volume / 1000.0 * rho


WHEEL_SET = [n for t, _ in SIDES for n in (f"rim_{t}", f"tire_{t}", f"rotor_{t}")] + \
    [n for n in parts if n.startswith("screw_whl_")]
body = [n for n in parts if n not in WHEEL_SET]
mb = sum(grams(n) for n in body) / 1000.0                                          # kg
zc = sum(grams(n) * parts[n].center(CenterOf.MASS).Z for n in body) / 1000.0 / mb
L_CG = (zc - R_WHEEL) / 1000.0                                                     # m above the axle
AVG_A = 2 * 0.3 * 0.4 + 0.2 * 5.0 / 11.1 / 0.85                                    # FOC holding + logic, A (ASSUMED)
RUN_MIN = 0.8 * 650 / 1000 / AVG_A * 60
CLEARANCE = R_WHEEL - GL30["od"] / 2
IMU_DZ = IMU_TOP - R_WHEEL
M_TOTAL = sum(grams(n) for n in parts)

OUTPUTS = {"cg_above_axle_mm": round(L_CG * 1000, 1), "imu_above_axle_mm": round(IMU_DZ, 1), "run_min": round(RUN_MIN),
           "mass_g": round(M_TOTAL), "clearance_mm": round(CLEARANCE, 1), "backlash_deg": 0.0}
REQUIRE = [{"output": "cg_above_axle_mm", "min": 60, "why": "a slow fall is an easy catch"},
           {"output": "imu_above_axle_mm", "max": 20, "why": "the accelerometer sees little of the body's own swing"},
           {"output": "run_min", "min": 45, "why": "a session on one pack"},
           {"output": "mass_g", "max": 700, "why": "a desk robot, carried in one hand"},
           {"output": "clearance_mm", "min": 20, "why": "the motors clear a door sill when it leans"},
           {"output": "backlash_deg", "max": 0.1, "why": "a balancer hunts in gearbox play: direct drive"}]

# ---- declarations -------------------------------------------------------------------------------------------------
CHOICES = {
    "drive motors": {"needs": "no backlash (a balancer's loop hunts in 1-3 deg of gear play), catch torque ~0.01 N m "
                              "a wheel at 15 deg (BALANCE), wheel speed > 1 m/s to run under a fall, an encoder for FOC",
                     "pick": "CubeMars GL30 KV290 gimbal BLDC with its built-in magnetic encoder, direct drive "
                             "(0.28 N m peak, 0.08 rated, 3060 rpm at 12 V; maker's drawing in pcad.GL30)",
                     "over": "N20 100:1 gearmotors: 1-3 deg backlash and gear noise, the jitter every geared balance "
                             "bot fights; GM2804 + AS5600 (cheaper, ~$25 a side vs ~$55): its data is not in the "
                             "library verified and it needs a separate encoder board and magnet on each motor"},
    "battery": {"needs": "~12 V for the gimbal motors' rated speed, >= 45 min, light and high on the body",
                "pick": "3S 650 mAh LiPo (11.1 V, 60 g) on the top deck, XT30",
                "over": "2S LiPo: 7.4 V gives the GL30 only ~60 % of its speed; 18650 3S holder: 150 g+ and bulkier"},
    "controller / drivers": {"needs": "two FOC channels (3 phase each, ~4 A), encoders read, IMU at >= 200 Hz, Bluetooth",
                             "pick": "ESP32 DevKit + two SimpleFOC Mini v2.3 (DRV8316, 8 A peak) + GY-521 MPU-6050",
                             "over": "TB6612 brushed driver: cannot drive a BLDC; ODrive-class boards: $100+ and "
                                     "far more current than 0.3 A of balancing needs"},
}
JOINS = [["rotor_l", "motor_l", "runs on a pin (the GL30's own bearings)"], ["rotor_r", "motor_r", "runs on a pin (the GL30's own bearings)"],
         ["tire_l", "rim_l", "stretched on"], ["tire_r", "rim_r", "stretched on"],
         ["xt30", "deck_top", "glue (hot glue)"],
         *[[f"socket_{nm}_{t}", "deck_bottom", "glue (its tails through the deck slot, hot glue)"] for nm in SOCKETS for t in DRV_LOC],
         *[[f"driver_{t}", f"socket_{nm}_{t}", "press fit (its header pins)"] for nm in SOCKETS for t in DRV_LOC],
         ["esp32", "deck_mid", "press fit (its pins in female headers glued to the deck)"],
         ["cable_bat", "battery", "weld (the pack's lead)"], ["cable_bat", "xt30", "weld (soldered)"],
         ["cable_drv", "xt30", "weld (soldered)"], ["cable_drv", "driver_r", "weld (soldered to VM)"],
         ["cable_vm", "driver_r", "weld (soldered to VM)"], ["cable_vm", "driver_l", "weld (soldered to VM)"],
         ["cable_reg", "xt30", "weld (soldered)"], ["cable_reg", "regulator", "weld (soldered)"],
         ["cable_esp", "regulator", "weld (soldered)"], ["cable_esp", "esp32", "press fit (DuPont on VIN)"],
         ["cable_imu", "regulator", "weld (soldered)"], ["cable_imu", "imu", "press fit (DuPont on VCC)"],
         ["cable_mot_l", "motor_l", "weld (the motor's own lead)"], ["cable_mot_l", "driver_l", "weld (soldered to M1-M3)"],
         ["cable_mot_r", "motor_r", "weld (the motor's own lead)"], ["cable_mot_r", "driver_r", "weld (soldered to M1-M3)"]]
ROOT = "deck_bottom"
DRIVE = [{"name": f"wheel {t}", "path": [f"rotor_{t}", f"rim_{t}"], "torque_Nm": GL30["stall_Nm"], "ratio": 1.0}   # (the rotor: the output)
         for t, _ in SIDES]
TRACTION = {"surface": "mixed"}
BALANCE = {"rolling": {"wheels": [[f"rim_{t}", f"tire_{t}", f"rotor_{t}"] +
                                  [n for n in parts if n.startswith(f"screw_whl_{t}")] for t, _ in SIDES],
                       "axis": [[0, 0, R_WHEEL], [0, 1, 0]], "motor": "gl30", "driver_A": 4.0},   # SimpleFOC Mini: 4 A cont.
           "v_bus": 10.5, "tilt0_deg": 15, "push_Ns": 0.05, "mu": 0.6}    # 3S near cut-off; TPU tyres on a desk
JOINTS = [{"part": f"rim_{t}", "axis": [[0, 0, R_WHEEL], [0, 1, 0]], "range": [-180, 180],
           "carry": [f"tire_{t}", f"rotor_{t}"] + [n for n in parts if n.startswith(f"screw_whl_{t}")]} for t, _ in SIDES]
FEATURE_PURPOSE = {f"rim_{t}": [{"cuts": "all", "for": "pcad.rc_wheel's spoke windows: lighten the printed rim"},
                                {"d": 6.2, "for": "clears the GL30's hollow shaft bore"},
                                {"d": 6.5, "for": "counterbores for the 4 M3 heads (rotor bolts)"}]
                   for t, _ in SIDES}
REFERENCES = {"deck_bottom": {"like": "SimpleFOC / 'Arduino FOC balancer' builds: two gimbal BLDCs driving the wheels "
                                      "directly on FOC, an MPU-6050, decks on standoffs, the battery high"},
              "bracket_l": {"like": "printed L-brackets holding a gimbal motor by its base holes"}}
PASS_THROUGH = [["cable_imu", "deck_bottom", "the IMU's lead down to the board hung under the deck"]]
BOARDS = {"battery": {"remove": [0, 0, 1], "retainers": ["battery_strap"]}}
ELECTRICAL = {
    "components": {
        "battery": elec("lipo_3s_650", part="battery"),
        "xt30": {"kind": "connector", "type": "XT30", "part": "xt30"},
        "driver_l": elec("simplefoc_mini_v23", part="driver_l"),
        "driver_r": elec("simplefoc_mini_v23", part="driver_r"),
        "motor_l": {"kind": "motor", "part": "motor_l", "v_in": [6.0, 16.0], "avg_A": 0.3, "max_A": GL30["A_peak"]},
        "motor_r": {"kind": "motor", "part": "motor_r", "v_in": [6.0, 16.0], "avg_A": 0.3, "max_A": GL30["A_peak"]},
        "regulator": elec("pololu_d24v10f5", part="regulator"),
        "esp32": elec("esp32_devkit", part="esp32"),
        "imu": elec("gy521_mpu6050", part="imu"),
    },
    "wires": [
        {"from": "battery", "to": "xt30", "gauge": "20AWG", "length_mm": cable_length(WIRE_ROUTES["cable_bat"]),
         "route": WIRE_ROUTES["cable_bat"], "cable": "cable_bat", "od_mm": 1.6},
        {"from": "xt30", "to": "driver_r", "gauge": "18AWG", "length_mm": cable_length(WIRE_ROUTES["cable_drv"]),
         "route": WIRE_ROUTES["cable_drv"], "cable": "cable_drv", "od_mm": 2.2},
        {"from": "driver_r", "to": "driver_l", "gauge": "20AWG", "length_mm": cable_length(WIRE_ROUTES["cable_vm"]),
         "route": WIRE_ROUTES["cable_vm"], "cable": "cable_vm", "od_mm": 1.9},
        {"from": "xt30", "to": "regulator", "gauge": "22AWG", "length_mm": cable_length(WIRE_ROUTES["cable_reg"]),
         "route": WIRE_ROUTES["cable_reg"], "cable": "cable_reg", "od_mm": 1.6},
        {"from": "regulator", "to": "esp32", "gauge": "24AWG", "length_mm": cable_length(WIRE_ROUTES["cable_esp"]),
         "route": WIRE_ROUTES["cable_esp"], "cable": "cable_esp", "od_mm": 1.6},
        {"from": "regulator", "to": "imu", "gauge": "26AWG", "length_mm": cable_length(WIRE_ROUTES["cable_imu"]),
         "route": WIRE_ROUTES["cable_imu"], "cable": "cable_imu", "od_mm": 1.6},
        {"from": "driver_l", "to": "motor_l", "gauge": "24AWG", "length_mm": cable_length(WIRE_ROUTES["cable_mot_l"]),
         "route": WIRE_ROUTES["cable_mot_l"], "cable": "cable_mot_l", "od_mm": 2.5},
        {"from": "driver_r", "to": "motor_r", "gauge": "24AWG", "length_mm": cable_length(WIRE_ROUTES["cable_mot_r"]),
         "route": WIRE_ROUTES["cable_mot_r"], "cable": "cable_mot_r", "od_mm": 2.5},
        {"from": "esp32", "to": "driver_l", "kind": "signal"}, {"from": "esp32", "to": "driver_r", "kind": "signal"},
        {"from": "esp32", "to": "imu", "kind": "signal"},
        {"from": "motor_l", "to": "esp32", "kind": "signal"}, {"from": "motor_r", "to": "esp32", "kind": "signal"},
    ],
}
BOM = {"motor_*": ("CubeMars GL30 KV290 gimbal motor with encoder, ~$55 each (ASSUMED price)", "CubeMars"),
       "rotor_*": ("(the GL30's rotor: comes with the motor)", ""),
       "driver_*": ("SimpleFOC Mini v2.3 BLDC driver, ~$12 each", "SimpleFOC / Aliexpress"),
       "socket_*": ("2.54 mm female header sockets, ~$1 the lot", ""),
       "screw_*": ("M3 socket head screws, ~$3 the lot", ""), "standoff_lo_*": ("M3 x 80 aluminium hex standoff F-F, ~$1 each", ""),
       "standoff_up_*": ("M3 x 80 aluminium hex standoff F-F, ~$1 each", ""), "standoff_imu_*": ("M3 x 6 nylon standoff F-F", ""),
       "xt30": ("XT30 pair, ~$1", ""), "battery_strap": ("hook-and-loop strap 15 mm", ""),
       "cable_*": ("silicone wire 20-26 AWG + DuPont leads, ~$3", "")}
# bought total ~ $55x2 + $12x2 + ESP32 $6 + GY-521 $2 + regulator $5 + 3S 650 $12 + standoffs $8 + small $8 = ~$175
COLORS = {"deck_bottom": "#c8a26b", "deck_mid": "#c8a26b", "deck_top": "#c8a26b", "bracket_l": "#37474f", "bracket_r": "#37474f",
          "rim_l": "#37474f", "rim_r": "#37474f", "tire_l": "#1f2124", "tire_r": "#1f2124",
          "motor_l": "#2b2d30", "motor_r": "#2b2d30", "rotor_l": "#9aa0a6", "rotor_r": "#9aa0a6",
          "battery_strap": "#263238", **{n: "#c62828" for n in WIRE_ROUTES}}
ASSEMBLY = [["bracket_l", "motor_l", "rotor_l"], ["bracket_r", "motor_r", "rotor_r"], "deck_bottom",   # (each motor on its bracket on the bench)
            "rim_l", "tire_l", "rim_r", "tire_r"] + \
    [n for n in parts if n.startswith(("standoff_", "imu", "socket_", "driver_", "deck_mid", "esp32", "deck_top",
                                        "battery", "xt30", "regulator"))]
for n in ("bracket_l", "bracket_r"):
    parts[n] = edge_break(parts[n], 0.6)
SPEC = {"size": [2 * DECK_X, 2 * (Y_ROT + W_WHEEL), BAT_TOP + 1.5], "tol": 0.05}
result = Compound(children=list(parts.values()))
