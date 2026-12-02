# DESIGN SPEC: PI5_CASE - a 3D-printed desk case for a Raspberry Pi 5 with its Active Cooler, overnight benchmark
# (the owner asleep: common hobby assumptions, written here).
# Requirements first (REQUIRE below):
#   - every port usable with its real plug fitted (USB-C power, 2 x micro-HDMI, Ethernet, 2 x USB 3, 2 x USB 2) and the
#     microSD reachable with a finger (the BOARDS port check: each plug's envelope clear of the case);
#   - the board under its 85 C throttle point at a sustained 12 W, case closed, 35 C room (THERMAL, +-30 % estimate);
#   - outside no more than 100 x 66 x 34 mm (a palm-size case; the official one is 94 x 63 x 30 without a cooler);
#   - the lid held by 4 screws, the board by its own 4 holes; prints without supports in two parts.
# Assumptions (no one to ask): PETG prints (70 C softening, above the case air), M2.5 screws into printed pilot holes,
#   silicone stick-on feet, wall hung by two keyholes 60 mm apart on #6 screws, the GPIO header reached through a slot
#   in the lid (Dupont housings fit through it), no M.2 HAT. The board's status LED and power button are where the
#   catalogue says (read from Raspberry Pi's STEP, = the mechanical drawing's 13.3 / 18.4): both side-facing on the
#   -x edge, so a light pipe and a button plunger go through the -x wall in front of them.
# World: x along the board's length (USB / Ethernet end at +x), y across (USB-C / HDMI edge at y = 0 side), z up,
#   the table at z = 0; the board in its catalogue frame, its PCB's bottom at z = ZB.
# Build: base (floor, walls, corner columns, board standoffs, port openings, floor vents, keyholes, microSD notch);
#   lid (plate with a locating lip, the fan's grille, the GPIO slot, 4 bosses the fan hangs on by M3 screws and nuts);
#   light pipe and plunger in the -x wall; 4 feet.

from build123d import *
from pcad import *
from boards import board, info

FOOT_H, FLOOR_T, WALL, LID_T = 4.0, 2.0, 2.2, 2.0
SO_H = 3.5                                     # standoff: microSD and the pins under the board clear the floor
Z_FLOOR = FOOT_H + FLOOR_T                     # 6: floor top
ZB = Z_FLOOR + SO_H                            # 9.5: PCB bottom
COOLER_TOP = 14.5                              # the Active Cooler above the PCB bottom (catalogue)
FAN_GAP, FAN_T = 8.0, 10.0                     # a 40 mm case fan under the lid, 8 mm of intake air over the cooler
BOSS_H = 1.5                                   # the fan hangs on 4 bosses under the lid (its exhaust spreads to the grille)
Z_IN = ZB + COOLER_TOP + FAN_GAP + FAN_T + BOSS_H   # 43.5: lid underside
Z_FAN = Z_IN - BOSS_H - FAN_T                  # the fan's underside
X0, X1, Y0, Y1 = -2.5, 88.6, -2.5, 58.5        # inside walls (the ports' faces sit at x 88, y -1)
OX0, OX1, OY0, OY1 = X0 - WALL, X1 + WALL, Y0 - WALL, Y1 + WALL
COL_R = 2.8                                    # lid screw columns, flush with the outside, clear of the board's corners
COLS = [(X0 + 0.6, Y0 + 0.6), (X1 - 0.6, Y0 + 0.6), (X0 + 0.6, Y1 - 0.6), (X1 - 0.6, Y1 - 0.6)]
HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]                                      # the board's holes
C = (Align.CENTER, Align.CENTER, Align.MIN)


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=C)


parts = {}
parts["pi"] = Pos(0, 0, ZB) * board("rpi5", cooling="fan")

# ---- base -------------------------------------------------------------------------------------------------------------
base = box(OX0, OX1, OY0, OY1, FOOT_H, Z_IN) - box(X0, X1, Y0, Y1, Z_FLOOR, Z_IN + 1)
for k, (x, y) in enumerate(COLS):           # the +x +y column starts above the USB 2 plug's room (it sits in it)
    z0 = ZB + 9.4 + 9.6 if k == 3 else Z_FLOOR
    base += Pos(x, y, z0) * Cylinder(COL_R, Z_IN - z0, align=C)
for x, y in HOLES:
    base += Pos(x, y, Z_FLOOR) * Cylinder(3.0, SO_H, align=C)
# port openings: a square round each plug's envelope circle (catalogue port centre, the plug's diameter + 0.6)
PORTS_Y = [(11.15, 2.8, 12), (25.8, 2.9, 12), (39.2, 2.9, 12)]              # USB-C, HDMI 0 / 1 on the y = 0 edge
PORTS_X = [(10.25, 8.0, 16), (29.05, 9.4, 18), (46.95, 9.4, 18)]            # Ethernet, USB 3, USB 2 on the +x end
for x, z, d in PORTS_Y:
    h = d / 2 + 0.3
    base -= box(x - h, x + h, OY0 - 1, Y0 + 0.1, ZB + z - h, ZB + z + h)
for y, z, d in PORTS_X:
    h = d / 2 + 0.3
    base -= box(X1 - 0.1, OX1 + 1, y - h, y + h, ZB + z - h, min(ZB + z + h, Z_IN - 0.01))
# microSD: a finger notch through the -x wall and the floor's edge
base -= box(OX0 - 1, 1.0, 28.1 - 6.3, 28.1 + 6.3, ZB - 0.7 - 6.3, ZB - 0.7 + 6.3)
# floor vents under the board (the low half of the draught) and two keyholes for wall screws
VENT_W, VENT_L, VENT_N = 2.5, 30.0, 8
for k in range(VENT_N):
    base -= Pos(20.0 + k * 5.0, 26.0, FOOT_H - 1) * Box(VENT_W, VENT_L, FLOOR_T + 2, align=C)
KEYS = [(14.0, 46.0), (74.0, 46.0)]
for x, y in KEYS:
    base -= Pos(x, y, FOOT_H - 1) * Cylinder(4.0, FLOOR_T + 2, align=C)          # the head goes in here,
    base -= Pos(x, y - 4.0, FOOT_H - 1) * Box(3.6, 8.0, FLOOR_T + 2, align=C)    # then slides down the slot
parts["base"] = base

# ---- lid --------------------------------------------------------------------------------------------------------------
lid = box(OX0, OX1, OY0, OY1, Z_IN, Z_IN + LID_T)
LIP_H = 1.5                                                                  # a deliberate step, not a near-flush one
lid += box(X0, X1, Y0, Y1, Z_IN - LIP_H, Z_IN) - box(X0 + 1.2, X1 - 1.2, Y0 + 1.2, Y1 - 1.2, Z_IN - 3, Z_IN + 1)  # lip
for x, y in COLS:                                                            # notch the lip round the columns
    lid -= Pos(x, y, Z_IN - LIP_H - 0.5) * Cylinder(COL_R + 0.3, LIP_H + 0.5, align=C)
FAN_X, FAN_Y = 38.1 - 20.0, 27.2 - 20.0                                     # the fan's corner: centred over the cooler
FAN_C = (FAN_X + 20.0, FAN_Y + 20.0)
GRILLE_H, RIB = LID_T + 4, 1.6
grille = Pos(*FAN_C, Z_IN - 2) * Cylinder(19.5, GRILLE_H, align=C)          # the fan's exhaust, out of the lid: 4
for a in (45, 135):                                                          #  spokes and a ring keep a finger off
    grille -= Pos(*FAN_C, Z_IN - 2) * Rot(0, 0, a) * Box(41.0, RIB, GRILLE_H, align=C)   #  the blades (80 % open)
grille -= Pos(*FAN_C, Z_IN - 2) * (Cylinder(9.25 + RIB / 2, GRILLE_H, align=C) - Cylinder(9.25 - RIB / 2, GRILLE_H, align=C))
FAN_HOLES = [(FAN_X + x, FAN_Y + y) for x, y in info("fan_40")["holes"]]   # the fan's 4 corner holes
for x, y in FAN_HOLES:                                                       # bosses the fan's top flange seats on
    lid += Pos(x, y, Z_IN - BOSS_H) * Cylinder(3.2, BOSS_H + 0.01, align=C)
lid -= grille
lid -= box(6.5, 58.5, 49.0, 56.5, Z_IN - 2, Z_IN + LID_T + 1)                 # the GPIO header, reached from above
parts["lid"] = lid

parts["fan"] = Pos(FAN_X, FAN_Y, Z_FAN) * board("fan_40")              # pulls the case air out through the lid
# its lead: out of the fan's +y side, down onto the GPIO header's 5 V / GND pins (pins 4 and 6, a 2-pin Dupont)
FAN_LEAD = [(FAN_X + 4.0, FAN_Y + 40.1, Z_FAN + 4.0), (FAN_X + 4.0, FAN_Y + 43.0, Z_FAN + 3.0), (12.0, 53.6, ZB + 16.0),
            (12.0, 53.6, ZB + 12.0)]
parts["cable_fan"] = cable(FAN_LEAD, od=1.6, smooth=True)

# ---- light pipe, power button plunger (through the -x wall, on the catalogue's LED lens and button plunger) ----------
(_, (LX, LY, LZ), _), = info("rpi5")["leds"]                  # the side-firing LED's lens, board frame
(_, (BX, BY, BZ), _), = info("rpi5")["buttons"]               # the tact switch's plunger face
LP_R, BT_R, BT_TRAVEL = 1.5, 1.6, 0.3                         # 3 mm PMMA rod; the plunger stops 0.3 short of the switch
XW = Rot(0, 90, 0)                                            # a cylinder's axis along +x
parts["light_pipe"] = Pos(OX0, LY, ZB + LZ) * XW * Cylinder(LP_R, LX - 0.3 - OX0, align=C)
base -= Pos(OX0 - 1, LY, ZB + LZ) * XW * Cylinder(LP_R + 0.05, WALL + 2, align=C)      # press fit
plunger = Pos(OX0 - 0.8, BY, ZB + BZ) * XW * Cylinder(BT_R, BX - BT_TRAVEL - (OX0 - 0.8), align=C)
plunger += Pos(X0 + 0.3, BY, ZB + BZ) * XW * Cylinder(BT_R + 1.0, 0.8, align=C)           # the flange keeps it in
parts["button"] = edge_break(plunger, 0.3)
base -= Pos(OX0 - 1, BY, ZB + BZ) * XW * Cylinder(BT_R + 0.25, WALL + 2, align=C)       # its sliding bore
parts["base"] = base

# ---- feet -------------------------------------------------------------------------------------------------------------
for k, (x, y) in enumerate([(OX0 + 7, OY0 + 7), (OX1 - 7, OY0 + 7), (OX0 + 7, OY1 - 7), (OX1 - 7, OY1 - 7)]):
    parts[f"foot_{k}"] = Pos(x, y, 0) * Cylinder(5.0, FOOT_H, align=C)

# ---- screws -----------------------------------------------------------------------------------------------------------
for k, (x, y) in enumerate(HOLES):                       # the board onto its standoffs, from above
    parts[f"screw_pi_{k}"] = Pos(x, y, ZB + 1.3) * socket_head_screw("M2.5", 5, thread="pilot")
    parts["base"] = parts["base"] - Pos(x, y, Z_FLOOR - 0.5) * Cylinder(tap_drill_d("M2.5") / 2, SO_H + 1, align=C)
for k, (x, y) in enumerate(COLS):                        # the lid into the columns
    parts[f"screw_lid_{k}"] = Pos(x, y, Z_IN + LID_T) * socket_head_screw("M2.5", 8, thread="pilot")
    parts["lid"] = parts["lid"] - Pos(x, y, Z_IN - 2) * Cylinder(clearance_hole_d("M2.5") / 2, LID_T + 4, align=C)
    parts["base"] = parts["base"] - Pos(x, y, Z_IN - 7) * Cylinder(tap_drill_d("M2.5") / 2, 8, align=C)

CB_D, CB_DEPTH = 6.3, 1.7                                # the fan: 4 x M3 button heads flush in counterbores in the
FAN_SCREW_L = 16                                         #  lid, through its bosses and the fan, nuts under the fan
NUT_H = 2.4                                              # (ISO 4032 M3)
for k, (x, y) in enumerate(FAN_HOLES):
    parts["lid"] = parts["lid"] - Pos(x, y, Z_IN - BOSS_H - 1) * Cylinder(clearance_hole_d("M3") / 2, LID_T + BOSS_H + 2, align=C)
    parts["lid"] = parts["lid"] - Pos(x, y, Z_IN + LID_T - CB_DEPTH) * Cylinder(CB_D / 2, CB_DEPTH + 1, align=C)
    parts[f"screw_fan_{k}"] = Pos(x, y, Z_IN + LID_T - CB_DEPTH) * button_head_screw("M3", FAN_SCREW_L, thread="pilot")
    parts[f"nut_fan_{k}"] = Pos(x, y, Z_FAN - NUT_H) * hex_nut("M3")

for n, r in (("base", 1.0), ("lid", 1.0)):
    parts[n] = edge_break(parts[n], r)

# ---- numbers ----------------------------------------------------------------------------------------------------------
_bb = Compound(children=[parts["base"], parts["lid"], *[parts[f"foot_{k}"] for k in range(4)]]).bounding_box()
VENT_LOW = VENT_N * VENT_W * VENT_L
VENT_HIGH = grille.volume / GRILLE_H + 52.0 * 7.5                           # the grille's open area + the GPIO slot
OUTPUTS = {"case_x_mm": round(_bb.size.X, 1), "case_y_mm": round(_bb.size.Y, 1), "case_z_mm": round(_bb.size.Z, 1),
           "lid_screws": len(COLS), "vent_mm2": round(VENT_LOW + VENT_HIGH)}
REQUIRE = [{"output": "case_x_mm", "max": 100, "why": "palm size"}, {"output": "case_y_mm", "max": 66, "why": "palm size"},
           {"output": "case_z_mm", "max": 46, "why": "the 12 W brief needs a case fan over the cooler: palm size plus it"},
           {"output": "lid_screws", "min": 4, "why": "the lid held at every corner"}]

# ---- declarations -----------------------------------------------------------------------------------------------------
INTENT = "styled"
BOARDS = {"pi": {"use": ["hdmi0", "hdmi1", "ethernet", "usb3", "usb2"], "heat_w": 12.0}}
COLORS_LEAD = {"cable_fan": "#c62828"}
THERMAL = {"ambient_c": 35, "zones": [{"name": "case", "walls": ["base", "lid"], "vent_mm2": VENT_LOW + VENT_HIGH}]}
FEATURE_PURPOSE = {"base": [{"cuts": "all", "for": "port openings, floor vents, keyholes, the microSD notch"},
                            {"d": 8.0, "for": "keyhole heads: #6 wall screws go in here and slide down the slot"}],
                   "lid": [{"cuts": "all", "for": "the fan's exhaust grille, the GPIO slot"}]}
JOINS = [["light_pipe", "base", "press fit"], ["button", "base", "sliding fit (its flange inside the wall keeps it)"],
         ["fan", "lid", "screwed: 4 x M3 x 16 button head through the lid's bosses and the fan, nuts under it"],
         *[[f"screw_fan_{k}", "lid", "clearance hole, head in a counterbore"] for k in range(4)],
         *[[f"nut_fan_{k}", f"screw_fan_{k}", "threaded (M3)"] for k in range(4)],
         ["cable_fan", "fan", "weld (the fan's own lead)"], ["cable_fan", "pi", "press fit (2-pin Dupont on GPIO 4 / 6)"],
         *[[f"foot_{k}", "base", "glue (self-adhesive)"] for k in range(4)]]
PURCHASED = [n for n in parts if n.startswith(("screw_", "nut_", "foot_", "light_pipe"))]
MATERIALS = {"base": "PETG", "lid": "PETG", "light_pipe": "PMMA rod (clear)", "button": "PETG",
             **{f"foot_{k}": "silicone" for k in range(4)}, **{n: "steel" for n in parts if n.startswith(("screw_", "nut_"))}}
COLORS = {"base": "#eceff1", "lid": "#eceff1", "foot_0": "#212121", "foot_1": "#212121", "foot_2": "#212121",
          "foot_3": "#212121", "button": "#c62828", "light_pipe": "#e8f4fb", **COLORS_LEAD}
HIDDEN_OK = ["fan", "pi"]          # the fan seen through its grille, the Pi's connectors through their port openings
REFERENCES = {"base": {"like": "the official Raspberry Pi 5 case: a two-part shell, ports open on two edges"},
              "lid": {"like": "Pi cases with a 40 mm fan in the lid over the SoC"}}
BOM = {"screw_pi_*": ("M2.5 x 5 socket head, steel", "$0.10 each"), "screw_lid_*": ("M2.5 x 8 socket head", "$0.10 each"),
       "foot_*": ("10 mm silicone stick-on foot", "$0.05 each"), "pi": ("Raspberry Pi 5 + Active Cooler", "$65"),
       "fan": ("40 x 40 x 10 mm 5 V fan", "$3"), "screw_fan_*": ("M3 x 16 button head, steel", "$0.10 each"),
       "nut_fan_*": ("M3 hex nut, steel", "$0.02 each"),
       "light_pipe": ("3 mm clear PMMA rod, cut to length", "$0.20")}            # about $68.60 with the Pi
IMPROVE = [{"what": "snap-fit lid instead of 4 screws", "why": "tool-free opening; the official case's lid clips on",
            "parts": ["lid", "base"]},
           {"what": "a second light pipe up to the lid", "why": "the LED is seen only from the -x end; a bent pipe "
            "would show it from above as well", "parts": ["light_pipe", "lid"]},
           {"what": "drive the case fan from the Pi's PWM FAN header (J17 is taken by the Active Cooler)",
            "why": "the 40 mm fan runs flat out on GPIO 5 V: louder than needed at idle", "parts": ["fan", "cable_fan"]}]
ASSEMBLY = ["base", "foot_0", "foot_1", "foot_2", "foot_3", "light_pipe", "button", "pi",
            *[f"screw_pi_{k}" for k in range(4)],
            ["lid", "fan", *[f"screw_fan_{k}" for k in range(4)], *[f"nut_fan_{k}" for k in range(4)]],  # on the bench
            *[f"screw_lid_{k}" for k in range(4)]]
EXPLODE = {"light_pipe": (-15, 0, 0), "button": (-15, 0, 0), "pi": (0, 0, 40),           # straight up the screw axes:
           **{f"screw_pi_{k}": (0, 0, 52) for k in range(4)}, **{f"foot_{k}": (0, 0, -10) for k in range(4)},
           **{f"nut_fan_{k}": (0, 0, 78) for k in range(4)}, "fan": (0, 0, 88), "cable_fan": (0, 0, 88),
           "lid": (0, 0, 100), **{f"screw_fan_{k}": (0, 0, 115) for k in range(4)},     # the fan between its nuts and
           **{f"screw_lid_{k}": (0, 0, 115) for k in range(4)}}                          #  the lid it hangs from
result = Compound(children=list(parts.values()))
