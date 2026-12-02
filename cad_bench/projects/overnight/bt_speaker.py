# DESIGN SPEC: BT_SPEAKER - a palm-size portable Bluetooth speaker, 120 x 60 x 70 mm, made at home: a 3D printer (PETG
#   shell, TPU feet) and one ordered 2-layer PCB, about $30 of bought parts.
# Assumed (the owner was asleep; agent_instructions 00, "where you cannot ask"): a hobbyist builder, indoor / desk use,
#   a single 45 mm full-range driver is enough (no stereo), an ESP32 doing Bluetooth A2DP + I2S is the simplest
#   cheap Bluetooth audio, one 18650 cell in a PCB holder, USB-C 5 V charging only (no data).
# Requirements first (REQUIRE below): >= 0.15 L of air behind the driver, a front port tuned to 80-140 Hz, >= 8 h at
#   0.5 W average, charge in <= 4 h, the shell within 125 x 75 x 75 mm, every part held.
# World: x right (seen from the front), y back, z up, the table at z = 0; the grille faces -y.
#   shell  : PETG, two halves split at y = 0 (front: grille, port, driver bosses; back: PCB standoffs, button and LED
#            holes, a locating lip into the front half), joined by 4 M2.5 screws from the back into bosses that meet
#            at the split. Long edges R18 (the silhouette), face edges R6; wall 2.5.
#   driver : 45 mm full-range (envelope only: PLACEHOLDER), screwed to 4 bosses behind the grille.
#   port   : a 12 mm front port tube beside the driver (bass reflex).
#   PCB    : vertical, behind the driver: ESP32-WROOM-32 (A2DP sink, I2S out) -> MAX98357A class-D amp -> driver;
#            TP4056 charger from USB-C; AP2112K 3.3 V LDO; 18650 holder, 3 buttons and the status LED on its back side.
#   controls: 3 tactile switches on the PCB's back, pressed through the back wall by printed plungers (play / vol- /
#            vol+); the charge LED shows through a printed light pipe. USB-C comes out of the right side on a PCB tab.
#   feet   : 4 TPU feet pressed into recesses under the shell.

import math
from pathlib import Path
from build123d import *
from pcad import *
from boards import board, elec
import pcb

W, D, H = 120.0, 60.0, 70.0          # outside: x, y, z
WALL, R_LONG, R_FACE = 2.5, 18.0, 6.0
DRV_X, DRV_Z, DRV_D, DRV_DEPTH = -25.0, 37.0, 50.0, 22.0     # driver: centre, frame diameter, depth (ASSUMED envelope)
PORT_X, PORT_ID, PORT_L = 32.0, 10.0, 28.0
SPLIT = 0.0
PCB_Y = 8.0                          # the PCB's back face (y); its front face is PCB_Y - 1.6
PCB_Z0 = 5.0                         # board y = 0 is at world z = PCB_Z0
BOSS_PTS = [(-52.0, 14.0), (52.0, 14.0), (-52.0, 56.0), (52.0, 56.0)]   # shell joining screws (x, z)


def rounded_box(w, d, h, r_long, r_face):
    b = Pos(0, 0, H / 2) * Box(w, d, h)
    b = fillet(b.edges().filter_by(Axis.Y), r_long)
    return fillet(b.edges().filter_by(lambda e: not (e.geom_type == GeomType.LINE and abs(e.tangent_at(0).Y) > 0.99)), r_face)


# ---- shell -----------------------------------------------------------------------------------------------------------
outer = rounded_box(W, D, H, R_LONG, R_FACE)
cavity = rounded_box(W - 2 * WALL, D - 2 * WALL, H - 2 * WALL, R_LONG - WALL, R_FACE - WALL)
shell = outer - cavity
front = shell & Pos(0, -D / 2 + (SPLIT + D / 2) / 2 - 1, H / 2) * Box(W + 2, SPLIT + D / 2 + 2, H + 2)
back = shell & Pos(0, SPLIT + D / 4 + 1, H / 2) * Box(W + 2, D / 2 + 2, H + 2)
_lip_in = rounded_box(W - 2 * WALL - 2.4, D - 2 * WALL - 2.4, H - 2 * WALL - 2.4, R_LONG - WALL - 1.2, R_FACE - WALL - 1.2)
lip = ((cavity - _lip_in) & Pos(0, SPLIT - 1.5, H / 2) * Box(W, 3.0, H)) + \
    ((rounded_box(W - 2 * WALL + 1.0, D - 2 * WALL + 1.0, H - 2 * WALL + 1.0, R_LONG - WALL + 0.5, R_FACE - WALL + 0.5)
      - _lip_in) & Pos(0, SPLIT + 1.5, H / 2) * Box(W, 3.0, H))          # (fused into the back wall)
back = back + lip

# grille: 2.4 mm holes on a 4 mm hex grid inside the driver's cone (r 21)
for i in range(-6, 7):
    for j in range(-6, 7):
        x, z = DRV_X + 4.0 * (i + 0.5 * (j % 2)), DRV_Z + 4.0 * 0.866 * j
        if math.hypot(x - DRV_X, z - DRV_Z) < 21.0:
            front -= Pos(x, -D / 2, z) * Rot(90, 0, 0) * Cylinder(1.2, 3 * WALL)

# port: a tube from the front wall inward
front -= Pos(PORT_X, -D / 2, DRV_Z) * Rot(90, 0, 0) * Cylinder(PORT_ID / 2, 3 * WALL)
port_y0, port_y1 = -D / 2 + WALL - 0.5, -D / 2 + WALL + PORT_L
front += Pos(PORT_X, (port_y0 + port_y1) / 2, DRV_Z) * Rot(90, 0, 0) * (Cylinder(PORT_ID / 2 + 1.6, port_y1 - port_y0)
                                                                         - Cylinder(PORT_ID / 2, port_y1 - port_y0))

# driver bosses: 4 on a 45 mm circle at 45 deg, 4 mm proud of the front wall
FLANGE_Y0 = -D / 2 + WALL + 4.0      # driver flange front face
BOSS_R = 22.5
drv_holes = [(DRV_X + BOSS_R * math.cos(math.radians(a)), DRV_Z + BOSS_R * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]
for x, z in drv_holes:
    front += Pos(x, (-D / 2 + WALL - 0.5 + FLANGE_Y0) / 2, z) * Rot(90, 0, 0) * Cylinder(3.0, FLANGE_Y0 - (-D / 2 + WALL - 0.5))

# joining bosses: a front half and a back half meet at the split; screws from the back
for x, z in BOSS_PTS:
    front += Pos(x, (-D / 2 + WALL - 0.5 + SPLIT) / 2, z) * Rot(90, 0, 0) * Cylinder(3.5, SPLIT - (-D / 2 + WALL - 0.5))
    back += Pos(x, (SPLIT + D / 2 - WALL + 0.5) / 2, z) * Rot(90, 0, 0) * Cylinder(3.5, D / 2 - WALL + 0.5 - SPLIT)
parts = {}

# ---- PCB -------------------------------------------------------------------------------------------------------------
BX = 44.0
outline = [(-BX, 0), (BX, 0), (BX, 30), (54.0, 30), (54.0, 42), (BX, 42), (BX, 60), (-BX, 60)]
b = pcb.Board("spk", outline, thickness=1.6, copper_oz=1.0, corner_r=2.0)
M = lambda lib, name: f"{lib}.3dshapes/{name}.step"
b.place("U1", "RF_Module:ESP32-WROOM-32", (0, 34), value="ESP32-WROOM-32E", mpn="ESP32-WROOM-32E-N4",
        model=M("RF_Module", "ESP32-WROOM-32"), overhang=True)        # (its antenna keep-out runs past the edge)
b.place("U2", "Package_DFN_QFN:TQFN-16-1EP_3x3mm_P0.5mm_EP1.23x1.23mm", (-22, 12), value="MAX98357A",
        mpn="MAX98357AETE+T", model=M("Package_DFN_QFN", "TQFN-16-1EP_3x3mm_P0.5mm_EP1.23x1.23mm"))
b.place("U3", "Package_SO:SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.29x3mm", (30, 14), value="TP4056", mpn="TP4056",
        model=M("Package_SO", "SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.29x3mm"))
b.place("U4", "Package_TO_SOT_SMD:SOT-23-5", (14, 8), value="AP2112K-3.3", mpn="AP2112K-3.3TRG1",
        model=M("Package_TO_SOT_SMD", "SOT-23-5"))
USB_FP = "USB_C_Receptacle_GCT_USB4125-xx-x-0190_6P_TopMnt_Horizontal"    # power-only USB-C: charging, no data
b.place("J1", "Connector_USB:" + USB_FP, (50.0, 36), rot=90, side="B", value="USB4125", mpn="USB4125-GF-A-0190",
        model=M("Connector_USB", USB_FP), overhang=True)               # (the mouth at the tab's edge)
J2_AT = (-15.0, 9.0)                                   # right of U2: its OUT pins face it
b.place("J2", "Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical", J2_AT, value="SPK", mpn="B2B-PH-K-S",
        model=M("Connector_JST", "JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical"))
b.place("BT1", "Battery:BatteryHolder_Keystone_1042_1x18650", (0, 13), side="B", value="18650 holder", mpn="1042")
# (its 3D part is the catalogue holder below: contact blocks the cell fits between, the pegs in the footprint's holes)
BTN = {"SW1": -30.0, "SW2": -18.0, "SW3": -6.0}                      # play, vol-, vol+ (board x), at board y BTN_Y
BTN_Y = 38.0
for ref, x in BTN.items():
    b.place(ref, "Button_Switch_SMD:SW_SPST_TL3342", (x, BTN_Y), side="B", value="TL3342", mpn="TL3342F160QG",
            model=M("Button_Switch_SMD", "SW_SPST_TL3342"))
LED_AT = (8.0, 38.0)
b.place("D1", "LED_SMD:LED_0603_1608Metric", LED_AT, side="B", value="red", model=M("LED_SMD", "LED_0603_1608Metric"))
r0603, c0805 = "Resistor_SMD:R_0603_1608Metric", "Capacitor_SMD:C_0805_2012Metric"
for ref, at, val in [("R1", (42, 30), "5k1"), ("R2", (42, 33), "5k1"), ("R3", (24, 20), "1k2"), ("R4", (8, 34), "1k"),
                     ("R5", (-14, 20), "10k")]:
    b.place(ref, r0603, at, value=val, model=M("Resistor_SMD", "R_0603_1608Metric"), side="B" if ref == "R4" else "F")
for ref, at, val in [("C1", (8, 4), "10u"), ("C2", (20, 4), "10u"), ("C3", (-30, 26), "1u"), ("C4", (-28, 6), "10u"),
                     ("C5", (36, 6), "10u")]:
    b.place(ref, c0805, at, value=val, model=M("Capacitor_SMD", "C_0805_2012Metric"))
for k, (x, y) in enumerate([(-40, 28), (40, 26), (-40, 55), (38, 56)]):
    b.hole((x, y), 2.2)
# nets (pin numbers ASSUMED from the datasheets: MAX98357A TQFN-16, TP4056 SOP-8-EP, AP2112K SOT-23-5, ESP32-WROOM-32)
b.net("GND", [("U1", "1"), ("U1", "15"), ("U1", "38"), ("U1", "39"), ("U2", "3"), ("U2", "11"), ("U2", "15"), ("U2", "17"),
              ("U2", "2"), ("U3", "1"), ("U3", "3"), ("U3", "9"), ("U4", "2"), ("J1", "A12"), ("J1", "B12"), ("J1", "SH"), ("BT1", "2"), ("SW1", "2"), ("SW2", "2"), ("SW3", "2"), ("R1", "2"), ("R2", "2"),
              ("R3", "2"), ("C1", "2"), ("C2", "2"), ("C3", "2"), ("C4", "2"), ("C5", "2")], amps=1.5, volts=0)
b.net("VBUS", [("J1", "A9"), ("J1", "B9"), ("U3", "4"), ("U3", "8"), ("C5", "1")], amps=1.0, volts=5)
b.net("VBAT", [("U3", "5"), ("BT1", "1"), ("U4", "1"), ("U4", "3"), ("U2", "7"), ("U2", "8"), ("U2", "5"), ("U2", "6"),
              ("C1", "1"), ("C4", "1")], amps=1.0, volts=3.7)      # (U2 5, 6: N.C., tied to VDD beside them: ASSUMED safe)
b.net("3V3", [("U4", "5"), ("U1", "2"), ("C2", "1"), ("R5", "1")], amps=0.5, volts=3.3)
b.net("EN", [("U1", "3"), ("R5", "2"), ("C3", "1")])
b.net("CC1", [("J1", "A5"), ("R1", "1")])
b.net("CC2", [("J1", "B5"), ("R2", "1")])
b.net("PROG", [("U3", "2"), ("R3", "1")])
b.net("BCLK", [("U1", "11"), ("U2", "16")])
b.net("LRCLK", [("U1", "10"), ("U2", "14")])
b.net("DIN", [("U1", "36"), ("U2", "1")])
b.net("AMP_SD", [("U1", "33"), ("U2", "4")])
b.net("SPK_P", [("U2", "9"), ("J2", "1")], amps=0.6)
b.net("SPK_N", [("U2", "10"), ("J2", "2")], amps=0.6)
b.net("BTN_PLAY", [("U1", "8"), ("SW1", "1")])
b.net("BTN_DN", [("U1", "12"), ("SW2", "1")])
b.net("BTN_UP", [("U1", "9"), ("SW3", "1")])
b.net("LED_K", [("U1", "24"), ("R4", "1")])
b.net("LED_A", [("R4", "2"), ("D1", "2")])
b.net("LED_RET", [("D1", "1"), ("U1", "26")])
ANT = [(-12, 44), (12, 44), (12, 62), (-12, 62)]                     # the module's antenna end: no copper under it
b.keepout(ANT, "FB", "ESP32 antenna")
GND_POLY = [(-BX, 0), (BX, 0), (BX, 30), (54.0, 30), (54.0, 42), (BX, 42), (BX, 60), (13, 60), (13, 43), (-13, 43), (-13, 60), (-BX, 60)]
b.pour("GND", "B", GND_POLY)
b.pour("GND", "F", GND_POLY)


def _route(bd):
    jobs = [(n, 0.2, None) for n in ("CC1", "CC2", "PROG", "EN", "BCLK", "LRCLK", "DIN", "AMP_SD", "BTN_PLAY", "BTN_DN",
                                      "BTN_UP", "LED_K", "LED_A", "LED_RET")] + \
        [("SPK_P", 0.25, None), ("SPK_N", 0.25, None), ("3V3", 0.4, None), ("VBUS", 0.35, None), ("VBAT", 0.25, [("U2", "5"), ("U2", "6"), ("U2", "7"), ("U2", "8")]),
         ("VBAT", 0.6, None)]                             # (the amp's VDD pins at 0.5 mm pitch: a narrow leg)
    probs = bd.drop("GND", width=0.4, pins=[p for p in bd.nets["GND"]["pins"] if p[0] in ("U1", "U3", "U4", "J1")])
    return probs + pcb.route_jobs(bd, jobs, kw=lambda n: {"grid": 0.25, "layers": "FB", "keepout": {"F": [ANT], "B": [ANT]}})


ROUTE_PROBLEMS = pcb.cached_route(b, _route, tag="spk_v9")
PCBS = {"main": b}
pcb_at = Pos(0, 0, PCB_Z0) * Rot(90, 0, 0)              # board (x, y, up) -> world (x, z, -y): F faces the driver
for n, p in b.parts(-PCB_Y).items():
    parts[n] = pcb_at * p

# ---- parts on the board's back: the cell in its holder --------------------------------------------------------------
CELL_Z, CELL_Y = PCB_Z0 + 13.0, PCB_Y + 9.55
parts["cell"] = Pos(-32.6, CELL_Y - 9.2, CELL_Z + 9.2) * Rot(0, 90, 0) * board("cell_18650")
parts["cell_holder"] = Pos(-43.2, PCB_Y, CELL_Z + 10.33) * Rot(-90, 0, 0) * board("holder_18650_keystone1042")

# ---- driver (envelope: PLACEHOLDER) and its screws ------------------------------------------------------------------
fy = FLANGE_Y0
drv = Pos(DRV_X, fy + 1.5, DRV_Z) * Rot(90, 0, 0) * Cylinder(DRV_D / 2, 3.0)
drv -= Pos(DRV_X, fy + 1.5, DRV_Z) * Rot(90, 0, 0) * Cylinder(20.0, 4.0)
drv += Pos(DRV_X, fy + 7.0, DRV_Z) * Rot(90, 0, 0) * Cone(21.0, 12.0, 8.0)          # cone and basket
drv += Pos(DRV_X, fy + 3.0 + DRV_DEPTH - 3.0 - 5.0, DRV_Z) * Rot(90, 0, 0) * Cylinder(15.0, 10.0)   # magnet
for x, z in drv_holes:
    drv -= Pos(x, fy + 1.5, z) * Rot(90, 0, 0) * Cylinder(1.4, 4.0)
parts["driver"] = drv
for k, (x, z) in enumerate(drv_holes):                     # M2.5 x 8 through the flange into the bosses (shank -y)
    parts[f"screw_drv_{k}"] = Pos(x, fy + 3.0, z) * Rot(-90, 0, 0) * socket_head_screw("M2.5", 8, thread="pilot")
    front -= Pos(x, fy - 3.0, z) * Rot(90, 0, 0) * Cylinder(tap_drill_d("M2.5") / 2, 6.0)

# ---- joining screws: from the back face into the front bosses ---------------------------------------------------------
for k, (x, z) in enumerate(BOSS_PTS):
    parts[f"screw_shell_{k}"] = Pos(x, D / 2 - 3.0, z) * Rot(-90, 0, 0) * socket_head_screw("M2.5", 35, thread="pilot")
    back -= Pos(x, D / 2 - 3.0 + 3.0 / 2, z) * Rot(90, 0, 0) * Cylinder(2.6, 3.2)            # counterbore
    back -= Pos(x, SPLIT + (D / 2) / 2, z) * Rot(90, 0, 0) * Cylinder(clearance_hole_d("M2.5") / 2, D / 2 + 1)
    front -= Pos(x, SPLIT - 6.0, z) * Rot(90, 0, 0) * Cylinder(tap_drill_d("M2.5") / 2, 12.0)

# ---- PCB standoffs from the back wall, M2 screws from the board's front --------------------------------------------
for k, (bx, by) in enumerate([(-40, 28), (40, 26), (-40, 55), (38, 56)]):
    z = PCB_Z0 + by
    back += Pos(bx, (PCB_Y + D / 2 - WALL + 0.5) / 2, z) * Rot(90, 0, 0) * Cylinder(2.5, D / 2 - WALL + 0.5 - PCB_Y)
    parts[f"screw_pcb_{k}"] = Pos(bx, PCB_Y - 1.6, z) * Rot(90, 0, 0) * socket_head_screw("M2", 6, thread="pilot")
    back -= Pos(bx, PCB_Y + 3.0, z) * Rot(90, 0, 0) * Cylinder(tap_drill_d("M2") / 2, 6.0)

# ---- controls: plungers through the back wall onto the switches; the LED light pipe ----------------------------------
SW_TOP = PCB_Y + 1.5                                      # TL3342 plunger top on the board's back
for ref, x in BTN.items():
    z = PCB_Z0 + BTN_Y
    back -= Pos(x, D / 2 - WALL / 2, z) * Rot(90, 0, 0) * Cylinder(3.2, WALL + 2)
    back += Pos(x, D / 2 - WALL - 3.0, z) * Rot(90, 0, 0) * (Cylinder(4.6, 6.0) - Cylinder(3.3, 6.0))   # guide sleeve
    stem = Pos(x, (SW_TOP + D / 2 + 1.0) / 2, z) * Rot(90, 0, 0) * Cylinder(3.0, D / 2 + 1.0 - SW_TOP)
    parts[f"button_{ref.lower()}"] = edge_break(stem + Pos(x, D / 2 - WALL - 7.5, z) * Rot(90, 0, 0) * Cylinder(4.2, 1.5), 0.4)   # stop collar
LED_Z = PCB_Z0 + LED_AT[1]
back -= Pos(LED_AT[0], D / 2 - WALL / 2, LED_Z) * Rot(90, 0, 0) * Cylinder(1.6, WALL + 2)
parts["light_pipe"] = Pos(LED_AT[0], (PCB_Y + 1.2 + D / 2) / 2, LED_Z) * Rot(90, 0, 0) * Cylinder(1.5, D / 2 - PCB_Y - 1.2)
back += Pos(LED_AT[0], D / 2 - WALL - 3.0, LED_Z) * Rot(90, 0, 0) * (Cylinder(2.8, 6.0) - Cylinder(1.6, 6.0))

# ---- USB-C opening in the right wall; feet -----------------------------------------------------------------------------
USB_Z = PCB_Z0 + 36.0                     # J1's mouth: the right wall opening
USB_WIN = (W / 2 - WALL / 2, PCB_Y + 1.6, USB_Z)
back -= Pos(*USB_WIN) * Box(WALL + 6, 4.5, 10.0)          # the USB-C plug's way in (all in the back half)
FEET = [(-45.0, -18.0), (45.0, -18.0), (-45.0, 18.0), (45.0, 18.0)]
for k, (x, y) in enumerate(FEET):
    cut = Pos(x, y, 0.75) * Cylinder(5.0, 1.5)
    if y < 0:
        front -= cut
    else:
        back -= cut
    parts[f"foot_{k}"] = edge_break(Pos(x, y, -0.75) * Cylinder(5.0, 3.0), 0.6)

# ---- speaker lead: J2 (board front) to the driver's terminals -------------------------------------------------------
J2_TOP = (J2_AT[0] + 1.0, PCB_Y - 1.6 - 6.5, PCB_Z0 + J2_AT[1])
DRV_TERM = (DRV_X - 6.0, fy + 3.0 + DRV_DEPTH - 8.0, DRV_Z - 15.5)
SPK_ROUTE = [J2_TOP, (J2_TOP[0], J2_TOP[1] - 3.0, J2_TOP[2]), (DRV_TERM[0], J2_TOP[1] - 3.0, DRV_TERM[2]), DRV_TERM]
parts["cable_spk"] = cable(SPK_ROUTE, od=2.0)

parts["shell_front"] = front
parts["shell_back"] = back

# ---- declarations ----------------------------------------------------------------------------------------------------
INTENT = "styled"
PROCESS = {n: "pcb" for n in ("spk_pcb", "spk_copper_top", "spk_pads_top", "spk_copper_bottom")}
# the board is ordered from a fab: its copper and parts are bought
PURCHASED = ["driver", "cell", "light_pipe", "spk_parts", "spk_pcb", "spk_copper_top", "spk_pads_top", "spk_copper_bottom"] + \
    [n for n in parts if n.startswith("screw_")]
MASSES = {"driver": 45}                                   # g, a 45 mm full-range (ASSUMED)
PLACEHOLDER = {"driver": "45 mm full-range envelope (frame, cone, magnet) only: model the bought driver from its drawing"}
MATERIALS = {"shell_front": "PETG", "shell_back": "PETG", **{n: "PETG" for n in parts if n.startswith("button_")},
             **{f"foot_{k}": "TPU 95A" for k in range(4)}, "light_pipe": "clear acrylic rod",
             **{n: "steel" for n in parts if n.startswith("screw_")}}
COLORS = {"shell_front": "#2b2f36", "shell_back": "#2b2f36", **{n: "#e07a1f" for n in parts if n.startswith("button_")},
          **{f"foot_{k}": "#15171a" for k in range(4)}, "driver": "#3a3a3a", "cable_spk": "#b71c1c"}
JOINS = [["cable_spk", "driver", "weld (soldered to its tabs)"], ["cable_spk", "spk_parts", "press fit (JST PH plug)"],
         ["light_pipe", "shell_back", "press fit"], *[[f"foot_{k}", "shell_front" if FEET[k][1] < 0 else "shell_back",
                                                        "glue (in its recess)"] for k in range(4)],
         ["cell", "cell_holder", "press fit (between its spring contacts)"], ["cell_holder", "spk_pcb", "weld (soldered pins)"],
         *[[f"button_{r.lower()}", "shell_back", "sliding in its guide sleeve"] for r in BTN]]
FEATURE_PURPOSE = {"shell_front": [{"d": 2.4, "for": "the speaker grille (sound out)"},
                                   {"d": PORT_ID, "for": "the bass-reflex port (air out)"}],
                   "shell_back": [{"at": [W / 2, USB_WIN[1], USB_WIN[2]], "for": "the USB-C charging plug's opening"}]}
REFERENCES = {"shell_front": {"like": "JBL Clip / Anker Soundcore Mini class: one full-range driver plus a port or a "
                                      "passive radiator in a palm-size sealed shell"},
              "spk_pcb": {"like": "ESP32-A2DP + MAX98357A I2S amp boards (the common DIY Bluetooth speaker pairing)"}}
_air = (cavity.volume - (math.pi * 15.0 ** 2 * 10.0 + math.pi * 21 ** 2 * 8 / 3) - 120 * 60 * 18 * 0.25) / 1e6
_port_a = math.pi * (PORT_ID / 2 / 1000) ** 2
F_PORT = 343.0 / (2 * math.pi) * math.sqrt(_port_a / ((_air / 1000) * (PORT_L / 1000 + 0.85 * PORT_ID / 1000)))
CELL_WH = 3.5 * 3.6
RUNTIME_H = CELL_WH / (0.5 / 0.85 + 0.12)                 # 0.5 W of audio through the amp + the ESP32 streaming
CHARGE_H = 3.5 / 1.0 * 1.15                               # TP4056 at 1 A (R_PROG 1.2k), taper
OUTPUTS = {"air_l": round(_air, 3), "port_hz": round(F_PORT, 1), "runtime_h": round(RUNTIME_H, 1),
           "charge_h": round(CHARGE_H, 1), "size_max_mm": round(max(W, D + 1, H), 1)}
REQUIRE = [{"output": "air_l", "min": 0.15, "why": "a 45 mm full-range needs ~0.15 L or its bass rolls off early"},
           {"output": "port_hz", "min": 80, "max": 140, "why": "a port tuned near the driver's bass corner"},
           {"output": "runtime_h", "min": 8, "why": "a day of listening at 0.5 W average"},
           {"output": "charge_h", "max": 4.0, "why": "charges overnight easily, an afternoon at most"},
           {"output": "size_max_mm", "max": 125.0, "why": "palm size: fits a jacket pocket"}]
ELECTRICAL = {
    "components": {"cell": elec("cell_18650", part="cell"),
                   "board": {"kind": "load", "part": "spk_pcb", "v_in": [3.0, 4.2], "A": 0.25, "max_A": 1.3},
                   "driver": {"kind": "load", "part": "driver", "v_in": [0.0, 5.5], "A": 0.2, "max_A": 0.8}},
    "wires": [{"from": "cell", "to": "board", "kind": "trace", "gauge": "18AWG", "length_mm": 10},
              {"from": "board", "to": "driver", "gauge": "24AWG", "length_mm": cable_length(SPK_ROUTE),
               "route": SPK_ROUTE, "cable": "cable_spk", "od_mm": 2.0}]}
CHOICES = {"power": {"needs": ">= 8 h at listening volume (~0.35 W average), charged from USB-C, safe in a printed shell",
                     "pick": "one 18650 Li-ion cell (3000 mAh) in a Keystone 1042 holder, a TP4056-class charger with protection",
                     "over": "a LiPo pouch (needs a protected pack and a cradle) or 3 x AA (bigger, 4.5 V sag)"},
           "controller": {"needs": "Bluetooth A2DP sink with I2S out, three buttons, an LED",
                          "pick": "ESP32-WROOM-32 (A2DP + I2S in one module)",
                          "over": "a BT audio module (fixed firmware, no button mapping) or an nRF52 (no A2DP)"},
           "amplifier": {"needs": "~3 W into the 4 ohm driver from 3.0-4.2 V, I2S in",
                         "pick": "MAX98357A class-D (I2S in, no DAC needed)",
                         "over": "PAM8403 (needs an analog DAC stage)"}}
BOM = {"driver": ("45 mm 4 ohm 3 W full-range driver (Dayton CE45-class), ~$5", ""),
       "cell": ("18650 Li-ion 3500 mAh (Samsung 35E / LG MJ1), ~$5", ""),
       "light_pipe": ("3 mm clear acrylic rod, 22 mm, ~$0.2", ""),
       "screw_drv_*": ("M2.5 x 8 socket head, ~$0.05 each", ""),
       "screw_shell_*": ("M2.5 x 35 socket head, ~$0.1 each", ""),
       "screw_pcb_*": ("M2 x 6 socket head, ~$0.05 each", ""),
       "spk_*": ("PCB: 2-layer 1.6 mm (JLCPCB-class, 5 pcs ~$5) + parts ~$12 (ESP32-WROOM-32E $4, MAX98357A $2, "
                 "TP4056 $0.3, AP2112K $0.3, USB4105 $0.6, Keystone 1042 $2, TL3342 x3 $1, passives $1)", "")}
# the back half is built up first (buttons, light pipe, the board screwed on its standoffs from the open front, the cell);
# the front half with its driver is a bench sub-assembly that closes it, then the joining screws from the back
ASSEMBLY = ["shell_back", *[f"button_{r.lower()}" for r in BTN], "light_pipe", "spk_pcb", "spk_copper_top", "spk_pads_top",
            "spk_copper_bottom", "spk_parts", "cell_holder", *[f"screw_pcb_{k}" for k in range(4)], "cell",
            ["shell_front", "driver", *[f"screw_drv_{k}" for k in range(4)]], "cable_spk",
            *[f"screw_shell_{k}" for k in range(4)], *[f"foot_{k}" for k in range(4)]]
result = Compound(children=list(parts.values()))
