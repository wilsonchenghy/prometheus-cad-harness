# DESIGN SPEC: HANDHELD - a two-handed Raspberry Pi 5 handheld with a 2.8 inch touch display, a 2S 18650 pack,
# USB-C charging and a power switch, in a rounded consumer-product shell printed as two halves.
# Requirements (no person to ask: an unattended run; correct these):
#   - made on a hobby FDM printer (256 mm bed), PETG, 2.2 mm walls; bought parts from the usual hobby suppliers;
#   - for one person's own use indoors (a pocket Linux terminal / emulation handheld): no drop rating, no sealing;
#   - budget: the Pi 5 and the display are the cost; every other bought part under ~10 USD; nothing owned already;
#   - comfortable in two hands held landscape: grips at both ends 36 mm thick, the whole 172 x 112 x 36, under 600 g;
#   - the screen's whole active area seen and touched; the USB-C charge port and the power switch reachable;
#   - the Pi's SoC under vents; at least 4 h on the pack.
# Layout: x to the user's right, y up the screen, z toward the user (the back shell lies on z = 0, the display face at
#   z = 36). The Pi lies component side up on four M2.5 standoffs in the back shell; the PiTFT plugs onto its header on
#   a 16.5 mm tall 2x20 socket; the Active Cooler sits in the 3 mm under the display board. One 18650 in a Keystone
#   1042 holder stands in each grip (two in series); the 5 V 3.2 A buck and the USB-C 2S charger / protection module
#   sit in the bands above and below the Pi; the rocker switch is in the back, under the left index finger.
#   The shells part at z = 21 (between the Pi and the display): the front shell carries the bezel, the display
#   hold-down posts and the lip; the back shell the floor, the standoffs, the holder pads and the vents. Six M3 x 20
#   screws from the back go into heat-set inserts in the front shell's bosses.
# ASSUMED: the charger module's outline (a generic 25 x 18 listing), the tall header's 16.5 mm, the buck's pin order.
import math
import os

import numpy as np
from build123d import *
from pcad import *
import pcad
from boards import board, elec

# ---- the shell's form --------------------------------------------------------------------------------------------
HL, HW, H = 86.0, 56.0, 36.0            # half length (x), half width (y), thickness (z)
RC = 22.0                               # plan corner radius: the grips' ends
RF = 11.0                               # the round over both faces' edges (a pebble, not a box)
WALL = 2.2
ZS = 21.0                               # the parting plane (on the straight band of the side wall)
LIP_T, LIP_H, LIP_GAP = 1.2, 1.6, 0.25  # the front shell's lip into the back shell
R_EDGE = 1.0                            # edge break on the cut edges (window, vents, parting line)

# ---- the parts' places (world) ----------------------------------------------------------------------------------
PI_AT = (-39.6, -31.3, 8.2)             # the Pi's frame origin: its active area centred on x = 0, y = 0
PI_STANDOFF = 6.0                       # the Pi's PCB underside above the back floor
HDR_H = 16.5                            # the tall 2x20 socket: the PiTFT's PCB underside above the Pi's PCB top
HOLDER_X0 = 55.0                        # the grips' holders span |x| 55 .. 75.66, |y| <= 43.2, on 4 mm end pads
PAD_H = 4.0
BUCK_AT = (-25.5, 47.8, 4.2)            # the buck: x -25.5 .. -5.2, y 30 .. 47.8, its pin row along x = -22.7 (pins toward -x), on a 2 mm pad
CHG_AT = (22.4, -52.6, 15.5)            # the charger: x 4.4 .. 22.4, y -52.6 .. -27.6, mid-height: the USB-C mouth at the bottom wall
SW_AT = (-41.8, -9.5)                   # the rocker switch's frame corner (turned 90 deg): x -54.6 .. -41.8, y -9.5 .. 9.5, in the back
BOSSES = [(-62.0, 48.0), (62.0, 48.0), (-62.0, -48.0), (62.0, -48.0), (0.0, 48.0), (0.0, -48.0)]
SIDE_N, SIDE_TOP_X, SIDE_BOT_X = 6, 35.0, -27.0   # side vents: exhaust on the top edge over the Pi's USB end, intake on the bottom edge
SCREW_SEAT = 6.5                        # the M3 heads seat here: 1.9 mm above the skin under the bosses (z 4.6)


def form(inset=0.0):
    """the shell's skin, inset by ``inset`` (the cavity): the rounded plan extruded, both faces' edges rounded R(RF - inset)"""
    hl, hw = HL - inset, HW - inset
    sol = Pos(0, 0, inset) * rounded_profile([(-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw)], RC - inset, H - 2 * inset)
    return sol.fillet(RF - inset, sol.edges().filter_by(Axis.Z, reverse=True))


def ring(out_in, in_in, z0, z1):
    """a band between the plan inset by out_in and by in_in, z0 .. z1"""
    def pl(i):
        return Pos(0, 0, z0) * rounded_profile([(-HL + i, -HW + i), (HL - i, -HW + i), (HL - i, HW - i), (-HL + i, HW - i)], RC - i, z1 - z0)
    return pl(out_in) - pl(in_in)


OUTER = form()
INNER = form(WALL)
CLIP = form(0.4)                        # bosses and ribs end 0.4 inside the skin (never on it: coincident faces)
C = (Align.CENTER, Align.CENTER, Align.MIN)


def _box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def z_in(x, y):
    """the cavity's ceiling over (x, y)"""
    from OCP.gp import gp_Dir, gp_Lin, gp_Pnt
    from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
    it = IntCurvesFace_ShapeIntersector()
    it.Load(INNER.wrapped, 1e-6)
    it.Perform(gp_Lin(gp_Pnt(x, y, 0.0), gp_Dir(0, 0, 1)), -1e4, 1e4)
    ws = sorted(it.WParameter(i) for i in range(1, it.NbPnt() + 1))
    return ws[-1] if ws else H - WALL


# ---- bought parts ------------------------------------------------------------------------------------------------
parts = {}
PI_LOC = Pos(*PI_AT)
parts["pi"] = PI_LOC * board("rpi5", cooling="fan")
PI_TOP = PI_AT[2] + 1.3
parts["display"] = Pos(PI_AT[0], PI_AT[1], PI_TOP + HDR_H) * board("pitft_plus_28_cap")
DISP_TOP = PI_TOP + HDR_H + 1.6                                   # the PiTFT's PCB top
PI_HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]
PI_PIN_HOLE = 3                         # the corner under the Active Cooler's lead: a printed pin, not a screw
DISP_HOLES = [(3.5, 3.5), (3.5, 52.5), (81.4, 3.5), (81.4, 52.5)]
AA = ((10.8, 9.7), (68.4, 52.9))                                  # the display's active area, in the Pi's frame

HOLDER_LOC = {"l": Pos(-HOLDER_X0, -43.2, WALL + PAD_H) * Rot(0, 0, 90),         # cell + at the top (y > 0)
              "r": Pos(HOLDER_X0, 43.2, WALL + PAD_H) * Rot(0, 0, -90)}          # cell + at the bottom
for s, loc in HOLDER_LOC.items():
    parts[f"holder_{s}"] = loc * board("holder_18650_keystone1042")
    parts[f"cell_{s}"] = loc * Pos(43.2 - 32.6, 10.33 - 9.2, 9.55 + 9.2) * Rot(0, 90, 0) * board("cell_18650")
HOLDER_TOP = WALL + PAD_H + 16.2
# the holders' PCB pins (world): the pack's terminals, where the wires are soldered
PIN = {"l-": (-HOLDER_X0 - 2.33, -27.6), "l+": (-HOLDER_X0 - 18.33, 27.6), "r-": (HOLDER_X0 + 2.33, 27.6), "r+": (HOLDER_X0 + 18.33, -27.6)}
PIN_Z = (WALL + PAD_H - 3.53, WALL + PAD_H)                        # the pins hang in the gap between the pads

parts["buck"] = Pos(*BUCK_AT) * Rot(0, 0, -90) * board("reg_pololu_d36v28f5")      # pin row along x = BUCK_AT[0] + 1.27
BUCK_Z = (BUCK_AT[2], BUCK_AT[2] + 1.1)
BUCK_PIN = {k: (BUCK_AT[0] + 1.27, BUCK_AT[1] - 4.0 - i * 2.54) for i, k in enumerate(("VIN", "GND", "VOUT", "PG", "EN", "NC"))}
parts["charger"] = Pos(*CHG_AT) * Rot(0, 0, 90) * board("charger_2s_typec")   # mouth toward -y
CHG_TOP = CHG_AT[2] + 1.2
CHG_PAD = {"B+": CHG_AT[0] - 4.0, "BM": CHG_AT[0] - 9.0, "B-": CHG_AT[0] - 14.0}     # x of each pad, at y = CHG_AT[1] + 24.6
CHG_USB = (CHG_AT[0] - 9.0, CHG_AT[2] + 1.2 + 1.65)                                   # the receptacle's mouth centre (x, z)
parts["switch_power"] = Pos(SW_AT[0], SW_AT[1], 0.0) * Rot(0, 0, 90) * board("switch_kcd1_101")   # flange on the back face
SW_C = (SW_AT[0] - 6.4, SW_AT[1] + 9.5)                                               # the switch's centre
SW_TERM = {1: (SW_AT[0] - 8.5, SW_AT[1] + 5.4), 2: (SW_AT[0] - 8.5, SW_AT[1] + 13.6)}   # spade blades: 4.8 along x
SW_TERM_TOP = 17.7

# ---- the two shells ----------------------------------------------------------------------------------------------
def shells():
    hollow = OUTER - INNER
    front = hollow & _box(-200, 200, -200, 200, ZS, 200)
    back = hollow & _box(-200, 200, -200, 200, -200, ZS)
    # the lip: a band of the front shell LIP_H down into the back shell's cavity, LIP_GAP off its wall
    lip = ring(WALL - 0.6, WALL + LIP_GAP + LIP_T, ZS, ZS + LIP_H) + ring(WALL + LIP_GAP, WALL + LIP_GAP + LIP_T, ZS - LIP_H, ZS)
    lip = lip - _box(CHG_USB[0] - 6.0, CHG_USB[0] + 6.0, -HW, -HW + 8.0, ZS - LIP_H - 1, ZS + 0.01)   # (over the USB-C receptacle)
    f_add, f_cut, b_add, b_cut = [lip], [], [], []
    # screw bosses: front with the insert pocket (from z = ZS up), back with the clearance hole and the counterbore
    for (x, y) in BOSSES:
        f_add.append((Pos(x, y, ZS) * Cylinder(3.5, H, align=C)) & CLIP)
        f_cut.append(Pos(x, y, ZS) * Cylinder(INSERTS["M3"][0] / 2, INSERTS["M3"][1] + 1.0, align=C))
        b_add.append((Pos(x, y, 0) * Cylinder(4.5, ZS, align=C)) & CLIP)
        b_cut.append(Pos(x, y, -1) * Cylinder(clearance_hole_d("M3") / 2, ZS + 2, align=C))
        b_cut.append(Pos(x, y, -1) * Cylinder(3.0, SCREW_SEAT + 1, align=C))
    # the Pi's standoffs (M2.5 inserts), the display's hold-down posts
    for k, (hx, hy) in enumerate(PI_HOLES):
        x, y = PI_AT[0] + hx, PI_AT[1] + hy
        b_add.append(Pos(x, y, WALL) * Cylinder(3.0, PI_STANDOFF, align=C))
        if k == PI_PIN_HOLE:              # under the Active Cooler's lead no driver reaches: a locating pin instead
            b_add.append(Pos(x, y, WALL + PI_STANDOFF - 0.1) * Cylinder(1.2, 1.4, align=C))
            continue
        b_cut.append(Pos(x, y, WALL + PI_STANDOFF - INSERTS["M2.5"][1] - 0.5) * Cylinder(INSERTS["M2.5"][0] / 2, INSERTS["M2.5"][1] + 1, align=C))
    for (hx, hy) in DISP_HOLES:
        x, y = PI_AT[0] + hx, PI_AT[1] + hy
        f_add.append((Pos(x, y, DISP_TOP) * Cylinder(2.5, H, align=C)) & CLIP)
    # the holders: end pads on the floor, a locating rib along each inner side, clamp ribs from the front shell
    for sx in (-1, 1):
        x0, x1 = sorted((sx * HOLDER_X0, sx * (HOLDER_X0 + 20.66)))
        for sy in (-1, 1):
            y0, y1 = sorted((sy * 43.2, sy * (43.2 - 10.5)))
            b_add.append(_box(x0, x1, y0, y1, WALL - 0.1, WALL + PAD_H))
            f_add.append(_box(x0 + 1, x1 - 1, (y0 + y1) / 2 - 1.5, (y0 + y1) / 2 + 1.5, HOLDER_TOP, H) & CLIP)
        xi = sx * (HOLDER_X0 - 1.0)
        for y0, y1 in ((-22.0, -12.0), (12.0, 22.0)):                        # (clear of the switch and the wire lanes)
            b_add.append(_box(min(xi, xi - sx * 2.0), max(xi, xi - sx * 2.0), y0, y1, WALL - 0.1, WALL + PAD_H + 3.0))
    # the buck's pad (the pin row recessed), the charger sits on the floor on tape
    b_add.append(_box(BUCK_AT[0], BUCK_AT[0] + 20.3, BUCK_AT[1] - 17.8, BUCK_AT[1], WALL - 0.1, BUCK_AT[2]))
    b_cut.append(_box(BUCK_AT[0] - 1, BUCK_AT[0] + 3.0, BUCK_AT[1] - 17.8 - 1, BUCK_AT[1] + 1, BUCK_AT[2] - 1.7, BUCK_AT[2] + 1))
    # the display opening (the active area plus 1 mm), through the front
    (ax0, ay0), (ax1, ay1) = AA
    win = rounded_profile([(PI_AT[0] + ax0 - 1, PI_AT[1] + ay0 - 1), (PI_AT[0] + ax1 + 1, PI_AT[1] + ay0 - 1),
                           (PI_AT[0] + ax1 + 1, PI_AT[1] + ay1 + 1), (PI_AT[0] + ax0 - 1, PI_AT[1] + ay1 + 1)], 2.0, 20.0)
    f_cut.append(Pos(0, 0, DISP_TOP + 2.0) * win)
    # the switch's panel cutout in the back, the wall thinned to 1.5 round it for the snap tabs
    b_cut.append(_box(SW_C[0] - 6.65, SW_C[0] + 6.65, SW_C[1] - 9.75, SW_C[1] + 9.75, -1, WALL + 1))
    b_cut.append(_box(SW_C[0] - 8.5, SW_C[0] + 8.5, SW_C[1] - 12.0, SW_C[1] + 12.0, 1.5, WALL + 1))
    # the USB-C opening in the bottom wall at the charger's mouth (the plug shell 8.34 x 2.56, +0.6)
    b_cut.append(Pos(CHG_USB[0], -HW + 1.0, CHG_USB[1]) * Rot(90, 0, 0) * extrude(RectangleRounded(9.6, 3.8, 1.5), 6.0, both=True))
    # the charger's pedestal: two ribs from the floor to its underside, clear of its pads' end and the lane beside it
    for xr in (CHG_AT[0] - 16.0, CHG_AT[0] - 2.0):
        b_add.append(_box(xr - 1.2, xr + 1.2, CHG_AT[1] + 2.0, CHG_AT[1] + 17.0, WALL - 0.1, CHG_AT[2]))
    # vents: slots through the back over the SoC and over the RP1 side, and through the front below the display
    b_cut.append(Pos(PI_AT[0] + 33.1, PI_AT[1] + 22.7, WALL + 1) * vent_slots(5, 14.0, 2.0, 3.6, WALL + 2))
    b_cut.append(Pos(PI_AT[0] + 58.5, PI_AT[1] + 35.1, WALL + 1) * vent_slots(4, 10.0, 2.0, 3.6, WALL + 2))
    f_cut.append(Pos(0, -41.0, H + 1) * vent_slots(3, 40.0, 2.0, 3.6, 8.0))
    for k in range(SIDE_N):                       # side slots, 2 x 7, through the vertical band of the wall
        for xc, sy in ((SIDE_TOP_X, 1), (SIDE_BOT_X, -1)):
            x = xc + (k - (SIDE_N - 1) / 2) * 4.0
            b_cut.append(Pos(x, sy * (HW - WALL / 2), 17.0) * extrude(RectangleRounded(2.0, 7.0 + 0.0, 0.99), 4.0, both=True).rotate(Axis.X, 90))
    front = solids_of(cut_each(front.fuse(*f_add).clean(), f_cut))
    back = solids_of(cut_each(back.fuse(*b_add).clean(), b_cut))
    return front, back


FRONT, BACK = shells()
parts["shell_front"] = edge_break(FRONT, R_EDGE, keep=lambda e: e.center().Z < ZS + 0.05)
parts["shell_back"] = edge_break(BACK, R_EDGE, keep=lambda e: e.center().Z > ZS - 0.05)

# ---- fasteners ---------------------------------------------------------------------------------------------------
for i, (x, y) in enumerate(BOSSES):
    parts[f"insert_{i + 1}"] = Pos(x, y, ZS) * Rot(180, 0, 0) * heat_set_insert("M3")
    parts[f"screw_{i + 1}"] = Pos(x, y, SCREW_SEAT) * Rot(180, 0, 0) * socket_head_screw("M3", 20, thread="pilot")
for i, (hx, hy) in enumerate(PI_HOLES):
    if i == PI_PIN_HOLE:
        continue
    x, y = PI_AT[0] + hx, PI_AT[1] + hy
    parts[f"insert_pi_{i + 1}"] = Pos(x, y, WALL + PI_STANDOFF) * heat_set_insert("M2.5")
    parts[f"screw_pi_{i + 1}"] = Pos(x, y, PI_TOP) * socket_head_screw("M2.5", 6, thread="pilot")

# ---- wiring: 22 AWG silicone in lanes that never cross at one height. Under the Pi (its PCB at z 8.2) the floor
# lanes are z 3.4 (the pack jumper), 4.0 (the charger's mid tap), 4.6 / 6.0 (pack -), 8.0 (pack +, outside the Pi);
# the charger's leads leave its pads westward at z 17.5 / 19.2 / 20.9 and come down left of the Pi
OD = 1.6
YC = CHG_AT[1] + 25.4                   # the charger's leads leave its pad row here
X_CB, X_CM = -40.6, -43.5               # where the charger's - and mid leads come down (between the switch and the Pi)
ROUTES = {
    "pack_jumper": [(PIN["l+"][0] + 2.64, 27.6, 3.4), (PIN["r-"][0] - 2.64, 27.6, 3.4)],      # left + to right -
    "pack_plus": [(PIN["r+"][0], -30.24, 4.6), (49.5, -30.24, 4.6), (49.5, -30.24, 10.5), (49.5, 28.8, 10.5), (-44.0, 28.8, 10.5),
                  (-44.0, 28.8, 22.0), (-44.0, SW_TERM[2][1], 22.0), (SW_TERM[2][0] + 0.8, SW_TERM[2][1], 22.0),
                  (SW_TERM[2][0] + 0.8, SW_TERM[2][1], SW_TERM_TOP + 0.8)],
    "pack_minus": [(PIN["l-"][0], -30.24, 4.6), (PIN["l-"][0], -32.0, 4.6), (-53.6, -32.0, 4.6), (-53.6, -32.0, 6.4), (-28.5, -32.0, 6.4),
                   (-28.5, -12.0, 6.4), (-28.5, -12.0, 5.6), (-28.5, 6.0, 5.6), (-28.5, 6.0, 6.4),   # (under the microSD socket)
                   (-28.5, BUCK_PIN["GND"][1], 6.4), (-28.5, BUCK_PIN["GND"][1], 4.4), (BUCK_AT[0] - 0.9, BUCK_PIN["GND"][1], 4.4)],
    "switch_vin": [(SW_TERM[1][0] + 0.8, SW_TERM[1][1], SW_TERM_TOP + 0.8), (SW_TERM[1][0] + 0.8, SW_TERM[1][1], 24.0),
                   (SW_TERM[1][0] + 0.8, BUCK_PIN["VIN"][1], 24.0), (-30.0, BUCK_PIN["VIN"][1], 24.0),
                   (-30.0, BUCK_PIN["VIN"][1], 4.75), (BUCK_AT[0] - 0.9, BUCK_PIN["VIN"][1], 4.75)],
    "chg_bplus": [(CHG_PAD["B+"], YC - 0.8, CHG_TOP + 0.8), (CHG_PAD["B+"], YC, CHG_TOP + 0.8), (CHG_PAD["B+"], YC, 20.9),
                  (-51.5, YC, 20.9), (-51.5, SW_TERM[2][1], 20.9), (SW_TERM[2][0] - 0.8, SW_TERM[2][1], 20.9),
                  (SW_TERM[2][0] - 0.8, SW_TERM[2][1], SW_TERM_TOP + 0.8)],
    "chg_bminus": [(CHG_PAD["B-"], YC - 0.8, CHG_TOP + 0.8), (CHG_PAD["B-"], YC, CHG_TOP + 0.8), (X_CB, YC, CHG_TOP + 0.8),
                   (X_CB, YC, 4.0), (X_CB, -24.96, 4.0), (PIN["l-"][0], -24.96, 4.0)],
    "chg_bmid": [(CHG_PAD["BM"], YC - 0.8, CHG_TOP + 0.8), (CHG_PAD["BM"], YC, CHG_TOP + 0.8), (CHG_PAD["BM"], YC, 19.2),
                 (X_CM, YC, 19.2), (X_CM, YC, 4.0), (X_CM, -34.0, 4.0), (-28.0, -34.0, 4.0), (-28.0, 26.0, 4.0),
                 (-66.0, 26.0, 4.0), (-69.0, 24.96, 4.0), (PIN["l+"][0], 24.96, 4.0)],
}
# 5 V and its ground return from the buck to the Pi's header tails (pins 2 and 6, soldered under the Pi); the return
# steps up to 6.4 where it crosses over the 5 V lead
PI_PIN2 = (PI_AT[0] + 7.1 + 1.27, PI_AT[1] + 53.78)
PI_PIN6 = (PI_PIN2[0] + 5.08, PI_PIN2[1])
ROUTES["buck_5v"] = [(BUCK_AT[0] - 0.9, BUCK_PIN["VOUT"][1], 4.4), (PI_PIN2[0], BUCK_PIN["VOUT"][1], 4.4), (PI_PIN2[0], 30.5, 4.4),
                     (PI_PIN2[0], 30.5, 7.4), (PI_PIN2[0], PI_PIN2[1], 7.4)]
ROUTES["buck_gnd"] = [(BUCK_PIN["GND"][0], BUCK_PIN["GND"][1], BUCK_AT[2] + 1.1 + 0.8), (PI_PIN6[0], BUCK_PIN["GND"][1], BUCK_AT[2] + 1.9),   # (on the pad's top)
                      (PI_PIN6[0], 30.5, BUCK_AT[2] + 1.9), (PI_PIN6[0], 30.5, 7.4), (PI_PIN6[0], PI_PIN6[1], 7.4)]
for n, r in ROUTES.items():
    parts[f"cable_{n}"] = cable(r, OD)

# ---- declarations ------------------------------------------------------------------------------------------------
INTENT = "mechanism"
CHOICES = {
    "battery": {"needs": "5 W average for 4 h+: 25 Wh; cells a person can buy and replace", "pick": "2 x 18650 3.5 Ah in series (7.2 V, 25 Wh) in Keystone 1042 holders",
                "over": "a 2S 2000 mAh LiPo pouch: lighter, but a hobby pouch has no cell protection and cannot be replaced from a shop"},
    "display": {"needs": "2.8 in touch, 320 x 240, plugs on the Pi's header, fits a 36 mm stack", "pick": "Adafruit PiTFT Plus 2.8 capacitive (#2423)",
                "over": "Waveshare 2.8 RPi LCD (A): cheaper, resistive touch (a stylus, not a thumb), no vendor outline found"},
    "cooling": {"needs": "a Pi 5 at 5 W sustained under a display, 85 C throttle", "pick": "the official Active Cooler (theta 2.5 K/W) under back vents",
                "over": "a passive heatsink (5 K/W): quieter, but 25 K hotter in a closed shell"},
    "power": {"needs": "5 V at up to 3 A for the Pi 5 and the display from 6-8.4 V", "pick": "Pololu D36V28F5 buck (3.2 A, 90 %)",
              "over": "a 5 V USB power bank module: no 2S input, and a 1 S cell would need a boost at 5 A"},
    "charging": {"needs": "charge 2S from USB-C, protect the cells", "pick": "a 2S USB-C charger / protection module (IP2326 class)",
                 "over": "a USB-PD trigger plus a separate BMS and CC/CV board: three boards where one is sold"},
    "switch": {"needs": "a positive mains cut at 3 A, a thumb or finger reaches it", "pick": "KCD1-101 snap-in rocker in the back",
               "over": "a 12 mm latching pushbutton: nicer on the top edge, but twice the price and its 20 mm body does not fit the top band"},
}
REFERENCES = {"display": {"like": "Adafruit PiGRRL 2: a PiTFT 2.8 stacked on the Pi in a two-handed shell",
                          "url": "https://learn.adafruit.com/adafruit-2-8-pitft-capacitive-touch"},
              "shell_back": {"like": "Steam Deck: grips at both ends, the USB-C on the top edge, a parting line round the middle"}}
PURCHASED = [n for n in parts if n.startswith(("insert_", "screw_", "cable_"))]
MATERIALS = {"shell_front": "PETG", "shell_back": "PETG",
             **{n: "brass" for n in parts if n.startswith("insert_")}, **{n: "steel" for n in parts if n.startswith("screw_")},
             **{n: "silicone-insulated copper" for n in parts if n.startswith("cable_")}}
DENSITY = {**{n: 8.5 for n in parts if n.startswith("insert_")}, **{n: 7.9 for n in parts if n.startswith("screw_")},
           **{n: 2.0 for n in parts if n.startswith("cable_")}}
COLORS = {"shell_front": "#e8e4dc", "shell_back": "#2b2d31",
          **{n: "#c62828" if n in ("cable_pack_plus", "cable_chg_bplus", "cable_buck_5v", "cable_switch_vin") else
             "#212121" if n in ("cable_pack_minus", "cable_chg_bminus", "cable_buck_gnd") else "#f9a825"
             for n in parts if n.startswith("cable_")}}
PROCESS = {"shell_front": "print", "shell_back": "print"}
ROOT = "shell_back"
JOINS = [["shell_front", "shell_back", "screwed (6 x M3 into heat-set inserts) + locating lip"],
         ["pi", "shell_back", "screwed (3 x M2.5 into inserts in the standoffs, a printed pin in the fourth hole)"],
         ["display", "pi", "plugged (2x20 socket on the Pi's header)"],
         ["display", "shell_front", "captured (four posts press on its corners)"],
         ["holder_l", "shell_back", "press fit (end pads, the locating rib) + the front shell's ribs clamp it"],
         ["holder_r", "shell_back", "press fit (end pads, the locating rib) + the front shell's ribs clamp it"],
         ["cell_l", "holder_l", "sprung contacts"], ["cell_r", "holder_r", "sprung contacts"],
         ["buck", "shell_back", "glue (double-sided tape on its pad)"], ["charger", "shell_back", "glue (double-sided tape)"],
         ["switch_power", "shell_back", "snap-fit (the rocker's tabs in the panel cutout)"],
         ["cable_pack_jumper", "holder_l", "weld (soldered to the pin)"], ["cable_pack_jumper", "holder_r", "weld (soldered to the pin)"],
         ["cable_pack_plus", "holder_r", "weld (soldered to the pin)"], ["cable_pack_plus", "switch_power", "press fit (4.8 mm spade)"],
         ["cable_pack_minus", "holder_l", "weld (soldered to the pin)"], ["cable_pack_minus", "buck", "weld (soldered)"],
         ["cable_switch_vin", "switch_power", "press fit (4.8 mm spade)"], ["cable_switch_vin", "buck", "weld (soldered)"],
         ["cable_chg_bminus", "charger", "weld (soldered)"], ["cable_chg_bminus", "holder_l", "weld (soldered to the pin)"],
         ["cable_chg_bmid", "charger", "weld (soldered)"], ["cable_chg_bmid", "holder_l", "weld (soldered to the pin)"],
         ["cable_chg_bplus", "charger", "weld (soldered)"], ["cable_chg_bplus", "switch_power", "press fit (4.8 mm spade, beside the pack lead)"],
         ["cable_buck_5v", "buck", "weld (soldered)"], ["cable_buck_5v", "pi", "weld (soldered to header pin 2 under the board)"],
         ["cable_buck_gnd", "buck", "weld (soldered)"], ["cable_buck_gnd", "pi", "weld (soldered to header pin 6 under the board)"]]
PI_SCREWS = [i + 1 for i in range(4) if i != PI_PIN_HOLE]
ASSEMBLY = ["shell_back", *[f"insert_pi_{i}" for i in PI_SCREWS], "buck", "switch_power", "holder_l", "holder_r",
            "cell_l", "cell_r", "pi", *[f"screw_pi_{i}" for i in PI_SCREWS], "charger",
            *[f"cable_{n}" for n in ROUTES], "display",
            ["shell_front", *[f"insert_{i + 1}" for i in range(6)]], *[f"screw_{i + 1}" for i in range(6)]]
BOARDS = {"pi": {"waive": {"usb-c power": "powered through the header's 5 V pins from the buck",
                           "microSD": "the card is fitted before the shells are screwed together (the Pi boots from it; swapped by opening six screws)"},
                 "heat_w": 5.0},
          "buck": {"allow": {"wires": ["cable_pack_minus", "cable_switch_vin", "cable_buck_5v", "cable_buck_gnd"]}},
          "charger": {"allow": {"battery wires": ["cable_chg_bminus", "cable_chg_bmid", "cable_chg_bplus"]},
                      "heat_w": 0.8},          # 2 A into 2S (~16 W) at the IP2326's 95 % (its datasheet's peak figure)
          "switch_power": {"allow": {"spade connectors": ["cable_pack_plus", "cable_switch_vin", "cable_chg_bplus"]}}}
HIDDEN_OK = ["display", "switch_power", "charger", "pi"]      # (the Pi is seen through the vents under its SoC: they are its air)
VENT_MM2 = round(5 * (14 * 2 + math.pi) + 4 * (10 * 2 + math.pi) + 3 * (40 * 2 + math.pi) + 2 * SIDE_N * (2 * 7 - (4 - math.pi)))
# the Active Cooler's blower pulls from the bottom-edge slots and pushes out of the top-edge ones: ASSUMED 1 CFM free air
THERMAL = {"ambient_c": 35, "zones": [{"name": "shell", "walls": ["shell_front", "shell_back"], "vent_mm2": VENT_MM2, "fan_cfm": 1.0}]}
ELECTRICAL = {
    "components": {
        "pack": {"kind": "battery", "part": "cell_r", "cells": 2, "chem": "liion", "capacity_mAh": 3500, "c_cont": 2.5, "c_burst": 3.0},
        "switch": {"kind": "connector", "part": "switch_power", "cont_A": 6.0, "burst_A": 10.0},
        "buck": elec("reg_pololu_d36v28f5", part="buck"),
        "pi": elec("rpi5", part="pi"),
        "display": elec("pitft_plus_28_cap", part="display"),
        "usb_c": {"kind": "connector", "part": "charger", "cont_A": 2.0, "burst_A": 3.0},
    },
    "wires": [
        {"from": "pack", "to": "switch", "gauge": "22AWG", "length_mm": cable_length(ROUTES["pack_plus"]), "route": ROUTES["pack_plus"], "cable": "cable_pack_plus", "od_mm": OD},
        {"from": "switch", "to": "buck", "gauge": "22AWG", "length_mm": cable_length(ROUTES["switch_vin"]), "route": ROUTES["switch_vin"], "cable": "cable_switch_vin", "od_mm": OD},
        {"from": "pack", "to": "buck", "kind": "ground", "gauge": "22AWG", "length_mm": cable_length(ROUTES["pack_minus"]), "route": ROUTES["pack_minus"], "cable": "cable_pack_minus", "od_mm": OD},
        {"from": "buck", "to": "pi", "gauge": "22AWG", "length_mm": cable_length(ROUTES["buck_5v"]), "route": ROUTES["buck_5v"], "cable": "cable_buck_5v", "od_mm": OD},
        {"from": "buck", "to": "pi", "kind": "ground", "gauge": "22AWG", "length_mm": cable_length(ROUTES["buck_gnd"]), "route": ROUTES["buck_gnd"], "cable": "cable_buck_gnd", "od_mm": OD},
        {"from": "pi", "to": "display", "gauge": "22AWG", "length_mm": 17, "kind": "power"},
        {"from": "usb_c", "to": "pack", "kind": "charge", "A": 2.0, "gauge": "22AWG", "length_mm": cable_length(ROUTES["chg_bplus"]), "route": ROUTES["chg_bplus"], "cable": "cable_chg_bplus", "od_mm": OD},
    ],
}
FEATURE_PURPOSE = {"shell_back": [{"at": [PI_AT[0] + 33.1, PI_AT[1] + 22.7 + (i - 2) * 3.6, 1.0], "for": "vent over the SoC (the Active Cooler's intake)"} for i in range(5)] +
                   [{"at": [PI_AT[0] + 58.5, PI_AT[1] + 35.1 + (i - 1.5) * 3.6, 1.0], "for": "vent over the RP1 (exhaust)"} for i in range(4)],
                   "shell_front": [{"at": [0.0, -41.0 + (i - 1) * 3.6, H - 1.0], "for": "vent below the display (exhaust)"} for i in range(3)]}
P_W = 4.5                                                                       # W average: the Pi at a desktop load + the display
RUNTIME_H = 2 * 3.5 * 3.6 * 0.85 / (P_W / 0.9)
OUTPUTS = {"runtime_h": round(RUNTIME_H, 1), "width_mm": 2 * HL, "thickness_mm": H, "screen_recess_mm": round(H - WALL - (DISP_TOP + 4.0), 1),
           "vent_mm2": VENT_MM2}
REQUIRE = [{"output": "runtime_h", "min": 4.0, "why": "an evening's use on one charge"},
           {"output": "width_mm", "max": 180.0, "why": "two hands with the thumbs on the screen"},
           {"output": "thickness_mm", "max": 40.0, "why": "a grip a hand closes round"},
           {"output": "screen_recess_mm", "min": 0.5, "max": 3.0, "why": "the glass sits just under the bezel, not proud, not in a well"},
           {"output": "mass_g", "max": 600.0, "why": "held up for an hour"}]
IMPROVE = [{"what": "A latching power button on the top edge instead of the rocker in the back", "why": "the rocker stands 6 mm proud of the back", "parts": ["switch_power", "shell_back"]},
           {"what": "Zip-tie saddles for the eight leads", "why": "the leads lie in their lanes but nothing holds them there", "parts": ["shell_back"]},
           {"what": "An opening for one USB 3 port in the right grip", "why": "no USB access without opening the shell", "parts": ["shell_back"]}]
SPEC = {"size": [2 * HL, 2 * HW, H + 6.0]}
result = Compound(children=list(parts.values()))
