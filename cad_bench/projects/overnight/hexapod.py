# DESIGN SPEC: HEXAPOD - a small 18-DOF hexapod walker for a hobbyist: six 3-joint legs (coxa yaw, femur and tibia
# pitch) on 18 MG90S micro servos, a printed PETG body of two plates, a 2S 850 mAh LiPo, a 10 A UBEC at 6 V for the
# servo bus, two PCA9685 16-channel servo boards and an ESP32 DevKit running the gait. Built with a 3D printer
# (owner unavailable overnight: the common hobby choice, ASSUMED).
# Requirements first (REQUIRE, CHOICES): body >= 40 mm off the floor standing, a step of >= 50 mm (coxa +-25 deg),
# every joint's stall torque >= 1.5 x its worst load on a tripod (STANCE x 1.5 against MG90S 0.216 N m at 6 V),
# <= 900 g, >= 10 min of walking on the pack, the UBEC above the servos' peak.
# World: x forward, y left, z up; floor z = 0; body centre on the z axis. Legs at 45 / 90 / 135 deg each side, the
# right side the mirror of the left.
# Structure (every joint held on BOTH sides, as the MG90S robot-bracket kits do it):
#   each servo sits in a holder (pcad.sg90_holder: a box under its tabs, 2 x M2 self-tappers) and the next link is a
#   U bracket (pcad.sg90_u_bracket) whose one arm is screwed to the horn and whose other arm turns on an M3 pivot
#   screw in the holder's bottom, on the output axis: the servo's bearing never carries the leg alone.
#   coxa  : the six coxa holders are moulded into the lower body plate (servo upright, horn up); the coxa link is the
#           coxa U bracket (34 wide) with the femur servo's holder on its outer face (one print).
#   femur : the femur U bracket with the tibia servo's holder on its outer face (one print).
#   tibia : the tibia U bracket running into a tapered blade, bowed outward, ending in a TPU foot cap.
#   body  : lower plate (the coxa holders, the two PCA9685 boards between the plates) and an upper plate on four M3
#           standoffs (battery under a strap, the inline XT30, the UBEC, the ESP32 on female headers on a perfboard carrier, its 5 wires under the carrier).
#   wiring: each lead leaves its servo through a slot in its holder's side; the femur and tibia leads run along their
#           links and cross each joint on its axis (where the joint does not move them), over the coxa horn arm and
#           into the body under the upper plate, down onto their PCA9685 channels.
#   not modelled: the gait firmware, the servo plugs' housings, the boards' 6-pin chain cable.

import math
from build123d import *
from pcad import *
from boards import board, elec

C1 = 0.0                                     # deg: the front-left leg's coxa (MOTION inputs; every other leg stands)
F1 = 0.0                                     # deg: its femur, + lifts the foot
T1 = 90.0                                    # deg: its tibia from the femur line, 90 = straight down

SV = SG90                                    # MG90S shares the SG90 case and tabs
MG90S_STALL = 0.216                          # N m at 6 V (2.2 kgf cm, TowerPro datasheet; ASSUMED for your batch)
REACH_U = 17.5                               # U bracket reach: beyond the holder's 15.5 mm swept radius
LINK = REACH_U + SG90_ARM_T - SG90_HOLDER_FACE   # 43.8: axis to axis through a U bracket and the next holder
W_COXA, W_FEMUR, W_TIBIA = 34.0, 16.8, 14.0  # bracket widths: the femur flush with the 16.8 holder face it carries; the
# tibia 1.4 mm a side narrower than the femur holder over it (a deliberate step: one outline read as a doubled plate)
LT = 70.0                                    # tibia: axis to the blade's tip
FOOT_R = 5.5
FOOT_X = LT + 2.0                            # foot cap centre along the tibia
ZC = FOOT_X + FOOT_R - SG90_MID_Z            # 90.9: coxa output height standing (femur level, tibia down)
LOW_Z0 = ZC + SG90_HOLDER_Z0                 # lower plate = the coxa holders' bottom plate
LOW_Z1 = LOW_Z0 + 2.5
UP_Z0 = ZC + 12.0                            # upper plate underside: above the leads crossing the coxa horn arms
UP_Z1 = UP_Z0 + 3.0
LEGS = [("L1", 55.0, 42.0, 45.0, 1), ("L2", 0.0, 57.0, 90.0, 1), ("L3", -55.0, 42.0, 135.0, 1),
        ("R1", 55.0, -42.0, -45.0, -1), ("R2", 0.0, -57.0, -90.0, -1), ("R3", -55.0, -42.0, -135.0, -1)]
POSE = {n: (0.0, 0.0, 90.0) for n, *_ in LEGS}
POSE["L1"] = (C1, F1, T1)

SG_BODY = sg90(horn=False)
HORN = sg90_horn()                           # (bored for the shaft)


def tab_screws():
    """the two M2 self-tappers through a servo's tabs, in its frame (heads on the tabs, shanks toward -Z)"""
    s = None
    for hx in SV["tab_holes_x"]:
        sc = Pos(hx, 0, SV["tab_z"][1]) * socket_head_screw("M2", 5, thread="pilot")
        s = sc if s is None else s + sc
    return s


PIVOT = Pos(0, 0, SG90_IDLER_Z1 - SG90_ARM_T) * Rot(180, 0, 0) * socket_head_screw("M3", 5, thread="pilot")
TABS = tab_screws()


def blade():
    """the tibia below its U bracket's bight: a loft from the bight's face to a small round tip, bowed outward (-Y)"""
    secs = [(REACH_U + SG90_ARM_T, 0.0, W_TIBIA, SG90_HORN_Z + SG90_ARM_T - (SG90_IDLER_Z1 - SG90_ARM_T)),
            (42.0, -4.0, 13.0, 20.0), (LT, 0.0, 9.0, 9.0)]
    faces = [Plane(origin=(x, y, SG90_MID_Z), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * RectangleRounded(w, h, min(w, h) / 2 - 0.6)
             for x, y, w, h in secs]
    return loft(faces, ruled=False)


# ---- the links, each in its own servo frame (cached, placed per leg) ---------------------------------------------------
def coxa_link(s):
    rel = Pos(LINK, s * -SG90_MID_Z, SG90_MID_Z) * Rot(-90 * s, 0, 0)         # the femur servo in the coxa frame
    return edge_break(sg90_u_bracket(REACH_U, W_COXA) + rel * sg90_holder(lead_side=-s), 0.6), rel


FEMUR_LINK = edge_break(sg90_u_bracket(REACH_U, W_FEMUR) + Pos(LINK, 0, 0) * sg90_holder(lead_side=-1), 0.6)
FEMUR_LINK_R = edge_break(sg90_u_bracket(REACH_U, W_FEMUR) + Pos(LINK, 0, 0) * sg90_holder(lead_side=1), 0.6)
TIBIA_LINK = edge_break(sg90_u_bracket(REACH_U, W_TIBIA) + blade(), 0.6)
TIBIA_LINK_R = TIBIA_LINK.mirror(Plane.XZ)                                       # the bow outward on the right too
FOOT = Pos(FOOT_X, 0, SG90_MID_Z) * Sphere(FOOT_R) - TIBIA_LINK                  # TPU cap over the blade's tip
FOOT_R_ = FOOT.mirror(Plane.XZ)
COXA = {1: coxa_link(1), -1: coxa_link(-1)}


def leg_frames(name, mx, my, yaw, s):
    c, f, t = POSE[name]
    L = Pos(mx, my, ZC) * Rot(0, 0, yaw)                                 # the coxa servo (body-fixed)
    Lc = L * Rot(0, 0, c)                                                # the coxa link
    Fs = Lc * COXA[s][1]                                                 # the femur servo (on the coxa link)
    Fb = Fs * Rot(0, 0, -s * f)                                          # the femur link
    Ts = Fb * Pos(LINK, 0, 0)                                            # the tibia servo (on the femur link)
    Tb = Ts * Rot(0, 0, s * t)                                           # the tibia link
    return L, Lc, Fs, Fb, Ts, Tb


def leg_parts(name, mx, my, yaw, s):
    L, Lc, Fs, Fb, Ts, Tb = leg_frames(name, mx, my, yaw, s)
    return {f"coxa_servo_{name}": L * SG_BODY, f"screw_coxa_{name}": L * TABS, f"pivot_coxa_{name}": L * PIVOT,
            f"coxa_horn_{name}": Lc * HORN, f"coxa_{name}": Lc * COXA[s][0],
            f"femur_servo_{name}": Fs * SG_BODY, f"screw_femur_{name}": Fs * TABS, f"pivot_femur_{name}": Fs * PIVOT,
            f"femur_horn_{name}": Fb * HORN, f"femur_{name}": Fb * (FEMUR_LINK if s > 0 else FEMUR_LINK_R),
            f"tibia_servo_{name}": Ts * SG_BODY, f"screw_tibia_{name}": Ts * TABS, f"pivot_tibia_{name}": Ts * PIVOT,
            f"tibia_horn_{name}": Tb * HORN, f"tibia_{name}": Tb * (TIBIA_LINK if s > 0 else TIBIA_LINK_R),
            f"sole_{name}": Tb * (FOOT if s > 0 else FOOT_R_)}


parts, FRAMES = {}, {}
for name, mx, my, yaw, s in LEGS:
    FRAMES[name] = leg_frames(name, mx, my, yaw, s)
    parts.update(leg_parts(name, mx, my, yaw, s))


def wpt(loc, x, y, z):
    v = (loc * Pos(x, y, z)).position
    return (round(v.X, 3), round(v.Y, 3), round(v.Z, 3))


# ---- body -------------------------------------------------------------------------------------------------------------
def hull(off):
    pts = [(mx + off * math.cos(math.radians(a)), my + off * math.sin(math.radians(a))) for _, mx, my, a, _ in LEGS]
    return sorted(pts, key=lambda q: math.atan2(q[1], q[0]))


GROUP = {"L1": ("a", 0), "L2": ("a", 4), "R1": ("a", 13), "R3": ("b", 0), "R2": ("b", 4), "L3": ("b", 13)}
# each coxa holder's lead slot on the side facing its servo board (A at x > 0, B at x < 0)
SLOT = {n: (1 if (1 if GROUP[n][0] == "a" else -1) * -math.sin(math.radians(yaw)) >= 0 else -1) for n, _, _, yaw, _ in LEGS}
low = Pos(0, 0, LOW_Z0) * rounded_profile(hull(11.0), 10.0, LOW_Z1 - LOW_Z0)
for name, *_ in LEGS:
    low = low + FRAMES[name][0] * sg90_holder(lead_side=SLOT[name])      # the coxa holders, moulded in
for name, *_ in LEGS:                                                    # (the plate filled their pivot pilots)
    low = low - FRAMES[name][0] * Pos(0, 0, SG90_IDLER_Z1 - 1) * Cylinder(1.25, 7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
POSTS = [(33.0, 37.0), (33.0, -37.0), (-42.0, 10.0), (-42.0, -10.0)]   # (+33 +37: nylon, by the antenna)
for x, y in POSTS:
    low = low - Pos(x, y, LOW_Z0 - 1) * Cylinder(1.7, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
# PCA9685 boards between the plates, lying along y, their servo header rows toward the middle (x = +-8) and their V+
# terminals at the outer ends (x = +-29.6)
PCA_Z = LOW_Z1 + 5.0
PCA_A = Pos(4.0, 31.1, PCA_Z) * Rot(0, 0, -90)
PCA_B = Pos(-4.0, -31.1, PCA_Z) * Rot(0, 0, 90)
parts["pca_a"] = PCA_A * board("pca9685")
parts["pca_b"] = PCA_B * board("pca9685")
PCA_HOLES = [(4.43, 3.18), (60.31, 3.18), (4.43, 22.23), (60.31, 22.23)]
for tag, at in (("a", PCA_A), ("b", PCA_B)):
    for k, (hx, hy) in enumerate(PCA_HOLES):
        parts[f"pca_standoff_{tag}{k}"] = at * Pos(hx, hy, -5.0) * Cylinder(2.0, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
        low = low - at * Pos(hx, hy, -5.0 - 4.0) * Cylinder(1.1, 4.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
CH_X = lambda ch: 7.2 + 3.15 * ch                                     # a channel's plug column on the board (ASSUMED pitch)
parts["lower_plate"] = edge_break(low, 0.8)

up = Pos(0, 0, UP_Z0) * rounded_profile(hull(-6.0), 10.0, UP_Z1 - UP_Z0)
for x, y in POSTS:
    up = up - Pos(x, y, UP_Z0 - 1) * Cylinder(1.7, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    parts[f"post_{x:+.0f}{y:+.0f}"] = Pos(x, y, LOW_Z1) * (Cylinder(2.5, UP_Z0 - LOW_Z1, align=(Align.CENTER, Align.CENTER, Align.MIN))
                                                           - Cylinder(1.25, 3 * (UP_Z0 - LOW_Z1)))   # M3 tapped through
    parts[f"screw_post_lo_{x:+.0f}{y:+.0f}"] = Pos(x, y, LOW_Z0) * Rot(180, 0, 0) * socket_head_screw("M3", 6, thread="pilot")
    parts[f"screw_post_hi_{x:+.0f}{y:+.0f}"] = Pos(x, y, UP_Z1) * socket_head_screw("M3", 6, thread="pilot")

# top plate: battery under a strap (right half), the inline XT30 beside it, the UBEC (left half), the ESP32 (front)
BAT_AT = Pos(-36.0, -38.0, UP_Z1)
parts["battery"] = BAT_AT * board("lipo_2s_850")                       # x -36..20, y -38..-8; lead out of its rear end
SW, ST, SX = 14.0, 1.2, -8.0
strap = Pos(SX, -23.0, UP_Z1 + 15.0) * Box(SW, 30.0 + 2 * ST, ST, align=(Align.CENTER, Align.CENTER, Align.MIN))
for y in (-38.0 - ST / 2, -8.0 + ST / 2):
    strap += Pos(SX, y, UP_Z0 - ST) * Box(SW, ST, 15.0 + 3.0 + 2 * ST, align=(Align.CENTER, Align.CENTER, Align.MIN))
    up = up - Pos(SX, y, UP_Z0 - 1) * Box(SW + 1, ST + 1, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
strap += Pos(SX, -23.0, UP_Z0 - ST) * Box(SW, 30.0 + 2 * ST, ST, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["battery_strap"] = strap
XT_L, XT_W, XT_H = 32.0, 10.0, 5.0
XT_C = (-20.0, -1.0, UP_Z1 + XT_H / 2 + 0.2)                           # x -36..-4
parts["xt30"] = Pos(*XT_C) * xt_pair(XT_L, XT_W, XT_H)
BEC = (45.0, 24.0, 12.0)
BEC_C = (-7.5, 22.0, UP_Z1 + BEC[2] / 2)                               # x -30..15, y 10..34: input at the front end
parts["ubec"] = Pos(*BEC_C) * Box(*BEC)
# the ESP32 plugged into two female header strips on a perfboard carrier, the carrier screwed down onto 4 bosses
# moulded into the plate (outside the ESP32, so a driver reaches them): its wires are soldered under the carrier and
# leave through holes in the plate (nothing runs over the board)
CAR_Z = UP_Z1 + 5.0                                                   # the carrier's underside (5 mm bosses)
ESP_Z = CAR_Z + 1.6 + 9.5                                             # on the header strips' tops
ESP_AT = Pos(50.3, -25.75, ESP_Z) * Rot(0, 0, 90)                      # x 22..50.3, USB end toward -y
parts["esp32"] = ESP_AT * board("esp32_devkit")
CAR = (21.0, 51.3, -31.0, 31.0)                                       # the carrier: x0, x1, y0, y1
parts["esp32_carrier"] = edge_break(Pos((CAR[0] + CAR[1]) / 2, (CAR[2] + CAR[3]) / 2, CAR_Z) * Box(CAR[1] - CAR[0], CAR[3] - CAR[2], 1.6,
                                    align=(Align.CENTER, Align.CENTER, Align.MIN)), 0.3)
for row, ly in (("1", 1.5), ("2", 26.8)):                               # one 15-pin strip per pin row
    strip = Pos(7.27 + 2.54 * 7, ly, -9.5) * Box(15 * 2.54, 2.54, 9.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    strip -= Pos(25.5, ly, -8.6) * Box(40.0, 2.1, 9.0, align=(Align.CENTER, Align.CENTER, Align.MIN))   # (the pins' sockets, a floor under them)
    parts[f"esp32_header_{row}"] = ESP_AT * strip
CAR_POSTS = [(CAR[0] + 2.5, CAR[2] + 2.5), (CAR[1] - 2.5, CAR[2] + 2.5), (CAR[0] + 2.5, CAR[3] - 2.5), (CAR[1] - 2.5, CAR[3] - 2.5)]
for k, (x, y) in enumerate(CAR_POSTS):
    parts["esp32_carrier"] -= Pos(x, y, CAR_Z - 1) * Cylinder(1.1, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    parts[f"carrier_screw_{k}"] = Pos(x, y, CAR_Z + 1.6) * socket_head_screw("M2", 6, thread="pilot")
ESP_PIN = lambda row, k: wpt(ESP_AT, 7.27 + 2.54 * k, 1.5 if row == 1 else 26.8, 0.0)[:2]   # (k from the USB end)

# ---- wiring -------------------------------------------------------------------------------------------------------------
OD_LEAD = 2.0
EXIT = lambda side: [(SV["body_x"][0] - 0.3, side * 1.4, SV["body_z"][0] + 3.0), (-19.5, side * 1.4, SV["body_z"][0] + 3.0)]
# (out of the case end, toward the holder's lead slot)
WIRE_ROUTES = {}
for name, mx, my, yaw, s in LEGS:
    L, Lc, Fs, Fb, Ts, Tb = FRAMES[name]
    tag, ch0 = GROUP[name]
    at = PCA_A if tag == "a" else PCA_B
    sc = SLOT[name]
    lead = {   # each lead to where it enters the body; then down onto its channel's plug
        # coxa: out of its holder's slot, up past the holder's end wall
        "coxa": [wpt(L, *p) for p in EXIT(sc)] + [wpt(L, -19.5, sc * 10.5, -22.7), wpt(L, -27.0, sc * 11.0, -10.0),
                 wpt(L, -32.0, sc * 8.0, 2.0)],   # (above the plug risers)
        # femur: out of its holder's top slot, along the holder's top to the coxa bight, up the bight's face, over its
        # edge and along the coxa horn arm to the coxa axis (each run on a surface, as it is tied down)
        "femur": [wpt(Fs, *p) for p in EXIT(-s)] + [wpt(Fs, -19.5, -s * 11.0, -23.7), wpt(Lc, 21.4, -s * 10.0, -3.6),
                  wpt(Lc, 21.2, -s * 9.5, 4.0), wpt(Lc, 20.6, -s * 9.0, 7.0), wpt(Lc, 16.5, -s * 6.5, 6.75), wpt(Lc, 10.0, -s * 3.5, 6.75),
                  wpt(Lc, 0.0, -s * 1.2, 6.75), wpt(L, -14.0, -s * 1.2, 6.75), wpt(L, -32.0, -s * 1.2, 6.8)],
        # tibia: out of its holder's top slot, along the holder's top to the femur horn arm, along its outer face to the
        # femur axis; out along the axis, back along the coxa link past the arm's sweep, up the coxa bight's edge, over
        # it and along the coxa horn arm to the coxa axis beside the femur lead
        "tibia": [wpt(Ts, *p) for p in EXIT(-s)] + [wpt(Ts, -19.5, -s * 11.0, -23.7), wpt(Fb, 24.3, -s * 9.6, -20.0),
                  wpt(Fb, 24.0, -s * 9.6, 1.0), wpt(Fb, 23.0, -s * 9.4, 7.0), wpt(Fb, 16.5, -s * 6.0, 6.75), wpt(Fb, 9.0, -s * 2.5, 6.75),
                  wpt(Fb, 0.0, 0.0, 6.8), wpt(Lc, 36.0, s * 20.2, -13.4), wpt(Lc, 23.0, s * 19.6, -13.4),
                  wpt(Lc, 19.0, s * 18.2, -9.0), wpt(Lc, 19.0, s * 18.2, 4.0), wpt(Lc, 18.6, s * 17.8, 7.0),
                  wpt(Lc, 15.0, s * 12.0, 6.75),
                  wpt(Lc, 10.0, s * 3.5, 6.75), wpt(Lc, 0.0, s * 1.2, 6.75), wpt(L, -14.0, s * 1.2, 6.75),
                  wpt(L, -32.0, s * 1.2, 9.8)]}
    # channels in the order the leads arrive along the header row (no two leads crossing over the board)
    order = sorted(lead, key=lambda k: lead[k][-1][1], reverse=(tag == "a"))
    # the front and rear legs come in from outboard of their header row, the middle legs down the strip between the
    # boards (local y -2 / 16 off the row): no lead crosses another channel's plug
    pre_y = -2.0 if name in ("L2", "R2") else 16.0
    for i, k in enumerate(order):
        ch = ch0 + i
        top = 12.0 + {"coxa": 0.0, "femur": 2.5, "tibia": 5.0}[k]
        WIRE_ROUTES[f"cable_{k}_{name}"] = lead[k] + [wpt(at, CH_X(ch), pre_y, top + 3.0), wpt(at, CH_X(ch), 4.0, top),
                                                      wpt(at, CH_X(ch), 4.0, 10.0)]
TERM_A = wpt(PCA_A, 31.1, 25.6, 6.0)                                   # board A's V+ terminal (x 29.6, y 0)
TERM_IN = wpt(PCA_A, 31.1, 32.0, 6.0)
HOLE = (24.0, 6.0)                                                     # the UBEC's output lead down through the upper plate
parts["upper_plate"] = edge_break(up - Pos(*HOLE, UP_Z0 - 1) * Cylinder(2.5, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN)), 0.8)
CUP_Z = XT_C[2] - 0.05 * XT_H
XT_F, XT_R = XT_C[0] + XT_L / 2, XT_C[0] - XT_L / 2
BAT_LEAD = (-36.3, -23.0, UP_Z1 + 7.5)
BEC_IN, BEC_OUT = (15.4, 30.0, BEC_C[2]), (15.4, 14.0, BEC_C[2])
POWER_ROUTES = {}
_bat = bundle_routes([BAT_LEAD, (BAT_LEAD[0] - 5.0, BAT_LEAD[1], BAT_LEAD[2]), (-45.5, BAT_LEAD[1] + 6.0, UP_Z1 + 6.5),
                      (-45.5, XT_C[1] - 4.0, UP_Z1 + 6.5), (XT_R - 4.5, XT_C[1], CUP_Z + 1.0),
                      (XT_R + 2.05, XT_C[1], CUP_Z)], 2, 5.0)   # (the run lifted over the rear post's screw head)
# (the pair abreast from the pack's lead to the XT30's rear cups, round a corner wide enough for the inner lane)
_bat.sort(key=lambda r: -r[0][1])
POWER_ROUTES["cable_bat_xt30_pos"], POWER_ROUTES["cable_bat_xt30_neg"] = _bat
_cup = {"pos": POWER_ROUTES["cable_bat_xt30_pos"][-1][1]}               # (the XT30 is straight through: the same lanes)
_cup["neg"] = 2 * XT_C[1] - _cup["pos"]
for t, cy in _cup.items():   # out of the front cups, up between the UBEC and the ESP32, into the UBEC's input end
    inner = cy > XT_C[1]                                               # (the left lane is inside both left turns)
    lx, by = (17.0, 28.5) if inner else (20.0, 31.5)
    POWER_ROUTES[f"cable_xt30_bec_{t}"] = [(XT_F - 2.05, cy, CUP_Z), (XT_F + 4.0, cy, CUP_Z), (lx, cy + 6.0, UP_Z1 + 6.0),
                                           (lx, by, UP_Z1 + 6.0), (BEC_IN[0], by, BEC_IN[2])]
POWER_ROUTES["cable_bec_pca"] = [BEC_OUT, (BEC_OUT[0] + 4.0, BEC_OUT[1], BEC_OUT[2]), (HOLE[0], HOLE[1], UP_Z1 + 4.0),
                                 (HOLE[0], HOLE[1], UP_Z0 - 4.0), (TERM_IN[0], TERM_IN[1], TERM_IN[2] + 4.0), TERM_IN, TERM_A]
# the ESP32's 5 wires (DevKit V1 30-pin, pins counted from the USB end: row 1 VIN 0; row 2 3V3 0, GND 1, D15 = SCL 2,
# D4 = SDA 4: any GPIO can carry I2C; D12 and D2 are boot straps and stay free) to the chain-out header at the PCA9685
# A's far end (GND, OE, SCL, SDA, VCC, V+ at 2.54; the near end's header is under the L2 leads and takes the chain to
# B). Logic 3V3 to VCC, VIN from V+ (the UBEC's 6 V rail). Each wire drops from its pin's tail through the plate under
# the carrier (VIN first runs under the carrier to beside row 2), then at its own height (1.5 mm apart, above the R1
# leads) across and along to its header pin: only two wires at different heights ever cross.
ESP_WIRES = {"gnd": ((2, 1), 12.0, 95.5),     # (GND runs at x 14.5, clear of the servo plugs, to past the board's end) "scl": ((2, 2), 17.1, 97.0), "sda": ((2, 4), 19.6, 98.5),
             "3v3": ((2, 0), 22.2, 100.0), "vin": ((1, 0), 24.7, 101.5)}
HDR_Y, HDR_TOP = 31.1 - 62.23 + 1.3, PCA_Z + 1.57 + 8.5               # the far-end header's pins, their tops
Z_UNDER = UP_Z1 + 1.5
VIN_DROP = (25.5, -20.5)
up_cut = None
for w, ((row, k), hx, zk) in ESP_WIRES.items():
    px, py = ESP_PIN(row, k)
    head = [(px, py, CAR_Z), (px, py, Z_UNDER)]
    if w == "vin":                                                     # (under the carrier, beside row 2's pins)
        head += [(px, VIN_DROP[1], Z_UNDER), (VIN_DROP[0], VIN_DROP[1], Z_UNDER)]
        px, py = VIN_DROP
    lane = max(hx, 14.5)
    POWER_ROUTES[f"cable_esp_{w}"] = head + [(px, py, zk), (lane, py, zk), (lane, HDR_Y + 2.5, zk), (hx, HDR_Y + 2.0, zk - 2.0),
                                             (hx, HDR_Y, HDR_TOP + 3.0), (hx, HDR_Y, HDR_TOP)]
    hole = Pos(px, py, UP_Z0 - 1) * Cylinder(1.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    up_cut = hole if up_cut is None else up_cut + hole
bosses = None
for x, y in CAR_POSTS:                                                # (the carrier's bosses, moulded in, M2 pilots)
    b = Pos(x, y, UP_Z1 - 0.5) * Cylinder(2.5, 5.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    bosses = b if bosses is None else bosses + b
    up_cut += Pos(x, y, CAR_Z - 4.5) * Cylinder(0.8, 5.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["upper_plate"] = parts["upper_plate"] + bosses - up_cut
for n, r in {**WIRE_ROUTES, **POWER_ROUTES}.items():
    parts[n] = cable(r, od=OD_LEAD if n in WIRE_ROUTES else (1.2 if n.startswith("cable_esp") else 1.6), smooth=True)
PASS_THROUGH = [["cable_bec_pca", "upper_plate", "the UBEC's output lead down through its hole"],
                *[[f"cable_esp_{w}", "upper_plate", "the ESP32's wires down through their holes under its carrier"] for w in ESP_WIRES]]

# ---- declarations ---------------------------------------------------------------------------------------------------------
JOINTS = []
for name, mx, my, yaw, s in LEGS:
    L, Lc, Fs, Fb, Ts, Tb = FRAMES[name]
    tib = [f"tibia_horn_{name}", f"sole_{name}"]
    fem = [f"femur_horn_{name}", f"tibia_servo_{name}", f"screw_tibia_{name}", f"pivot_tibia_{name}", f"tibia_{name}"] + tib
    cox = [f"coxa_horn_{name}", f"femur_servo_{name}", f"screw_femur_{name}", f"pivot_femur_{name}", f"femur_{name}"] + fem
    ax = lambda loc: [list(wpt(loc, 0, 0, 0)), [round(v, 6) for v in (lambda q: (q.X, q.Y, q.Z))((loc * Pos(0, 0, 1)).position - (loc * Pos(0, 0, 0)).position)]]
    JOINTS += [{"name": f"{name}_coxa", "part": f"coxa_{name}", "carry": cox, "axis": ax(L), "range": [-25, 25]},
               {"name": f"{name}_femur", "part": f"femur_{name}", "carry": fem, "axis": ax(Fs), "range": [-45, 45]},
               {"name": f"{name}_tibia", "part": f"tibia_{name}", "carry": tib, "axis": ax(Ts), "range": [-30, 30]}]
MOTION = [{"param": "C1", "range": [-25, 25], "steps": 3, "unit": "deg"},
          {"param": "F1", "range": [-30, 45], "steps": 3, "unit": "deg"},
          {"param": "T1", "range": [60, 120], "steps": 3, "unit": "deg"}]
FLEX = [n for n in parts if n.startswith("cable_")]
SOLES = {n: f"sole_{n}" for n, *_ in LEGS}
STANCE = {"cases": {"six": list(SOLES.values()), "tripod_a": [SOLES["L1"], SOLES["R2"], SOLES["L3"]],
                    "tripod_b": [SOLES["R1"], SOLES["L2"], SOLES["R3"]]}, "factor": 1.5}
TORQUE_LIMIT = {j["name"]: MG90S_STALL for j in JOINTS}
JOINS = []
for name, *_ in LEGS:
    for k in ("coxa", "femur", "tibia"):
        JOINS += [[f"{k}_horn_{name}", f"{k}_servo_{name}", "spline (horn on the output shaft, horn screw)"],
                  [f"{k}_horn_{name}", f"{k}_{name}", "screwed (2 x M2 self-tappers through the U bracket's horn arm)"],
                  [f"cable_{k}_{name}", f"{k}_servo_{name}", "weld (the servo's own lead)"]]
    JOINS += [[f"sole_{name}", f"tibia_{name}", "glue (TPU cap over the blade's tip)"]]
for name, *_ in LEGS:                                                   # the leads end on their channels' pins
    tag = GROUP[name][0]
    JOINS += [[f"cable_{k}_{name}", f"pca_{tag}", "press fit (servo plug on its header)"] for k in ("coxa", "femur", "tibia")]
JOINS += [["ubec", "upper_plate", "tape (double-sided foam)"],
          *[j for t in ("pos", "neg") for j in ([f"cable_bat_xt30_{t}", "battery", "weld (the pack's lead)"],
                                                [f"cable_bat_xt30_{t}", "xt30", "weld (soldered into its cup)"],
                                                [f"cable_xt30_bec_{t}", "xt30", "weld (soldered into its cup)"],
                                                [f"cable_xt30_bec_{t}", "ubec", "weld (the UBEC's input lead)"])],
          ["xt30", "upper_plate", "tape (double-sided foam)"],
          ["esp32", "esp32_header_1", "press fit (its pins in the female header)"], ["esp32", "esp32_header_2", "press fit (its pins in the female header)"],
          *[[f"esp32_header_{r}", "esp32_carrier", "weld (soldered)"] for r in "12"],
          *[[f"carrier_screw_{k}", "esp32_carrier", "screwed (M2 x 6 into the plate's boss)"] for k in range(4)],
          ["esp32_carrier", "upper_plate", "screwed (4 x M2 into its bosses)"],
          *[j for w in ESP_WIRES for j in ([f"cable_esp_{w}", "esp32_carrier", "weld (soldered to the header's tail)"],
                                           [f"cable_esp_{w}", "pca_a", "press fit (Dupont on the control header)"])],
          ["cable_bec_pca", "ubec", "weld (the UBEC's output lead)"], ["cable_bec_pca", "pca_a", "screwed (V+ terminal)"],
          *[[f"pca_standoff_{t}{k}", f"pca_{t}", "screwed (M2.5 nylon screw)"] for t in "ab" for k in range(4)],
          *[[f"pca_standoff_{t}{k}", "lower_plate", "screwed (M2.5 nylon screw from below)"] for t in "ab" for k in range(4)]]
ROOT = "lower_plate"
# the coxa servos are screwed into the lower plate's holders before the upper plate and the battery go on
ASSEMBLY = ["lower_plate", *[f"coxa_servo_{n}" for n, *_ in LEGS], *[f"screw_coxa_{n}" for n, *_ in LEGS],
            *[n for n in parts if n.startswith("cable_")], "upper_plate", "battery"]   # (leads dressed after)
FEATURE_PURPOSE = {f"{k}_{n}": [{"d": 5.2, "for": "driver access to the servo's horn screw (through the U bracket's horn arm)"}]
                   for n, *_ in LEGS for k in ("coxa", "femur", "tibia")}
PLACEHOLDER = {"ubec": "10 A UBEC drawn as its 45 x 24 x 12 envelope (Hobbywing class, ASSUMED)"}
MATERIALS = {"lower_plate": "PETG", "upper_plate": "PETG", "battery_strap": "nylon hook-and-loop", "esp32_carrier": "FR4 perfboard",
             **{n: "PETG" for n in parts if n.startswith(("coxa_L", "coxa_R", "femur_L", "femur_R", "tibia_L", "tibia_R"))},
             **{n: "TPU 95A" for n in parts if n.startswith("sole_")},
             **{n: "aluminium 6061" for n in parts if n.startswith("post_")},
             **{n: "nylon PA66" for n in parts if n.startswith("pca_standoff_")},
             **{n: "steel" for n in parts if n.startswith(("screw_", "pivot_"))},
             **{n: "nylon PA66 (in the ESP32 antenna keep-out)" for n in ("post_+33+37", "screw_post_lo_+33+37", "screw_post_hi_+33+37")},
             **{n: "MG90S servo (bought)" for n in parts if "_servo_" in n},
             **{n: "nylon (servo horn)" for n in parts if "_horn_" in n}}
PURCHASED = [n for n in parts if n.startswith(("screw_", "pivot_", "post_", "pca_standoff_", "cable_")) or "_servo_" in n
             or "_horn_" in n] + ["battery_strap", "xt30", "ubec"]
MASSES = {**{n: 13.4 for n in parts if "_servo_" in n}, **{n: 0.8 for n in parts if "_horn_" in n}, "ubec": 22.0,
          **{n: 0.012 * cable_length(r) for n, r in {**WIRE_ROUTES, **POWER_ROUTES}.items()}}
COLORS = {"lower_plate": "#37474f", "upper_plate": "#37474f",
          **{n: "#f57c00" for n in parts if n.startswith(("coxa_L", "coxa_R", "femur_L", "femur_R", "tibia_L", "tibia_R"))},
          **{n: "#212121" for n in parts if n.startswith("sole_")}, **{n: "#1565c0" for n in parts if "_servo_" in n},
          **{n: "#eeeeee" for n in parts if "_horn_" in n}, **{n: "#6d4c41" for n in parts if n.startswith("cable_")},
          "battery_strap": "#263238", "xt30": "#fbc02d", "esp32_carrier": "#2e6b3f",
          **{n: "#151515" for n in parts if n.startswith("esp32_header")},
          **{f"cable_esp_{w}": c for w, c in {"gnd": "#202020", "vin": "#c62828", "3v3": "#ef6c00", "sda": "#1e88e5", "scl": "#fdd835"}.items()}}

# ---- what it does ----------------------------------------------------------------------------------------------------------
_low_z = min(p.bounding_box().min.Z for n, p in parts.items() if not n.startswith(("femur", "tibia", "sole", "cable", "screw_femur", "screw_tibia", "pivot_femur", "pivot_tibia")))
REACH = 2 * LINK                                                      # coxa axis to the foot, standing
STEP = 2 * REACH * math.sin(math.radians(25.0))                       # foot travel over the coxa's +-25 deg
SERVO_AVG_A, SERVO_PEAK_A = 0.15, 0.7                                 # walking average, stall (ASSUMED, MG90S at 6 V)
BUS_W = 18 * SERVO_AVG_A * 6.0 + 0.6                                  # servos + ESP32
RUN_MIN = 0.8 * 0.85 * 7.4 * 0.85 / BUS_W * 60.0                      # 80 % of 850 mAh at 7.4 V through the 85 % UBEC
LEAD_MAX = max(cable_length(r) for r in WIRE_ROUTES.values())
OUTPUTS = {"body_clearance_mm": round(_low_z, 1), "step_mm": round(STEP, 1), "reach_mm": REACH,
           "runtime_min": round(RUN_MIN, 1), "bus_peak_A": round(18 * SERVO_PEAK_A + 0.25, 1), "longest_lead_mm": round(LEAD_MAX)}
REQUIRE = [{"output": "body_clearance_mm", "min": 40, "when": {"C1": 0}, "why": "the body clears a door sill and the grass"},
           {"output": "step_mm", "min": 50, "why": "a usable stride"},
           {"output": "runtime_min", "min": 10, "why": "a play session on one pack"},
           {"output": "bus_peak_A", "max": 20, "why": "the UBEC's 20 A burst covers every servo at stall at once"},
           {"output": "longest_lead_mm", "max": 250, "why": "the MG90S's own 250 mm lead reaches its channel: no extensions"},
           {"output": "mass_g", "max": 900, "why": "light enough for 18 micro servos on a tripod"}]
CHOICES = {"leg servos": {"needs": "18 joints at <= $4 each; tripod load x 1.5 <= stall (~0.15 N m at the femur, 44 mm lever); "
                                   "gears that survive a fall",
                          "pick": "MG90S metal-gear micro servo (0.216 N m at 6 V), held both sides in holder + U bracket",
                          "over": "SG90: same case but plastic gears and 0.176 N m (strips on a tripod); bus servos "
                                  "(STS3032 class): position feedback but ~$12 each, 3x the leg budget"},
           "battery and regulator": {"needs": "6 V for the servos at up to 13 A (all stalled), >= 10 min walking (~17 W)",
                                     "pick": "2S 850 mAh LiPo (52 g) through a 10 A / 20 A burst 6 V UBEC",
                                     "over": "4 x AA NiMH: no regulator, but sags under 18 servos; 2S straight to the "
                                             "servos: over the MG90S's 6 V rating"},
           "controller": {"needs": "18 PWM channels at 50 Hz, a gait loop, Wi-Fi / BLE remote",
                          "pick": "ESP32 DevKit + 2 x PCA9685 (I2C, 32 channels)",
                          "over": "Arduino Mega: 18 Servo-library pins but no radio and jittery under load"}}
ELECTRICAL = {
    "components": {
        "battery": elec("lipo_2s_850", part="battery"),
        "xt30": {"kind": "connector", "type": "XT30", "part": "xt30"},
        "ubec": {"kind": "regulator", "part": "ubec", "v_in": [6.0, 26.0], "v_out": 6.0, "max_A": 20.0, "eff": 0.85},
        "esp32": elec("esp32_devkit", part="esp32"),
        "pca_a": elec("pca9685", part="pca_a"), "pca_b": elec("pca9685", part="pca_b"),
        **{f"servo_{k}_{n}": {"kind": "load", "part": f"{k}_servo_{n}", "v_in": [4.8, 6.0], "A": SERVO_AVG_A,
                               "max_A": SERVO_PEAK_A, "actuator": True} for n, *_ in LEGS for k in ("coxa", "femur", "tibia")},
    },
    "wires": [
        {"from": "battery", "to": "xt30", "gauge": "18AWG", "length_mm": cable_length(POWER_ROUTES["cable_bat_xt30_pos"]),
         "route": POWER_ROUTES["cable_bat_xt30_pos"], "cable": "cable_bat_xt30_pos", "od_mm": 1.6},
        {"from": "xt30", "to": "ubec", "gauge": "18AWG", "length_mm": cable_length(POWER_ROUTES["cable_xt30_bec_pos"]),
         "route": POWER_ROUTES["cable_xt30_bec_pos"], "cable": "cable_xt30_bec_pos", "od_mm": 1.6},
        {"from": "ubec", "to": "pca_a", "gauge": "16AWG", "length_mm": cable_length(POWER_ROUTES["cable_bec_pca"]),
         "route": POWER_ROUTES["cable_bec_pca"], "cable": "cable_bec_pca", "od_mm": 1.6, "through": ["upper_plate"]},
        {"from": "pca_a", "to": "esp32", "gauge": "24AWG", "length_mm": cable_length(POWER_ROUTES["cable_esp_vin"]),
         "route": POWER_ROUTES["cable_esp_vin"], "cable": "cable_esp_vin", "od_mm": 1.2},   # (V+ on its control header)
        {"from": "pca_a", "to": "pca_b", "gauge": "16AWG", "length_mm": 80, "kind": "trace"},   # the 6-pin chain's V+
        *[{"from": "pca_a" if GROUP[n][0] == "a" else "pca_b", "to": f"servo_{k}_{n}", "gauge": "26AWG",
           "length_mm": cable_length(WIRE_ROUTES[f"cable_{k}_{n}"]), "route": WIRE_ROUTES[f"cable_{k}_{n}"],
           "cable": f"cable_{k}_{n}", "od_mm": OD_LEAD}
          for n, *_ in LEGS for k in ("coxa", "femur", "tibia")],
        {"from": "esp32", "to": "pca_a", "kind": "signal"}, {"from": "pca_a", "to": "pca_b", "kind": "signal"},
        *[{"from": "pca_a" if GROUP[n][0] == "a" else "pca_b", "to": f"servo_{k}_{n}", "kind": "signal"}
          for n, *_ in LEGS for k in ("coxa", "femur", "tibia")],
    ],
}
BOARDS = {"battery": {"remove": [0, 0, 1], "retainers": ["battery_strap"], "allow": {"leads": ["cable_bat_xt30_neg", "cable_bat_xt30_pos"]}},
          "pca_a": {"allow": {"servo plugs": [n for n in WIRE_ROUTES if GROUP[n.rsplit("_", 1)[1]][0] == "a"]}},
          "pca_b": {"allow": {"servo plugs": [n for n in WIRE_ROUTES if GROUP[n.rsplit("_", 1)[1]][0] == "b"]}}}
BOM = {"*_servo_*": ("MG90S metal-gear micro servo (x18)", "$3.50 each"), "*_horn_*": ("comes with the servo", ""),
       "screw_*": ("M2 x 5 self-tappers / M3 x 6 socket screws", "$4"), "pivot_*": ("M3 x 5 socket screw (the idler pivots, x18)", "$2"),
       "post_*": ("M3 x 39 aluminium standoff", "$0.40 each"),
       "pca_standoff_*": ("M2.5 x 5 nylon standoff + screws", "$0.20 each"), "pca_*": ("PCA9685 16-ch servo board", "$6 each"),
       "battery": ("2S 850 mAh 25C LiPo, XT30", "$9"), "battery_strap": ("hook-and-loop strap 15 mm", "$1"),
       "xt30": ("XT30 pair", "$1"), "ubec": ("10 A UBEC, 6 V (Hobbywing class)", "$14"), "esp32": ("ESP32 DevKit V1", "$6"),
       "esp32_carrier": ("perfboard 30 x 55, cut", "$0.50"), "esp32_header_*": ("15-pin female header strip", "$0.30 each"),
       "carrier_screw_*": ("M2 x 6 socket screw", "$0.05 each"),
       "cable_*": ("the servos' own leads; 18 AWG / 16 AWG silicone for power", "$3")}
# BOM total about $125: servos 63, PCA boards 12, UBEC 14, LiPo 9, ESP32 6, hardware ~21 (ASSUMED prices)
REFERENCES = {"coxa_L1": {"like": "MG90S / SG90 robot servo bracket kits: a multi-function bracket holding the servo and a U bracket on the horn and an idler pivot"},
              "tibia_L1": {"like": "printed hexapod tibias (PhantomX-style): a tapered blade bowed outward to a rubber foot"},
              "lower_plate": {"like": "two-plate hexapod bodies with the servo boards between the plates and the battery on top"}}
result = Compound(children=list(parts.values()))
