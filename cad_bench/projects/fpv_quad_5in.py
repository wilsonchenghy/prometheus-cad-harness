# DESIGN SPEC: PROMETHEUS 5 - a 5-inch freestyle FPV quadcopter with its own flight controller and 4-in-1 ESC.
# World: X forward, Y left, Z up; z = 0 is the underside of the bottom plate; the thrust centre is the origin.
# Requirements (ASSUMED where the brief is silent - vendor numbers are typical values, marked ASSUMED, not datasheets)
#   power    : 4 x 2207 1950 KV motors on 6S, 5.1 x 3.1 tri-blade props: ~14.5 N static thrust, ~32 A peak each
#              (ASSUMED); 6S 1100 mAh 120C pack, XT60, 12 AWG pigtail, 1000 uF low-ESR cap on the ESC's battery pads.
#   layout   : true X, 225 mm motor-to-motor diagonal (R 112.5); props 129.5 mm, so 29.6 mm between neighbouring tips.
#              Betaflight motor order: 1 rear-right, 2 front-right, 3 rear-left, 4 front-left; props out.
#   frame    : 5 mm 3K carbon unibody bottom plate (arms + body, no arm joints to loosen in crashes), 2 mm top plate on
#              four 27 mm aluminium standoffs, 2 mm carbon camera side plates keyed into slots in both plates.
#   stack    : 30.5 mm, M3 on soft grommets: 4-in-1 ESC (bottom), flight controller, 5.8 GHz VTX (top). The FC and the
#              ESC are designed here (pcb.Board); the VTX and the ELRS receiver are bought.
#   camera   : 19 mm micro camera between the side plates, 30 deg uptilt (adjustable 15-45 deg in an arc slot).
#   battery  : on top (freestyle), two 20 mm straps, a grip pad.
#   process  : carbon parts are 2D-routed plates (PROCESS cnc3: R >= 1.5 inside corners); TPU parts printed.

import math
from build123d import *
from pcad import *
from pcb import Board, route, cached_route
from vendor_parts import kicad

C = (Align.CENTER, Align.CENTER, Align.CENTER)
CM = (Align.CENTER, Align.CENTER, Align.MIN)

# ---- bought parts (ASSUMED typical dimensions unless noted) -----------------------------------------------------------
PROP_D = 129.5                  # 5.1 in
PROP_PITCH_IN = 3.1
PROP_DEG = 0.0                  # prop rotation (MOTION sweeps one blade pitch, 120 deg; neighbours counter-rotate)
HUB_D, HUB_H = 13.0, 7.0
M_BASE_D, M_BASE_H = 27.0, 3.2  # 2207: base, windings gap, bell, shaft (ASSUMED from typical 2207 drawings)
M_GAP = 1.6
M_BELL_D, M_BELL_H = 27.9, 14.5
M_SHAFT_D, M_SHAFT_L = 5.0, 11.0
M_HOLE = 8.0                    # 16 x 16 mm M3 pattern
M_TOP = M_BASE_H + M_GAP + M_BELL_H   # bell top above the arm
STACK = 30.5
CAM = 19.0                      # micro camera, 19 x 19 face (ASSUMED Caddx Ratel 2 class)
CAM_DEPTH, LENS_D, LENS_L = 19.0, 14.0, 8.0
BATT = (72.0, 35.0, 39.0)       # 6S 1100 mAh LiPo envelope (ASSUMED)

# ---- frame -----------------------------------------------------------------------------------------------------------
R_MOTOR = 112.5
MOTORS = {1: -135.0, 2: -45.0, 3: 135.0, 4: 45.0}     # Betaflight numbering -> arm angle
SPIN = {1: 1, 2: -1, 3: -1, 4: 1}                     # props out (Betaflight "motor direction reversed"): +1 = CCW from above
T_BOT, T_TOP, T_SIDE = 5.0, 2.0, 2.0
H_SO = 27.0                     # standoff: bottom plate top to top plate bottom
Z_TOP0 = T_BOT + H_SO
PAD_R = 15.0
ROOT_R, NECK_R, NECK_IN = 11.0, 7.5, 22.0
ROOT_AT = 30.0
BODY_X, BODY_Y = (-50.0, 58.0), 23.0
R_IN, R_OUT = 1.5, 5.0
SO_PTS = [(36.0, 19.5), (36.0, -19.5), (-36.0, 19.5), (-36.0, -19.5)]
STACK_X = 0.0
CAM_X, CAM_Z, CAM_TILT = 47.0, 18.5, 30.0
SIDE_Y = CAM / 2 + 0.5
SIDE_X = (38.0, 60.0)
TAB_W, TAB_X = 6.0, (42.0, 55.0)
BATT_X = 0.0
STRAP_W, STRAP_T = 21.0, 3.5
ARM_SLOT, ARM_SLOT_W = (50.0, 88.0), 5.0
MOTOR_SCREW_L = 8.0
NOTCH_Y = 10.0


def polar(r, a, x0=0.0, y0=0.0):
    return x0 + r * math.cos(math.radians(a)), y0 + r * math.sin(math.radians(a))


def motor_xy(k):
    return polar(R_MOTOR, MOTORS[k])


def motor_holes(k):
    a = MOTORS[k] + 45.0                                  # the pattern square to the frame axes
    mx, my = motor_xy(k)
    return [polar(M_HOLE * math.sqrt(2), a + 90 * j, mx, my) for j in range(4)]


def zcyl(r, z0, h, x=0.0, y=0.0):
    return Pos(x, y, z0) * Cylinder(r, h, align=CM)


# ---------------------------------------------------------------------------------------------------------------------
# BOTTOM PLATE: body + four tapered arms in one 5 mm carbon plate
# ---------------------------------------------------------------------------------------------------------------------
body_pts = [(BODY_X[0], -BODY_Y), (BODY_X[1] - 8.0, -BODY_Y), (BODY_X[1], -BODY_Y + 8.0), (BODY_X[1], BODY_Y - 8.0),
            (BODY_X[1] - 8.0, BODY_Y), (BODY_X[0], BODY_Y)]
bot = rounded_profile(body_pts, R_OUT, T_BOT)
for k, a in MOTORS.items():
    neck = polar(R_MOTOR - NECK_IN, a)
    bot += tapered_link(polar(ROOT_AT, a), ROOT_R, neck, NECK_R, T_BOT)
    bot += tapered_link(neck, NECK_R, motor_xy(k), PAD_R, T_BOT)
bot = safe_fillet(bot, [e for e in bot.edges().filter_by(Axis.Z) if e.geom_type != GeomType.CIRCLE], 8.0)
for k, a in MOTORS.items():
    mx, my = motor_xy(k)
    bot -= zcyl(3.6, -0.1, T_BOT + 0.2, mx, my)                                  # shaft clip clearance
    for (x, y) in motor_holes(k):
        bot -= zcyl(1.6, -0.1, T_BOT + 0.2, x, y)
    w0, w1 = ARM_SLOT
    cx, cy = polar((w0 + w1) / 2, a)
    bot -= Pos(cx, cy, -0.1) * Rot(0, 0, a) * extrude(SlotCenterToCenter(w1 - w0, ARM_SLOT_W), T_BOT + 0.2)
for (x, y) in SO_PTS:
    bot -= zcyl(1.6, -0.1, T_BOT + 0.2, x, y)
for sx in (-1, 1):
    for sy in (-1, 1):
        bot -= zcyl(1.6, -0.1, T_BOT + 0.2, STACK_X + sx * STACK / 2, sy * STACK / 2)
for s in (-1, 1):
    for tx in TAB_X:
        bot -= Pos(tx, s * (SIDE_Y + T_SIDE / 2), -0.1) * extrude(RectangleRounded(TAB_W + 2.4, T_SIDE + 0.4, 1.19), T_BOT + 0.2)
bot -= Pos(STACK_X, 0, -0.1) * extrude(RectangleRounded(18.0, 18.0, 5.0), T_BOT + 0.2)    # lightening under the stack
bottom_plate = bot

# ---------------------------------------------------------------------------------------------------------------------
# TOP PLATE: battery deck with strap slots and a lens notch
# ---------------------------------------------------------------------------------------------------------------------
top_pts = [(-44.0, -23.0), (44.0, -23.0), (60.0, -14.0), (60.0, 14.0), (44.0, 23.0), (-44.0, 23.0)]
top = Pos(0, 0, Z_TOP0) * rounded_profile(top_pts, R_OUT, T_TOP)
for (x, y) in SO_PTS:
    top -= zcyl(1.6, Z_TOP0 - 0.1, T_TOP + 0.2, x, y)
for s in (-1, 1):
    for sx in (-1, 1):
        top -= Pos(BATT_X + sx * 18.0, s * 19.5, Z_TOP0 - 0.1) * extrude(RectangleRounded(STRAP_W, STRAP_T, R_IN), T_TOP + 0.2)
    top -= Pos(TAB_X[0], s * (SIDE_Y + T_SIDE / 2), Z_TOP0 - 0.1) * extrude(RectangleRounded(TAB_W + 2.4, T_SIDE + 0.4, 1.19), T_TOP + 0.2)
top -= Pos(BATT_X, 0, Z_TOP0 - 0.1) * extrude(RectangleRounded(16.0, 14.0, 4.0), T_TOP + 0.2)
top -= Pos(-3.0, 0, Z_TOP0 - 0.1) * extrude(SlotCenterToCenter(22.0, 6.0), T_TOP + 0.2)          # lightening
top -= Pos(60.0, 0, Z_TOP0 - 0.1) * extrude(RectangleRounded(14.0, 2 * NOTCH_Y, 3.0), T_TOP + 0.2)  # camera notch
top_plate = top

# ---------------------------------------------------------------------------------------------------------------------
# CAMERA SIDE PLATES: keyed into both plates; pivot hole + arc slot for 15-45 deg uptilt
# ---------------------------------------------------------------------------------------------------------------------
_tilt_arc = CenterArc((CAM_X, CAM_Z), 6.5, 180 + 15, 30)
_slot_mid = _tilt_arc @ 0.5


def side_plate(sign):
    pts = [(SIDE_X[0], T_BOT), (SIDE_X[1], T_BOT), (SIDE_X[1], Z_TOP0), (SIDE_X[0], Z_TOP0)]
    with BuildSketch() as sk:
        with BuildLine():
            Polyline(*pts, close=True)
        make_face()
        for tx in TAB_X:
            with Locations((tx, T_BOT / 2)):
                Rectangle(TAB_W, T_BOT + 0.01)
        with Locations((TAB_X[0], Z_TOP0 + T_TOP / 2)):
            Rectangle(TAB_W, T_TOP + 0.01)
        with Locations((CAM_X, CAM_Z)):
            Circle(1.1, mode=Mode.SUBTRACT)
        SlotArc(_tilt_arc, 2.2, mode=Mode.SUBTRACT)
    p = Rot(90, 0, 0) * extrude(sk.sketch, T_SIDE)
    y0 = SIDE_Y if sign > 0 else -SIDE_Y - T_SIDE
    return Pos(0, y0 + T_SIDE, 0) * p


cam_plate_l, cam_plate_r = side_plate(1), side_plate(-1)


# ---------------------------------------------------------------------------------------------------------------------
# bought parts, drawn from their makers' outlines
# ---------------------------------------------------------------------------------------------------------------------
def motor_2207():
    """2207 outrunner on its base frame: base with the 16 x 16 tapped pattern, the windings showing in the gap, the
    bell (vented top, five spokes), the M5 shaft"""
    base = zcyl(M_BASE_D / 2, 0, M_BASE_H)
    for j in range(4):
        x, y = polar(M_HOLE * math.sqrt(2), 45 + 90 * j)
        base -= zcyl(1.5, -0.1, M_BASE_H + 0.2, x, y)
    for j in range(4):                                         # base lightening between the screws
        x, y = polar(8.5, 90 * j)
        base -= Pos(x, y, -0.1) * Rot(0, 0, 90 * j) * extrude(SlotCenterToCenter(4.0, 3.0), M_BASE_H + 0.2)
    stator = zcyl(11.0, M_BASE_H - 0.01, M_GAP + 0.02)
    z0 = M_BASE_H + M_GAP
    bell = zcyl(M_BELL_D / 2, z0, M_BELL_H) - zcyl(M_BELL_D / 2 - 1.2, z0 - 0.1, M_BELL_H - 1.6)
    for j in range(5):                                         # vents in the top between five spokes
        a = 72 * j
        bell -= Pos(0, 0, z0 + M_BELL_H - 2.0) * Rot(0, 0, a) * extrude(
            make_face(Polyline(*[polar(r, a2) for r, a2 in ((5.0, -22), (11.0, -27), (11.0, 27), (5.0, 22))], close=True)), 2.2)
    bell += zcyl(11.0, z0 + 0.5, M_BELL_H - 2.0) - zcyl(10.0, z0 + 0.4, M_BELL_H)   # the magnet ring's inside / windings
    for z in (z0 + 3.0, z0 + 6.0):                             # grip grooves round the bell
        bell -= zcyl(M_BELL_D / 2 + 0.1, z, 0.6) - zcyl(M_BELL_D / 2 - 0.3, z - 0.1, 0.8)
    bell += zcyl(4.0, z0 + M_BELL_H - 0.01, 1.2)               # shaft boss
    shaft = zcyl(M_SHAFT_D / 2, z0 + M_BELL_H + 1.19, M_SHAFT_L)
    return base + stator + bell + shaft


def _blade_section(r, chord, t, ang, sweep):
    n = 14
    pts = []
    for i in range(n + 1):
        s = i / n
        pts.append(((0.35 - s) * chord, 4 * t * s * (1 - s) ** 1.3))   # leading edge at +y (CCW spin)
    for i in range(n - 1, 0, -1):
        s = i / n
        pts.append(((0.35 - s) * chord, -0.15 * t * math.sin(math.pi * s)))
    a = math.radians(ang)
    return Wire.make_polygon([Vector(r, sweep + y * math.cos(a) - z * math.sin(a), y * math.sin(a) + z * math.cos(a))
                              for (y, z) in pts], close=True)


def _blade():
    """planform of a 5.1 x 3.1 tri-blade (ASSUMED, from a typical HQ / Gemfan blade): chord grows from the root to
    19 mm at 40 % radius and rounds off at the tip; twist from the pitch, thinner toward the tip, swept back"""
    R = PROP_D / 2
    plan = [(3.5, 9.0), (10.0, 13.0), (18.0, 17.5), (28.0, 19.0), (38.0, 18.5), (48.0, 16.5), (56.0, 14.0),
            (61.0, 11.0), (63.5, 7.0), (R - 0.15, 3.0)]
    secs = []
    for r, chord in plan:
        f = max(0.0, (r - 6.0) / (R - 6.0))
        ang = math.degrees(math.atan(PROP_PITCH_IN * 25.4 / (2 * math.pi * max(r, 12.0))))
        secs.append(_blade_section(r, chord, (1.9 - 1.1 * f) * min(1.0, 0.4 + chord / 15.0), ang, -8.0 * f * f))
    return fix_orientation(Solid.make_loft(secs))


BLADE = _blade()


def prop(phase, spin):
    """5.1 x 3.1 tri-blade on the shaft (hub on the bell's boss), M5 nyloc nut; spin +1 = CCW from above"""
    z0 = M_TOP + 1.2
    p = zcyl(HUB_D / 2, z0, HUB_H)
    bl = Pos(0, 0, z0 + HUB_H / 2) * BLADE
    if spin < 0:
        bl = bl.mirror(Plane.XZ.offset(0))
    for k in range(3):
        p += Rot(0, 0, phase + 120.0 * k) * bl
    p -= zcyl(M_SHAFT_D / 2 + 0.1, z0 - 0.1, HUB_H + 0.2)
    p -= zcyl(M_BELL_D / 2 + 1.0, z0 - 6.0, 6.0) + zcyl(HUB_D / 2 + 2.0, z0 + HUB_H, 6.0)   # blade roots end at the hub faces, clear of the bell
    nut = zcyl(4.6, z0 + HUB_H - 0.01, 5.01) - zcyl(M_SHAFT_D / 2 + 0.05, z0 + HUB_H - 0.1, 5.2)
    nut = nut - zcyl(5.0, z0 + HUB_H + 4.0, 1.1) + zcyl(4.0, z0 + HUB_H + 4.0, 1.0) - zcyl(2.55, z0 + HUB_H + 3.9, 1.3)
    return p + nut


def screw_up(x, y, z_head, length, d=3.0, head_d=5.5, head_h=3.0):
    """socket head below z_head, shank up"""
    s = zcyl(head_d / 2, z_head - head_h, head_h, x, y) - Pos(x, y, z_head - head_h - 0.01) * extrude(RegularPolygon(1.3, 6), 1.6)
    return s + zcyl(d / 2, z_head - 0.01, length + 0.01, x, y)


def camera():
    """micro FPV camera: 19 x 19 aluminium body (rounded), M12 lens barrel with a knurled ring and glass, M2 side taps"""
    body = Box(CAM_DEPTH, CAM, CAM, align=(Align.MAX, Align.CENTER, Align.CENTER))
    body = safe_fillet(body, body.edges().filter_by(Axis.X), 2.0)
    lens = Rot(0, 90, 0) * (Cylinder(LENS_D / 2 - 1.5, 2.0, align=CM) + Pos(0, 0, 2.0) * Cylinder(LENS_D / 2, LENS_L - 2.0, align=CM))
    for k in range(18):
        lens -= Rot(0, 90, 0) * Pos(*polar(LENS_D / 2 + 0.2, 20 * k), 2.5) * Cylinder(0.45, LENS_L - 3.0, align=CM)
    lens -= Pos(LENS_L - 0.6, 0, 0) * Rot(0, 90, 0) * Cylinder(4.5, 1.0, align=CM)
    return body + lens


parts = {"bottom_plate": bottom_plate, "top_plate": top_plate, "cam_plate_l": cam_plate_l, "cam_plate_r": cam_plate_r}
MOTOR = motor_2207()
for k, a in MOTORS.items():
    mx, my = motor_xy(k)
    loc = Pos(mx, my, T_BOT) * Rot(0, 0, a)
    parts[f"motor_{k}"] = loc * MOTOR
    parts[f"prop_{k}"] = Pos(mx, my, T_BOT) * prop(SPIN[k] * PROP_DEG + 30.0 * k, SPIN[k])
    for j, (x, y) in enumerate(motor_holes(k), 1):
        parts[f"screw_motor_{k}_{j}"] = screw_up(x, y, 0.0, MOTOR_SCREW_L, head_h=2.0)
for k, (x, y) in enumerate(SO_PTS, 1):
    so = zcyl(2.5, T_BOT, H_SO, x, y)
    so -= zcyl(1.5, T_BOT - 0.1, 6.0, x, y) + zcyl(1.5, Z_TOP0 - 5.9, 6.0, x, y)
    parts[f"standoff_{k}"] = so
    parts[f"screw_so_bot_{k}"] = screw_up(x, y, 0.0, T_BOT + 5.0, head_h=2.0)
    parts[f"screw_so_top_{k}"] = Pos(0, 0, Z_TOP0 + T_TOP) * Rot(180, 0, 0) * Pos(0, 0, 0) * \
        screw_up(x, -y, 0.0, T_TOP + 5.0, head_h=2.0)

# =====================================================================================================================
# THE TWO BOARDS (pcb.Board): parts on KiCad footprints, nets, copper, checked; pin maps from the makers' datasheets as
# remembered, marked ASSUMED where they are: verify before fab
# =====================================================================================================================
# STSPIN32F0A (VFQFPN-48 7x7): pin numbers ASSUMED (grouped for this layout; verify against ST's datasheet before fab)
SP_PINS = {"SIG": "13", "S_A": "14", "S_B": "17", "S_C": "20", "S_V": "23", "GND": "18", "GND2": "33",
           "VDD": "34", "VREG": "35", "VM": "36",
           "OUT_A": "48", "LS_A": "47", "HS_A": "46", "BOOT_A": "45", "OUT_B": "44", "LS_B": "43", "HS_B": "42",
           "BOOT_B": "41", "OUT_C": "40", "LS_C": "39", "HS_C": "38", "BOOT_C": "37", "EP": "49"}
CH_MOTOR = {0: 4, 1: 3, 2: 1, 3: 2}     # channel k on side k (k = 0: +y side, 90 deg steps ccw): FL, RL, RR, FR
COLS = (-1.5, 4.0, 9.5)                  # the three half-bridges of a channel along its side
Y_FET, Y_PAD = 16.6, 21.2
UX, UY = 4.0, 5.0                        # the channel's controller
LANE_Y = 13.3                            # where the lanes from the half-bridges drop to the bottom fan


def rot(p, k):
    x, y = p
    a = math.radians(90 * k)
    return (round(x * math.cos(a) - y * math.sin(a), 4), round(x * math.sin(a) + y * math.cos(a), 4))


def rpoly(pts, k):
    return [rot(p, k) for p in pts]


def esc_board():
    HX, HY = 23.0, 23.0                 # the 46 mm square round the stack, a 6 mm battery tab at the rear, 2 mm at the front
    b = Board("esc", [(-29.0, -HY), (HX + 2.0, -HY), (HX + 2.0, HY), (-29.0, HY)], thickness=1.6, copper_oz=3.0,
              clearance=0.15, max_rise_c=40.0, corner_r=3.0)
    for sx in (-1, 1):
        for sy in (-1, 1):
            b.hole((sx * 15.25, sy * 15.25), 4.0, keepout=3.4)        # M3 in a soft grommet (4 mm hole)
    FET = "Package_TO_SOT_SMD:LFPAK33"
    C04, c04m = "Capacitor_SMD:C_0402_1005Metric", "Capacitor_SMD.3dshapes/C_0402_1005Metric.step"
    R04, r04m = "Resistor_SMD:R_0402_1005Metric", "Resistor_SMD.3dshapes/R_0402_1005Metric.step"
    PAD25 = "TestPoint:TestPoint_Pad_2.5x2.5mm"
    QFN48 = "Package_DFN_QFN:QFN-48-1EP_7x7mm_P0.5mm_EP5.15x5.15mm"
    pours = []
    for k in range(4):
        m = CH_MOTOR[k]
        a = 90 * k
        for X, ph in zip(COLS, "ABC"):
            # low side on top (sources inward onto the top ground), high side under it (drain inward onto the bottom
            # VBAT ring); both drains / sources outward onto the phase copper and the motor pad
            b.place(f"Q{m}{ph}L", FET, rot((X, Y_FET), k), a + 90, "40V 1m6", "Nexperia PSMN1R0-40YLD (LFPAK33)",
                    model="Package_TO_SOT_SMD.3dshapes/LFPAK33.step", note=f"motor {m} phase {ph} low side")
            b.place(f"Q{m}{ph}H", FET, rot((X, Y_FET), k), a + 90, "40V 1m6", "Nexperia PSMN1R0-40YLD (LFPAK33)",
                    model="Package_TO_SOT_SMD.3dshapes/LFPAK33.step", note=f"motor {m} phase {ph} high side", side="B")
            b.place(f"P{m}{ph}", PAD25, rot((X, Y_PAD), k), a, "pad", "motor wire pad", note=f"motor {m} phase {ph}")
            pours.append((f"M{m}{ph}", "F", rpoly([(X - 2.0, 16.05), (X + 2.0, 16.05), (X + 2.0, 24.0), (X - 2.0, 24.0)], k)))
            pours.append((f"M{m}{ph}", "B", rpoly([(X - 2.0, 17.45), (X + 2.0, 17.45), (X + 2.0, 24.0), (X - 2.0, 24.0)], k)))
            for v in ((X - 0.6, 19.2), (X - 1.6, 19.2), (X - 1.65, 18.2), (X - 1.7, 21.2), (X + 1.7, 21.2)):
                b.via(f"M{m}{ph}", rot(v, k), 0.4, 0.7)
        # the channel's controller: STM32F031 + 3-phase gate driver + 12 V / 3.3 V regulators in one package
        b.place(f"U{m}", QFN48, rot((UX, UY), k), a, "STSPIN32F0A", "ST STSPIN32F0ATR",
                model="Package_DFN_QFN.3dshapes/QFN-48-1EP_7x7mm_P0.5mm_EP5.15x5.15mm.step", note=f"motor {m} controller")
        for i, ph in enumerate("ABC"):                               # bootstrap caps over their OUT and BOOT vias
            b.place(f"C{m}{ph}B", C04, rot((2.0 + 2.0 * i, 11.15), k), a, "1u 25V", "X7R 0402", model=c04m, note="bootstrap")
        # back-EMF and bus sensing (ST 6-step: phase / 2 against the bus / 2 on the ADC): a 22k / 2k2 divider per phase
        # and one for VM, each a vertical chain under the controller
        for j, ph in enumerate("ABCV"):
            x = 2.5 + 1.5 * j
            b.place(f"RT{m}{ph}", R04, rot((x, 5.85), k), a + 90, "22k", "RC0402FR-0722KL", model=r04m, side="B")
            b.place(f"RB{m}{ph}", R04, rot((x, 3.75), k), a + 90, "2k2", "RC0402FR-072K2L", model=r04m, side="B")
        b.place(f"C{m}R", C04, rot((10.7, 5.5), k), a, "1u 25V", "X7R 0402", model=c04m, note="12 V regulator")
        b.place(f"C{m}D", C04, rot((10.7, 4.1), k), a, "1u", "X7R 0402", model=c04m, note="3.3 V")
        b.place(f"C{m}VM", "Capacitor_SMD:C_0603_1608Metric", rot((9.6, 8.6), k), a + 90, "100n 50V", "X7R 0603",
                model="Capacitor_SMD.3dshapes/C_0603_1608Metric.step", note="VM decoupling", side="B")
        kat, krot = (rot((-8.4, 13.4), k), a + 90) if k != 3 else ((15.5, 6.1), 270)   # (FR's: on its ring piece's end)
        b.place(f"C{m}K", "Capacitor_SMD:C_1210_3225Metric", kat, krot, "10u 50V", "GRM32ER71H106KA12L",
                model="Capacitor_SMD.3dshapes/C_1210_3225Metric.step", note="half-bridge bulk", side="B")
        x0 = -4.9 if k == 3 else -16.4      # (the front-right stays open: the FC signal lines come in there)
        pours.append(("VBAT", "B", rpoly([(x0, 13.85), (16.4, 13.85), (16.4, 17.2), (x0, 17.2)], k)))
    b.place("J1", "TestPoint:TestPoint_Pad_4.0x4.0mm", (-25.8, -6.0), 0, "VBAT", "battery + pad (12 AWG + 1000 uF cap)")
    b.place("J2", "TestPoint:TestPoint_Pad_4.0x4.0mm", (-25.8, -12.6), 0, "GND", "battery - pad")
    b.place("D1", "Diode_SMD:D_SMA", (-24.5, -19.5), 0, "SMAJ26A", "Littelfuse SMAJ26A", model="Diode_SMD.3dshapes/D_SMA.step")
    b.place("J3", "Connector_JST:JST_SH_BM08B-SRSS-TB_1x08-1MP_P1.00mm_Vertical", (22.3, 9.4), 90, "SH 8p",
            "JST BM08B-SRSS-TB", model="Connector_JST.3dshapes/JST_SH_BM08B-SRSS-TB_1x08-1MP_P1.00mm_Vertical.step",
            note="to the flight controller")
    pours.append(("VBAT", "B", [(-28.4, -9.3), (-13.85, -9.3), (-13.85, -4.0), (-28.4, -4.0)]))     # the battery feed
    pours.append(("GND", "F", [(-15.85, -15.85), (15.85, -15.85), (15.85, 15.85), (-15.85, 15.85)]))  # the top ground
    pours.append(("GND", "F", [(-28.4, -16.4), (-20.0, -16.4), (-20.0, -11.6), (-15.6, -11.6), (-15.6, -9.8),
                               (-28.4, -9.8)]))                                             # out to the battery pad
    pours.append(("GND", "F", [(15.5, 3.9), (24.6, 3.9), (24.6, 13.6), (15.5, 13.6)]))         # round the FC connector
    b.track("GND", "F", [(23.625, 5.9), (24.2, 4.9)], 0.3, amps=0.1)               # the FC connector's ground pin
    b.via("GND", (24.2, 4.9), 0.3, 0.6)
    for v in ((-26.8, -5.0), (-24.8, -5.0), (-26.8, -7.0), (-24.8, -7.0), (-25.8, -6.0)):
        b.via("VBAT", v, 0.4, 0.7)
    for v in ((-26.8, -11.6), (-24.8, -11.6), (-26.8, -13.6), (-24.8, -13.6), (-21.2, -15.8), (-27.9, -15.8),
              (-23.7, -15.8)):
        b.via("GND", v, 0.4, 0.7)
    from shapely.geometry import Polygon, Point
    from shapely.ops import unary_union
    # the bottom VBAT ring: the four side pieces lose their corners to the grommet keep-outs, so they join round the
    # outside of each hole (an annulus clear of the phase pours and the fan-in)
    ring = [p for p in pours if p[0] == "VBAT" and p[1] == "B"]
    pours = [p for p in pours if not (p[0] == "VBAT" and p[1] == "B")]
    no = unary_union([Polygon(p[2]).buffer(0.3, join_style=2) for p in pours if p[1] == "B" and p[0].startswith("M")] +
                     [Polygon(rpoly([(-4.3, 9.0), (12.4, 9.0), (12.4, 13.75), (-4.3, 13.75)], k)) for k in range(4)])
    ann = unary_union([Point(sx * 15.25, sy * 15.25).buffer(6.2, 48).difference(Point(sx * 15.25, sy * 15.25).buffer(3.75, 48))
                       for sx, sy in ((-1, 1), (-1, -1), (1, -1))])   # (open at the front-right: the FC lines pass)
    vb = unary_union([Polygon(p[2]) for p in ring] + [ann]).difference(no).intersection(
        Polygon([(-28.6, -22.6), (24.6, -22.6), (24.6, 22.6), (-28.6, 22.6)]))
    vb = max(getattr(vb, "geoms", None) or [vb], key=lambda q: q.area)
    pours.append(("VBAT", "B", [tuple(c) for c in list(vb.exterior.coords)[:-1]],
                  [[tuple(c) for c in list(r.coords)[:-1]] for r in vb.interiors]))
    other_b = unary_union([Polygon(p[2], p[3] if len(p) > 3 else None).buffer(0.25, join_style=2) for p in pours if p[1] == "B"])
    g = Polygon([(-29.5, -24.0), (26.0, -24.0), (26.0, 24.0), (-29.5, 24.0)]).difference(other_b)
    for q in (getattr(g, "geoms", None) or [g]):          # (inside the ring, and the corners outside it)
        if q.area > 4.0:
            pours.append(("GND", "B", [tuple(c) for c in list(q.exterior.coords)[:-1]],
                          [[tuple(c) for c in list(r.coords)[:-1]] for r in q.interiors]))
    return b, pours


def esc_nets(b):
    V = 25.2
    P = SP_PINS
    gnd = [("J2", "1"), ("D1", "2"), ("J3", "1")]
    vbat = [("J1", "1"), ("D1", "1"), ("J3", "2")]
    for k, m in CH_MOTOR.items():
        U = f"U{m}"
        for i, ph in enumerate("ABC"):
            H, L = f"Q{m}{ph}H", f"Q{m}{ph}L"
            vbat += [(H, "5")]
            gnd += [(L, "1"), (L, "2"), (L, "3"), (f"RB{m}{ph}", "2")]
            b.net(f"M{m}{ph}", [(H, "1"), (H, "2"), (H, "3"), (L, "5"), (f"P{m}{ph}", "1"), (U, P[f"OUT_{ph}"]),
                                (f"C{m}{ph}B", "1"), (f"RT{m}{ph}", "1")], amps=15.0, volts=V)
            b.net(f"HG{m}{ph}", [(U, P[f"HS_{ph}"]), (H, "4")], amps=0.2, volts=V)
            b.net(f"LG{m}{ph}", [(U, P[f"LS_{ph}"]), (L, "4")], amps=0.2, volts=12.0)
            b.net(f"VB{m}{ph}", [(U, P[f"BOOT_{ph}"]), (f"C{m}{ph}B", "2")], amps=0.1, volts=V)
        for ph in "ABCV":       # (bottom-side 0402s: pad 1 is the upper one)
            b.net(f"S{m}{ph}", [(f"RT{m}{ph}", "2"), (f"RB{m}{ph}", "1"), (U, P[f"S_{ph}"])], amps=0.01, volts=3.3)
        gnd += [(f"RB{m}V", "2")]
        vbat += [(f"RT{m}V", "1")]
        b.net(f"SIG{m}", [(U, P["SIG"]), ("J3", str(4 + m))], amps=0.01, volts=3.3)
        b.net(f"VREG{m}", [(U, P["VREG"]), (f"C{m}R", "1")], amps=0.05, volts=12.0)
        b.net(f"VDD{m}", [(U, P["VDD"]), (f"C{m}D", "1")], amps=0.05, volts=3.3)
        gnd += [(U, P["GND"]), (U, P["GND2"]), (U, P["EP"]), (f"C{m}K", "2"), (f"C{m}R", "2"), (f"C{m}D", "2"),
                (f"C{m}VM", "2")]
        vbat += [(f"C{m}K", "1"), (U, P["VM"]), (f"C{m}VM", "1")]
    b.net("VBAT", vbat, amps=60.0, volts=V)
    b.net("GND", gnd, amps=60.0, volts=V)


def esc_hand(b):
    """the hand-routed copper: lanes out of the half-bridges, the controller's via rows and the fan-in between them"""
    for k, m in CH_MOTOR.items():
        for X, ph in zip(COLS, "ABC"):
            # top lanes in the 1.5 mm gaps between the phase pours: the phase (M, off its via) on the column's left,
            # the high-side gate (through a via behind its bottom pin) on its right; the low-side gate straight in
            b.track(f"M{m}{ph}", "F", [rot(p, k) for p in ((X - 1.6, 19.2), (X - 2.3, 19.2), (X - 2.3, LANE_Y))], 0.15,
                    amps=0.01)
            b.via(f"HG{m}{ph}", rot((X + 0.97, 19.15), k), 0.3, 0.6)
            b.track(f"HG{m}{ph}", "F", [rot(p, k) for p in ((X + 0.97, 19.15), (X + 2.3, 19.15), (X + 2.3, LANE_Y))], 0.15)
            b.track(f"LG{m}{ph}", "F", [rot((X + 0.97, 14.15), k), rot((X + 0.97, LANE_Y), k)], 0.15)
            for nm, x in (("M", X - 2.3), ("HG", X + 2.3), ("LG", X + 0.97)):
                b.via(f"{nm}{m}{ph}", rot((x, LANE_Y), k), 0.3, 0.6)
        # the controller's gate-drive row (12 pins at 0.5 mm, all bound for the bottom): staggered vias off its stubs
        U = f"U{m}"
        for pin in range(37, 49):
            i = 48 - pin
            x = UX - 2.75 + 0.5 * i
            yv = UY + 4.65 if i % 2 == 0 else UY + 5.35
            net = b.pad_net()[(U, str(pin))]
            b.track(net, "F", [rot((x, UY + 4.375), k), rot((x, yv), k)], 0.1, amps=0.01 if net.startswith("M") else None)
            b.via(net, rot((x, yv), k), 0.3, 0.6)
        # the fan-in (bottom, between the via rows and the VBAT ring): nine traces in the same order at both ends;
        # rightward movers step up as they start further right, leftward ones as they start further left: none cross
        fan = [("M", "A", -3.8, 1.25, 10.95), ("LG", "A", -0.53, 1.75, 11.3), ("HG", "A", 0.8, 2.25, 11.65),
               ("M", "B", 1.7, 3.25, 12.0), ("LG", "B", 4.97, 3.75, 12.7), ("HG", "B", 6.3, 4.25, 12.35),
               ("M", "C", 7.2, 5.25, 12.0), ("LG", "C", 10.47, 5.75, 11.65), ("HG", "C", 11.8, 6.25, 11.3)]
        for kind, ph, xs, xt, yl in fan:
            yt = UY + 4.65 if kind != "LG" else UY + 5.35
            b.track(f"{kind}{m}{ph}", "B", [rot(p, k) for p in ((xs, LANE_Y), (xs, yl), (xt, yl), (xt, yt))],
                    0.1, amps=0.01 if kind == "M" else None)
        # regulator caps straight off their pins
        b.track(f"VREG{m}", "F", [rot(p, k) for p in ((8.375, 7.25), (9.55, 7.25), (9.9, 6.1), (10.22, 5.6))], 0.2)
        b.track(f"VDD{m}", "F", [rot(p, k) for p in ((8.375, 6.75), (9.25, 6.75), (9.25, 4.1), (10.1, 4.1))], 0.2)
        for i, ph in enumerate("ABC"):
            xo = 1.25 + 2.0 * i                        # OUT via at xo (lower row), BOOT via at xo + 1.5 (upper row)
            b.track(f"M{m}{ph}", "F", [rot(p, k) for p in ((xo, 9.65), (xo, 10.7), (xo + 0.27, 11.0))], 0.1, amps=0.01)
            b.track(f"VB{m}{ph}", "F", [rot(p, k) for p in ((xo + 1.5, 10.35), (xo + 1.23, 10.9), (xo + 1.23, 11.1))], 0.1)
            xcol = 2.5 + 1.5 * i                       # and down under the controller to its sense divider
            b.track(f"M{m}{ph}", "B", [rot(p, k) for p in ((xo, 9.65), (xo, 7.1), (xcol, 6.4))], 0.1, amps=0.01)
        b.track("VBAT", "B", [rot(p, k) for p in ((7.0, 6.45), (8.0, 7.45), (8.7, 9.0), (9.6, 9.25))], 0.15, amps=0.01)  # bus sense
        b.track(f"SIG{m}", "F", [rot((1.25, 0.625), k), rot((0.95, 0.85), k)], 0.1)   # the signal drops to the bottom
        b.via(f"SIG{m}", rot((0.95, 0.85), k), 0.3, 0.6)                                # in the middle of the board
        for j, ph in enumerate("ABCV"):                # each sense node: via off the controller's pin, up into its chain
            xp, xcol = 1.75 + 1.5 * j, 2.5 + 1.5 * j
            b.track(f"S{m}{ph}", "F", [rot((xp, 0.625), k), rot((xp, 0.45), k)], 0.1)
            b.via(f"S{m}{ph}", rot((xp, 0.45), k), 0.3, 0.6)
            b.track(f"S{m}{ph}", "B", [rot(p, k) for p in ((xp, 0.45), (xp, 4.8), (xcol, 4.8))], 0.1)
            b.track(f"S{m}{ph}", "B", [rot((xcol, 4.25), k), rot((xcol, 5.35), k)], 0.1)
            if ph != "V":                              # the divider's ground: a via up into the controller's pad
                b.via("GND", rot((xcol, 2.55), k), 0.3, 0.6)


def esc_route(b, pours):
    probs = []
    top, bot = {}, {}
    for n, L, p, *h in pours:
        (top if L == "F" else bot).setdefault(n, []).append(p)

    def ko(own=()):
        return {"F": [p for n, ps in top.items() if n not in own and n != "GND" for p in ps],
                "B": [p for n, ps in bot.items() if n not in own and n != "GND" for p in ps]}
    b.corridor = 0.4
    b.fanout(width=0.1)
    esc_hand(b)
    for n in ("SIG4", "SIG3", "SIG2", "SIG1"):
        probs += route(b, n, width=0.1, keepout=ko())
    for m in (4, 3, 1, 2):
        for ph in "ABC":
            for nm in ("HG", "LG", "VB"):
                probs += route(b, f"{nm}{m}{ph}", width=0.15, keepout=ko(tuple(f"M{m}{q}" for q in "ABC")))
            probs += route(b, f"M{m}{ph}", width=0.1, amps=0.01, keepout=ko((f"M{m}{ph}",)),
                           only=[(f"U{m}", SP_PINS[f"OUT_{ph}"]), (f"C{m}{ph}B", "1"), (f"RT{m}{ph}", "1")])
        for n in [f"S{m}{ph}" for ph in "ABCV"] + [f"VREG{m}", f"VDD{m}"]:
            probs += route(b, n, width=0.1, keepout=ko())
    probs += route(b, "VBAT", width=0.3, amps=0.3, keepout=ko(("VBAT",)),
                   only=[p for p in b.nets["VBAT"]["pins"] if p[0] in ("D1", "J3") or p[0].startswith("U")
                         or p[0].startswith("RT") or (p[0].startswith("C") and p[0].endswith("VM"))])
    b.stitch("GND", [(-15.85, -15.85), (15.85, -15.85), (15.85, 15.85), (-15.85, 15.85)], pitch=1.0)
    gnd = [p for p in b.nets["GND"]["pins"] if p[0] not in ("J2",) and not p[0].startswith("Q")]
    probs += route(b, "GND", width=0.25, amps=0.3, only=gnd, keepout=ko(("GND",)))
    b.stitch("GND", [(-15.85, -15.85), (15.85, -15.85), (15.85, 15.85), (-15.85, 15.85)], pitch=1.0)
    return probs


def pour_all(b, pours):
    for n, L, p, *h in pours:
        rear = min(x for x, y in p) < -20
        amps = 30.0 if (n in ("VBAT", "GND") and rear) else (10.0 if n.startswith("M") or n == "VBAT" else 2.0)
        b.pour(n, L, p, amps=amps, holes=h[0] if h else None)


def esc_build():
    b, pours = esc_board()
    esc_nets(b)
    pour_all(b, pours)
    rp = esc_route(b, pours)
    return b, rp


# STM32F405RGT6 (LQFP-64) pins (from ST's datasheet as remembered: verify before fab). Turned 180 deg on the board.
F4 = {"VBAT": "1", "PC14": "3", "PC15": "4", "OSC_IN": "5", "OSC_OUT": "6", "NRST": "7", "PC2": "10", "VSSA": "12",
      "VDDA": "13", "PA2": "16", "PA3": "17", "VSS1": "18", "VDD1": "19", "PA4": "20", "PA5": "21", "PA6": "22",
      "PA7": "23", "PC4": "24", "PB0": "26", "PB1": "27", "VCAP1": "31", "VDD2": "32", "PC6": "37", "PC7": "38",
      "PA9": "42", "PA10": "43", "PA11": "44", "PA12": "45", "VCAP2": "47", "VDD3": "48", "PA15": "50", "PC10": "51",
      "PC11": "52", "PC12": "53", "BOOT0": "60", "VSS2": "63", "VDD4": "64"}


def fc_board():
    b = Board("fc", [(-18.0, -18.0), (18.0, -18.0), (18.0, 18.0), (-18.0, 18.0)], thickness=1.6, copper_oz=1.0,
              clearance=0.15, max_rise_c=20.0, corner_r=3.0)
    for sx in (-1, 1):
        for sy in (-1, 1):
            b.hole((sx * 15.25, sy * 15.25), 4.0, keepout=3.2)
    C04, c04m = "Capacitor_SMD:C_0402_1005Metric", "Capacitor_SMD.3dshapes/C_0402_1005Metric.step"
    R04, r04m = "Resistor_SMD:R_0402_1005Metric", "Resistor_SMD.3dshapes/R_0402_1005Metric.step"
    C06, c06m = "Capacitor_SMD:C_0603_1608Metric", "Capacitor_SMD.3dshapes/C_0603_1608Metric.step"
    P = "Package_TO_SOT_SMD.3dshapes/"
    # MCU, gyro, crystal, flash
    b.place("U1", "Package_QFP:LQFP-64_10x10mm_P0.5mm", (0.0, 0.0), 180, "STM32F405RGT6", "ST STM32F405RGT6",
            model="Package_QFP.3dshapes/LQFP-64_10x10mm_P0.5mm.step")
    b.place("U2", "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y", (1.5, 10.75), 180, "ICM-42688-P", "TDK ICM-42688-P",
            model="Package_LGA.3dshapes/LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y.step", side="B")
    b.place("C20", C04, (-1.5, 11.5), 90, "100n", "X7R 0402", model=c04m, side="B")
    b.place("C21", C04, (4.0, 12.85), 0, "100n", "X7R 0402", model=c04m, side="B")
    b.place("Y1", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm", (9.5, -1.5), 90, "8 MHz", "Abracon ABM8-8.000MHZ-B2-T",
            model="Crystal.3dshapes/Crystal_SMD_3225-4Pin_3.2x2.5mm.step")
    b.place("C22", C04, (9.5, 1.25), 0, "12p", "C0G 0402", model=c04m)
    b.place("C23", C04, (9.5, -4.25), 0, "12p", "C0G 0402", model=c04m)
    b.place("U3", "Package_SO:SOIC-8_5.3x5.3mm_P1.27mm", (4.5, -11.0), 90, "W25Q128JV", "Winbond W25Q128JVSIQ",
            model="Package_SO.3dshapes/SOIC-8_5.3x5.3mm_P1.27mm.step", side="B", note="blackbox flash")
    b.place("C24", C04, (8.25, -11.0), 90, "100n", "X7R 0402", model=c04m, side="B")
    # MCU decoupling under it (bottom), VCAP, NRST, BOOT0
    for ref, at, rot_, val in (("C1", (2.75, 4.2), 90, "100n"), ("C2", (-4.0, 4.2), 90, "100n"), ("C3", (-4.2, -3.75), 0, "100n"),
                               ("C4", (3.25, -4.2), 90, "100n"), ("C5", (4.2, 2.25), 0, "1u"), ("C6", (-2.5, 4.2), 90, "2u2"),
                               ("C7", (-4.2, -2.25), 0, "2u2"), ("C8", (4.75, -2.75), 0, "100n")):
        b.place(ref, C04, at, rot_, val, "X7R 0402", model=c04m, side="B")
    b.place("R1", R04, (0.0, -7.6), 0, "10k", "RC0402FR-0710KL", model=r04m)           # BOOT0 pull-down
    b.place("SW1", "Button_Switch_SMD:SW_Push_1P1T_NO_CK_KMR2", (4.5, -13.5), 0, "BOOT", "C&K KMR211NGLFS",
            model="Button_Switch_SMD.3dshapes/SW_Push_1P1T_NO_CK_KMR2.step")
    # status LEDs
    b.place("D1", "LED_SMD:LED_0603_1608Metric", (9.0, -8.5), 0, "blue", "Kingbright APT1608QBC/D",
            model="LED_SMD.3dshapes/LED_0603_1608Metric.step")
    b.place("D2", "LED_SMD:LED_0603_1608Metric", (9.0, -10.5), 0, "green", "Kingbright APT1608SGC",
            model="LED_SMD.3dshapes/LED_0603_1608Metric.step")
    b.place("R2", R04, (11.5, -8.5), 0, "1k", "RC0402FR-071KL", model=r04m)
    b.place("R3", R04, (11.5, -10.5), 0, "1k", "RC0402FR-071KL", model=r04m)
    # battery sense divider to PC2
    b.place("R4", R04, (12.75, -6.6), 0, "10k", "RC0402FR-0710KL", model=r04m)
    b.place("R5", R04, (12.75, -6.6), 0, "1k", "RC0402FR-071KL", model=r04m, side="B")
    # power: VBAT (from the ESC) -> 5 V buck (bottom) -> 3.3 V LDO; USB VBUS -> 5 V through a Schottky
    b.place("U4", "Package_TO_SOT_SMD:SOT-23-6", (8.5, 7.75), 90, "LMR51420", "TI LMR51420YDDCR",
            model=P + "SOT-23-6.step", side="B")
    b.place("L1", "Inductor_SMD:L_Coilcraft_XAL4020-XXX", (8.0, 12.5), 0, "6u8", "Coilcraft XAL4020-682",
            model="Inductor_SMD.3dshapes/L_Coilcraft_XAL4020-XXX.step", side="B")
    b.place("C9", "Capacitor_SMD:C_1206_3216Metric", (11.75, 8.75), 90, "4u7 50V", "GRM31CR71H475KA12L",
            model="Capacitor_SMD.3dshapes/C_1206_3216Metric.step", side="B")
    b.place("C10", C04, (6.25, 8.75), 90, "100n", "X7R 0402", model=c04m, side="B")
    b.place("C11", "Capacitor_SMD:C_0805_2012Metric", (6.5, 16.0), 0, "22u 10V", "GRM21BR61A226ME44L",
            model="Capacitor_SMD.3dshapes/C_0805_2012Metric.step", side="B")
    b.place("R6", R04, (5.5, 6.0), 0, "100k", "RC0402FR-07100KL", model=r04m, side="B")
    b.place("R7", R04, (5.5, 4.75), 0, "13k7", "RC0402FR-0713K7L", model=r04m, side="B")
    b.place("U5", "Package_TO_SOT_SMD:SOT-23-5", (-6.5, 11.0), 0, "AP2112K-3.3", "Diodes AP2112K-3.3TRG1",
            model=P + "SOT-23-5.step")
    b.place("C12", C06, (-9.5, 11.0), 90, "1u", "X7R 0603", model=c06m)
    b.place("C13", C06, (-3.5, 11.0), 90, "1u", "X7R 0603", model=c06m)
    b.place("D3", "Diode_SMD:D_SOD-323", (-6.0, -8.25), 0, "BAT60A", "Infineon BAT60A", model="Diode_SMD.3dshapes/D_SOD-323.step", side="B")
    # USB-C (data + power for setup), on the right-hand edge
    b.place("J1", "Connector_USB:USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal", (-6.0, -14.6), 0, "USB-C",
            "GCT USB4105-GF-A", model="Connector_USB.3dshapes/USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal.step",
            overhang=True)
    b.place("R8", R04, (-10.25, -9.25), 0, "5k1", "RC0402FR-075K1L", model=r04m)
    b.place("R9", R04, (0.25, -9.0), 0, "5k1", "RC0402FR-075K1L", model=r04m)
    # connectors: ESC (bottom, facing the 4-in-1 below), receiver and VTX
    b.place("J2", "Connector_JST:JST_SH_SM08B-SRSS-TB_1x08-1MP_P1.00mm_Horizontal", (14.6, 0.0), 90, "SH 8p",
            "JST SM08B-SRSS-TB", model="Connector_JST.3dshapes/JST_SH_SM08B-SRSS-TB_1x08-1MP_P1.00mm_Horizontal.step",
            note="to the 4-in-1 ESC (mouth forward, the harness loops down to the ESC)")
    b.place("J3", "Connector_JST:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal", (-14.7, -6.5), 270, "SH 4p",
            "JST SM04B-SRSS-TB", model="Connector_JST.3dshapes/JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal.step",
            note="ELRS receiver")
    b.place("J4", "Connector_JST:JST_SH_SM06B-SRSS-TB_1x06-1MP_P1.00mm_Horizontal", (-14.6, 6.0), 270, "SH 6p",
            "JST SM06B-SRSS-TB", model="Connector_JST.3dshapes/JST_SH_SM06B-SRSS-TB_1x06-1MP_P1.00mm_Horizontal.step",
            note="HD VTX (power, MSP), mouth rearward")
    return b


def fc_nets(b):
    U = "U1"
    n = lambda name, pins, amps=0.01, volts=3.3: b.net(name, pins, amps=amps, volts=volts)
    n("GND", [(U, F4["VSS1"]), (U, F4["VSS2"]), (U, F4["VSSA"]), ("U2", "6"), ("C20", "2"), ("C21", "2"), ("C22", "2"),
              ("C23", "2"), ("U3", "4"), ("C24", "2")] + [(c, "2") for c in ("C1", "C2", "C3", "C4", "C5", "C6", "C7", "C8")]
      + [("R1", "2"), ("R5", "2"), ("U4", "2"), ("C9", "2"), ("C11", "2"), ("R7", "2"), ("U5", "2"), ("C12", "2"),
         ("C13", "2"), ("J1", "A1"), ("J1", "B12"), ("J1", "A12"), ("J1", "B1"), ("R8", "2"), ("R9", "2"), ("J2", "1"),
         ("J3", "1"), ("J4", "2"), ("J4", "5"), ("D1", "1"), ("D2", "1")], amps=1.5, volts=25.0)
    n("3V3", [(U, F4["VBAT"]), (U, F4["VDD1"]), (U, F4["VDD2"]), (U, F4["VDD3"]), (U, F4["VDD4"]), (U, F4["VDDA"]),
              ("U2", "5"), ("U2", "8"), ("C20", "1"), ("C21", "1"), ("U3", "8"), ("U3", "3"), ("U3", "7"), ("C24", "1"),
              ("C1", "1"), ("C2", "1"), ("C3", "1"), ("C4", "1"), ("C5", "1"), ("C8", "1"), ("U5", "5"), ("C13", "1"),
              ("SW1", "1"), ("R3", "1")], amps=0.3)                # (D2 through R3: the 3.3 V power LED)
    n("VBAT", [("J2", "2"), ("U4", "5"), ("U4", "4"), ("C9", "1"), ("R4", "1"), ("J4", "1")], amps=1.5, volts=25.2)
    n("5V", [("L1", "2"), ("C11", "1"), ("R6", "1"), ("U5", "1"), ("U5", "3"), ("C12", "1"), ("J3", "2"), ("D3", "1")],
      amps=1.5, volts=5.0)
    n("VBUS", [("J1", "A4"), ("J1", "B9"), ("J1", "B4"), ("J1", "A9"), ("D3", "2")], amps=0.5, volts=5.0)
    n("SW", [("U4", "6"), ("L1", "1"), ("C10", "2")], amps=1.5, volts=25.2)
    n("CB", [("U4", "1"), ("C10", "1")])
    n("FB", [("U4", "3"), ("R6", "2"), ("R7", "1")])
    n("VCAP1", [(U, F4["VCAP1"]), ("C6", "1")])
    n("VCAP2", [(U, F4["VCAP2"]), ("C7", "1")])
    n("BOOT0", [(U, F4["BOOT0"]), ("R1", "1"), ("SW1", "2")])
    n("OSC_IN", [(U, F4["OSC_IN"]), ("Y1", "1"), ("C22", "1")])
    n("OSC_OUT", [(U, F4["OSC_OUT"]), ("Y1", "3"), ("C23", "1")])
    n("GYRO_SCK", [(U, F4["PA5"]), ("U2", "13")])
    n("GYRO_MISO", [(U, F4["PA6"]), ("U2", "1")])
    n("GYRO_MOSI", [(U, F4["PA7"]), ("U2", "14")])
    n("GYRO_CS", [(U, F4["PA4"]), ("U2", "12")])
    n("GYRO_INT", [(U, F4["PC4"]), ("U2", "4")])
    n("FL_SCK", [(U, F4["PC10"]), ("U3", "6")])
    n("FL_MISO", [(U, F4["PC11"]), ("U3", "2")])
    n("FL_MOSI", [(U, F4["PC12"]), ("U3", "5")])
    n("FL_CS", [(U, F4["PA15"]), ("U3", "1")])
    n("USB_DM", [(U, F4["PA11"]), ("J1", "A7"), ("J1", "B7")])
    n("USB_DP", [(U, F4["PA12"]), ("J1", "A6"), ("J1", "B6")])
    n("CC1", [("J1", "A5"), ("R8", "1")])
    n("CC2", [("J1", "B5"), ("R9", "1")])
    n("VSENSE", [(U, F4["PC2"]), ("R4", "2"), ("R5", "1")])
    n("LED1", [(U, F4["PC14"]), ("R2", "1")])
    n("LED1K", [("R2", "2"), ("D1", "2")])
    n("LED2K", [("R3", "2"), ("D2", "2")])
    n("M1", [(U, F4["PB0"]), ("J2", "5")])
    n("M2", [(U, F4["PB1"]), ("J2", "6")])
    n("M3", [(U, F4["PA3"]), ("J2", "7")])
    n("M4", [(U, F4["PA2"]), ("J2", "8")])
    n("RX_TX", [(U, F4["PA9"]), ("J3", "4")])        # UART1: the ELRS receiver (CRSF)
    n("RX_RX", [(U, F4["PA10"]), ("J3", "3")])
    n("VTX_TX", [(U, F4["PC6"]), ("J4", "4")])       # UART6: the HD VTX (MSP DisplayPort OSD)
    n("VTX_RX", [(U, F4["PC7"]), ("J4", "3")])


def fc_route(b):
    probs = []
    b.corridor = 0.4
    b.fanout(width=0.1)
    b.via("GND", (10.4, 1.25), 0.3, 0.6)                      # the crystal's load caps to the ground plane
    b.via("GND", (10.4, -4.25), 0.3, 0.6)
    order = ["GYRO_SCK", "GYRO_MISO", "GYRO_MOSI", "GYRO_CS", "GYRO_INT", "M1", "M2", "M3", "M4", "OSC_IN", "OSC_OUT", "USB_DM", "USB_DP",
             "FL_SCK", "FL_MISO", "FL_MOSI", "FL_CS", "VCAP1", "VCAP2", "RX_TX", "RX_RX",
             "VTX_TX", "VTX_RX", "VSENSE", "LED1", "LED1K", "LED2K", "BOOT0", "CC1", "CC2", "CB", "FB"]
    for nm in order[:9]:
        probs += route(b, nm, width=0.1)
    probs += route(b, "3V3", width=0.2)
    for nm in order[9:]:
        probs += route(b, nm, width=0.1)
    probs += route(b, "SW", width=0.5)
    probs += route(b, "VBUS", width=0.3)
    probs += route(b, "VBAT", width=0.4, only=[p for p in b.nets["VBAT"]["pins"][1:] if p[0] != "R4"])
    probs += route(b, "VBAT", width=0.2, amps=0.01, only=[("R4", "1")])
    probs += route(b, "5V", width=0.4)
    probs += route(b, "GND", width=0.2, amps=0.3, only=[p for p in b.nets["GND"]["pins"]][1:])
    b.stitch("GND", [(-17.5, -17.5), (17.5, -17.5), (17.5, 17.5), (-17.5, 17.5)], pitch=1.5)
    return probs


def fc_build():
    b = fc_board()
    fc_nets(b)
    b.pour("GND", "B", [(-18.5, -18.5), (18.5, -18.5), (18.5, 18.5), (-18.5, 18.5)], amps=1.5)
    b.pour("GND", "F", [(-18.5, -18.5), (18.5, -18.5), (18.5, 18.5), (-18.5, 18.5)], amps=1.5)
    rp = fc_route(b)
    return b, rp


# ---- the stack: 4-in-1 ESC on the bottom plate, the FC over it, the HD VTX on top; M3 through soft grommets ----------
Z_ESC = T_BOT + 3.5                 # (its bottom-side parts hang 2.5 mm under it)
Z_FC = Z_ESC + 1.6 + 6.4            # (the FC's bottom parts over the ESC's top ones)
Z_VTX = Z_FC + 1.6 + 4.9
ESC_B, _ep = esc_board()
esc_nets(ESC_B)
pour_all(ESC_B, _ep)
ESC_B.silk_text = [("PROMETHEUS 4-IN-1", (-26.0, 4.0), 1.6, 90.0), ("6S  4x40A", (-23.6, 4.0), 1.3, 90.0)]
ESC_ROUTE_PROBLEMS = cached_route(ESC_B, lambda b_: esc_route(b_, _ep), tag="fpv-esc-r1")
FC_B = fc_board()
fc_nets(FC_B)
FC_B.pour("GND", "B", [(-18.5, -18.5), (18.5, -18.5), (18.5, 18.5), (-18.5, 18.5)], amps=1.5)
FC_B.pour("GND", "F", [(-18.5, -18.5), (18.5, -18.5), (18.5, 18.5), (-18.5, 18.5)], amps=1.5)
FC_B.silk_text = [("PROMETHEUS F405", (0.0, 15.6), 1.5, 0.0), ("ICM-42688-P", (0.0, -16.3), 1.0, 0.0)]
FC_ROUTE_PROBLEMS = cached_route(FC_B, fc_route, tag="fpv-fc-r1")
PCBS = {"esc": ESC_B, "fc": FC_B}
parts.update(ESC_B.parts(Z_ESC))
parts.update(FC_B.parts(Z_FC))
b_ = Pos(STACK_X, 0, Z_VTX) * extrude(RectangleRounded(36.0, 36.0, 3.0), 1.2)
for sx in (-1, 1):
    for sy in (-1, 1):
        b_ -= zcyl(2.0, Z_VTX - 0.1, 1.4, STACK_X + sx * STACK / 2, sy * STACK / 2)
parts["vtx"] = b_
STACK_TOP = Z_VTX + 1.2
for k, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)], 1):
    x, y = STACK_X + sx * STACK / 2, sy * STACK / 2
    post = screw_up(x, y, 0.0, STACK_TOP + 2.0, head_h=2.0)
    for z0, z1 in ((T_BOT, Z_ESC), (Z_ESC + 1.6, Z_FC), (Z_FC + 1.6, Z_VTX)):
        post += zcyl(2.6, z0, z1 - z0, x, y)                       # nylon spacers
    for z0 in (Z_ESC, Z_FC, Z_VTX):                                 # the silicone grommet in each board's 4 mm hole
        post += zcyl(1.98, z0, 1.6 if z0 != Z_VTX else 1.2, x, y)
    post += zcyl(2.75, STACK_TOP, 2.4, x, y)                       # nylon nut
    parts[f"stack_screw_{k}"] = post
parts["camera"] = Pos(CAM_X, 0, CAM_Z) * Rot(0, -CAM_TILT, 0) * Pos(CAM_DEPTH / 2, 0, 0) * camera()
batt = Box(*BATT, align=CM)
batt = safe_fillet(batt, batt.edges(), 3.0)
parts["battery"] = Pos(BATT_X, 0, Z_TOP0 + T_TOP + 0.6) * batt


# =====================================================================================================================
# PERIPHERALS: HD VTX, receiver, antennas, the XT60 pigtail and its cap (drawn from the makers' outlines, ASSUMED)
# =====================================================================================================================
def _d_prof(hx, hy, ch):
    return Polygon((-hx, -hy), (hx, -hy), (hx, hy - ch), (hx - ch, hy), (-hx + ch, hy), (-hx, hy - ch), align=None)


def xt60_mated():
    """AMASS XT60, mated, along its own z: the male plug (on the ESC pigtail, below) and the female (on the battery
    lead, above), 15.5 x 8.0 D-profile, grip ribs, the seam between them (AMASS outline; body length ASSUMED)"""
    body = extrude(_d_prof(7.75, 4.0, 2.0), 15.0) + Pos(0, 0, 14.99) * extrude(_d_prof(7.35, 3.6, 1.8), 1.0) + \
        Pos(0, 0, 15.99) * extrude(_d_prof(7.75, 4.0, 2.0), 15.0)
    for z in (3.0, 5.0, 26.0, 28.0):
        body -= Pos(0, 0, z) * (Box(17.0, 9.0, 0.8, align=C) - extrude(_d_prof(7.3, 3.55, 1.8), 0.8, both=True))
    return Pos(0, 0, -15.5) * body


XT60_C = (-62.0, -6.0, 40.0)                     # the mated XT60 behind the stack, upright, its long side (and pins) across y
XT60_PIN = {"pos": XT60_C[1] + 3.6, "neg": XT60_C[1] - 3.6}   # (7.2 mm pin pitch)
parts["xt60"] = Pos(*XT60_C) * Rot(0, 0, 90) * xt60_mated()
CAP_C = (-40.0, -9.3, T_BOT + 5.0)               # the 1000 uF 35 V low-ESR cap on the ESC's battery pads, lying back
cap = Rot(0, 90, 0) * (Cylinder(5.0, 20.0, align=C) - Pos(0, 0, 9.6) * Cylinder(4.2, 1.0, align=CM))
parts["cap_bulk"] = Pos(*CAP_C) * cap

# HD VTX on top of the stack: board, finned heatsink, the antenna connector (rear), MSP / power port (rear left)
VTX_TOP = Z_VTX + 1.2
hs = Pos(STACK_X + 1.0, 0, VTX_TOP) * extrude(RectangleRounded(23.0, 23.0, 1.5), 1.6)
for k in range(7):
    hs += Pos(STACK_X + 1.0 - 9.0 + 3.0 * k, 0, VTX_TOP + 1.59) * Box(1.2, 23.0, 3.4, align=CM)
parts["vtx_heatsink"] = hs
parts["vtx_port"] = Pos(-15.2, 6.0, VTX_TOP) * Rot(0, 0, 270) * kicad(
    "Connector_JST.3dshapes/JST_SH_SM06B-SRSS-TB_1x06-1MP_P1.00mm_Horizontal.step")
VTX_ANT_PT = (-14.5, -2.0, VTX_TOP)
parts["vtx_ufl"] = Pos(*VTX_ANT_PT) * Cylinder(1.3, 1.25, align=CM)

# TPU antenna mount, slid down the two rear standoffs: the VTX antenna's boss angled up and back on its rear face, two
# tubes holding the receiver's two antennas in a V; the receiver is taped under it, its two U.FL leads and the VTX
# pigtail run in channels printed through the block
AM_X, AM_Z = SO_PTS[2][0], (19.0, 29.0)
AM_BACK = AM_X - 6.5                                      # the block's rear face
am = Pos(AM_X - 2.0, 0, AM_Z[0]) * extrude(RectangleRounded(9.0, 2 * (SO_PTS[2][1] + 4.0), 4.0), AM_Z[1] - AM_Z[0])
ANT_A = 30.0
_ant_o = Vector(AM_X - 6.0, 7.0, 25.5)
_ant_dir = Vector(-math.cos(math.radians(ANT_A)), 0, math.sin(math.radians(ANT_A)))
_ant_pl = Plane(origin=_ant_o, z_dir=_ant_dir)
am += _ant_pl * Cylinder(5.5, 6.0, align=C)
RXT = []                                                  # the two receiver antenna tubes: 55 deg out, 55 deg up
for s in (-1, 1):
    az, el = math.radians(55.0), math.radians(55.0)
    d = Vector(-math.cos(az) * math.cos(el), s * math.sin(az) * math.cos(el), math.sin(el))
    pl = Plane(origin=(AM_BACK, s * 17.0, 24.0), z_dir=d)
    RXT.append(pl)
    am += pl * Pos(0, 0, 3.0) * Cylinder(2.6, 10.0, align=C)
for (x, y) in (SO_PTS[2], SO_PTS[3]):
    am -= zcyl(2.6, AM_Z[0] - 0.1, AM_Z[1] - AM_Z[0] + 0.2, x, y)
am -= _ant_pl * (Pos(0, 0, -0.75) * Cylinder(3.3, 3.5, align=C) + Pos(0, 0, 2.75) * Cylinder(4.1, 3.5, align=C))
for pl in RXT:
    am -= pl * Pos(0, 0, 3.0) * Cylinder(1.3, 10.2, align=C)
parts["antenna_mount"] = am
ANT_L = 26.0                                              # HD stubby (ASSUMED): 8 mm, 26 mm, on a 1.37 mm pigtail
parts["vtx_antenna"] = _ant_pl * (Pos(0, 0, -0.5) * Cylinder(3.2, 3.0, align=C)
                                  + Pos(0, 0, 1.0) * Cylinder(4.0, ANT_L, align=CM)
                                  + Pos(0, 0, 1.0 + ANT_L) * Sphere(4.0))
for i, pl in enumerate(RXT, 1):                           # each antenna: its coax in heat-shrink, then the bare 31 mm element
    parts[f"rx_whip_{i}"] = pl * (Pos(0, 0, -1.0) * Cylinder(1.25, 9.0, align=CM)
                                  + Pos(0, 0, 7.99) * Cylinder(0.75, 23.0, align=CM))

# receiver (ExpressLRS 2.4 GHz diversity, ASSUMED 16 x 11 x 3.2): taped under the mount, clear of the motor leads
RX_C = (AM_X - 2.0, 8.5, AM_Z[0])
rx = Box(11.0, 16.0, 3.2, align=(Align.CENTER, Align.CENTER, Align.MAX))
rx = safe_fillet(rx, rx.edges().filter_by(Axis.Z), 1.0)
parts["receiver"] = Pos(*RX_C) * rx

# battery strap (two 20 mm Kevlar straps round the pack and under the top plate, through its slots); grip pad under it
BAT_Z0 = Z_TOP0 + T_TOP + 0.6
parts["grip_pad"] = Pos(BATT_X, 0, Z_TOP0 + T_TOP) * extrude(RectangleRounded(BATT[0] - 6.0, BATT[1] - 4.0, 3.0), 0.6)
_ST_IN, _ST_OUT = BATT[1] / 2 + 0.8, BATT[1] / 2 + 2.1     # inside the 17.75..21.25 slots
for i, sx in enumerate((-1, 1), 1):
    xs = BATT_X + sx * 18.0
    z0, z1 = Z_TOP0 - 1.2, BAT_Z0 + BATT[2] + 1.3
    outer = Pos(xs, 0, z0) * Box(STRAP_W - 1.0, 2 * _ST_OUT, z1 - z0, align=CM)
    inner = Pos(xs, 0, Z_TOP0) * Box(STRAP_W + 1.0, 2 * _ST_IN, BAT_Z0 + BATT[2] + 0.1 - Z_TOP0, align=CM)
    parts[f"strap_{i}"] = outer - inner - Pos(xs, 0, Z_TOP0) * Box(STRAP_W + 1.0, 2 * _ST_IN, T_TOP, align=CM)

# =====================================================================================================================
# WIRING: every lead routed and modelled
# =====================================================================================================================
M_OD = 2.3                                               # 18 AWG silicone motor leads (20 AWG is 0.4 A short of the peak)
LP = M_OD + 0.15                                         # three abreast
PADZ = Z_ESC + 1.6 + 0.105                               # the ESC's pad surface (3 oz copper)
ESC_BOX = (-29.0, 25.0, -23.0, 23.0)                     # the ESC's outline (esc_board)


def esc_pad(m, j):
    k = {v_: k_ for k_, v_ in CH_MOTOR.items()}[m]
    return rot((COLS[j], Y_PAD), k), rot((0.0, 1.0), k)    # the pad, and outward


def _edge(p, o):
    """distance from a pad to the board edge, outward"""
    return min([ESC_BOX[1] - p[0]] * (o[0] > 0.5) + [p[0] - ESC_BOX[0]] * (o[0] < -0.5) +
               [ESC_BOX[3] - p[1]] * (o[1] > 0.5) + [p[1] - ESC_BOX[2]] * (o[1] < -0.5))


# where each motor's bundle turns to run along the board edge (motor 2's passes inside its standoff, motor 3's outside)
LANE_START = {1: (-30.0, None), 4: (30.0, None), 2: (None, -25.0), 3: (None, 25.0)}
LANE_DC = {2: 8.25, 3: 21.85}                             # the middle lane's distance out from the pads (default edge + 8.5)


def motor_leads(m):
    """motor m's three leads as one bundle: out of the base on the arm's top, along the arm three abreast, turning to
    run along the board edge, each peeling off where its pad is (the nearest pad takes the lane nearest the board, so
    no two cross), up over the edge onto the pad"""
    a = math.radians(MOTORS[m])
    u = (-math.cos(a), -math.sin(a))                      # inward along the arm
    mx, my = motor_xy(m)
    zw = T_BOT + M_OD / 2
    pads = [esc_pad(m, j) for j in range(3)]
    (px0, py0), o = pads[1]
    e = _edge((px0, py0), o)
    dc = LANE_DC.get(m, e + 6.0 + LP)
    sx, sy = LANE_START[m]
    S = (px0 + o[0] * dc if sx is None else sx, py0 + o[1] * dc if sy is None else sy, zw)
    # travel along the edge, towards the pads
    t = (-o[1], o[0]) if ((pads[0][0][0] - S[0]) * -o[1] + (pads[0][0][1] - S[1]) * o[0]) > 0 else (o[1], -o[0])
    F = (S[0] + t[0] * 120.0, S[1] + t[1] * 120.0, zw)
    centre = [(mx + u[0] * 14.2, my + u[1] * 14.2, T_BOT + 1.6), (mx + u[0] * 19.0, my + u[1] * 19.0, zw),
              (mx + u[0] * (R_MOTOR - 52.0), my + u[1] * (R_MOTOR - 52.0), zw), S, F]
    left_in = (-t[1] * -o[0] + t[0] * -o[1]) > 0           # is the board on the bundle's left?
    order = sorted(range(3), key=lambda j: (pads[j][0][0] - S[0]) * t[0] + (pads[j][0][1] - S[1]) * t[1])
    routes = {}
    for lane, j in enumerate(order):
        dl = (1 - lane) * LP * (1 if left_in else -1)
        off = offset_route(centre, dl)
        (px, py), _ = pads[j]
        s_ = off[3]
        d_ = (px - s_[0]) * t[0] + (py - s_[1]) * t[1]
        T = (s_[0] + t[0] * d_, s_[1] + t[1] * d_, zw)
        routes[j] = off[:4] + [T, (px + o[0] * (e + 1.0), py + o[1] * (e + 1.0), PADZ + M_OD / 2 + 1.2),
                               (px, py, PADZ + M_OD / 2)]
    return routes


LEADS = {}
for m in MOTORS:
    for j, rt in motor_leads(m).items():
        LEADS[(m, j)] = rt
        parts[f"lead_m{m}_{'abc'[j]}"] = cable(rt, od=M_OD)
    # a zip tie round the arm and its three leads, 34 mm in from the motor, its head under the arm
    a = math.radians(MOTORS[m])
    mx, my = motor_xy(m)
    r_t = 34.0
    c = (mx - math.cos(a) * r_t, my - math.sin(a) * r_t)
    pl = Plane(origin=(c[0], c[1], 0.0), x_dir=(math.sin(a), -math.cos(a), 0.0), z_dir=(-math.cos(a), -math.sin(a), 0.0))
    sec = bottom_plate & (pl * Box(80.0, 40.0, 0.4, align=C))
    hw = max(abs(pl.to_local_coords(v_).X) for v_ in sec.vertices()) + 0.05
    parts[f"tie_m{m}"] = zip_tie(pl, [("rect", (-hw, -0.05), (hw, T_BOT + 0.05))] +
                                  [("circle", ((i - 1) * LP, T_BOT + M_OD / 2), M_OD / 2 + 0.06) for i in range(3)],
                                  head_at=(0.0, -3.0))

# the ESC's battery pigtail: 12 AWG pair off its rear pads, past the bulk cap under the antenna mount, up into the
# XT60's male half
P_OD = 4.0
_xb = XT60_C[2] - 15.5                                   # the XT60's pin ends (male side, down)
PIG = {}
for nm, (py, yp) in {"pig_pos": (-6.0, XT60_PIN["pos"]), "pig_neg": (-12.6, XT60_PIN["neg"])}.items():
    PIG[nm] = [(-25.8, py, PADZ + P_OD / 2), (-28.5, py, 16.2), (-48.0, py, 16.8),
               (XT60_C[0], yp, 12.5), (XT60_C[0], yp, _xb)]
    parts[nm] = cable(PIG[nm], od=P_OD, bend_r=5.0)
# the pack's own lead, out of its rear face, down into the XT60's female half
_bx0 = BATT_X - BATT[0] / 2
_xt = XT60_C[2] + 15.5
BLEAD = {}
for nm, (yb, yp) in {"batt_pos": (-5.5, XT60_PIN["pos"]), "batt_neg": (-12.5, XT60_PIN["neg"])}.items():
    BLEAD[nm] = [(_bx0, yb, BAT_Z0 + 8.0), (_bx0 - 8.0, yb, BAT_Z0 + 8.0), (XT60_C[0], yp, _xt + 14.5), (XT60_C[0], yp, _xt)]
    parts[nm] = cable(BLEAD[nm], od=P_OD, bend_r=5.0)

# FC <-> ESC harness (8 x 28 AWG in one braid): out of the FC's front port, an S down into the ESC's port
H_OD = 2.2
_fcj = Z_FC + 1.6 + 1.5
_whip_base = [pl.from_local_coords((0, 0, -1.0)) for pl in RXT]
_rxp = [pl.from_local_coords((0, 0, -2.5 / pl.z_dir.Z)) for pl in RXT]       # where each lead turns into its tube
HARN = {
    "harness_esc": [(17.6, 0.0, _fcj), (21.0, 0.0, _fcj), (23.0, 6.0, Z_ESC + 1.6 + 11.0), (22.3, 9.4, Z_ESC + 1.6 + 7.0),
                    (22.3, 9.4, Z_ESC + 1.6 + 4.6)],
    # FC -> receiver (4 wires): out of the rear-right port, back and down to the receiver's front edge
    "harness_rx": [(-17.9, -6.5, _fcj), (-21.0, -6.5, _fcj), (-28.0, 3.0, RX_C[2] - 1.6), (RX_C[0] + 5.5, 3.0, RX_C[2] - 1.6)],
    # FC -> VTX (power + MSP, 6 wires): out of the rear-left port, a loop up into the VTX's port
    "harness_vtx": [(-17.9, 6.0, _fcj), (-21.0, 6.0, _fcj), (-22.0, 6.0, VTX_TOP + 1.5), (-17.9, 6.0, VTX_TOP + 1.5)],
    # camera coax (the HD camera's MIPI cable) from the VTX's front edge to the camera's back
    "cam_coax": [(17.5, 0.0, VTX_TOP + 0.72), (24.0, 0.0, VTX_TOP + 0.72),
                 tuple((Pos(CAM_X, 0, CAM_Z) * Rot(0, -CAM_TILT, 0) * Pos(-CAM_DEPTH / 2 - 3.0, 0, 0)).position),
                 tuple((Pos(CAM_X, 0, CAM_Z) * Rot(0, -CAM_TILT, 0) * Pos(-CAM_DEPTH / 2 + 0.05, 0, 0)).position)],
    # VTX antenna pigtail (1.37 coax) from its U.FL, back into the mount's front face and along its channel to the antenna
    "vtx_pigtail": [(VTX_ANT_PT[0], VTX_ANT_PT[1], VTX_ANT_PT[2] + 1.25), (VTX_ANT_PT[0], VTX_ANT_PT[1], VTX_ANT_PT[2] + 3.5),
                    (-26.0, 6.0, 26.5), (AM_X + 4.5, 7.0, 26.5),
                    tuple(_ant_pl.from_local_coords((0, 0, -8.0))), tuple(_ant_pl.from_local_coords((0, 0, -2.0)))],
    # the receiver's two antenna leads (1.13 coax): off its top, up the mount's channels into the tubes
    "rx_coax_2": [(_rxp[1].X, _rxp[1].Y, AM_Z[0]), tuple(_rxp[1]), tuple(_whip_base[1])],
    "rx_coax_1": [(-38.0, 2.5, AM_Z[0]), (-38.0, 2.5, AM_Z[0] + 1.5), (-40.0, -12.0, AM_Z[0] + 1.5),
                  tuple(_rxp[0]), tuple(_whip_base[0])],
}
H_ODS = {"harness_esc": H_OD, "harness_rx": 1.8, "harness_vtx": 2.0, "cam_coax": 1.4, "vtx_pigtail": 1.4,
         "rx_coax_1": 1.2, "rx_coax_2": 1.2}
_BEND = {"vtx_pigtail": 2.8, "rx_coax_1": 1.4, "rx_coax_2": 1.4}
for nm, rt in HARN.items():
    parts[nm] = cable(rt, od=H_ODS[nm], bend_r=_BEND.get(nm))
for nm, gap in (("vtx_pigtail", 0.6), ("rx_coax_1", 0.2), ("rx_coax_2", 0.2)):   # their channels through the TPU mount
    parts["antenna_mount"] = parts["antenna_mount"] - cable(HARN[nm], od=H_ODS[nm] + gap, bend_r=_BEND[nm])

CARBON = ["bottom_plate", "top_plate", "cam_plate_l", "cam_plate_r"]
PRINTED = ["antenna_mount"]
for _n in ("bottom_plate", "top_plate"):                    # cut carbon is sanded: outside edges 0.4 x 45, the slots
    parts[_n] = edge_break(parts[_n], 0.4, chamfer=True,     # the side plates key into crisp (the side plates stay
                           keep=touching(*(parts[m] for m in CARBON if m != _n)))   # square: their chamfers would run
#                                                              out into the sharp seat edge, a corner no cutter makes)
parts["antenna_mount"] = edge_break(parts["antenna_mount"], 1.0)   # moulded-looking TPU, no saw-cut edges
FASTENERS = [n for n in parts if n.startswith(("screw", "standoff", "stack_screw", "tie_"))]
PCB_PARTS = [n for n in parts if n.startswith(("esc_", "fc_"))]
CABLES = [n for n in parts if n.startswith(("lead_", "pig_", "batt_", "harness_", "cam_coax", "vtx_pigtail", "rx_coax"))]
PURCHASED = [n for n in parts if n not in CARBON + PRINTED]
FEATURE_PURPOSE = {
    "bottom_plate": [{"d": 7.2, "for": "clearance for each motor's shaft e-clip under the arm"}] +
                    [{"at": [sx * 48.8, sy * 48.8, 0.0], "for": "arm lightening window (carbon plate)"}
                     for sx in (-1, 1) for sy in (-1, 1)] +
                    [{"at": [0.0, 0.0, 0.0], "for": "lightening under the stack, clear of the ESC's bottom-side parts"}],
    "top_plate": [{"at": [-1.8, 0.0, 32.0], "for": "lightening slot under the battery"}],
    "cam_plate_l": [{"at": [41.5, 12.0, 15.3], "for": "camera uptilt arc slot (M2 screw, 15-45 deg)"}],
    "cam_plate_r": [{"at": [41.5, -10.0, 15.3], "for": "camera uptilt arc slot (M2 screw, 15-45 deg)"}]}
# the antenna mount is loaded on the bench (receiver taped under it, antennas and pigtail threaded through) before it
# slides down the rear standoffs
ASSEMBLY = [["antenna_mount", "receiver", "rx_coax_1", "rx_coax_2", "rx_whip_1", "rx_whip_2", "vtx_antenna"]]
MOTION = {"param": "PROP_DEG", "range": [0.0, 120.0], "steps": 3, "unit": "deg"}
PROCESS = {n: "cnc3" for n in CARBON}
MATERIALS = {**{n: "3K carbon fibre plate" for n in CARBON}, **{n: "steel / 7075 aluminium" for n in FASTENERS},
             "antenna_mount": "TPU 95A", **{n: "nylon 6/6" for n in parts if n.startswith("tie_")},
             **{n: "silicone-jacketed copper" for n in CABLES}, "esc_pcb": "FR4", "fc_pcb": "FR4",
             "esc_copper_top": "copper under solder mask", "esc_copper_bottom": "copper under solder mask",
             "esc_pads_top": "copper, ENIG", "fc_copper_top": "copper under solder mask",
             "fc_copper_bottom": "copper under solder mask", "fc_pads_top": "copper, ENIG", "vtx_heatsink": "6061 aluminium",
             "strap_1": "Kevlar-reinforced rubber", "strap_2": "Kevlar-reinforced rubber", "grip_pad": "silicone rubber"}
DENSITY = {**{n: 1.55 for n in CARBON}, **{n: 7.85 for n in parts if n.startswith("screw")},
           **{n: 2.8 for n in parts if n.startswith("standoff")}, **{n: 3.0 for n in parts if n.startswith("stack_screw")},
           **{n: 1.14 for n in parts if n.startswith("tie_")}, "antenna_mount": 1.21, **{n: 2.6 for n in CABLES},
           "esc_pcb": 1.85, "fc_pcb": 1.85, "esc_copper_top": 8.96, "esc_copper_bottom": 8.96, "esc_pads_top": 8.96,
           "fc_copper_top": 8.96, "fc_copper_bottom": 8.96, "fc_pads_top": 8.96, "vtx_heatsink": 2.7,
           "strap_1": 1.2, "strap_2": 1.2, "grip_pad": 1.2}
MASSES = {**{f"motor_{k}": 32.0 for k in MOTORS}, **{f"prop_{k}": 4.3 for k in MOTORS}, "esc_parts": 7.0,
          "fc_parts": 2.5, "vtx": 6.0, "vtx_port": 0.2, "vtx_ufl": 0.1, "camera": 6.5, "battery": 185.0, "xt60": 5.5,
          "cap_bulk": 3.0, "receiver": 1.5, "vtx_antenna": 3.5, "rx_whip_1": 0.3, "rx_whip_2": 0.3}
_CF, _OR, _GR, _BLK, _AL = "#2b2d31", "#ff6a00", "#3a3d42", "#18191b", "#b8bcc2"
COLORS = {**{n: _CF for n in CARBON}, **{f"motor_{k}": _GR for k in MOTORS}, **{f"prop_{k}": _OR for k in MOTORS},
          **{n: "#5a5e63" for n in FASTENERS}, **{f"standoff_{k}": _OR for k in range(1, 5)},
          **{n: "#151515" for n in parts if n.startswith("tie_")},
          "vtx": "#1e2a44", "vtx_heatsink": "#2b2e33", "vtx_port": "#e9e4d8", "vtx_ufl": "#c9a640", "camera": _BLK,
          "battery": "#3b4250", "xt60": "#f2c41a", "cap_bulk": "#20242a", "receiver": "#2c6bd6", "antenna_mount": _OR,
          "vtx_antenna": _BLK, "rx_whip_1": "#e8e8e8", "rx_whip_2": "#e8e8e8", "grip_pad": "#141414",
          "strap_1": "#b3261e", "strap_2": "#b3261e", "esc_pcb": "#15171a", "esc_copper_top": "#22262b",
          "esc_copper_bottom": "#22262b", "esc_pads_top": "#d9b44a", "esc_parts": "#2a2b2f", "fc_pcb": "#15171a",
          "fc_copper_top": "#22262b", "fc_copper_bottom": "#22262b", "fc_pads_top": "#d9b44a", "fc_parts": "#2a2b2f",
          **{n: "#1b1b1b" for n in parts if n.startswith("lead_m")},
          "pig_pos": "#c62828", "pig_neg": "#1b1b1b", "batt_pos": "#c62828", "batt_neg": "#1b1b1b",
          "harness_esc": "#2b2b2b", "harness_rx": "#2b2b2b", "harness_vtx": "#2b2b2b", "cam_coax": "#7a6a50",
          "vtx_pigtail": "#3a3a3a", "rx_coax_1": "#3a3a3a", "rx_coax_2": "#3a3a3a"}
_BOARD = ["esc_pads_top", "esc_copper_top", "esc_parts"]
_FCB = ["fc_pads_top", "fc_copper_top", "fc_parts"]
JOINS = [[f"prop_{k}", f"motor_{k}", "screwed (M5 nyloc prop nut on the shaft, modelled with the prop)"] for k in MOTORS] + \
        [["cam_plate_l", "bottom_plate", "press fit (two tabs keyed in its slots, clamped by the top plate)"],
         ["cam_plate_r", "bottom_plate", "press fit (two tabs keyed in its slots, clamped by the top plate)"],
         ["camera", "cam_plate_l", "screwed (M2 pivot + M2 in the uptilt slot, each side)"],
         ["battery", "top_plate", "strap (two 20 mm Kevlar battery straps through the slots, on a grip pad)"],
         ["grip_pad", "top_plate", "glue (self-adhesive)"], ["strap_1", "top_plate", "press fit (through its two slots)"],
         ["strap_2", "top_plate", "press fit (through its two slots)"],
         ["esc_pcb", "stack_screw_1", "press fit (silicone grommets on the four M3 stack screws)"],
         ["fc_pcb", "stack_screw_1", "press fit (silicone grommets on the four M3 stack screws)"],
         ["vtx", "stack_screw_1", "press fit (silicone grommets on the four M3 stack screws)"],
         ["vtx_heatsink", "vtx", "glue (thermal pad, two M2 screws not modelled)"], ["vtx_port", "vtx", "weld (soldered)"],
         ["vtx_ufl", "vtx", "weld (soldered)"], ["receiver", "antenna_mount", "glue (foam tape under the TPU mount)"],
         ["antenna_mount", "standoff_3", "press fit (slid down the two rear standoffs, clamped by the top plate)"],
         ["vtx_antenna", "antenna_mount", "press fit (the TPU boss grips its pigtail)"],
         ["rx_whip_1", "antenna_mount", "press fit (in its tube)"], ["rx_whip_2", "antenna_mount", "press fit (in its tube)"],
         ["cap_bulk", "esc_pads_top", "weld (legs soldered to the battery pads)"], ["xt60", "pig_pos", "weld (soldered)"],
         ["pig_pos", "esc_pads_top", "weld (soldered to the battery pads)"], ["pig_neg", "esc_pads_top", "weld (soldered)"],
         ["pig_neg", "xt60", "weld (soldered)"], ["batt_pos", "battery", "weld (the pack's lead)"],
         ["batt_neg", "battery", "weld (the pack's lead)"], ["batt_pos", "xt60", "weld (soldered female half)"],
         ["batt_neg", "xt60", "weld (soldered female half)"],
         ["harness_esc", "esc_parts", "press fit (JST-SH in the ESC's port)"], ["harness_esc", "fc_parts", "press fit (JST-SH)"],
         ["harness_rx", "fc_parts", "press fit (JST-SH)"], ["harness_rx", "receiver", "weld (soldered pads)"],
         ["harness_vtx", "fc_parts", "press fit (JST-SH)"], ["harness_vtx", "vtx_port", "press fit (JST-SH)"],
         ["cam_coax", "camera", "press fit (its MIPI coax plug)"], ["cam_coax", "vtx", "press fit (its MIPI coax plug)"],
         ["vtx_pigtail", "vtx_ufl", "press fit (U.FL)"], ["vtx_pigtail", "vtx_antenna", "weld (the antenna's own pigtail)"],
         ["rx_coax_1", "receiver", "press fit (U.FL)"], ["rx_coax_1", "rx_whip_1", "weld (the antenna's own lead)"],
         ["rx_coax_2", "receiver", "press fit (U.FL)"], ["rx_coax_2", "rx_whip_2", "weld (the antenna's own lead)"]] + \
        [[n, n.split("_")[0] + "_pcb", "weld (plated copper on the board)"] for n in parts
         if n.startswith(("esc_", "fc_")) and ("copper" in n or "pads" in n)] + \
        [[f"lead_m{m}_{c}", f"motor_{m}", "weld (the motor's own lead)"] for m in MOTORS for c in "abc"] + \
        [[f"lead_m{m}_{c}", "esc_pads_top", "weld (soldered to its phase pad)"] for m in MOTORS for c in "abc"]
# for its flight sim (motors, props, IMU), which lives in the private drone-flight repository
FLIGHT = {"motors": [{"part": f"motor_{k}", "pos": [*motor_xy(k), M_TOP + 1.2 + HUB_H / 2], "spin": SPIN[k]}
                     for k in sorted(MOTORS)],
          "prop_d_in": PROP_D / 25.4, "thrust_max_N": 14.5, "k_torque": 0.012, "motor_tau_s": 0.025, "idle": 0.05,
          "cell_count": 6, "imu": [STACK_X + 1.5, 10.75, Z_FC], "drag_coef": [0.010, 0.010, 0.025]}

# ---------------------------------------------------------------------------------------------------------------------
# ELECTRICAL: the power tree and its ratings (vendor-typical values, ASSUMED)
# ---------------------------------------------------------------------------------------------------------------------
_ESC_T = ["esc_pads_top", "esc_copper_top", "esc_parts", "esc_pcb"]


def _w(a, b, gauge, cab, rt, od, **kw):
    return {"from": a, "to": b, "gauge": gauge, "length_mm": cable_length(rt), "route": rt, "cable": cab, "od_mm": od,
            **kw}


_comps = {
    "battery": {"kind": "battery", "part": "battery", "chem": "lipo", "cells": 6, "capacity_mAh": 1100, "c_cont": 100,
                "c_burst": 150, "limit_A": 100},                       # Betaflight current limit (punches last < 1 s)
    "xt60": {"kind": "connector", "type": "XT60", "part": "xt60", "cont_A": 60.0, "burst_A": 120.0},   # AMASS XT60H (ASSUMED)
    "esc": {"kind": "esc", "part": "esc_pcb", "v_in": [12.0, 26.0], "channels": 4, "cont_A": 40, "burst_A": 50},
    **{f"motor_{m}": {"kind": "motor", "part": f"motor_{m}", "v_in": [7.0, 26.0], "max_A": 32.0, "avg_A": 8.0}
       for m in MOTORS},
    "fc": {"kind": "load", "part": "fc_pcb", "v_in": [7.0, 26.0], "A": 0.05},
    "fc_5v": {"kind": "regulator", "part": "fc_pcb", "v_in": [7.0, 26.0], "v_out": 5.0, "max_A": 2.0, "eff": 0.88},
    "fc_3v3": {"kind": "regulator", "part": "fc_parts", "v_in": [4.3, 6.0], "v_out": 3.3, "max_A": 0.6, "eff": 0.66},
    "mcu": {"kind": "load", "part": "fc_parts", "v_in": [3.0, 3.6], "A": 0.12},
    "receiver": {"kind": "load", "part": "receiver", "v_in": [4.5, 5.5], "A": 0.12},
    "vtx": {"kind": "load", "part": "vtx", "v_in": [7.0, 26.0], "A": 0.45},             # HD VTX + its camera, ~9 W
    "camera": {"kind": "connector", "type": "MIPI coax", "part": "camera", "cont_A": 0.5, "burst_A": 1.0},  # (the VTX powers it)
    "vtx_ant": {"kind": "connector", "type": "U.FL", "part": "vtx_antenna", "cont_A": 0.1, "burst_A": 0.2},
    **{f"rx_ant_{i}": {"kind": "connector", "type": "U.FL", "part": f"rx_whip_{i}", "cont_A": 0.1, "burst_A": 0.2}
       for i in (1, 2)},
}
_wires = [_w("battery", "xt60", "12AWG", "batt_pos", BLEAD["batt_pos"], P_OD),
          _w("battery", "xt60", "12AWG", "batt_neg", BLEAD["batt_neg"], P_OD, kind="ground"),
          _w("xt60", "esc", "12AWG", "pig_pos", PIG["pig_pos"], P_OD, through=_ESC_T + ["cap_bulk"]),
          _w("xt60", "esc", "12AWG", "pig_neg", PIG["pig_neg"], P_OD, kind="ground", through=_ESC_T + ["cap_bulk"]),
          _w("esc", "fc", "28AWG", "harness_esc", HARN["harness_esc"], H_ODS["harness_esc"],
             through=_ESC_T + ["fc_parts", "fc_pads_top", "fc_copper_top", "fc_pcb"]),
          {"from": "fc", "to": "fc_5v", "gauge": "24AWG", "length_mm": 12, "kind": "trace"},
          {"from": "fc_5v", "to": "fc_3v3", "gauge": "26AWG", "length_mm": 25, "kind": "trace"},
          {"from": "fc_3v3", "to": "mcu", "gauge": "28AWG", "length_mm": 20, "kind": "trace"},
          _w("fc_5v", "receiver", "28AWG", "harness_rx", HARN["harness_rx"], H_ODS["harness_rx"],
             through=["fc_parts", "fc_pads_top", "fc_copper_top", "fc_pcb"]),
          _w("fc", "vtx", "26AWG", "harness_vtx", HARN["harness_vtx"], H_ODS["harness_vtx"],
             through=["fc_parts", "fc_pads_top", "fc_copper_top", "fc_pcb", "vtx_port"]),
          {"from": "fc", "to": "esc", "kind": "signal"},                                  # 4 x DShot600 (bidirectional)
          {"from": "receiver", "to": "fc", "kind": "signal"},                             # CRSF
          {"from": "fc", "to": "vtx", "kind": "signal"},                                  # MSP DisplayPort
          _w("camera", "vtx", "30AWG", "cam_coax", HARN["cam_coax"], H_ODS["cam_coax"], kind="signal",
             through=["vtx_heatsink", "cam_plate_l", "cam_plate_r"]),
          _w("vtx", "vtx_ant", "30AWG", "vtx_pigtail", HARN["vtx_pigtail"], H_ODS["vtx_pigtail"], kind="signal",
             through=["vtx_ufl", "antenna_mount", "vtx_antenna"]),
          *[_w("receiver", f"rx_ant_{i}", "30AWG", f"rx_coax_{i}", HARN[f"rx_coax_{i}"], H_ODS[f"rx_coax_{i}"], kind="signal",
               through=["antenna_mount", f"rx_whip_{i}", "receiver"]) for i in (1, 2)]]
for m in MOTORS:
    for j, c in enumerate("abc"):
        _wires.append(_w("esc", f"motor_{m}", "18AWG", f"lead_m{m}_{c}", LEADS[(m, j)], M_OD,
                         kind="phase" if c == "a" else "phase lead",    # (one per motor carries the motor's current)
                         through=_ESC_T + ["bottom_plate", f"tie_m{m}"]))
ELECTRICAL = {"components": _comps, "wires": _wires, "flight": {"avg_fraction": 0.3}}
result = Compound(children=list(parts.values()))
