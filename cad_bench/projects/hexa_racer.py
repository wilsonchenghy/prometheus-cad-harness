# DESIGN SPEC: HEXA RACER - a 6-motor FPV racing drone built for speed (owner's brief: "a hexacopter drone specifically
# designed for high speed racing").
# World: X forward, Y left, Z up; z = 0 is the underside of the bottom plate; the thrust centre is the origin.
# Requirements (ASSUMED where the brief is silent - every vendor number below is a typical value, not a datasheet)
#   power    : 6 x 2306 1950 KV motors on 6S, 5.1" tri-blade props: ~14.5 N static thrust, ~30 A peak each (ASSUMED);
#              6S 1800 mAh with a 150 A firmware current limit (sized by ELECTRICAL: the first spec could not be fed).
#   layout   : flat "hex X": arms at 30 + 60 k deg, so the camera looks forward between the two front props. Motor radius
#              140 mm = prop dia 129.5 + 10.5 mm tip-to-tip gap (280 mm wheelbase).
#   speed    : low frontal area - everything sits inside a 54 mm wide, 34 mm tall body between two carbon plates; the
#              battery rides on top (CG close to the thrust plane), camera uptilt 45 deg (adjustable 25-55 deg) for
#              flying at high pitch angles.
#   frame    : 7 mm 3K carbon unibody bottom plate (arms + body in one piece, no arm joints to loosen in crashes), 2 mm top
#              plate on four 27 mm aluminium standoffs, 2 mm carbon camera side plates keyed into slots in both plates.
#   strength : full throttle (6 x 17 N) with safety 2 and <= 0.5 mm tip deflection (vibration); a crash case of 60 N
#              sideways at a front motor with safety 1.5; motor screws (4 x M3 into each motor base) checked in BOLTS.
#   process  : all carbon parts are 2D-routed plates (PROCESS cnc3): R >= 1.5 inside corners (3 mm router bit).

import math
from build123d import *
from pcad import *

# ---- bought parts (ASSUMED typical dimensions) ----
PROP_D = 129.5                  # 5.1 in
PROP_T = 6.0                    # hub height; the pitched blades stay inside it
BLADE_PITCH = 15.0
PROP_DEG = 0.0                  # prop rotation (MOTION sweeps one blade pitch, 120 deg, with neighbours counter-rotating)
MOTOR_BASE_D, MOTOR_BASE_T = 27.0, 3.0
MOTOR_BELL_D, MOTOR_BELL_Z = 28.5, (3.5, 18.5)
MOTOR_SHAFT_D, MOTOR_SHAFT_TOP = 5.0, 30.0
MOTOR_HOLE = 8.0                # 16 x 16 mm M3 pattern (+-8)
STACK = 30.5                    # FC / ESC hole spacing
BOARD = 36.0
CAM = 19.0                      # micro FPV camera (19 x 19 face)
CAM_DEPTH, LENS_D, LENS_L = 17.0, 14.0, 7.0
BATT = (104.0, 37.0, 44.0)      # 6S 1800 mAh LiPo envelope

# ---- frame ----
R_MOTOR = 140.0
ARM_ANGLES = [30.0 + 60.0 * k for k in range(6)]
T_BOT, T_TOP, T_SIDE = 7.0, 2.0, 2.0        # (7: six arms at full throttle deflect under 0.5 mm; 6 mm gave 0.52)
H_SO = 27.0                     # standoff: bottom plate top to top plate bottom
Z_TOP0 = T_BOT + H_SO
PAD_R = 15.0                    # motor pad (covers the 27 mm motor base)
ROOT_R = 12.0                   # arm half-width at the root (max bending moment) ...
NECK_R, NECK_IN = 8.0, 24.0     # ... tapering to 16 mm wide 24 mm before the motor centre, then flaring into the pad
ROOT_AT = 38.0                  # arm root circle centre, from the frame centre
BODY_X, BODY_Y = (-58.0, 62.0), 27.0
R_IN, R_OUT = 1.5, 6.0          # inside corners (router), outside corners; tab slots: full-radius ends (R1.2),
                                # 2.4 mm longer than the tab so its square corners seat on the straight part
SO_PTS = [(40.0, 21.0), (40.0, -21.0), (-50.0, 21.0), (-50.0, -21.0)]
STACK_X = -6.0
CAM_X, CAM_Z, CAM_TILT = 55.0, 19.5, 45.0
SIDE_Y = CAM / 2 + 0.5          # inner face of each camera side plate
SIDE_X = (40.0, 71.0)
TAB_W, TAB_X = 8.0, (47.0, 64.0)
BATT_X = 0.0                    # centres the CG over the thrust centre (with the 1800 mAh pack)
VTX_X = -40.0
STRAP_W, STRAP_T = 21.0, 3.5
STRAP_X = (-36.0, 22.0)          # the two strap slots' x (the rear one behind the stack's screws: at -22 the strap's
                                 # run under the deck crossed two of them)
ARM_SLOT, ARM_SLOT_W = (58.0, 100.0), 6.0   # radius span and width of each arm's lightening slot
MOTOR_SCREW_L = 8.0             # M3 x 8: 2 mm into the motor base (its holes are 3 mm deep)
NOTCH_Y = 8.5                   # top-plate nose notch: the tilted lens rises through the top plate's plane


def motor_xy(a):
    return R_MOTOR * math.cos(math.radians(a)), R_MOTOR * math.sin(math.radians(a))


def motor_holes(a):
    """the 16 x 16 pattern, square to the arm"""
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    mx, my = motor_xy(a)
    return [(mx + u * ca - v * sa, my + u * sa + v * ca) for u in (-MOTOR_HOLE, MOTOR_HOLE) for v in (-MOTOR_HOLE, MOTOR_HOLE)]


def zcyl(r, z0, h, x=0.0, y=0.0):
    return Pos(x, y, z0) * Cylinder(r, h, align=(Align.CENTER, Align.CENTER, Align.MIN))


# ---------------------------------------------------------------------------------------------------------------------
# BOTTOM PLATE: body + six tapered arms in one 5 mm carbon plate
# ---------------------------------------------------------------------------------------------------------------------
body_pts = [(BODY_X[0], -BODY_Y), (BODY_X[1], -BODY_Y), (BODY_X[1], BODY_Y), (BODY_X[0], BODY_Y)]
bot = rounded_profile(body_pts, R_OUT, T_BOT)
for a in ARM_ANGLES:
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    neck = ((R_MOTOR - NECK_IN) * ca, (R_MOTOR - NECK_IN) * sa)
    bot += tapered_link((ROOT_AT * ca, ROOT_AT * sa), ROOT_R, neck, NECK_R, T_BOT)
    bot += tapered_link(neck, NECK_R, motor_xy(a), PAD_R, T_BOT)
bot = safe_fillet(bot, [e for e in bot.edges().filter_by(Axis.Z)
                        if not (e.geom_type == GeomType.CIRCLE)], 8.0)          # arms flow into the body
for a in ARM_ANGLES:
    mx, my = motor_xy(a)
    bot -= zcyl(3.6, -0.1, T_BOT + 0.2, mx, my)                                 # clearance for the motor's shaft clip
    for (x, y) in motor_holes(a):
        bot -= zcyl(1.6, -0.1, T_BOT + 0.2, x, y)
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    w0, w1 = ARM_SLOT                                                            # lightening slot down the neutral strip
    bot -= Pos((w0 + w1) / 2 * ca, (w0 + w1) / 2 * sa, -0.1) * Rot(0, 0, a) * extrude(
        SlotCenterToCenter(w1 - w0, ARM_SLOT_W), T_BOT + 0.2)
    for s in (-1, 1):                                                            # zip-tie slots for the motor wires
        cx, cy = 106.0 * ca, 106.0 * sa
        nx, ny = -sa * s * 7.5, ca * s * 7.5
        bot -= Pos(cx + nx, cy + ny, -0.1) * Rot(0, 0, a) * extrude(SlotCenterToCenter(3.0, 2.2), T_BOT + 0.2)
for (x, y) in SO_PTS:
    bot -= zcyl(1.6, -0.1, T_BOT + 0.2, x, y)
for sx in (-1, 1):
    for sy in (-1, 1):
        bot -= zcyl(1.6, -0.1, T_BOT + 0.2, STACK_X + sx * STACK / 2, sy * STACK / 2)
for s in (-1, 1):                                                                # camera side-plate tab slots
    for tx in TAB_X:
        bot -= Pos(tx, s * (SIDE_Y + T_SIDE / 2), -0.1) * extrude(RectangleRounded(TAB_W + 2.4, T_SIDE + 0.4, 1.19), T_BOT + 0.2)
bot -= Pos(STACK_X, 0, -0.1) * extrude(RectangleRounded(20.0, 20.0, 5.0), T_BOT + 0.2)   # under the stack: wires
bot -= Pos(25.0, 0, -0.1) * extrude(RectangleRounded(20.0, 26.0, 5.0), T_BOT + 0.2)      # lightening (nothing mounts)
bottom_plate = bot

# ---------------------------------------------------------------------------------------------------------------------
# TOP PLATE: battery deck with strap slots
# ---------------------------------------------------------------------------------------------------------------------
top_pts = [(-56.0, -25.0), (56.0, -25.0), (72.0, -14.0), (72.0, 14.0), (56.0, 25.0), (-56.0, 25.0)]
top = Pos(0, 0, Z_TOP0) * rounded_profile(top_pts, R_OUT, T_TOP)
for (x, y) in SO_PTS:
    top -= zcyl(1.6, Z_TOP0 - 0.1, T_TOP + 0.2, x, y)
for s in (-1, 1):
    for sx in (-1, 1):                                                           # two straps around the battery
        top -= Pos(BATT_X + STRAP_X[(sx + 1) // 2], s * 20.5, Z_TOP0 - 0.1) * extrude(RectangleRounded(STRAP_W, STRAP_T, R_IN), T_TOP + 0.2)
    top -= Pos(TAB_X[0], s * (SIDE_Y + T_SIDE / 2), Z_TOP0 - 0.1) * extrude(RectangleRounded(TAB_W + 2.4, T_SIDE + 0.4, 1.19), T_TOP + 0.2)
top -= Pos(BATT_X, 0, Z_TOP0 - 0.1) * extrude(RectangleRounded(30.0, 14.0, 4.0), T_TOP + 0.2)   # lightening / XT60 lead
top -= Pos(66.0, 0, Z_TOP0 - 0.1) * extrude(RectangleRounded(16.0, 2 * NOTCH_Y, R_IN), T_TOP + 0.2)   # lens notch
top_plate = top


# ---------------------------------------------------------------------------------------------------------------------
# CAMERA SIDE PLATES: keyed into both plates, pivot hole + arc slot for 25-55 deg uptilt
# ---------------------------------------------------------------------------------------------------------------------
_tilt_arc = CenterArc((CAM_X, CAM_Z), 6.5, 180 + 25, 30)      # second M2 screw: uptilt 30 deg of adjustment
_slot_mid = _tilt_arc @ 0.5


def side_plate(sign):
    pts = [(SIDE_X[0], T_BOT), (SIDE_X[1], T_BOT), (SIDE_X[1], Z_TOP0), (SIDE_X[0], Z_TOP0)]
    with BuildSketch() as sk:
        with BuildLine():
            Polyline(*pts, close=True)
        make_face()
        for tx in TAB_X:                                                        # tabs: both into the bottom plate,
            with Locations((tx, T_BOT / 2)):                                    # the rear one into the top plate too
                Rectangle(TAB_W, T_BOT + 0.01)
        with Locations((TAB_X[0], Z_TOP0 + T_TOP / 2)):
            Rectangle(TAB_W, T_TOP + 0.01)
        with Locations((CAM_X, CAM_Z)):
            Circle(1.1, mode=Mode.SUBTRACT)
        SlotArc(_tilt_arc, 2.2, mode=Mode.SUBTRACT)
    p = extrude(sk.sketch, T_SIDE)
    p = Rot(90, 0, 0) * p                                                        # sketch y -> world Z, thickness -> -Y
    y0 = SIDE_Y if sign > 0 else -SIDE_Y - T_SIDE
    return Pos(0, y0 + T_SIDE, 0) * p


cam_plate_l, cam_plate_r = side_plate(1), side_plate(-1)


# ---------------------------------------------------------------------------------------------------------------------
# bought parts
# ---------------------------------------------------------------------------------------------------------------------
def motor_2306():
    m = zcyl(MOTOR_BASE_D / 2, 0, MOTOR_BASE_T)
    for u in (-MOTOR_HOLE, MOTOR_HOLE):
        for v in (-MOTOR_HOLE, MOTOR_HOLE):
            m -= zcyl(1.5, -0.1, MOTOR_BASE_T + 0.2, u, v)                         # tapped M3
    m = safe_chamfer(m, m.edges().group_by(Axis.Z)[0].filter_by(GeomType.CIRCLE), 0.5)
    # drawn as a 2306 inside the same envelope: the bell (rounded rim, a groove above its magnet ring, a vented cap:
    # six pockets between spokes), the stator's windings showing in the gap between bell and base
    rb = MOTOR_BELL_D / 2
    z0, z1 = MOTOR_BELL_Z
    bell = zcyl(rb, z0, z1 - z0)
    bell = safe_fillet(bell, bell.edges().group_by(Axis.Z)[-1], 1.5)
    bell -= zcyl(rb + 1.0, z0 + 3.0, 0.8) - zcyl(rb - 0.4, z0 + 3.0 - 0.1, 1.0)          # the groove
    for k in range(6):                                                                    # the vented cap
        bell -= Pos(0, 0, z1 - 1.0) * Rot(0, 0, 30.0 + 60.0 * k) * \
            extrude(Pos(0.62 * rb, 0) * SlotCenterToCenter(0.32 * rb, 2.6), 1.2)
    m += bell
    m += zcyl(0.8 * rb, MOTOR_BASE_T - 0.1, z0 - MOTOR_BASE_T + 0.2)                     # stator windings
    m += zcyl(MOTOR_SHAFT_D / 2, z1 - 0.01, MOTOR_SHAFT_TOP - z1 + 0.01)
    return m


def prop(phase):
    """tri-blade 5.1 in prop at its rotation angle: 15 deg blade pitch, hub, M5 nut"""
    z0 = MOTOR_BELL_Z[1] + 0.3
    zm = z0 + PROP_T / 2
    # the blade's planform (a 5.1 in tri-blade): narrow at the root, widest near 40 % of the radius, a rounded tip;
    # the leading edge (-y) straighter than the trailing one; within the old blade's radius and the hub height
    R = PROP_D / 2
    lead = [(4.0, -3.2), (0.25 * R, -6.0), (0.45 * R, -6.6), (0.70 * R, -5.6), (0.90 * R, -3.6), (R - 2.2, -1.6)]
    trail = [(R - 2.2, 1.9), (0.90 * R, 4.0), (0.70 * R, 6.4), (0.45 * R, 7.4), (0.25 * R, 6.4), (4.0, 3.2)]
    with BuildSketch() as _sk:
        with BuildLine():
            Spline(*lead)
            ThreePointArc(lead[-1], (R, 0.1), trail[0])
            Spline(*trail)
            Line(trail[-1], lead[0])
        make_face()
    blade = Pos(0, 0, -0.7) * extrude(_sk.sketch, 1.4)
    blade = Pos(0, 0, zm) * Rot(BLADE_PITCH, 0, 0) * blade
    p = zcyl(6.0, z0, PROP_T)
    p = safe_fillet(p, p.edges().group_by(Axis.Z)[-1], 1.0)
    for k in range(3):
        p += Rot(0, 0, phase + 120.0 * k) * blade
    p -= zcyl(MOTOR_SHAFT_D / 2 + 0.1, z0 - 0.1, PROP_T + 0.2)
    nut = zcyl(4.0, z0 + PROP_T + 0.1, 6.0)
    nut = safe_fillet(nut, nut.edges().group_by(Axis.Z)[-1], 2.0)                       # a domed prop nut
    nut -= zcyl(MOTOR_SHAFT_D / 2 + 0.05, z0 + PROP_T, MOTOR_SHAFT_TOP + 0.2 - (z0 + PROP_T))   # blind: to the shaft's tip
    return p + nut


def screw_up(x, y, z_head, length, d=3.0, head_d=5.5, head_h=1.7):
    """head below z_head, shank up"""
    return zcyl(head_d / 2, z_head - head_h, head_h, x, y) + zcyl(d / 2, z_head - 0.01, length + 0.01, x, y)


parts = {"bottom_plate": bottom_plate, "top_plate": top_plate, "cam_plate_l": cam_plate_l, "cam_plate_r": cam_plate_r}
for k, a in enumerate(ARM_ANGLES, 1):
    mx, my = motor_xy(a)
    loc = Pos(mx, my, T_BOT) * Rot(0, 0, a)
    parts[f"motor_{k}"] = loc * motor_2306()
    spin = 1 if k % 2 else -1                                                    # neighbours counter-rotate
    parts[f"prop_{k}"] = loc * prop(spin * PROP_DEG + 60.0 * k)
    for j, (x, y) in enumerate(motor_holes(a), 1):
        parts[f"screw_motor_{k}_{j}"] = screw_up(x, y, 0.0, MOTOR_SCREW_L)
for k, (x, y) in enumerate(SO_PTS, 1):
    so = zcyl(2.5, T_BOT, H_SO, x, y) + screw_up(x, y, 0.0, T_BOT)                # aluminium standoff + M3 screws
    so += zcyl(1.5, Z_TOP0 - 0.01, T_TOP + 0.02, x, y) + zcyl(2.75, Z_TOP0 + T_TOP, 1.7, x, y)
    parts[f"standoff_{k}"] = so
# the flight stack: 2 x 4-in-1 ESC (3 motors each) + FC on M3 posts with soft spacers (ASSUMED 5 mm board envelopes)
BOARDS = {"esc_1": (9.0, 5.0), "esc_2": (16.0, 5.0), "fc": (23.0, 5.0)}
for n, (z0, h) in BOARDS.items():
    b = Pos(STACK_X, 0, z0) * extrude(RectangleRounded(BOARD, BOARD, 3.0), h)
    for sx in (-1, 1):
        for sy in (-1, 1):
            b -= zcyl(1.6, z0 - 0.1, h + 0.2, STACK_X + sx * STACK / 2, sy * STACK / 2)
    parts[n] = b
for k, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)], 1):
    x, y = STACK_X + sx * STACK / 2, sy * STACK / 2
    post = screw_up(x, y, 0.0, 30.0)
    for z0, z1 in ((T_BOT, 9.0), (14.0, 16.0), (21.0, 23.0)):
        post += zcyl(2.75, z0, z1 - z0, x, y)
    post += zcyl(2.75, 28.0, 2.4, x, y)                                          # nylon nut
    parts[f"screw_stack_{k}"] = post
# a 19 mm micro FPV camera as the makers draw it: a moulded case with R2 corners, the M12 lens barrel out of its face
cam = edge_break(Pos(-CAM_DEPTH / 2, 0, 0) * Box(CAM_DEPTH, CAM, CAM, align=(Align.MIN, Align.CENTER, Align.CENTER)), 2.0)
cam += Pos(CAM_DEPTH / 2 - 0.01, 0, 0) * Rot(0, 90, 0) * Cylinder(LENS_D / 2, LENS_L + 0.01, align=(Align.CENTER, Align.CENTER, Align.MIN))
cam += Pos(CAM_DEPTH / 2 + LENS_L - 2.5, 0, 0) * Rot(0, 90, 0) * Cylinder(LENS_D / 2 + 0.8, 2.5, align=(Align.CENTER, Align.CENTER, Align.MIN))   # the focus ring
parts["camera"] = Pos(CAM_X, 0, CAM_Z) * Rot(0, -CAM_TILT, 0) * cam
# 20x20 VTX (clears the rear motor leads), drawn as one: a 1.2 mm board on 20 mm, its shield can, the MMCX jack and a
# component row, inside the 20 x 20 x 6 envelope it always had
_vtx = Box(20.0, 20.0, 1.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
_can = Pos(1.0, 0, 1.2) * Box(15.0, 16.0, 3.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
_vtx += safe_fillet(_can, _can.edges().group_by(Axis.Z)[-1], 0.8)
_vtx += Pos(-8.0, 0, 1.2) * Box(3.5, 4.0, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))          # MMCX jack
_vtx += Pos(-8.0, 0, 4.2) * Cylinder(1.6, 1.8, align=(Align.CENTER, Align.CENTER, Align.MIN))
for _k in range(4):
    _vtx += Pos(-8.2, -8.0 + 1.6 * _k + (5.5 if _k > 1 else 0), 1.2) * Box(1.6, 1.0, 0.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["vtx"] = Pos(VTX_X, 0, T_BOT + 0.3) * _vtx
_rx = Box(18.0, 12.0, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))                # receiver in clear heat shrink
parts["receiver"] = Pos(VTX_X, 0, T_BOT + 0.3 + 6.0 + 0.3) * safe_fillet(_rx, _rx.edges(), 1.2)   # taped on the VTX
batt = Box(*BATT, align=(Align.CENTER, Align.CENTER, Align.MIN))
batt = safe_fillet(batt, batt.edges(), 3.0)
parts["battery"] = Pos(BATT_X, 0, Z_TOP0 + T_TOP + 0.5) * batt          # on a 0.5 mm grip pad

# ---------------------------------------------------------------------------------------------------------------------
# ANTENNA MOUNT (TPU, printed): slides down the two rear standoffs before the top plate goes on; holds the VTX
# antenna's pigtail angled up and back, clear of the battery strap and the rear props
# ---------------------------------------------------------------------------------------------------------------------
AM_X, AM_T, AM_Z = SO_PTS[2][0], 8.0, (18.0, 30.0)
ANT_A, ANT_D, ANT_L = 25.0, 8.0, 42.0          # antenna elevation above -X, stubby antenna dia, length (ASSUMED)
am = Pos(AM_X, 0, AM_Z[0]) * extrude(RectangleRounded(AM_T, 2 * (SO_PTS[2][1] + 4.0), 3.5), AM_Z[1] - AM_Z[0])
_ant_o = Vector(AM_X - AM_T / 2 + 1.0, 0, (AM_Z[0] + AM_Z[1]) / 2)
_ant_dir = Vector(-math.cos(math.radians(ANT_A)), 0, math.sin(math.radians(ANT_A)))
_ant_pl = Plane(origin=_ant_o, z_dir=_ant_dir)
am += _ant_pl * Cylinder(6.0, 7.0, align=(Align.CENTER, Align.CENTER, Align.MIN))          # boss along the antenna
for y in (SO_PTS[2][1], SO_PTS[3][1]):
    am -= zcyl(2.6, AM_Z[0] - 0.1, AM_Z[1] - AM_Z[0] + 0.2, AM_X, y)                    # on the standoffs
am -= _ant_pl * Pos(0, 0, -6.0) * Cylinder(3.3, 14.0, align=(Align.CENTER, Align.CENTER, Align.MIN))   # pigtail
antenna_mount = edge_break(am, 1.0)                     # moulded-looking TPU, no saw-cut edges
parts["antenna_mount"] = antenna_mount
parts["vtx_antenna"] = (_ant_pl * Pos(0, 0, -6.0) * Cylinder(3.2, 13.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
                        + _ant_pl * Pos(0, 0, 7.0) * Cylinder(ANT_D / 2, ANT_L, align=(Align.CENTER, Align.CENTER, Align.MIN)))

# ---------------------------------------------------------------------------------------------------------------------
# WIRING: every lead routed and modelled. Behind the frame the rear props' discs and the VTX antenna leave no room
# for the AS150, so it rides on top of the pack under the strap (as on most racers): the pack's 10 AWG lead loops up
# from its rear face onto the top, and the two 12 AWG ESC feeds drop down the body's open sides (clear of the top
# plate's edge) into the 4-in-1 boards' edge pads. The stack's own leads stay inside the body.
# ---------------------------------------------------------------------------------------------------------------------
AS150_L, AS150_W, AS150_H = 55.0, 17.0, 11.0                 # a mated AS150 pair (ASSUMED envelope)
_bt = Z_TOP0 + T_TOP + 0.5 + BATT[2]                         # pack top
AS150_C = (BATT_X - 2.0, 0.0, _bt + 0.5 + AS150_H / 2)
_as = Box(AS150_L, AS150_W, AS150_H)                          # the two mated housings: rounded, the split line between
_as = safe_fillet(_as, _as.edges(), 2.5) - Box(0.8, AS150_W + 1, AS150_H + 1) + Box(0.8, AS150_W - 2.0, AS150_H - 2.0)
parts["as150"] = Pos(*AS150_C) * _as


def _strap(xc):
    """a 20 mm hook-and-loop battery strap: through the deck's slots, up the pack's sides, over the AS150 on top, back
    under the deck (closed on itself there); its section a 3.5 mm band, drawn in the YZ plane at x = xc"""
    yi, yo = 20.5 - STRAP_T / 2 + 0.4, 20.5 + STRAP_T / 2 - 0.4   # the band, 0.4 inside the slot's faces
    za, zt = _bt + 0.5 + AS150_H + 0.3, Z_TOP0                    # over the AS150; the deck's underside
    ya = AS150_W / 2 - 1.5                                         # its chamfered top corners
    inner = [(-yi, zt), (yi, zt), (yi, _bt + 0.3), (ya, za), (-ya, za), (-yi, _bt + 0.3)]
    outer = [(-yo, zt - STRAP_T + 0.8), (yo, zt - STRAP_T + 0.8), (yo, _bt + 0.3 + 1.0), (ya + 1.2, za + STRAP_T),
             (-ya - 1.2, za + STRAP_T), (-yo, _bt + 0.3 + 1.0)]
    with BuildSketch(Plane.YZ) as sk:
        Polygon(*outer, align=None)
        Polygon(*inner, align=None, mode=Mode.SUBTRACT)
    band = extrude(sk.sketch, (STRAP_W - 1.4) / 2, both=True)
    return Pos(xc, 0, 0) * edge_break(band, 1.2)                   # a tensioned band's corners lie round


for _i, _sx in enumerate((-1, 1)):
    parts[f"strap_{_i + 1}"] = _strap(BATT_X + STRAP_X[_i])
_ar, _af, _az = AS150_C[0] - AS150_L / 2, AS150_C[0] + AS150_L / 2, AS150_C[2]
_bx0 = BATT_X - BATT[0] / 2                                  # pack rear face
_e1, _e2 = BOARDS["esc_1"][0] + BOARDS["esc_1"][1] / 2, BOARDS["esc_2"][0] + BOARDS["esc_2"][1] / 2
_fz = BOARDS["fc"][0] + 2.5
_ex = STACK_X + BOARD / 2                                    # the stack's front edge
_cam_pt = lambda x: tuple((Pos(CAM_X, 0, CAM_Z) * Rot(0, -CAM_TILT, 0) * Pos(x, 4.0, 0)).position)   # on its back
WIRE_ROUTES = {
    "lead_batt": [(_bx0, 0.0, _bt - 9.5), (_bx0 - 6.0, 0.0, _bt - 9.5), (_bx0 - 6.0, 0.0, _az - 1.5),
                  (_bx0 + 2.0, 0.0, _az), (_ar, 0.0, _az)],
    "lead_esc_1": [(_af, -5.0, _az), (35.0, -5.0, _az), (35.0, -28.0, _az - 3.5), (35.0, -28.0, _e1),
                   (2.0, -28.0, _e1), (2.0, -BOARD / 2, _e1)],   # between the stack posts
    "lead_esc_2": [(_af, 5.0, _az), (35.0, 5.0, _az), (35.0, 28.0, _az - 3.5), (35.0, 28.0, _e2),
                   (2.0, 28.0, _e2), (2.0, BOARD / 2, _e2)],
    "lead_esc_fc": [(_ex, 0.0, _e1), (_ex + 3.0, 0.0, _e1), (_ex + 3.0, 0.0, _fz), (_ex, 0.0, _fz)],
    "lead_fc_cam": [(_ex, 4.0, _fz), (_ex + 8.0, 4.0, _fz), _cam_pt(-CAM_DEPTH / 2 - 5.0), _cam_pt(-CAM_DEPTH / 2)],
    "lead_fc_rx": [(_ex - BOARD, 4.0, _fz), (_ex - BOARD - 4.0, 4.0, _fz), (VTX_X, 3.0, T_BOT + 14.0), (VTX_X, 3.0, T_BOT + 10.6)],
    "lead_fc_vtx": [(_ex - BOARD, -6.0, _fz), (_ex - BOARD - 4.0, -6.0, _fz), (VTX_X + 7.0, -8.5, T_BOT + 10.0),
                    (VTX_X + 7.0, -8.5, T_BOT + 6.3)],
}
WIRE_OD = {"lead_batt": 5.0, "lead_esc_1": 4.0, "lead_esc_2": 4.0, "lead_esc_fc": 1.4, "lead_fc_cam": 1.0,
           "lead_fc_rx": 1.0, "lead_fc_vtx": 1.4}
for _n, _r in WIRE_ROUTES.items():
    parts[_n] = cable(_r, od=WIRE_OD[_n])

CARBON = ["bottom_plate", "top_plate", "cam_plate_l", "cam_plate_r"]
for _n in ("bottom_plate", "top_plate"):                    # cut carbon is sanded: every outside edge 0.4 x 45, the
    parts[_n] = edge_break(parts[_n], 0.4, chamfer=True,     # slots the side plates key into crisp (the side plates
                           keep=touching(*(parts[m] for m in CARBON if m != _n)))   # stay square: their chamfers would
#                                                              run out into the sharp seat edge, a corner no cutter makes)
PRINTED = ["antenna_mount"]
FASTENERS = [n for n in parts if n.startswith("screw") or n.startswith("standoff") or n.startswith("screw_stack")]
PURCHASED = [n for n in parts if n not in CARBON + PRINTED]
PRINT_BED = [220, 220, 250]                  # (was {"size": [...]}: the bed check crashed on it)
MOTION = {"param": "PROP_DEG", "range": [0.0, 120.0], "steps": 6, "unit": "deg"}
PROCESS = {n: "cnc3" for n in CARBON}
MATERIALS = {**{n: "3K carbon fibre plate" for n in CARBON}, "antenna_mount": "TPU 95A", **{n: "steel / 7075 aluminium" for n in FASTENERS}}
DENSITY = {**{n: 1.55 for n in CARBON}, "antenna_mount": 1.21, **{n: 7.85 for n in parts if n.startswith("screw")},
           **{n: 2.8 for n in parts if n.startswith("standoff") or n.startswith("screw_stack")}}
MASSES = {**{f"motor_{k}": 32.0 for k in range(1, 7)}, **{f"prop_{k}": 4.6 for k in range(1, 7)},
          "vtx_antenna": 4.0, "esc_1": 14.0, "esc_2": 14.0, "fc": 8.0, "camera": 6.0, "vtx": 5.0, "receiver": 2.0, "battery": 290.0}
CF = {"E": 50000, "yield": 400}            # quasi-isotropic 3K twill plate (ASSUMED; brittle, so the safety covers it)
_fix = {"box": [[STACK_X - 22.0, -24.0, -0.1], [42.0, 24.0, T_BOT + 0.1]]}
STRUCTURE = [
    {"part": "bottom_plate", "material": CF, "safety": 2.0, "max_deflection_mm": 0.5, "fixed": [_fix],
     "loads": [{"at": [*motor_xy(a), T_BOT], "r": 12, "force": [0, 0, 17.0]} for a in ARM_ANGLES]},
    {"part": "bottom_plate", "material": CF, "safety": 1.5, "max_deflection_mm": 5.0, "fixed": [_fix],
     "loads": [{"at": [*motor_xy(30.0), T_BOT], "r": 12,
                "force": [-60.0 * math.sin(math.radians(30)), 60.0 * math.cos(math.radians(30)), 0.0]}]},
]
CHOICES = {"motors and props": {"needs": "thrust to weight over 4:1 for racing, six motors inside a 280 mm wheelbase, 6S",
                                "pick": "6 x 2306 1950 KV on 5.1 in tri-blades: ~87 N static for a ~900 g all-up weight",
                                "over": "2207 2750 KV on 4S (hotter, less headroom) or four bigger motors (a quad: not the brief)"},
           "power": {"needs": "~150 A peak for six motors, under 300 g, a CG on the thrust plane",
                     "pick": "6S 1800 mAh 65C LiPo on top of the deck under two hook-and-loop straps, AS150 lead",
                     "over": "6S 1300 (too little for six motors at 30 A each) or 4S (more current, hotter ESCs)"},
           "stack": {"needs": "six ESC channels at 30 A, a flight controller with a 6-motor map, 20 x 20 or 30 x 30 holes",
                     "pick": "two 4-in-1 ESCs (channels 1-6 used) under one F7 flight controller on the 30.5 mm stack",
                     "over": "six single ESCs on the arms (more wiring in the airflow, more to break in a crash)"},
           "camera and video": {"needs": "a micro camera with 25-55 deg of uptilt between the front props, a VTX clear of the motor leads",
                                "pick": "19 mm micro FPV camera on carbon side plates keyed into both decks, a 20 x 20 VTX under the top plate",
                                "over": "a nano camera (worse image, same tilt range) or a full-size one (does not fit a 54 mm body)"}}
BOLTS = [{"name": "motor_1_mount", "at": [[x, y, T_BOT] for (x, y) in motor_holes(30.0)], "axis": [0, 0, 1],
          "size": "M3", "grade": "12.9", "tapped_in": "6061-T6", "engagement_mm": MOTOR_SCREW_L - T_BOT,
          "force": [-30.0, 52.0, 17.0], "moment": [-0.62, -0.36, 0.1], "safety": 2.0}]   # crash side load 12 mm up
_CF, _RED, _STEEL, _BLK = "#2b2d31", "#d6402b", "#5a5e63", "#18191b"
COLORS = {**{n: _CF for n in CARBON}, **{f"motor_{k}": _RED for k in range(1, 7)},
          **{f"prop_{k}": "#ff9f1a" for k in range(1, 7)}, **{n: _STEEL for n in FASTENERS},
          "standoff_1": "#2f6fd6", "standoff_2": "#2f6fd6", "standoff_3": "#2f6fd6", "standoff_4": "#2f6fd6",
          "esc_1": "#1d4d2a", "esc_2": "#1d4d2a", "fc": "#22232a", "camera": _BLK, "vtx": "#b4b8bd",
          "receiver": "#3a3f46", "strap_1": "#1d1e21", "strap_2": "#1d1e21", "battery": "#e8c22a", "antenna_mount": "#ff6a00", "vtx_antenna": _BLK,
          "as150": "#fbc02d", "lead_batt": "#c62828", "lead_esc_1": "#c62828", "lead_esc_2": "#c62828",
          "lead_esc_fc": _BLK, "lead_fc_cam": _BLK, "lead_fc_rx": _BLK, "lead_fc_vtx": _BLK}
FEATURE_PURPOSE = {
    "bottom_plate": [{"at": [*motor_xy(a), T_BOT / 2], "for": "motor shaft clip clearance"} for a in ARM_ANGLES] + [{"at": [STACK_X, 0.0, T_BOT / 2], "for": "ESC power and motor wires up into the stack"}, {"at": [25.0, 0.0, T_BOT / 2], "for": "lightening window (nothing mounts there)"}]
                    + [{"at": [106.0 * math.cos(math.radians(a)), 106.0 * math.sin(math.radians(a)), T_BOT / 2],
                        "for": "zip ties holding the motor wires to the arm"} for a in ARM_ANGLES] + [{"at": [79.0 * math.cos(math.radians(a)), 79.0 * math.sin(math.radians(a)), T_BOT / 2], "for": "arm lightening slot on the neutral strip (motor wires run along it)"} for a in ARM_ANGLES],
    "top_plate": [{"at": [BATT_X + STRAP_X[(sx + 1) // 2], s * 20.5, Z_TOP0], "for": "battery strap"} for sx in (-1, 1) for s in (-1, 1)]
                 + [{"at": [BATT_X, 0.0, Z_TOP0], "for": "battery lead pass-through / lightening"}],
    "cam_plate_l": [{"at": [CAM_X, SIDE_Y, CAM_Z], "for": "camera pivot screw (M2)"},
                    {"at": [_slot_mid.X, SIDE_Y, _slot_mid.Y], "for": "uptilt arc slot: second M2 screw, 25-55 deg"}],
    "cam_plate_r": [{"at": [CAM_X, -SIDE_Y, CAM_Z], "for": "camera pivot screw (M2)"},
                    {"at": [_slot_mid.X, -SIDE_Y, _slot_mid.Y], "for": "uptilt arc slot: second M2 screw, 25-55 deg"}],
}
# how the parts without a modelled fastener are held
JOINS = [[f"prop_{k}", f"motor_{k}", "screwed (M5 nyloc prop nut on the shaft, modelled with the prop)"] for k in range(1, 7)] + \
        [["cam_plate_l", "bottom_plate", "press fit (two tabs keyed in its slots, clamped by the top plate)"],
         ["cam_plate_r", "bottom_plate", "press fit (two tabs keyed in its slots, clamped by the top plate)"],
         ["camera", "cam_plate_l", "screwed (M2 pivot + M2 in the uptilt slot, each side; not modelled)"],
         ["vtx", "bottom_plate", "glue (3M VHB foam tape + a zip tie)"], ["receiver", "vtx", "glue (foam tape)"],
         ["vtx_antenna", "antenna_mount", "press fit (the TPU boss grips the pigtail)"],
         ["as150", "battery", "glue (grip pad on the pack, held under the battery strap)"],
         ["strap_1", "top_plate", "snap-fit (hook-and-loop strap through the deck's slots, closed on itself)"],
         ["strap_2", "top_plate", "snap-fit (hook-and-loop strap through the deck's slots, closed on itself)"],
         ["lead_batt", "battery", "weld (the pack's soldered lead)"], ["lead_batt", "as150", "weld (soldered)"],
         ["lead_esc_1", "as150", "weld (soldered)"], ["lead_esc_1", "esc_1", "weld (soldered to the battery pads)"],
         ["lead_esc_2", "as150", "weld (soldered)"], ["lead_esc_2", "esc_2", "weld (soldered to the battery pads)"],
         ["lead_esc_fc", "esc_1", "press fit (8-pin JST-SH harness)"], ["lead_esc_fc", "fc", "press fit (8-pin JST-SH harness)"],
         ["lead_fc_cam", "fc", "weld (soldered)"], ["lead_fc_cam", "camera", "press fit (JST-SH)"],
         ["lead_fc_rx", "fc", "weld (soldered)"], ["lead_fc_rx", "receiver", "weld (soldered)"],
         ["lead_fc_vtx", "fc", "press fit (JST-SH)"], ["lead_fc_vtx", "vtx", "press fit (JST-SH)"]]
# build order: the stack screws go in from below into the bare plate, the antenna mount slides down the rear standoffs
# before its antenna and the top plate, the motors bolt on last before the props
ASSEMBLY = (["bottom_plate"] + [f"screw_stack_{k}" for k in range(1, 5)] + ["esc_1", "esc_2", "fc", "vtx", "receiver",
                                                                         "lead_esc_fc", "lead_fc_rx", "lead_fc_vtx"]
            + [f"standoff_{k}" for k in range(1, 5)] + ["antenna_mount", "vtx_antenna", "cam_plate_l", "cam_plate_r",
                                                         "camera", "lead_fc_cam", "top_plate"]
            + [n for k in range(1, 7) for n in [f"screw_motor_{k}_{j}" for j in range(1, 5)] + [f"motor_{k}", f"prop_{k}"]]
            + ["battery", "as150", "lead_batt", "lead_esc_1", "lead_esc_2"])
# ---------------------------------------------------------------------------------------------------------------------
# ELECTRICAL: the power tree and its ratings (ASSUMED typical vendor numbers - replace with the chosen parts' datasheets)
# ---------------------------------------------------------------------------------------------------------------------
# v1 (2450 KV, 6S 1300, XT60, 12 AWG main, 20 AWG motor leads) drew 229 A peak (5 kW) against a 130 A pack, a 60 A
# connector and 100 A wire, and flew ~1.1 min. v2: 1950 KV (~30 A peak, ~14.5 N), 6S 1800 mAh, a 150 A firmware
# current limit (Betaflight / ESC), AS150 connector, 10 AWG battery lead, 12 AWG ESC branches, 18 AWG motor leads.
MOTOR_MAX_A, MOTOR_AVG_A = 30.0, 7.5           # per motor at full throttle / over a race (2306 1950 KV, 6S, 5.1 in)
BATT_SPEC = {"cells": 6, "capacity_mAh": 1800, "c_cont": 65, "c_burst": 130, "limit_A": 150}
MAIN_CONN, MAIN_GAUGE, PHASE_GAUGE = {"type": "AS150"}, "12AWG", "18AWG"
LEAD_GAUGE = "10AWG"                           # battery pigtail: carries the whole 150 A
_r_ph = {"12AWG": 2.0, "14AWG": 1.65, "16AWG": 1.4, "18AWG": 1.15, "20AWG": 0.95}[PHASE_GAUGE]
PHASE_OFF = 0.0                                # lateral offset of each motor lead from the arm's centre line


def _phase_route(k, a):
    """ESC pad at the stack edge -> down to the plate -> along the arm -> the motor's base"""
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    z_esc = BOARDS["esc_1" if k <= 3 else "esc_2"][0] + 2.5
    z_w = T_BOT + _r_ph + 0.2
    ox, oy = -sa * PHASE_OFF, ca * PHASE_OFF

    def at(r, z):
        return [STACK_X * (1 if r < 40 else 0) + r * ca + ox, r * sa + oy, z]
    return [at(19.0, z_esc), at(24.0, z_w), at(R_MOTOR - 15.5, z_w)]


def _w(a, b, gauge, cab, **kw):
    return {"from": a, "to": b, "gauge": gauge, "length_mm": cable_length(WIRE_ROUTES[cab]), "route": WIRE_ROUTES[cab],
            "cable": cab, "od_mm": WIRE_OD[cab], **kw}


_wires = [_w("battery", "main_conn", LEAD_GAUGE, "lead_batt"),
          _w("main_conn", "esc_1", MAIN_GAUGE, "lead_esc_1"),
          _w("main_conn", "esc_2", MAIN_GAUGE, "lead_esc_2"),
          _w("esc_1", "fc", "24AWG", "lead_esc_fc"),
          {"from": "fc", "to": "fc_5v", "gauge": "26AWG", "length_mm": 1},
          _w("fc_5v", "receiver", "28AWG", "lead_fc_rx"),
          _w("fc_5v", "camera", "28AWG", "lead_fc_cam"),
          _w("fc", "vtx", "24AWG", "lead_fc_vtx"),
          {"from": "receiver", "to": "fc", "kind": "signal"}, {"from": "camera", "to": "vtx", "kind": "signal"},
          {"from": "fc", "to": "esc_1", "kind": "signal"}, {"from": "fc", "to": "esc_2", "kind": "signal"}]
for k, a in enumerate(ARM_ANGLES, 1):
    _rt = _phase_route(k, a)
    _wires.append({"from": "esc_1" if k <= 3 else "esc_2", "to": f"motor_{k}", "gauge": PHASE_GAUGE, "kind": "phase",
                   "length_mm": round(sum(math.dist(p, q) for p, q in zip(_rt[:-1], _rt[1:]))) + 5, "route": _rt,
                   "through": ["esc_1", "esc_2"]})
ELECTRICAL = {
    "components": {
        "battery": {"kind": "battery", "part": "battery", "chem": "lipo", **BATT_SPEC},
        "main_conn": {"kind": "connector", "part": "as150", **MAIN_CONN},
        "esc_1": {"kind": "esc", "part": "esc_1", "v_in": [7.0, 26.0], "channels": 4, "cont_A": 45, "burst_A": 55},
        "esc_2": {"kind": "esc", "part": "esc_2", "v_in": [7.0, 26.0], "channels": 4, "cont_A": 45, "burst_A": 55},
        **{f"motor_{k}": {"kind": "motor", "part": f"motor_{k}", "max_A": MOTOR_MAX_A, "avg_A": MOTOR_AVG_A}
           for k in range(1, 7)},
        "fc": {"kind": "load", "part": "fc", "v_in": [7.0, 26.0], "A": 0.15},
        "fc_5v": {"kind": "regulator", "v_in": [7.0, 26.0], "v_out": 5.0, "max_A": 2.0, "eff": 0.85},
        "receiver": {"kind": "load", "part": "receiver", "v_in": [4.5, 5.5], "A": 0.1},
        "camera": {"kind": "load", "part": "camera", "v_in": [4.5, 20.0], "A": 0.2},
        "vtx": {"kind": "load", "part": "vtx", "v_in": [7.0, 26.0], "A": 0.6},
    },
    "wires": _wires,
}
result = Compound(children=list(parts.values()))
