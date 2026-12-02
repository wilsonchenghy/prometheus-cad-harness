# DESIGN SPEC: QUADRUPED_QDD - a 12-DOF robot dog on 12 CubeMars AK60-6 V1.1 quasi-direct-drive actuators (BLDC +
# 6:1 planetary + CAN FOC driver, 24 V), Mini-Cheetah layout, ~8 kg.
# World: X forward, Y left, Z up, ground z = 0; standing pose: every foot under its hip, hips 246 mm up.
# Layout (owner's call, Oct 6): the hip modules sit level with the abad axes and reach out horizontally beyond the
# body's ends (Mini Cheetah style), not hung below them: a low body, and abad travel swings the modules up / down
# instead of into each other.
# ---- architecture (per leg; the four legs share one builder, mirrored by their joint frames) ----
#   abad : AK60 in the body's end wall (axis along X), its housing's rear face bolted to the wall (6 x M3, PCD 68), the
#          output facing out of the body's end. An aluminium L-bracket on its output carries the hip module level
#          with the abad axis, 60 mm further out along X.
#   hip  : AK60 on the bracket (axis along Y), rear face on the bracket plate; its output drives the thigh through an
#          aluminium hub.
#   knee : AK60 coaxial with the hip, inside the thigh's cup (so the leg swings almost no motor mass), its front face
#          bolted to the thigh plate. It drives the knee through a 2:1 HTD-3M timing belt (16T -> 32T, 9 mm, 375 mm
#          long) running inside the thigh: the knee gets 18 N m peak and the shank is light.
#   thigh: PA-CF cup + belt housing + cover, hip -> knee L1 = 151.3 (the 375 mm belt's centre distance).
#   shank: on a D-flat knee axle (2 x 688 bearings in the thigh), knee -> foot centre L2 = 150, TPU foot.
#   "X" stance: front knees point forward, rear knees back.
# ---- joint angles (deg; one MOTION parameter per joint drives all four legs, mirrored) ----
#   ABAD 0 = leg vertical, + = foot outward        HIP 0 = thigh horizontal (away from the body's middle), + = down
#   KNEE 0 = shank straight on from the thigh, + = folds back
#   standing: HIP 49.97, KNEE 80.48 -> foot 230 below the hip, under it.
# ---- actuators: CubeMars AK60-6 V1.1 KV80 datasheet (24 V): 3 N m rated, 9 N m peak, 320 rpm no load (1920 deg/s),
#   4.5 A rated, 13.5 A peak, 368 g. 6S LiPo (22.2 - 25.2 V) feeds them straight. Sized by the harness from STANCE
#   (trot: a diagonal pair carries 2.5 x the weight) through ACTUATORS (stance_joint), safety 1.5 on the peak torque.
# ---- materials: PA-CF printed body, thighs, covers, shanks (4 walls + 40 % gyroid, ~0.9 g/cm3 as printed); 6061
#   aluminium bracket and hubs (machined); TPU 95A feet; steel axles.

import math
from build123d import *
from pcad import *
from boards import board, elec
from vendor_parts import kicad
from pcb import Board, route, cached_route

C = (Align.CENTER, Align.CENTER, Align.MIN)

# ---- layout --------------------------------------------------------------------------------------------------------
XH, ZH = 200.0, 246.0                      # hip axes at x = +-XH, height ZH
Y0 = 25.0                                  # hip motor rear face |y|: the leg stack's local z = 0
XAO, YA = XH - 60.0, 75.0                  # abad output boss face x (the hip module reaches out beyond it), axis |y|
ZA = ZH                                    # abad axis height: level with the hips
L1 = 151.307                               # hip -> knee: HTD-3M 375 mm belt on 16T / 32T pulleys
L2 = 150.0                                 # knee -> foot centre
FOOT_R = 16.0
ABAD = 0.0                                 # modelled pose: standing
HIP = 49.97
KNEE = 80.48
LEGS = {"fl": (1, 1), "fr": (-1, 1), "rl": (1, -1), "rr": (-1, -1)}   # name: (s = side +left, e = end +front)

# leg stack, local z from the hip motor's rear face, outward (+s y)
Z_HB = 38.0                                # hip motor output boss face
BR_Z = (5.0, 10.5)                         # bracket hip plate (on the hip motor's rear housing face)
HUB_Z = (38.0, 43.0)                       # hip hub on the hip motor's output boss
Z_KB = 82.0                                # knee motor output boss face (its rear at 44, front face 80.5)
FL_Z = (43.0, 47.0)                        # thigh flange ring on the hub
SHELL_R = (40.0, 43.0)                     # thigh cup round the knee motor (R38)
PLATE_Z = (80.5, 86.0)                     # thigh plate on the knee motor's front face
WALL_Z = (86.0, 99.0)                      # belt housing walls
COVER_Z = (99.0, 102.0)                    # belt cover (+ knee bearing boss to 104)
SHANK_Z = (104.5, 114.5)
LEG_Z = (SHANK_Z[0] + SHANK_Z[1]) / 2      # leg plane: world |y| = Y0 + LEG_Z = 134.5
R_HIP, R_KNEE = 45.0, 22.0                 # thigh outline radii
P16, P32 = 16 * 3.0 / math.pi, 32 * 3.0 / math.pi      # pitch diameters
BELT_Z = (88.0, 97.0)

# body
X_END = XAO - 27.5                         # end wall outer face = the abad motor's rear housing face (x 112.5)
END_T = 5.5
Y_BODY = 115.0                             # side wall outer face
Z_BOT, Z_TOP = ZA - 41.0, ZA + 46.0        # tray floor underside, rim
WALL = 2.5
LID_T = 3.0

M3_CLR, M3_PILOT = 3.4, 2.5


def gland_angle_hip(s, e):
    return -90.0 * s * e                   # hip motor's lead points up


def frames(s, e, abad=ABAD, hip=HIP, knee=KNEE):
    """abad motor frame (fixed), abad rotation, hip motor frame (on the bracket, abad 0), thigh, knee (shank)"""
    AM = joint_frame((e * XAO, s * YA, ZA), (e, 0, 0), (0, 0, -1)) * Rot(0, 0, s * e * 90.0)   # lead: inward
    A = Pos(0, s * YA, ZA) * Rot(s * abad, 0, 0) * Pos(0, -s * YA, -ZA)
    H0 = joint_frame((e * XH, s * Y0, ZH), (0, s, 0), (-e, 0, 0))
    H = A * H0 * Rot(0, 0, s * e * hip)
    K = H * Pos(L1, 0, 0) * Rot(0, 0, s * e * knee)
    return AM, A, H0, H, K


def ring(r_out, r_in, z0, z1):
    return Pos(0, 0, z0) * (Cylinder(r_out, z1 - z0, align=C) - Cylinder(r_in, z1 - z0, align=C))


def zcyl(r, z0, z1, x=0.0, y=0.0):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=C)


def polar(r, n, a0):
    return [(r * math.cos(math.radians(a0 + 360.0 * k / n)), r * math.sin(math.radians(a0 + 360.0 * k / n)))
            for k in range(n)]


def outline(z0, z1, inset=0.0):
    return tapered_link((0, 0), R_HIP - inset, (L1, 0), R_KNEE - inset, z1 - z0, z0=z0)


def pulley(teeth, z0, z1, flange_z=None):
    """HTD-3M pulley, axis Z: toothed hub (OD = PD - 0.762) with a groove per tooth, an optional flange, D bore 8"""
    pd = teeth * 3.0 / math.pi
    ro = pd / 2 - 0.381
    p = zcyl(ro, z0, z1)
    for k in range(teeth):
        a = 2 * math.pi * k / teeth
        p -= zcyl(0.85, z0 - 0.1, z1 + 0.1, (ro + 0.3) * math.cos(a), (ro + 0.3) * math.sin(a))
    if flange_z:
        p += zcyl(pd / 2 + 1.8, *flange_z)
    lo, hi = min(z0, *(flange_z or (z0,))), max(z1, *(flange_z or (z1,)))
    return p - Pos(0, 0, lo - 0.1) * d_bore_cut(8.0, hi - lo + 0.2, 0.6)


# ---- leg parts in their local frames (H: thigh, K: shank) -----------------------------------------------------------
def knee_gland(se):
    return -135.0 * se                     # the knee motor's lead leaves the cup up and back (thigh frame)


HIP_OUT = polar(10.0, 6, 0.0)              # hip output holes as the hub sees them (the motor turned -+90: same set)
HUB_BOLTS = polar(46.0, 6, 0.0)
COVER_BOSSES = [(0.0, 39.0), (0.0, -39.0), (L1 / 2, 28.5), (L1 / 2, -28.5)]


def hub_part():
    h = ring(50.0, 0.0, *HUB_Z) if False else zcyl(50.0, *HUB_Z)
    for (x, y) in HIP_OUT:
        h -= zcyl(M3_CLR / 2, HUB_Z[0] - 0.1, HUB_Z[1] + 0.1, x, y)
        h -= zcyl(3.25, HUB_Z[1] - 3.0, HUB_Z[1] + 0.1, x, y)                 # counterbore
    for (x, y) in HUB_BOLTS:
        h -= zcyl(M3_PILOT / 2, HUB_Z[0] - 0.1, HUB_Z[1] + 0.1, x, y)          # tapped M3
    for (x, y) in polar(29.0, 6, 30.0):
        h -= zcyl(7.5, HUB_Z[0] - 0.1, HUB_Z[1] + 0.1, x, y)                   # lightening
    return safe_fillet(h, h.edges().filter_by(GeomType.CIRCLE).group_by(Axis.Z)[-1].sort_by(SortBy.RADIUS)[-1:], 1.0)


def thigh_part(se):
    g = knee_gland(se)
    t = ring(50.0, SHELL_R[0], *FL_Z) + ring(SHELL_R[1], SHELL_R[0], FL_Z[0], PLATE_Z[0] + 0.01)
    t += outline(*PLATE_Z)
    t += outline(*WALL_Z) - outline(WALL_Z[0] - 0.1, WALL_Z[1] + 0.1, inset=2.5)
    for (x, y) in COVER_BOSSES:
        t += zcyl(4.0, WALL_Z[0], WALL_Z[1], x, y) - zcyl(M3_PILOT / 2, WALL_Z[1] - 8.0, WALL_Z[1] + 0.1, x, y)
    t -= zcyl(28.0, PLATE_Z[0] - 0.1, PLATE_Z[1] + 0.1)                         # the knee motor's output passes
    for (x, y) in polar(34.0, 6, 30.0 + g):                                     # knee motor housing holes
        t -= zcyl(M3_CLR / 2, PLATE_Z[0] - 0.1, PLATE_Z[1] + 0.1, x, y)
    for (x, y) in HUB_BOLTS:
        t -= zcyl(M3_CLR / 2, FL_Z[0] - 0.1, FL_Z[1] + 0.1, x, y)
    t -= zcyl(8.0, PLATE_Z[0] + 0.5, PLATE_Z[1] + 0.1, L1, 0)                   # 688 bearing seat (shoulder below)
    t -= zcyl(6.0, PLATE_Z[0] - 0.1, PLATE_Z[1] + 0.1, L1, 0)
    t -= Rot(0, 0, g) * Pos(46.0, 0, 49.5) * Box(14.0, 11.0, 13.0)             # knee motor lead slot (shell + flange)
    return t


def cover_part():
    c = outline(*COVER_Z) + zcyl(11.0, COVER_Z[0], COVER_Z[1] + 2.0, L1, 0)
    c -= zcyl(8.0, COVER_Z[0] - 0.1, COVER_Z[1] + 2.1, L1, 0)                   # 688 seat
    for (x, y) in COVER_BOSSES:
        c -= zcyl(M3_CLR / 2, COVER_Z[0] - 0.1, COVER_Z[1] + 0.1, x, y)
        c -= zcyl(3.25, COVER_Z[1] - 1.0, COVER_Z[1] + 0.1, x, y)
    return safe_fillet(c, c.edges().group_by(Axis.Z)[-1], 1.0)


def belt_part():
    zo = BELT_Z
    return tapered_link((0, 0), P16 / 2 + 1.0, (L1, 0), P32 / 2 + 1.0, zo[1] - zo[0], z0=zo[0]) - \
        tapered_link((0, 0), P16 / 2 - 0.33, (L1, 0), P32 / 2 - 0.33, zo[1] - zo[0] + 0.2, z0=zo[0] - 0.1)


def knee_flange_part():
    """aluminium output flange on the knee motor's boss (6 x M3 counterbored, a dowel in the locating hole) with a
    D-flat spigot for the 16T pulley; in the knee motor's own frame (boss face z = 0)"""
    f = zcyl(13.5, 0.0, 4.0)
    for (x, y) in ak60_holes("output"):
        f -= zcyl(M3_CLR / 2, -0.1, 4.1, x, y) + zcyl(3.25, 1.0, 4.1, x, y)
    f += zcyl(1.5, -2.5, 0.01, 0.0, 10.0)                                        # dowel into the locating hole
    f += Pos(0, 0, 4.0) * d_shaft(8.0, 11.5, 0.6)
    return f


def shank_part():
    sh = tapered_link((0, 0), 13.0, (L2 - 6.0, 0), 8.0, SHANK_Z[1] - SHANK_Z[0], z0=SHANK_Z[0])
    sh -= tapered_link((32.0, 0), 5.0, (L2 - 40.0, 0), 3.0, 20.0, z0=SHANK_Z[0] - 5.0)       # lightening slot
    sh = safe_fillet(sh, sh.edges().filter_by(Axis.Z, reverse=True), 1.5)
    return sh - Pos(0, 0, SHANK_Z[0] - 0.1) * d_bore_cut(8.0, 10.2, 0.6)


def foot_part():
    return Pos(L2, 0, LEG_Z) * Sphere(FOOT_R) - shank_part() - Pos(L2 - 6.0, 0, LEG_Z) * Cylinder(8.0, 10.0)


HUB, COVER, BELT = hub_part(), cover_part(), belt_part()
COVER = edge_break(COVER, 1.0, keep=lambda e: e.center().Z < COVER_Z[0] + 0.05)   # broken; its seat on the thigh true
THIGHS = {se: edge_break(thigh_part(se), 1.0, keep=touching(HUB, COVER)) for se in (1, -1)}   # broken; hub and cover seats true
FLANGE = edge_break(knee_flange_part(), 0.4, keep=lambda e: abs(e.center().Z) < 0.05)   # its face on the boss true
P16_PART = pulley(16, 87.5, 97.5, (86.5, 87.5))
P32_PART = pulley(32, 87.5, 97.5, (97.5, 98.5))
AXLE = Pos(0, 0, PLATE_Z[0] + 0.5) * d_shaft(8.0, SHANK_Z[1] - PLATE_Z[0] - 0.5, 0.6, flat_from=BELT_Z[0] - PLATE_Z[0] - 1.0)
SHANK, FOOT = shank_part(), foot_part()
BRG = ball_bearing("688")


# ---- the abad bracket (world, abad 0, built for the front-left leg and mirrored) ------------------------------------
def _xz_plate(face_xy, y0, t):
    """a profile drawn in (x, z) as (u, v), extruded over y in [y0, y0 + t]"""
    return Pos(0, y0 + t, 0) * Rot(90, 0, 0) * extrude(face_xy, t)


def _yz_plate(face_xy, x0, t):
    """a profile drawn in (y, z) as (u, v), extruded over x in [x0, x0 + t]"""
    return Pos(x0, 0, 0) * Rot(0, 0, 90) * Rot(90, 0, 0) * extrude(face_xy, t)


TAB_X, TAB_Y, TAB_TOP = (150.0, 158.0), (28.5, 31.5), ZA + 54.0      # bracket tie tab (front-left, world)
LEAD_DY = 6.0                              # the hip / knee leads run 6 mm either side of the tab (and the grommet)


def bracket_fl():
    s, e = 1, 1
    y0 = Y0 + BR_Z[0]
    with BuildSketch() as sk:
        with Locations((XH, ZH)):
            Circle(42.0)
        with Locations(((XH + XAO) / 2, ZH)):
            Rectangle(XH - XAO, 72.0)
    hp = _xz_plate(sk.sketch.faces()[0], y0, BR_Z[1] - BR_Z[0])
    hp = safe_fillet(hp, hp.edges().filter_by(Axis.Y), 8.0)
    with BuildSketch() as sk2:
        with Locations(((y0 + YA) / 2, ZA)):
            Rectangle(YA - y0, 72.0)
        with Locations((YA, ZA)):
            Circle(36.0)
    xp = _yz_plate(sk2.sketch.faces()[0], XAO, 7.0)
    xp = safe_fillet(xp, xp.edges().filter_by(Axis.X), 6.0)
    b = hp + xp
    # hip motor: bore for its driver, 6 x M3 clearance, the lead's notch (pointing up)
    b -= Pos(XH, 0, ZH) * Rot(90, 0, 0) * Cylinder(29.5, 100.0)
    for (u, v) in polar(34.0, 6, 0.0):
        b -= Pos(XH + u, 0, ZH + v) * Rot(90, 0, 0) * Cylinder(M3_CLR / 2, 100.0)
    b -= Pos(XH, y0 + 2.75, ZH + 35.5) * Box(9.0, 6.0, 19.0)                   # (open to the top edge)
    # tie tab: rises from the hip plate's top edge between the two leads; a zip tie through its slot holds both
    tab = Pos(TAB_X[0] + 4.0, (TAB_Y[0] + TAB_Y[1]) / 2, ZA + 33.0) * Box(8.0, TAB_Y[1] - TAB_Y[0], TAB_TOP - ZA - 33.0, align=C)
    tab = safe_fillet(tab, tab.edges().group_by(Axis.Z)[-1].filter_by(Axis.Y), 1.5)
    tab -= Pos(TAB_X[0] + 4.0, (TAB_Y[0] + TAB_Y[1]) / 2, ZA + 44.0) * Box(3.0, 10.0, 4.0)        # tie slot
    b += tab
    return b                               # (the abad output's screw holes are cut per leg, from its frame)


BRACKET_FL = edge_break(bracket_fl(), 0.5)          # machined: every outside edge broken (the abad holes are 16 mm in)


def mirror_leg(shape, s, e):
    if s < 0:
        shape = mirror(shape, Plane.XZ)
    if e < 0:
        shape = mirror(shape, Plane.YZ)
    return shape


def at(loc, p):
    q = (loc * Location(p)).position
    return (q.X, q.Y, q.Z)


parts = {}
for leg, (s, e) in LEGS.items():
    AM, A, H0, H, K = frames(s, e)
    HM = A * H0 * Pos(0, 0, Z_HB) * Rot(0, 0, gland_angle_hip(s, e))
    KM = H * Pos(0, 0, Z_KB) * Rot(0, 0, knee_gland(s * e))
    parts[f"motor_ab_{leg}"] = AM * ak60_6()
    br = mirror_leg(BRACKET_FL, s, e)
    for (x, y) in ak60_holes("output"):                   # 6 x M3 counterbored into the abad output boss
        br -= AM * (zcyl(M3_CLR / 2, -0.1, 7.1, x, y) + zcyl(3.25, 4.0, 7.1, x, y))
    parts[f"bracket_{leg}"] = A * br
    parts[f"motor_hip_{leg}"] = HM * ak60_6()
    parts[f"hub_{leg}"] = H * HUB
    parts[f"thigh_{leg}"] = H * THIGHS[s * e]
    parts[f"motor_knee_{leg}"] = KM * ak60_6()
    parts[f"flange_{leg}"] = KM * FLANGE                 # (the STEP's output boss does not turn: neither do these)
    parts[f"pulley16_{leg}"] = H * Rot(0, 0, knee_gland(s * e)) * P16_PART
    parts[f"belt_{leg}"] = H * BELT
    parts[f"cover_{leg}"] = H * COVER
    parts[f"pulley32_{leg}"] = K * P32_PART
    parts[f"axle_{leg}"] = K * AXLE
    parts[f"brg_a_{leg}"] = K * Pos(0, 0, PLATE_Z[0] + 0.5) * BRG
    parts[f"brg_b_{leg}"] = K * Pos(0, 0, COVER_Z[0]) * BRG
    parts[f"shank_{leg}"] = K * SHANK
    parts[f"foot_{leg}"] = K * FOOT


# ---- body: a PA-CF tray (end walls = the abad motors' bulkheads), collars round the abad motors, a lid ------------
X_IN = X_END - END_T
tray = Pos(0, 0, Z_BOT) * Box(2 * X_END, 2 * Y_BODY, Z_TOP - Z_BOT, align=C)
tray = safe_fillet(tray, tray.edges().filter_by(Axis.Z), 12.0)
tray = safe_fillet(tray, tray.edges().group_by(Axis.Z)[0], 5.0)
tray -= Pos(0, 0, Z_BOT + WALL) * Box(2 * X_IN, 2 * (Y_BODY - WALL), Z_TOP - Z_BOT, align=C)
body_box = Pos(0, 0, Z_BOT) * Box(2 * X_END, 2 * Y_BODY, Z_TOP - Z_BOT, align=C)
for leg, (s, e) in LEGS.items():
    AM = frames(s, e)[0]
    tray += (AM * ring(42.0, 37.5, -46.0, -27.5 - END_T + 0.01)) & body_box            # collar: stiffens the wall
    tray -= AM * zcyl(AK60_6["driver_r"] + 1.0, -40.0, -27.4)                         # bore for the driver
    for (x, y) in ak60_holes("housing"):
        tray -= AM * zcyl(M3_CLR / 2, -40.0, -27.4, x, y)
    tray -= AM * Pos(42.0, 0, -37.0) * Box(36.0, 9.0, 21.0)                          # the lead's notch (wall + collar)
LID_SCREWS = [(x, y) for x in (-70.0, 0.0, 70.0) for y in (-108.5, 108.5)]   # clear of the abad screws' driver path
for (x, y) in LID_SCREWS:
    tray += Pos(x, y, Z_TOP - 30.0) * Cylinder(4.5, 30.0, align=C) - Pos(x, y, Z_TOP - 10.0) * Cylinder(M3_PILOT / 2, 10.1, align=C)
GROMMET = {leg: (s * 30.0, ZA + 24.0) for leg, (s, e) in LEGS.items()}   # (y, z) in the end wall: hip + knee leads
for leg, (y, z) in GROMMET.items():
    tray -= Pos(LEGS[leg][1] * X_END, y, z) * Rot(0, 90, 0) * Cylinder(10.5, 2 * END_T + 2.0)
parts["chassis"] = tray
lid = Pos(0, 0, Z_TOP) * rounded_profile([(-X_END, -Y_BODY), (X_END, -Y_BODY), (X_END, Y_BODY), (-X_END, Y_BODY)], 12.0, LID_T)
lid = safe_fillet(lid, lid.edges().group_by(Axis.Z)[-1], 2.0)
for (x, y) in LID_SCREWS:
    lid -= Pos(x, y, Z_TOP - 0.1) * Cylinder(M3_CLR / 2, LID_T + 0.2, align=C)
parts["lid"] = lid
for i, (x, y) in enumerate(LID_SCREWS):
    parts[f"screw_lid_{i + 1}"] = Pos(x, y, Z_TOP + LID_T) * socket_head_screw("M3", 10, thread="pilot")

# ---- electronics: 6S pack on the floor (right side), the power / CAN board on posts beside it --------------------
Z_FLOOR = Z_BOT + WALL
BAT_Y0 = -105.0                                    # pack y -105 .. -62, x -69 .. 69
PCB_Z, PCB_T = Z_FLOOR + 27.5, 1.6
PCB_TOP = PCB_Z + PCB_T
PCB_Y = (-56.0, 102.0)
POSTS = [(x, y) for x in (-58.0, 58.0) for y in (-52.0, 97.0)]   # clear of the abad screws
XT30_H = 22.0                                      # XT30 pair, vertical, mated: body + plug height above the board
XT_Y = {1: [69.0, 82.0, 95.0], -1: [-19.0, -32.0, -45.0]}
XT = {(leg, k): (e * 78.0, XT_Y[s][k]) for leg, (s, e) in LEGS.items() for k in range(3)}   # k: 0 abad, 1 hip, 2 knee
SW_X = 30.0
AUX_XT, UART_GH = (-78.0, 30.0), (-48.0, 8.0)                       # r5: J26 (24 V out), J27 (Pi UART)
CHG_P1, CHG_D = (-49.5, -24.0), (-47.0, -31.5)                      # r6: J28's + pin (dock charge in), D4
CHG_XT = (CHG_P1[0] - 2.5, CHG_P1[1])                               # J28's body (turned 180: its - pin outboard)
for (x, y) in POSTS:
    parts["chassis"] = parts["chassis"] + Pos(x, y, Z_FLOOR - 0.5) * Cylinder(4.0, PCB_Z - Z_FLOOR + 0.5, align=C) - \
        Pos(x, y, PCB_Z - 8.0) * Cylinder(1.05, 8.1, align=C)
for x in (-35.0, 35.0):                                                         # battery strap slots
    for y in (BAT_Y0 - 0.8, BAT_Y0 + 43.0 + 0.8):
        parts["chassis"] = parts["chassis"] - Pos(x, y, Z_BOT - 1.0) * Box(22.0, 2.6, WALL + 2.0, align=C)
parts["chassis"] = parts["chassis"] - Pos(SW_X + 0.58, Y_BODY - WALL / 2, PCB_TOP + 1.0) * Box(7.5, WALL + 2.0, 2.8)

parts["battery"] = Pos(-69.0, BAT_Y0, Z_FLOOR) * board("lipo_6s_3000")
strap = None
for x in (-35.0, 35.0):
    band = Pos(x, BAT_Y0 + 21.5, Z_BOT - 1.6) * Box(20.0, 43.0 + 2 * 1.6, 46.0 + WALL + 3.2, align=C)
    band -= Pos(x, BAT_Y0 + 21.5, Z_BOT - 2.0) * Box(22.0, 43.0, 46.0 + WALL + 2.0, align=C)   # snug on the pack
    band -= Pos(x, BAT_Y0 + 21.5, Z_BOT) * Box(22.0, 43.0, WALL, align=C)       # (its legs pass through the slots)
    strap = band if strap is None else strap + band
parts["strap_battery"] = strap

# ---- r6: charge pads on the belly for the dock's pogo pins (the dock: quadruped-autonomy's scene/charging_dock.py: +, detect, - at y -14, 0, +14
# under the body centre). A 1.6 mm FR4 board, ENIG pads, potted flush with the belly in a pocket under a floor boss:
# the + and - pads are wide (a pin may land 5 mm inboard or 12 mm outboard of its centre), the detect pad narrow, with
# a 10k ID resistor to - on the board's top side (the dock reads it before switching its charger on). The twin lead
# rises through a window in the boss, runs under the main board and up past its edge into J28.
CHG_PAD = {"pos": (-26.0, -8.5), "det": (-5.0, 5.0), "neg": (8.5, 26.0)}       # y spans (each x -12 .. 12)
CHG_B, CHG_CU = (30.0, 54.0, 1.6), 0.07                                     # board x, y, t; pad copper + ENIG
CHG_BOSS, CHG_WIN = (36.0, 60.0, 3.5), (4.0, 16.0, 36.0)                    # boss x, y, rise; window x0, x1, length
_pk = CHG_B[2] + CHG_CU
parts["chassis"] = parts["chassis"] + Pos(0, 0, Z_FLOOR - 0.5) * Box(CHG_BOSS[0], CHG_BOSS[1], CHG_BOSS[2] + 0.5, align=C)
parts["chassis"] = parts["chassis"] - Pos(0, 0, Z_BOT - 0.1) * Box(CHG_B[0] + 0.4, CHG_B[1] + 0.4, _pk + 0.1, align=C)
parts["chassis"] = parts["chassis"] - Pos((CHG_WIN[0] + CHG_WIN[1]) / 2, 0, Z_BOT) * \
    Box(CHG_WIN[1] - CHG_WIN[0], CHG_WIN[2], WALL + CHG_BOSS[2] + 1.0, align=C)
parts["chg_pcb"] = Pos(0, 0, Z_BOT + CHG_CU) * Box(*CHG_B, align=C)
_pads = None
for y0_, y1_ in CHG_PAD.values():
    pd = Pos(0, (y0_ + y1_) / 2, Z_BOT) * Box(24.0, y1_ - y0_, CHG_CU, align=C)
    _pads = pd if _pads is None else _pads + pd
parts["chg_pads"] = _pads
parts["chg_parts"] = Pos(8.0, 6.5, Z_BOT + _pk) * Box(2.0, 1.25, 0.5, align=C)       # R1 10k 0805 (detect -> -)

# ---- the power / CAN board, designed (pcb.Board): parts on KiCad footprints, nets, copper, checked -------------------
# Circuit (6S, 21-25.2 V; ASSUMED pinouts are from the makers' datasheets as remembered: verify before fab):
#   J1 XT60 in -> RS1 1 mOhm sense -> Q1 || Q2 (BSC014N06NS, 60 V 1.45 mOhm: above D1's 45 V clamp) -> VBUS, under
#   U1 LM5069 hot-swap control (its VIN through R11 / C13):
#   soft start (no spark at plug-in), a 55 A circuit breaker (55 mV / RS1), UVLO 18 V / OVLO 30 V on R1-R3, and SW1
#   (PCM12, through the side wall) pulling UVLO to ground = off. D1 SMBJ28A clamps braking spikes on VIN (28 V stand-off
#   over the 25.2 V full pack, <= 45 V clamp). Off, the board draws only the UVLO divider (~0.2 mA).
#   VBUS -> 12 x XT30 (J2-J13, one per motor) on 2 oz pours; CB1-2 330 uF bulk.
#   U2 LMR51420 buck 24 -> 5 V (L1 10 uH, C3-C6) -> the ESP32 DevKit V1's VIN pin (H1, H2 sockets; its 3V3 LDO feeds
#   U3 SN65HVD230 CAN transceiver and U4 ICM-42688-P IMU on SPI). CAN H / L to 12 x JST-GH (J14-J25) per motor, RT 120 R.
#   Bus voltage R7 / R8 to IO35; LM5069 power-good to IO34 (R9 pull-up); D2 PESD2CAN clamps ESD on the 12 CAN leads;
#   D3 shows 5 V. Off-board: per-motor fuses are not fitted (the AK60's driver limits its current; the LM5069 trips at
#   55 A for the whole bus).
CU_T = 2 * 0.0347                                  # 2 oz outer copper
XT60 = (-48.0, -42.0)                              # battery connector (pin 1 at XT60, turned 180: its body to -x)
SW_Y = PCB_Y[1] - 2.5                              # its mounting pads 0.7 mm inside the board edge
_x60 = kicad("Connector_AMASS.3dshapes/AMASS_XT60-F_1x02_P7.2mm_Vertical.step").solids()
_good = [s_ for s_ in _x60[1:] if s_.is_valid][0]            # one contact in KiCad's model does not tessellate closed:
XT60_BODY = Compound(children=[_x60[0]] + [Pos(c.center().X - _good.center().X, 0, 0) * _good for c in _x60[1:]])
def _xt30_mated():
    """AMASS XT30U, mated (no maker 3D model; drawn from its datasheet outline): the D-profile female socket on the
    board (10.2 x 5.2, chamfered on one long side), a seam, the male plug on top with its grip grooves"""
    def d_prof(i):
        hx, hy, ch = 5.1 - i, 2.6 - i, 1.2
        return Polygon((-hx, -hy), (hx, -hy), (hx, hy - ch), (hx - ch, hy), (-hx + ch, hy), (-hx, hy - ch), align=None)
    body = extrude(d_prof(0.0), 8.0) + Pos(0, 0, 7.99) * extrude(d_prof(0.35), 0.62) + \
        Pos(0, 0, 8.6) * extrude(d_prof(0.1), XT30_H - 8.6)
    for z in (12.5, 14.0, 15.5):                                   # grip grooves across the plug's long faces
        body = body - Pos(0, 0, z) * Box(12.0, 6.0, 0.5, align=C) + Pos(0, 0, z) * extrude(d_prof(0.35), 0.5)
    return Pos(2.5, 0, 0) * body


XT30_BODY = _xt30_mated()                          # XT30 pair, mated


def power_board():
    b = Board("main", [(-90.0, PCB_Y[0]), (90.0, PCB_Y[0]), (90.0, PCB_Y[1]), (-90.0, PCB_Y[1])],
              thickness=1.6, copper_oz=2.0, clearance=0.15, max_rise_c=20.0, corner_r=5.0)
    for p in POSTS:
        b.hole(p, 2.7, keepout=4.6)                       # M2.5 on the chassis posts (R4)
    P = "Package_TO_SOT_SMD.3dshapes/"
    # power entry and switch
    b.place("J1", "Connector_AMASS:AMASS_XT60-F_1x02_P7.20mm_Vertical", XT60, 180, "XT60-F", "AMASS XT60-F",
            body=XT60_BODY)
    b.place("D1", "Diode_SMD:D_SMB", (-38.0, -30.0), 0, "SMBJ28A", "Littelfuse SMBJ28A", model="Diode_SMD.3dshapes/D_SMB.step")
    b.place("RS1", "Resistor_SMD:R_2512_6332Metric", (-30.0, -42.0), 0, "1m 3W", "Vishay WSLP25121L000FEA",
            model="Resistor_SMD.3dshapes/R_2512_6332Metric.step")
    for ref, y in (("Q1", -47.0), ("Q2", -37.0)):
        b.place(ref, "Package_TO_SOT_SMD:TDSON-8-1", (-14.0, y), 180, "60V 1m45", "Infineon BSC014N06NS",
                model=P + "TDSON-8-1.step")
    b.place("U1", "Package_SO:MSOP-10_3x3mm_P0.5mm", (-28.0, -22.0), 0, "LM5069", "TI LM5069MM-2/NOPB",
            model="Package_SO.3dshapes/MSOP-10_3x3mm_P0.5mm.step")
    R06, C06 = "Resistor_SMD:R_0603_1608Metric", "Capacitor_SMD:C_0603_1608Metric"
    r06m, c06m = "Resistor_SMD.3dshapes/R_0603_1608Metric.step", "Capacitor_SMD.3dshapes/C_0603_1608Metric.step"
    for ref, at, val, mpn in (("R1", (-37.0, -16.0), "102k", "RC0603FR-07102KL"), ("R2", (-37.0, -19.0), "6k65", "RC0603FR-076K65L"),
                              ("R3", (-37.0, -22.0), "10k", "RC0603FR-0710KL"), ("R10", (-19.0, -18.0), "10k", "RC0603FR-0710KL"),
                              ("RG1", (-5.0, -45.1), "10R", "RC0603FR-0710RL"), ("RG2", (-5.0, -35.1), "10R", "RC0603FR-0710RL"),
                              ("R7", (-40.0, 30.0), "100k", "RC0603FR-07100KL"), ("R8", (-40.0, 27.0), "10k", "RC0603FR-0710KL"),
                              ("R9", (-52.0, 30.0), "10k", "RC0603FR-0710KL"), ("R4", (12.0, 22.0), "100k", "RC0603FR-07100KL"),
                              ("R5", (12.0, 18.0), "13k7", "RC0603FR-0713K7L")):
        b.place(ref, R06, at, 0, val, mpn, model=r06m)
    b.place("R11", R06, (-33.0, -14.5), 0, "10R", "RC0603FR-0710RL", model=r06m)          # U1 supply filter
    b.place("C13", C06, (-29.5, -14.5), 0, "1u", "X7R 50 V", model=c06m)
    b.place("D2", "Package_TO_SOT_SMD:SOT-23", (-20.0, 80.5), 0, "PESD2CAN", "Nexperia PESD2CAN,215",
            model="Package_TO_SOT_SMD.3dshapes/SOT-23.step")                                   # CAN bus ESD clamp
    b.place("D3", "LED_SMD:LED_0603_1608Metric", (45.0, 28.0), 0, "green", "Kingbright APT1608SGC",
            model="LED_SMD.3dshapes/LED_0603_1608Metric.step")                                # 5 V on
    b.place("R12", R06, (45.0, 31.0), 0, "1k", "RC0603FR-071KL", model=r06m)
    for ref, at, val in (("C12", (-19.0, -24.0), "10n"), ("C11", (-36.0, 27.0), "100n"), ("C7", (20.0, 25.0), "100n"),
                         ("C8", (-37.0, 84.0), "100n"), ("C9", (21.0, 47.0), "100n"), ("C10", (21.0, 41.0), "100n")):
        b.place(ref, C06, at, 0, val, "X7R 50 V", model=c06m)
    for ref, x in (("CB1", 12.0), ("CB2", 32.0)):
        b.place(ref, "Capacitor_SMD:CP_Elec_10x10.5", (x, -40.0), 0, "330u 35V", "Panasonic EEE-FK1V331P",
                model="Capacitor_SMD.3dshapes/CP_Elec_10x10.5.step")
    b.place("SW1", "Button_Switch_SMD:SW_SPDT_PCM12", (SW_X, SW_Y), 180, "PCM12", "C&K PCM12SMTR",
            model="Button_Switch_SMD.3dshapes/SW_SPDT_PCM12.step", overhang=True)   # its lever reaches the wall
    # 5 V buck
    b.place("U2", "Package_TO_SOT_SMD:SOT-23-6", (20.0, 20.0), 0, "LMR51420", "TI LMR51420YDDCR", model=P + "SOT-23-6.step")
    b.place("L1", "Inductor_SMD:L_Bourns_SRN6045TA", (31.0, 20.0), 0, "10u", "Bourns SRN6045TA-100M",
            model="Inductor_SMD.3dshapes/L_Bourns_SRN6045TA.step")
    for ref, at in (("C3", (22.0, 12.0)), ("C4", (22.0, 8.0))):
        b.place(ref, "Capacitor_SMD:C_1210_3225Metric", at, 0, "10u 50V", "GRM32ER71H106KA12L",
                model="Capacitor_SMD.3dshapes/C_1210_3225Metric.step")
    for ref, at in (("C5", (38.0, 14.0)), ("C6", (38.0, 10.0))):
        b.place(ref, "Capacitor_SMD:C_0805_2012Metric", at, 0, "22u 10V", "GRM21BR61A226ME44L",
                model="Capacitor_SMD.3dshapes/C_0805_2012Metric.step")
    # logic: ESP32 sockets (DevKit V1 30-pin, rows 25.4 apart), CAN, IMU
    # ESP32 DevKit V1 (DOIT, 30 pin): pins measured from its STEP: rows 25.4 apart, pin 1 at the antenna end
    b.place("H1", "Connector_PinSocket_2.54mm:PinSocket_1x15_P2.54mm_Vertical", (-17.44, 66.85), 270, "socket 1x15",
            "Samtec SSW-115-01-T-S")             # (its 3D body: the ESP32 catalogue model's 8.5 mm header envelope)
    b.place("H2", "Connector_PinSocket_2.54mm:PinSocket_1x15_P2.54mm_Vertical", (-17.44, 41.45), 270, "socket 1x15",
            "Samtec SSW-115-01-T-S")
    b.place("U3", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", (-25.0, 85.0), 0, "SN65HVD230", "TI SN65HVD230DR",
            model="Package_SO.3dshapes/SOIC-8_3.9x4.9mm_P1.27mm.step")
    b.place("RT", "Resistor_SMD:R_0805_2012Metric", (-16.0, 85.0), 90, "120R", "RC0805FR-07120RL",
            model="Resistor_SMD.3dshapes/R_0805_2012Metric.step")
    b.place("U4", "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y", (16.0, 44.0), 0, "ICM-42688-P", "TDK ICM-42688-P",
            model="Package_LGA.3dshapes/LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y.step")
    # motor connectors
    for i, ((leg, k), (x, y)) in enumerate(XT.items()):
        e = LEGS[leg][1]
        b.place(f"J{2 + i}", "Connector_AMASS:AMASS_XT30UPB-F_1x02_P5.0mm_Vertical", (x, y - 2.5), 90, "XT30-F",
                "AMASS XT30UPB-F", body=XT30_BODY, note=f"motor {leg} {('abad', 'hip', 'knee')[k]} power")
        b.place(f"J{14 + i}", "Connector_JST:JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Vertical", (x - e * 12.0, y), 90,
                "GH 4p", "JST BM04B-GHS-TBT", model="Connector_JST.3dshapes/JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Vertical.step",
                note=f"motor {leg} {('abad', 'hip', 'knee')[k]} CAN")
    XT30S, GHS = [f"J{2 + i}" for i in range(12)], [f"J{14 + i}" for i in range(12)]
    # r5: 24 V out for the Raspberry Pi's 5 V BEC (on the left VBUS spine) and the Pi <-> ESP32 UART (UART2)
    b.place("J26", "Connector_AMASS:AMASS_XT30UPB-F_1x02_P5.0mm_Vertical", (AUX_XT[0], AUX_XT[1] - 2.5), 90, "XT30-F",
            "AMASS XT30UPB-F", body=XT30_BODY, note="24 V out to the Pi's 5 V BEC")
    b.place("J27", "Connector_JST:JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Vertical", UART_GH, 90, "GH 4p",
            "JST BM04B-GHS-TBT", model="Connector_JST.3dshapes/JST_GH_BM04B-GHS-TBT_1x04-1MP_P1.25mm_Vertical.step",
            note="UART to the Raspberry Pi")
    # r6: charge input from the belly pads (the dock's pogo pins): J28 -> D4 Schottky -> VIN, the battery side of the
    # hot-swap switch (the pack charges with the robot off); D4 also keeps the exposed pads dead when undocked
    b.place("J28", "Connector_AMASS:AMASS_XT30UPB-F_1x02_P5.0mm_Vertical", CHG_P1, 180, "XT30-F",
            "AMASS XT30UPB-F", body=XT30_BODY, note="charge in from the belly pads")
    b.place("D4", "Diode_SMD:D_PowerDI-5", CHG_D, 90, "45V 10A", "Diodes Inc PDS1045-13",
            model="Diode_SMD.3dshapes/D_PowerDI-5.step")
    # no copper on either layer under the DevKit's antenna (its keep-out, 15 mm round the module's antenna end,
    # reaches down to this board 8.5 mm below): the IMU moved out of it in r4
    b.keepout([(-15.0, 30.0), (6.5, 30.0), (6.5, 78.5), (-15.0, 78.5)], "FB", "ESP32 antenna")

    # ---- nets (pin numbers are the footprints'; ESP32 DevKit V1 (DOIT 30 pin), from the antenna end: H1 = EN VP VN
    # D34 D35 D32 D33 D25 D26 D27 D14 D12 D13 GND VIN, H2 = D23 D22 TX0 RX0 D21 D19 D18 D5 TX2 RX2 D4 D2 D15 GND 3V3)
    V = 25.2
    b.net("VIN", [("J1", "1"), ("D1", "1"), ("RS1", "1"), ("R11", "1"), ("R1", "1"), ("D4", "1")], amps=30.0, volts=V)
    b.net("VCHG", [("J28", "1"), ("D4", "2")], amps=4.0, volts=V)
    b.net("VINF", [("R11", "2"), ("U1", "2"), ("C13", "1")], amps=0.01, volts=V)
    b.net("VD", [("RS1", "2"), ("Q1", "5"), ("Q2", "5"), ("U1", "1")], amps=30.0, volts=V)
    b.net("VBUS", [("Q1", s_) for s_ in "123"] + [("Q2", s_) for s_ in "123"] + [(j, "1") for j in XT30S] + [("J26", "1")]
          + [("U1", "9"), ("CB1", "1"), ("CB2", "1"), ("U2", "5"), ("U2", "4"), ("C3", "1"), ("C4", "1"), ("R7", "1")],
          amps=30.0, volts=V)
    b.net("GND", [("J1", "2"), ("D1", "2"), ("U1", "5"), ("R3", "2"), ("R10", "2"), ("C12", "2"), ("R8", "2"),
                  ("C11", "2"), ("CB1", "2"), ("CB2", "2"), ("SW1", "1"), ("U2", "2"), ("C3", "2"), ("C4", "2"),
                  ("C5", "2"), ("C6", "2"), ("R5", "2"), ("H1", "14"), ("H2", "14"), ("U3", "2"), ("U3", "8"),
                  ("C8", "2"), ("U4", "6"), ("C9", "2"), ("C10", "2"), ("C13", "2"), ("D2", "3"), ("D3", "1")] + [(j, "2") for j in XT30S] + [(j, "3") for j in GHS] + [("J26", "2"), ("J27", "3"), ("J28", "2")],
          amps=30.0, volts=V)
    b.net("GATE", [("U1", "10"), ("RG1", "1"), ("RG2", "1")], amps=0.05, volts=V)
    b.net("G1", [("RG1", "2"), ("Q1", "4")], amps=0.05, volts=V)
    b.net("G2", [("RG2", "2"), ("Q2", "4")], amps=0.05, volts=V)
    b.net("UVLO", [("U1", "3"), ("R1", "2"), ("R2", "1"), ("SW1", "2")], amps=0.01, volts=V)
    b.net("OVLO", [("U1", "4"), ("R2", "2"), ("R3", "1")], amps=0.01, volts=V)
    b.net("TIMER", [("U1", "6"), ("C12", "1")], amps=0.01, volts=V)
    b.net("PWR", [("U1", "7"), ("R10", "1")], amps=0.01, volts=V)
    b.net("PGD", [("U1", "8"), ("R9", "2"), ("H1", "4")], amps=0.01, volts=3.3)          # D34 (input only)
    b.net("VSENSE", [("R7", "2"), ("R8", "1"), ("C11", "1"), ("H1", "5")], amps=0.01, volts=3.3)   # D35 (ADC1_7)
    b.net("SW", [("U2", "6"), ("L1", "1"), ("C7", "2")], amps=1.5, volts=V)
    b.net("CB", [("U2", "1"), ("C7", "1")], amps=0.1, volts=V)
    b.net("FB", [("U2", "3"), ("R4", "2"), ("R5", "1")], amps=0.01, volts=1.0)
    b.net("5V", [("L1", "2"), ("C5", "1"), ("C6", "1"), ("R4", "1"), ("H1", "15"), ("R12", "1")], amps=1.5, volts=5.0)
    b.net("LED", [("R12", "2"), ("D3", "2")], amps=0.01, volts=5.0)
    b.net("3V3", [("H2", "15"), ("U3", "3"), ("C8", "1"), ("U4", "5"), ("U4", "8"), ("C9", "1"), ("C10", "1"), ("R9", "1")],
          amps=0.2, volts=3.3)
    b.net("CAN_TX", [("H2", "8"), ("U3", "1")], amps=0.01, volts=3.3)        # D5
    b.net("CAN_RX", [("H2", "11"), ("U3", "4")], amps=0.01, volts=3.3)       # D4
    b.net("CANH", [("U3", "7"), ("RT", "1"), ("D2", "2")] + [(j, "1") for j in GHS], amps=0.05, volts=3.3)
    b.net("CANL", [("U3", "6"), ("RT", "2"), ("D2", "1")] + [(j, "2") for j in GHS], amps=0.05, volts=3.3)
    b.net("SCK", [("H2", "7"), ("U4", "13")], amps=0.01, volts=3.3)          # D18 (VSPI)
    b.net("MOSI", [("H2", "1"), ("U4", "14")], amps=0.01, volts=3.3)         # D23
    b.net("MISO", [("H2", "6"), ("U4", "1")], amps=0.01, volts=3.3)          # D19
    b.net("IMU_CS", [("H2", "13"), ("U4", "12")], amps=0.01, volts=3.3)      # D15
    b.net("UART_TX", [("H2", "9"), ("J27", "1")], amps=0.01, volts=3.3)      # TX2 (GPIO17) -> Pi RXD
    b.net("UART_RX", [("H2", "10"), ("J27", "2")], amps=0.01, volts=3.3)     # RX2 (GPIO16) <- Pi TXD

    # ---- copper: the power path in pours (2 oz both layers: VIN, VD, VBUS on top; GND the whole bottom), signals routed
    top_pours = {
        "VIN": [(-51.0, -50.0), (-31.4, -50.0), (-31.4, -34.0), (-38.0, -34.0), (-38.0, -28.5), (-43.0, -28.5),
                (-43.0, -34.0), (-51.0, -34.0)],                      # D4's cathode tab overlaps its top edge
        "VD": [(-29.5, -50.0), (-13.2, -50.0), (-13.2, -34.0), (-29.5, -34.0)],
    }
    I3 = 13.5                                   # a spine feeds 3 motors: 3 x 4.5 A rated (the 60 A peak is seconds)
    vbus = [([(-12.0, -53.0), (58.0, -53.0), (58.0, -12.0), (-12.0, -12.0)], None),   # A: from the FET sources
            ([(-86.0, -13.0), (86.0, -13.0), (86.0, -3.0), (-86.0, -3.0)], 27.0),     # B: across, above the GH columns
            ([(-86.0, -53.0), (-72.0, -53.0), (-72.0, -3.0), (-86.0, -3.0)], I3),      # C: rr column
            ([(72.0, -53.0), (86.0, -53.0), (86.0, -3.0), (72.0, -3.0)], I3),         # D: fr column
            ([(72.0, -3.0), (86.0, -3.0), (86.0, 100.0), (72.0, 100.0)], I3),         # E: right spine (fl)
            ([(-86.0, -3.0), (-72.0, -3.0), (-72.0, 100.0), (-86.0, 100.0)], I3)]     # F: left spine (rl)
    b.silk_text = [("PROMETHEUS  QDD POWER / CAN", (30.0, 64.0), 3.2, 0.0), ("rev r6  ·  6S IN  ·  12 x AK60-6", (30.0, 58.5), 2.2, 0.0),
                   ("FL", (80.0, 59.0), 2.4, 0.0), ("FR", (80.0, -9.0), 2.4, 0.0), ("RL", (-80.0, 59.0), 2.4, 0.0),
                   ("RR", (-80.0, -9.0), 2.4, 0.0), ("CHG", (-49.5, -18.5), 1.8, 0.0)]   # legend (renders only)
    return b, top_pours, vbus


def board_pours(b, top_pours, vbus):
    x0, x1 = -90.0, 90.0
    y0, y1 = PCB_Y
    # pours first: VIN, VD, VBUS on top (2 oz), GND the whole bottom in current zones (the middle power band carries
    # the 30 A return, each corner / outer column three motors' returns, the logic area a few amps)
    for n, poly in top_pours.items():
        b.pour(n, "F", poly)
    for poly, amps in vbus:
        b.pour("VBUS", "F", poly, amps=amps)
    for poly, amps in (([(-62.0, y0), (62.0, y0), (62.0, -3.0), (-62.0, -3.0)], 30.0),
                       ([(x0, y0), (-62.0, y0), (-62.0, y1), (x0, y1)], 13.5),
                       ([(62.0, y0), (x1, y0), (x1, y1), (62.0, y1)], 13.5),
                       ([(-62.0, -3.0), (62.0, -3.0), (62.0, y1), (-62.0, y1)], 2.0)):
        b.pour("GND", "B", poly, amps=amps)
    # r6 VCHG (4 A): J28's + pin straight across to D4's anode pair, beside the VIN pour D4's cathode sits in
    ya = CHG_D[1] + 2.862
    b.track("VCHG", "F", [CHG_P1, (CHG_D[0], CHG_P1[1] - 2.5), (CHG_D[0], ya)], width=1.0)
    b.track("VCHG", "F", [(CHG_D[0] - 0.92, ya), (CHG_D[0] + 0.92, ya)], width=1.0)


def board_route(b, top_pours, vbus):
    probs = []
    widths = {"SW": 0.8, "5V": 0.8, "3V3": 0.25, "CANH": 0.3, "CANL": 0.3, "SCK": 0.15, "MOSI": 0.15, "MISO": 0.15,
              "IMU_CS": 0.15}
    b.fanout(width=0.15)
    ko_all = list(top_pours.values()) + [p for p, _ in vbus]
    # every small GND pin down to the bottom pour first (vias need room), then the signals, then the power pins' links
    gnd_small = [p for p in b.nets["GND"]["pins"] if not (p[0].startswith("J") and p[1] == "2" and p[0] != "J1")
                 and p[0] not in ("H1", "H2", "J1")]
    probs += route(b, "GND", width=0.3, amps=0.5, only=gnd_small, keepout={"F": ko_all})
    ko = lambda own: {"F": [p for p in ko_all if p not in own]}
    probs += route(b, "VBUS", width=0.25, amps=0.01, only=[("U1", "9")], keepout=ko([p for p, _ in vbus]))
    for n in ("UVLO", "OVLO", "PGD", "TIMER", "PWR", "GATE", "G1", "G2"):        # the hot-swap controller's pins first
        probs += route(b, n, width=0.25, keepout={"F": ko_all})
    probs += route(b, "VIN", width=0.25, amps=0.01, only=[("R11", "1"), ("R1", "1")], keepout=ko([top_pours["VIN"]]))
    probs += route(b, "VINF", width=0.25, keepout={"F": ko_all})
    probs += route(b, "VD", width=0.25, amps=0.01, only=[("U1", "1")], keepout=ko([top_pours["VD"]]))
    probs += route(b, "VBUS", width=0.6, amps=1.0, only=[("U2", "5"), ("U2", "4"), ("C3", "1"), ("C4", "1"), ("R7", "1")],
                   keepout=ko([p for p, _ in vbus]))
    for n in ("CB", "SW", "FB", "5V", "LED", "VSENSE", "CAN_TX", "CAN_RX", "SCK", "MOSI", "MISO", "IMU_CS", "UART_TX", "UART_RX", "3V3",
              "CANH", "CANL"):
        probs += route(b, n, width=widths.get(n, 0.25), keepout={"F": ko_all})
    return probs


# for the schematic (pcb.schematic): pin functions from the makers' datasheets, and the board's functional blocks
PCB_PIN_NAMES = {
    "U1": dict(zip("1 2 3 4 5 6 7 8 9 10".split(), "SENSE VIN UVLO OVLO GND TIMER PWR PGD OUT GATE".split())),
    "U2": dict(zip("1 2 3 4 5 6".split(), "CB GND FB EN VIN SW".split())),
    "U3": dict(zip("1 2 3 4 5 6 7 8".split(), "D GND VCC R Vref CANL CANH Rs".split())),
    "U4": {"1": "SDO", "5": "VDDIO", "6": "GND", "8": "VDD", "12": "CS", "13": "SCLK", "14": "SDI"},
    "Q1": {"1": "S", "2": "S", "3": "S", "4": "G", "5": "D"}, "Q2": {"1": "S", "2": "S", "3": "S", "4": "G", "5": "D"},
    "J1": {"1": "+", "2": "-"}, "SW1": {"1": "A", "2": "COM", "3": "B"}, "D2": {"1": "CANL", "2": "CANH", "3": "GND"},
    "H1": dict(zip([str(i) for i in range(1, 16)], "EN VP VN D34 D35 D32 D33 D25 D26 D27 D14 D12 D13 GND VIN".split())),
    "H2": dict(zip([str(i) for i in range(1, 16)], "D23 D22 TX0 RX0 D21 D19 D18 D5 TX2 RX2 D4 D2 D15 GND 3V3".split())),
    **{f"J{2 + i}": {"1": "+", "2": "-"} for i in range(12)},
    **{f"J{14 + i}": {"1": "CANH", "2": "CANL", "3": "GND"} for i in range(12)},
    "J26": {"1": "+", "2": "-"}, "J27": {"1": "TX", "2": "RX", "3": "GND", "4": "NC"}, "J28": {"1": "+", "2": "-"},
    "D4": {"1": "K", "2": "A"}}
PCB_GROUPS = [("Battery in, protection, hot-swap switch", ["J1", "D1", "RS1", "Q1", "Q2", "RG1", "RG2"]),
              ("LM5069 hot-swap controller", ["U1", "R11", "C13", "R1", "R2", "R3", "R10", "C12", "SW1"]),
              ("24 V bus: bulk caps, battery sense", ["CB1", "CB2", "R7", "R8", "C11", "R9"]),
              ("24 V -> 5 V buck, power LED", ["U2", "L1", "C3", "C4", "C5", "C6", "C7", "R4", "R5", "R12", "D3"]),
              ("ESP32 DevKit V1, 30 pin (on sockets)", ["H1", "H2"]),
              ("CAN bus + IMU", ["U3", "C8", "RT", "D2", "U4", "C9", "C10"]),
              ("Motor power (XT30) - fl, fr", [f"J{2 + i}" for i in range(6)]),
              ("Motor power (XT30) - rl, rr", [f"J{2 + i}" for i in range(6, 12)]),
              ("Motor CAN (JST-GH, daisy chain)", [f"J{14 + i}" for i in range(12)]),
              ("Raspberry Pi: 24 V out, UART", ["J26", "J27"]),
              ("Dock charge input", ["J28", "D4"])]

MAIN, _tp, _vb = power_board()
board_pours(MAIN, _tp, _vb)
PCB_ROUTE_PROBLEMS = cached_route(MAIN, lambda b_: board_route(b_, _tp, _vb), tag="qdd-main-r6")
PCBS = {"main": MAIN}
parts.update(MAIN.parts(PCB_Z))                    # main_pcb, main_copper_top / _bottom, main_parts (the components)
parts["esp32"] = Pos(-60.0, 40.0, PCB_TOP + CU_T + 8.5) * board("esp32_devkit")   # in H1 / H2 (8.5 mm socket stack)
LEVER = Pos(SW_X + 0.58, SW_Y + 2.37, PCB_TOP + CU_T + 0.8) * Box(1.3, 1.55, 0.8)                     # the PCM12's lever nub
slider = Pos(SW_X + 0.58, (SW_Y + 1.65 + Y_BODY + 0.6) / 2, PCB_TOP + CU_T + 1.0) * Box(3.5, Y_BODY + 0.6 - SW_Y - 1.65, 2.0)
parts["switch_slider"] = slider - LEVER

# ---- wiring: each motor's lead (XT30 power pair + CAN pair in one sleeve) to the board, the battery lead -----------
MOTOR_OD, LEAD_OD = 6.5, 8.0
Z_RUN = {k: PCB_TOP + XT30_H + dz for k, dz in ((0, 9.0), (1, 18.0), (2, 27.0))}   # each lead at its own height


def lead_routes(leg, s, e, abad=ABAD, hip=HIP, knee=KNEE):
    AM, A, H0, H, K = frames(s, e, abad, hip, knee)
    HM = A * H0 * Pos(0, 0, Z_HB) * Rot(0, 0, gland_angle_hip(s, e))
    gy, gz = GROMMET[leg]
    out = []
    for k in range(3):
        xx, yy = XT[(leg, k)]
        top = [(xx, yy, Z_RUN[k]), (xx, yy, PCB_TOP + XT30_H + 0.3)]
        if k == 0:                                   # abad: out of its gland, past the collar, over the board
            r = [at(AM, (37.5, 0, -33.0)), at(AM, (52.0, 0, -33.0)), (e * 95.0, s * 12.0, ZA + 4.0)]
        else:
            dy = -LEAD_DY if k == 1 else LEAD_DY     # the hip and knee leads share the grommet, side by side
            y_ = gy + s * dy
            # free span from the bracket (near the abad axis, where it sweeps least) to a clip on the end wall, down
            # the wall and in through the grommet
            hole = [at(A, (e * 164.0, y_, ZA + 50.0)), at(A, (e * 144.0, y_, ZA + 50.0)),   # straight through the tie
                    (e * (X_END + 6.0), y_, ZA + 68.0), (e * (X_END + 6.0), y_, gz),
                    (e * (X_END - END_T - 8.0), y_, gz), (e * 86.0, y_, Z_RUN[k])]
            if k == 1:                               # hip: up out of its gland, inward over the bracket, down
                r = [at(HM, (37.5, 0, -33.0)), at(HM, (47.0, 0, -33.0))] + hole
            else:                                    # knee: out of the thigh cup (up and back), a loop over the hip
                g = math.radians(knee_gland(s * e))
                r = [at(H, (37.5 * math.cos(g), 37.5 * math.sin(g), 49.0)),
                     at(H, (66.0 * math.cos(g), 66.0 * math.sin(g), 49.0)),
                     at(H, (66.0 * math.cos(g), 66.0 * math.sin(g), 26.0)),
                     at(A, (e * (XH - 18.0), y_, ZH + 60.0))] + hole
        out.append(r + top)
    return out


ROUTES = {}
for leg, (s, e) in LEGS.items():
    for k, r in enumerate(lead_routes(leg, s, e)):
        ROUTES[f"lead_{leg}_{k}"] = r
        parts[f"lead_{leg}_{k}"] = cable(r, MOTOR_OD)
ROUTES["lead_batt"] = [(-69.0, BAT_Y0 + 21.5, Z_FLOOR + 23.0), (-76.0, BAT_Y0 + 21.5, Z_FLOOR + 23.0),
                       (-76.0, -60.0, PCB_TOP + 14.0), (XT60[0] - 3.6, XT60[1], PCB_TOP + 30.0),
                       (XT60[0] - 3.6, XT60[1], PCB_TOP + 18.0)]           # into the XT60 plug on the socket
parts["lead_batt"] = cable(ROUTES["lead_batt"], LEAD_OD)

# ---- zip ties: one per leg through the bracket tab's slot, round both leads (they move with the abad bracket)
for leg, (s, e) in LEGS.items():
    A = frames(s, e)[1]
    zc = ZA + 50.0
    tie_plane = Plane(origin=(e * (TAB_X[0] + 4.0), 0, 0), x_dir=(0, s, 0), z_dir=(s, 0, 0))   # local (u, v) = (s y, z)
    parts[f"tie_{leg}"] = A * zip_tie(tie_plane, [("circle", (30.0 - LEAD_DY, zc), MOTOR_OD / 2),
                                                  ("circle", (30.0 + LEAD_DY, zc), MOTOR_OD / 2),
                                                  ("rect", (TAB_Y[0], ZA + 46.0), (TAB_Y[1], TAB_TOP))],
                                   head_at=(30.0 + LEAD_DY + 10.0, zc))     # head outboard: the pair swings inward

# ---- lead clips: a printed snap-in clip per leg on the end wall's outer face holds the hip and knee leads where the
# free span from the bracket ends and the drop to the grommet starts; 2 x M3 x 16 into pilots in the end wall
CLIP_X, CLIP_Y, CLIP_Z = (X_END, X_END + 13.0), (15.0, 45.0), (ZA + 33.0, ZA + 47.0)
CLIP_SCREWS_Y = (18.0, 42.0)
for leg, (s, e) in LEGS.items():
    x0, x1 = sorted((e * CLIP_X[0], e * CLIP_X[1]))
    y0, y1 = sorted((s * CLIP_Y[0], s * CLIP_Y[1]))
    clip = Pos((x0 + x1) / 2, (y0 + y1) / 2, CLIP_Z[0]) * Box(x1 - x0, y1 - y0, CLIP_Z[1] - CLIP_Z[0], align=C)
    clip = safe_fillet(clip, clip.edges().filter_by(Axis.X), 3.0)
    rest = lead_routes(leg, s, e, 0.0, 49.97, 80.48)            # the clip is cut once, round the leads at rest
    for k in (1, 2):
        r = rest[k]
        clip -= cable(r, MOTOR_OD + 0.6)                       # snug: the lead is fixed from here to the grommet
        yk = r[-4][1]                                            # the lead's y along the end wall
        xs = sorted((e * (X_END + 6.0), e * (CLIP_X[1] + 1.0)))
        clip -= Pos((xs[0] + xs[1]) / 2, yk, (CLIP_Z[0] + CLIP_Z[1]) / 2) * Box(xs[1] - xs[0], MOTOR_OD - 1.0, 40.0)  # snap-in slot
    for i, yy in enumerate(CLIP_SCREWS_Y):
        loc = Location(Plane(origin=(e * CLIP_X[1], s * yy, ZA + 40.0), z_dir=(e, 0, 0)))
        clip -= loc * Pos(0, 0, -CLIP_X[1] + CLIP_X[0] - 0.1) * Cylinder(M3_CLR / 2, CLIP_X[1] - CLIP_X[0] + 0.2, align=C)
        parts["chassis"] = parts["chassis"] - loc * Pos(0, 0, -(CLIP_X[1] - CLIP_X[0]) - 4.0) * Cylinder(M3_PILOT / 2, 4.1, align=C)
        parts[f"screw_clip_{leg}_{i + 1}"] = loc * socket_head_screw("M3", 16, thread="pilot")
    parts[f"clip_{leg}"] = clip

# ---- function ------------------------------------------------------------------------------------------------------
OUTPUTS = {"abad_deg": ABAD, "hip_deg": HIP, "knee_deg": KNEE, "knee_motor_deg": 2.0 * KNEE}
STALL, SPEED = AK60_6["stall_Nm"], AK60_6["speed_dps"]
MASS_KG = 8.0                                                       # checked against the harness's mass below
_F_FOOT = 2.5 * MASS_KG * 9.81 / 2                                  # N, a diagonal pair at 2.5 g
ABAD_SIDE_NM = round(0.15 * _F_FOOT * ZA / 1000.0, 2)              # side load 0.15 x the foot force, lever = abad height
HIP_FWD_NM = round(0.2 * _F_FOOT * ZH / 1000.0, 2)                 # push-off / braking 0.2 x, lever = hip height
ACTUATORS = {
    "ABAD": {"output": "abad_deg", "model": "CubeMars AK60-6", "stall_Nm": STALL, "speed_dps": SPEED,
             "travel": [-720, 720], "load_Nm": ABAD_SIDE_NM, "stance_joint": "abad_fl", "rate_dps": 400,
             "efficiency": 1.0, "safety": 1.5, "joints": [f"bracket_{l}" for l in LEGS]},
    "HIP": {"output": "hip_deg", "model": "CubeMars AK60-6", "stall_Nm": STALL, "speed_dps": SPEED,
            "travel": [-720, 720], "load_Nm": HIP_FWD_NM, "stance_joint": "hip_fl", "rate_dps": 600,
            "efficiency": 1.0, "safety": 1.5, "joints": [f"thigh_{l}" for l in LEGS]},
    "KNEE": {"output": "knee_motor_deg", "model": "CubeMars AK60-6 + 2:1 belt", "stall_Nm": STALL, "speed_dps": SPEED,
             "travel": [-720, 720], "load_Nm": 0.5, "stance_joint": "knee_fl", "rate_dps": 600,
             "efficiency": 0.95, "safety": 1.5, "joints": [f"shank_{l}" for l in LEGS], "ratio": 2.0}}
MOTION = [{"param": "ABAD", "range": [-15.0, 25.0], "steps": 4, "unit": "deg"},
          {"param": "HIP", "range": [0.0, 90.0], "steps": 4, "unit": "deg"},
          {"param": "KNEE", "range": [30.0, 150.0], "steps": 4, "unit": "deg"}]
_pt = lambda loc: [round(v, 3) for v in (loc.position.X, loc.position.Y, loc.position.Z)]
_KNEE_SET = lambda l: [f"pulley32_{l}", f"axle_{l}", f"shank_{l}", f"foot_{l}"]
_THIGH_SET = lambda l: [f"hub_{l}", f"motor_knee_{l}", f"flange_{l}", f"pulley16_{l}", f"belt_{l}", f"cover_{l}",
                        f"brg_a_{l}", f"brg_b_{l}", *_KNEE_SET(l)]
JOINTS = []
for _l, (_s, _e) in LEGS.items():                      # all 12: the MuJoCo export builds its body tree from them
    _AM, _A, _H0, _H, _K = frames(_s, _e)
    JOINTS += [{"name": f"abad_{_l}", "part": f"bracket_{_l}", "axis": [[_e * XAO, _s * YA, ZA], [_s, 0, 0]],
                "range": [-15 - ABAD, 25 - ABAD], "carry": [f"motor_hip_{_l}", f"thigh_{_l}", f"tie_{_l}", *_THIGH_SET(_l)]},
               {"name": f"hip_{_l}", "part": f"thigh_{_l}", "axis": [[_e * XH, _s * Y0, ZH], [0, _e, 0]],
                "range": [0 - HIP, 90 - HIP], "carry": _THIGH_SET(_l)},
               {"name": f"knee_{_l}", "part": f"shank_{_l}", "axis": [_pt(_H * Pos(L1, 0, 0)), [0, _e, 0]],
                "range": [30 - KNEE, 150 - KNEE], "carry": [f"pulley32_{_l}", f"axle_{_l}", f"foot_{_l}"]}]
STANCE = {"cases": {"stand": [f"foot_{l}" for l in LEGS], "trot_a": ["foot_fl", "foot_rr"],
                    "trot_b": ["foot_fr", "foot_rl"]}, "factor": 2.5}
SUPPORT = {"feet": [f"foot_{l}" for l in LEGS], "margin": 10}
DRIVE = [{"name": f"knee {l}", "path": [f"motor_knee_{l}", f"flange_{l}", f"pulley16_{l}", f"belt_{l}", f"pulley32_{l}",
                                        f"axle_{l}", f"shank_{l}"], "torque_Nm": STALL, "ratio": 2.0} for l in LEGS]
GEAR_PAIRS = [[f"pulley16_{l}", f"belt_{l}"] for l in LEGS] + [[f"belt_{l}", f"pulley32_{l}"] for l in LEGS]
# ---- sensor / compute deck on the lid (r5): an RPLIDAR A1 at the front (its scan plane clear over everything), a
# Raspberry Pi 5 with its active cooler at the back (it runs the MPC, the planner and the lidar: the ESP32 cannot,
# and keeps the CAN / IMU real-time loop), a 5 V 5 A BEC for the Pi from the board's 24 V out (J26); the Pi's power
# and the UART to the ESP32 (J27) come up through one grommet in the lid. All on M2.5 standoffs screwed through
# the lid from below (a bench sub-assembly before the lid goes on); the lidar's base is tapped (M2.5), so its
# standoffs are male-female (a stud up into the base) and only the Pi has screws on top.
LID_TOP = Z_TOP + LID_T
PI_AT, PI_SO = (-95.0, -64.0), 8.0                 # microSD reachable clear of the rear leads' loop
LI_AT, LI_SO = (105.15, 35.15), 8.0                 # lidar frame origin, turned 180 deg: the head forward, cable aft
BEC_AT = (-80.0, 20.0)                              # its input end clear of the rear-left leads' loop
DECK_GROMMET, DECK_GROMMET_R = (-90.0, 10.0), 7.0
pi_at = Pos(PI_AT[0], PI_AT[1], LID_TOP + PI_SO)
lidar_at = Pos(LI_AT[0], LI_AT[1], LID_TOP + LI_SO) * Rot(0, 0, 180)
parts["pi"] = pi_at * board("rpi5", cooling="fan")
parts["lidar"] = lidar_at * board("rplidar_a1")
parts["bec_pi"] = Pos(BEC_AT[0], BEC_AT[1], LID_TOP) * board("ubec_5v5a")
_xy = lambda loc, x, y: tuple((loc * Pos(x, y, 0)).position)[:2]
DECK_HOLES = ([("pi", i + 1, _xy(pi_at, x, y), PI_SO, 1.3) for i, (x, y) in
               enumerate([(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)])] +
              [("lidar", i + 1, _xy(lidar_at, x, y), LI_SO, 3.0) for i, (x, y) in
               enumerate([(9.9, 14.3), (60.4, 14.3), (9.9, 56.0), (60.4, 56.0)])])
M25_CLR = 2.9
for who, i, (x, y), h, t_pcb in DECK_HOLES:
    parts["lid"] = parts["lid"] - Pos(x, y, Z_TOP - 0.1) * Cylinder(M25_CLR / 2, LID_T + 0.2, align=C)
    so = Cylinder(2.5, h, align=C) - Pos(0, 0, -0.1) * Cylinder(tap_drill_d("M2.5") / 2, 4.0, align=C)
    if who == "lidar":                          # male-female: a stud into the lidar's tapped base
        so += Pos(0, 0, h - 0.01) * Cylinder(tap_drill_d("M2.5") / 2, t_pcb + 0.01, align=C)
    else:
        so -= Pos(0, 0, h - 3.5) * Cylinder(tap_drill_d("M2.5") / 2, 3.6, align=C)
        parts[f"screw_{who}_{i}"] = Pos(x, y, LID_TOP + h + t_pcb) * socket_head_screw("M2.5", 4, thread="pilot")
    parts[f"standoff_{who}_{i}"] = Pos(x, y, LID_TOP) * so
    parts[f"screw_{who}_lid_{i}"] = Pos(x, y, Z_TOP) * Rot(180, 0, 0) * socket_head_screw("M2.5", 5, thread="pilot")
parts["lid"] = parts["lid"] - Pos(*DECK_GROMMET, Z_TOP - 0.1) * Cylinder(DECK_GROMMET_R, LID_T + 0.2, align=C)
_gx, _gy = DECK_GROMMET
_on = lambda x, y, dz: (x, y, LID_TOP + dz)
LIDAR_USB = tuple((lidar_at * Pos(96.8, 35.0, 8.0)).position)
PI_USB3 = tuple((pi_at * Pos(88.0, 29.05, 9.4)).position)
PI_5V, PI_TXRX = tuple((pi_at * Pos(12.0, 53.0, 9.9)).position), tuple((pi_at * Pos(20.0, 53.0, 9.9)).position)  # on the pin tips
ROUTES["lead_aux"] = [(AUX_XT[0], AUX_XT[1], PCB_TOP + XT30_H + 0.3), (AUX_XT[0], AUX_XT[1], Z_TOP - 8.0),
                      (_gx, _gy + 3.0, Z_TOP - 5.0), _on(_gx, _gy + 3.0, 1.6), _on(_gx, BEC_AT[1] + 12.0, 6.0),
                      _on(BEC_AT[0], BEC_AT[1] + 12.0, 6.0)]
ROUTES["lead_pi5v"] = [_on(BEC_AT[0] + 45.0, BEC_AT[1] + 12.0, 6.0), _on(BEC_AT[0] + 50.0, BEC_AT[1] + 12.0, 6.0),
                       _on(BEC_AT[0] + 50.0, BEC_AT[1], 28.0), _on(PI_5V[0], BEC_AT[1], 28.0),
                       _on(PI_5V[0], PI_5V[1], 28.0), PI_5V]
ROUTES["lead_uart"] = [(UART_GH[0], UART_GH[1], PCB_TOP + 3.0), (UART_GH[0], UART_GH[1], Z_TOP - 12.0),
                       (_gx, _gy - 3.0, Z_TOP - 5.0), _on(_gx, _gy - 3.0, 34.0), _on(PI_TXRX[0], _gy - 3.0, 34.0),
                       _on(PI_TXRX[0], PI_TXRX[1], 34.0), PI_TXRX]
ROUTES["lead_lidar"] = [LIDAR_USB, (0.0, LIDAR_USB[1], LIDAR_USB[2]), (0.0, PI_USB3[1], PI_USB3[2]), PI_USB3]
ROUTES["lead_chg"] = [(10.0, 0.0, Z_BOT + _pk), (10.0, 0.0, Z_FLOOR + CHG_BOSS[2] + 4.0),
                      (-50.0, -59.0, Z_FLOOR + CHG_BOSS[2] + 4.0), (-50.0, -59.0, PCB_TOP + 40.0),
                      (CHG_XT[0], CHG_XT[1], PCB_TOP + 40.0), (CHG_XT[0], CHG_XT[1], PCB_TOP + XT30_H + 0.3)]
# ---- stereo cameras (r7): two OV9281 global-shutter modules at the deck's front corners, 111 mm apart, level: tilted down,
# the front legs' lead loops and brackets come into the lower view; the boards stay under the lidar's scan band (344)
# (visual odometry and the dock's AprilTag). Each sits on a printed mount screwed through the lid from below; its
# ribbon (a 22-pin Pi 5 "mini" FFC, 11 mm) folds down onto the deck, runs aft (the left one under the lidar, lying
# on the right one where they cross), climbs over the Pi's edge and drops into MIPI0 / MIPI1.
CAM_LENS = {"l": (112.0, 55.5, 330.0), "r": (112.0, -55.5, 330.0)}     # lens fronts (the sim's cameras): 111 mm apart
CAM_TILT = 0.0
_cs, _cc = math.sin(math.radians(CAM_TILT)), math.cos(math.radians(CAM_TILT))
_CX, _CY, _CZ = Vector(0, 1, 0), Vector(_cs, 0, _cc), Vector(_cc, 0, -_cs)   # board x, y (up the board), z (the view)
_cam_pt = lambda o, x, y, z: o + _CX * x + _CY * y + _CZ * z
CAM_AT = {}
for _k, _lens in CAM_LENS.items():
    _o = Vector(*_lens) - _CX * 12.5 - _CY * 14.5 - _CZ * 18.0          # board origin from its lens front
    CAM_AT[_k] = Location(Plane(origin=_o, x_dir=_CX, z_dir=_CZ))
    parts[f"cam_{_k}"] = CAM_AT[_k] * board("ov9281_m12")
    _side = 1 if _k == "l" else -1                                   # the mount's column stands outboard
    _cx = 30.0 if _k == "l" else -5.0
    mt = Pos(12.5, 9.0, -6.5) * Box(25.0, 18.0, 3.0) + Pos(_cx, 9.0, -6.5) * Box(10.0, 18.0, 3.0)
    for hx, hy in [(2.0, 2.0), (23.0, 2.0), (2.0, 14.5), (23.0, 14.5)]:
        mt += Pos(hx, hy, -5.0) * Cylinder(2.0, 5.0, align=C)
        mt -= Pos(hx, hy, -9.0) * Cylinder(tap_drill_d("M2") / 2, 9.1, align=C)
    mt = CAM_AT[_k] * mt
    _top = _cam_pt(_o, _cx, 9.0, -6.5)
    mt += Pos(_top.X - 4.0, _top.Y, LID_TOP) * Box(14.0, 10.0, _top.Z - LID_TOP + 6.0, align=C)
    mt = mt - (CAM_AT[_k] * Pos(_cx, 9.0, 3.0) * Box(14.0, 30.0, 12.0))       # trimmed flush with the board's face
    parts[f"cam_mount_{_k}"] = mt
    for _i, _dx in enumerate((-8.0, -1.5)):
        _sx, _sy = _top.X + _dx, _top.Y
        parts["lid"] = parts["lid"] - Pos(_sx, _sy, Z_TOP - 0.1) * Cylinder(1.7, LID_T + 0.2, align=C)
        parts[f"cam_mount_{_k}"] = parts[f"cam_mount_{_k}"] - Pos(_sx, _sy, LID_TOP - 0.1) * Cylinder(
            tap_drill_d("M3") / 2, 8.0, align=C)
        parts[f"screw_cam_{_k}_{_i + 1}"] = Pos(_sx, _sy, Z_TOP) * Rot(180, 0, 0) * socket_head_screw("M3", 8, thread="pilot")
    for _i, (hx, hy) in enumerate([(2.0, 2.0), (23.0, 2.0), (2.0, 14.5), (23.0, 14.5)]):
        parts[f"screw_cam_{_k}_pcb_{_i + 1}"] = CAM_AT[_k] * Pos(hx, hy, 1.0) * socket_head_screw("M2", 6, thread="pilot")
    parts[f"cam_mount_{_k}"] = edge_break(parts[f"cam_mount_{_k}"], 0.8,      # broken; its seat on the lid and the
                                          keep=touching(parts["lid"]))           # camera board's face stay true
_MIPI = {"l": tuple((pi_at * Pos(49.05, 8.5, 5.3)).position), "r": tuple((pi_at * Pos(55.25, 8.5, 5.3)).position)}
_DZ = {"l": 0.65, "r": 0.2}                        # the left ribbon lies on the right one where they cross
_TOPZ = {"l": 329.0, "r": 323.0}
_RISE_X = {"l": 4.0, "r": -6.0}
for _k in ("l", "r"):
    _a = _cam_pt(CAM_AT[_k].position, 12.5, 0.0, -1.25)
    _down = -_CY
    _b = _a + _down * ((_a.Z - (LID_TOP + _DZ[_k])) / _cc)
    _y0, _y1 = CAM_LENS[_k][1], _MIPI[_k][1]
    _z = LID_TOP + _DZ[_k]
    _r = [tuple(_a), tuple(_b)]
    if _k == "l":                                  # aft, across under the lidar, aft again
        _r += [(25.0, _y0, _z), (25.0, _y1, _z)]
    _r += [(_RISE_X[_k], _y1, _z), (_RISE_X[_k], _y1, _TOPZ[_k]), (_MIPI[_k][0], _y1, _TOPZ[_k]), _MIPI[_k]]
    ROUTES[f"ribbon_{_k}"] = _r
    parts[f"ribbon_{_k}"] = ribbon(_r, width=11.0, flat_dir=tuple(_CZ))
DECK_OD = {"lead_aux": 3.0, "lead_pi5v": 2.6, "lead_uart": 1.4, "lead_lidar": 4.0, "lead_chg": 3.4}
for _n, _d in DECK_OD.items():
    parts[_n] = cable(ROUTES[_n], _d)

JOINS = [[f"bracket_{l}", f"motor_ab_{l}", "screwed (6 x M3 into the output boss)"] for l in LEGS] + \
        [[f"motor_hip_{l}", f"bracket_{l}", "screwed (6 x M3 into the rear housing face)"] for l in LEGS] + \
        [[f"hub_{l}", f"motor_hip_{l}", "screwed (6 x M3 into the output boss)"] for l in LEGS] + \
        [[f"thigh_{l}", f"hub_{l}", "screwed (6 x M3)"] for l in LEGS] + \
        [[f"motor_knee_{l}", f"thigh_{l}", "screwed (6 x M3 into the front housing face)"] for l in LEGS] + \
        [[f"flange_{l}", f"motor_knee_{l}", "screwed (6 x M3 into the output boss) + dowel"] for l in LEGS] + \
        [[f"pulley16_{l}", f"flange_{l}", "press fit (D-flat spigot + set screw)"] for l in LEGS] + \
        [[f"belt_{l}", f"pulley16_{l}", "belt on its pulleys"] for l in LEGS] + \
        [[f"cover_{l}", f"thigh_{l}", "screwed (4 x M3)"] for l in LEGS] + \
        [[f"brg_a_{l}", f"thigh_{l}", "press fit"] for l in LEGS] + [[f"brg_b_{l}", f"cover_{l}", "press fit"] for l in LEGS] + \
        [[f"axle_{l}", f"brg_a_{l}", "press fit"] for l in LEGS] + \
        [[f"pulley32_{l}", f"axle_{l}", "press fit (D-flat)"] for l in LEGS] + \
        [[f"shank_{l}", f"axle_{l}", "screwed (D-flat + M3 end screw)"] for l in LEGS] + \
        [[f"foot_{l}", f"shank_{l}", "press fit + glued"] for l in LEGS] + \
        [["lid", "chassis", "screwed (6 x M3)"]] + \
        [[f"lead_{l}_{k}", f"clip_{l}", "snap-fit (pressed into the clip)"] for l in LEGS for k in (1, 2)] + \
        [[f"motor_ab_{l}", "chassis", "screwed (6 x M3 into the rear housing face)"] for l in LEGS] + \
        [["main_pcb", "chassis", "screwed (4 x M2 into the posts)"], ["esp32", "main_pcb", "press fit (headers)"],
         ["main_parts", "main_pcb", "weld (soldered)"], ["main_copper_top", "main_pcb", "weld (plated)"],
         ["main_copper_bottom", "main_pcb", "weld (plated)"], ["main_pads_top", "main_pcb", "weld (plated)"], ["switch_slider", "main_parts", "press fit (on the lever)"],
         ["battery", "chassis", "strap"], ["strap_battery", "chassis", "strap"],
         ["lead_batt", "battery", "weld (soldered pack lead)"], ["lead_batt", "main_parts", "press fit (XT60 plug)"]] + \
        [[f"lead_{l}_{k}", m, "weld (the motor's own lead)"] for l in LEGS
         for k, m in enumerate((f"motor_ab_{l}", f"motor_hip_{l}", f"motor_knee_{l}"))] + \
        [[f"lead_{l}_{k}", "main_parts", "press fit (XT30 + CAN plugs)"] for l in LEGS for k in range(3)] + \
        [["bec_pi", "lid", "glue (VHB tape)"], ["lead_aux", "main_parts", "press fit (XT30 plug in J26)"],
         ["lead_aux", "bec_pi", "weld (the BEC's soldered input lead)"], ["lead_pi5v", "bec_pi", "weld (its output lead)"],
         ["lead_pi5v", "pi", "press fit (Dupont on GPIO 4 / 6: 5 V, GND)"],
         ["lead_uart", "main_parts", "press fit (JST-GH in J27)"], ["lead_uart", "pi", "press fit (Dupont on GPIO 8 / 10)"],
         ["lead_lidar", "lidar", "press fit (micro-USB on its adapter board)"], ["lead_lidar", "pi", "press fit (USB-A)"],
         ["chg_pcb", "chassis", "glue (potted in its pocket, epoxy)"], ["chg_pads", "chg_pcb", "weld (plated)"],
         ["chg_parts", "chg_pcb", "weld (soldered)"], ["lead_chg", "chg_pcb", "weld (soldered to the + / - pads' vias)"],
         ["lead_chg", "main_parts", "press fit (XT30 plug in J28)"]] + \
        [j for k in ("l", "r") for j in ([f"cam_mount_{k}", "lid", "screwed (2 x M3 from under the lid)"],
                                          [f"cam_{k}", f"cam_mount_{k}", "screwed (4 x M2 into the bosses)"],
                                          [f"ribbon_{k}", f"cam_{k}", "press fit (FFC latch)"],
                                          [f"ribbon_{k}", "pi", "press fit (FFC latch, MIPI" + ("0" if k == "l" else "1") + ")"],
                                          [f"ribbon_{k}", "lid", "glue (taped to the deck)"])]
PURCHASED = [n for n in parts if n.startswith(("motor_", "belt_", "brg_", "axle_", "screw_", "pulley", "lead_", "tie_",
                                               "standoff_", "ribbon_"))] + \
    ["main_pcb", "main_copper_top", "main_pads_top", "main_copper_bottom", "main_parts", "strap_battery",
     "chg_pcb", "chg_pads", "chg_parts"]
MASSES = {n: AK60_6["mass_g"] for n in parts if n.startswith("motor_")}
PRINTED = [n for n in parts if n.startswith(("chassis", "lid", "thigh_", "cover_", "shank_", "foot_", "switch_slider",
                                             "clip_", "cam_mount_"))]
ALU = [n for n in parts if n.startswith(("bracket_", "hub_", "flange_"))]
DENSITY = {**{n: 0.9 for n in PRINTED}, **{f"foot_{l}": 1.2 for l in LEGS}, **{n: 2.7 for n in ALU},
           **{n: 1.2 for n in parts if n.startswith("belt_")}, **{n: 2.7 for n in parts if n.startswith("pulley")},
           **{n: 7.8 for n in parts if n.startswith(("axle_", "brg_", "screw_"))},
           **{n: 1.7 for n in parts if n.startswith("lead_")}, **{n: 2.7 for n in parts if n.startswith("standoff_")}, **{n: 1.14 for n in parts if n.startswith("tie_")},
           **{n: 1.6 for n in parts if n.startswith("ribbon_")}, "main_pcb": 1.85, "main_parts": 2.0,
           "main_copper_top": 8.96, "main_pads_top": 8.96, "main_copper_bottom": 8.96, "strap_battery": 1.0,
           "chg_pcb": 1.85, "chg_pads": 8.96, "chg_parts": 2.0}
MATERIALS = {**{n: "PA-CF" for n in PRINTED if not n.startswith("foot_")}, **{f"foot_{l}": "TPU 95A" for l in LEGS},
             **{n: "6061 aluminium" for n in ALU}, **{n: "neoprene rubber (fibre cord)" for n in parts if n.startswith("belt_")},
             **{n: "aluminium" for n in parts if n.startswith("pulley")},
             **{n: "steel" for n in parts if n.startswith(("axle_", "brg_"))}, "main_pcb": "FR4", "main_copper_top": "copper under solder mask", "main_pads_top": "copper, ENIG",
             "main_copper_bottom": "copper under solder mask", "chg_pcb": "FR4", "chg_pads": "copper, ENIG",
             **{n: "silicone-jacketed copper" for n in parts if n.startswith("lead_")},
             **{n: "nylon 6/6" for n in parts if n.startswith("tie_")},
             **{n: "polyimide flat flex (FFC)" for n in parts if n.startswith("ribbon_")}}
COLORS = {"chassis": "#2a2c30", "lid": "#e8742c", "cam_mount_l": "#2a2c30", "cam_mount_r": "#2a2c30",
          "ribbon_l": "#c9a227", "ribbon_r": "#c9a227", **{f"tie_{l}": "#151515" for l in LEGS}, **{f"clip_{l}": "#e8742c" for l in LEGS},
          "main_pcb": "#1d6b3a", "main_parts": "#2a2b2f", "chg_pcb": "#1d6b3a", "chg_pads": "#d9b44a",
          "chg_parts": "#2a2b2f", "main_copper_top": "#2f8f52", "main_pads_top": "#d9b44a",
          "main_copper_bottom": "#2f8f52",
          "switch_slider": "#e8742c", "lead_batt": "#c62828",
          **{n: "#1f1f1f" for n in parts if n.startswith("lead_") and n != "lead_batt"}, **{f"thigh_{l}": "#2a2c30" for l in LEGS},
          **{f"cover_{l}": "#e8742c" for l in LEGS}, **{f"shank_{l}": "#2a2c30" for l in LEGS},
          **{f"foot_{l}": "#1a1a1a" for l in LEGS}, **{n: "#b8bcc2" for n in ALU},
          **{n: "#1c1c1c" for n in parts if n.startswith("belt_")}, **{n: "#c9ccd1" for n in parts if n.startswith("pulley")},
          **{n: "#4a4d52" for n in parts if n.startswith("motor_")}, "lead_aux": "#c62828",
          **{n: "#2f6fd0" for n in parts if n.startswith("lead_") and n[5:7] in ("fl", "fr", "rl", "rr")},
          "lead_batt": "#d32f2f", "lead_pi5v": "#ef6c00", "lead_uart": "#fbc02d", "lead_lidar": "#37474f",
          "lead_chg": "#8e24aa",
          **{n: "#b8bcc2" for n in parts if n.startswith("standoff_")}}
_DECK = [*[f"standoff_{w}_{i}" for w, i, *_ in DECK_HOLES], *[f"screw_{w}_lid_{i}" for w, i, *_ in DECK_HOLES],
         "pi", "lidar", *[f"screw_{w}_{i}" for w, i, *_ in DECK_HOLES if w == "pi"], "bec_pi", "lead_pi5v", "lead_lidar",
         *[n for n in parts if n.startswith(("cam_", "screw_cam_", "ribbon_"))]]
ASSEMBLY = ["chassis", "chg_pcb", "chg_pads", "chg_parts", *[f"motor_ab_{l}" for l in LEGS],
            *[[f"bracket_{l}", f"motor_hip_{l}", f"hub_{l}", f"motor_knee_{l}", f"thigh_{l}", f"flange_{l}",
               f"pulley16_{l}", f"brg_a_{l}", f"axle_{l}", f"pulley32_{l}", f"belt_{l}", f"brg_b_{l}", f"cover_{l}",
               f"shank_{l}", f"foot_{l}"] for l in LEGS],
            "main_pcb", "main_copper_top", "main_pads_top", "main_copper_bottom", "main_parts", "esp32", "switch_slider",
            "battery", "strap_battery", "lead_batt", "lead_chg", *[f"lead_{l}_{k}" for l in LEGS for k in range(3)],
            *[f"tie_{l}" for l in LEGS], *[f"clip_{l}" for l in LEGS], *[n for n in parts if n.startswith("screw_clip_")],
            ["lid", *_DECK], "lead_aux", "lead_uart", *[f"screw_lid_{i + 1}" for i in range(len(LID_SCREWS))]]
FLEX = [f"lead_{l}_{k}" for l in LEGS for k in (1, 2)]          # they cross the abad (and hip) joints
FEATURE_PURPOSE = {}
for l in LEGS:
    FEATURE_PURPOSE[f"bracket_{l}"] = [{"d": 6.5, "for": "counterbores for the 6 x M3 x 8 socket heads into the abad "
                                                        "output boss (screws not modelled)"}]
    FEATURE_PURPOSE[f"hub_{l}"] = [{"d": 15.0, "for": "lightening (the hub carries hip torque on its two bolt circles)"}]
    FEATURE_PURPOSE[f"thigh_{l}"] = [{"d": 12.0, "for": "inner-race clearance under the knee bearing: the shoulder "
                                                       "only carries the outer race"}]
    FEATURE_PURPOSE[f"shank_{l}"] = [{"cuts": "all", "for": "lightening slot along the shank's neutral axis"}]
PASS_THROUGH = [[f"motor_hip_{l}", f"bracket_{l}", "the hip motor's driver section passes through the bracket's bore"]
                for l in LEGS] + [["switch_slider", "chassis", "the power switch's slider stands 0.6 mm proud"]]
MOTOR_A, MOTOR_MAX_A = 1.2, AK60_6["A_peak"]                  # per motor: trot average (ASSUMED), datasheet peak
_comps = {"battery": {**elec("lipo_6s_3000"), "part": "battery", "limit_A": 60},   # firmware current budget
          "xt60": {"kind": "connector", "type": "XT60", "part": "main_parts"},
          "switch": {"kind": "connector", "cont_A": 60.0, "burst_A": 120.0, "part": "main_pcb"},     # 4 x MOSFET latch
          "buck_5v": {"kind": "regulator", "part": "main_pcb", "v_in": [6.0, 30.0], "v_out": 5.0, "max_A": 2.0, "eff": 0.9},
          "esp32": {**elec("esp32_devkit"), "part": "esp32"}}
_wires = [{"from": "battery", "to": "xt60", "gauge": "12AWG", "length_mm": cable_length(ROUTES["lead_batt"]),
           "route": ROUTES["lead_batt"], "cable": "lead_batt", "od_mm": LEAD_OD, "through": ["chassis", "main_parts"]},
          {"from": "xt60", "to": "switch", "gauge": "12AWG", "length_mm": 20},
          {"from": "switch", "to": "buck_5v", "gauge": "24AWG", "length_mm": 10},
          {"from": "buck_5v", "to": "esp32", "gauge": "24AWG", "length_mm": 10}]
for l in LEGS:
    for k, a in enumerate(("ab", "hip", "knee")):
        n, c = f"motor_{a}_{l}", f"xt30_{l}_{k}"
        _comps[c] = {"kind": "connector", "type": "XT30", "part": "main_parts"}
        _comps[n] = {"kind": "load", "part": n, "v_in": [18.0, 30.0], "A": MOTOR_A, "max_A": MOTOR_MAX_A, "actuator": True}
        _wires.append({"from": "switch", "to": c, "gauge": "14AWG", "length_mm": 120, "kind": "trace"})   # 2 oz pour
        _wires.append({"from": c, "to": n, "gauge": "16AWG", "length_mm": cable_length(ROUTES[f"lead_{l}_{k}"]),
                       "route": ROUTES[f"lead_{l}_{k}"], "cable": f"lead_{l}_{k}", "od_mm": MOTOR_OD,
                       "through": ["chassis", f"bracket_{l}", f"thigh_{l}", "main_parts", f"clip_{l}"]})
        _wires.append({"from": "esp32", "to": n, "kind": "signal"})     # CAN (one bus, through the transceiver)
_comps.update({"xt30_aux": {"kind": "connector", "type": "XT30", "part": "main_parts"},
               "bec_pi": {**elec("ubec_5v5a"), "part": "bec_pi"}, "pi": {**elec("rpi5"), "part": "pi"},
               "lidar": {**elec("rplidar_a1"), "part": "lidar"},
               "pi_3v3": {"kind": "regulator", "part": "pi", "v_in": [4.75, 5.25], "v_out": 3.3, "max_A": 1.0, "eff": 0.85},
               **{f"cam_{k}": {**elec("ov9281_m12"), "part": f"cam_{k}"} for k in ("l", "r")},
               "chg_pads": {"kind": "connector", "type": "dock pads", "part": "chg_pcb", "cont_A": 5.0, "burst_A": 8.0},
               "xt30_chg": {"kind": "connector", "type": "XT30", "part": "main_parts"}})
_wires += [{"from": "switch", "to": "xt30_aux", "gauge": "14AWG", "length_mm": 60, "kind": "trace"},
           {"from": "xt30_aux", "to": "bec_pi", "gauge": "18AWG", "length_mm": cable_length(ROUTES["lead_aux"]),
            "route": ROUTES["lead_aux"], "cable": "lead_aux", "od_mm": DECK_OD["lead_aux"], "through": ["lid", "main_parts"]},
           {"from": "bec_pi", "to": "pi", "gauge": "20AWG", "length_mm": cable_length(ROUTES["lead_pi5v"]),
            "route": ROUTES["lead_pi5v"], "cable": "lead_pi5v", "od_mm": DECK_OD["lead_pi5v"]},
           {"from": "pi", "to": "lidar", "gauge": "24AWG", "length_mm": cable_length(ROUTES["lead_lidar"]),
            "route": ROUTES["lead_lidar"], "cable": "lead_lidar", "od_mm": DECK_OD["lead_lidar"]},     # USB
           {"from": "esp32", "to": "pi", "kind": "signal", "gauge": "28AWG", "route": ROUTES["lead_uart"],
            "cable": "lead_uart", "od_mm": DECK_OD["lead_uart"], "through": ["lid", "main_parts"]},      # UART2
           {"from": "pi", "to": "pi_3v3", "gauge": "24AWG", "length_mm": 10, "kind": "trace"},     # the Pi's 3.3 V rail
           *[{"from": "pi_3v3", "to": f"cam_{k}", "gauge": "30AWG", "length_mm": cable_length(ROUTES[f"ribbon_{k}"]),
              "route": ROUTES[f"ribbon_{k}"], "cable": f"ribbon_{k}", "od_mm": 1.0} for k in ("l", "r")],   # MIPI + power
           {"from": "chg_pads", "to": "xt30_chg", "gauge": "18AWG", "length_mm": cable_length(ROUTES["lead_chg"]),
            "route": ROUTES["lead_chg"], "cable": "lead_chg", "od_mm": DECK_OD["lead_chg"],
            "through": ["chassis", "chg_pcb", "main_parts"], "kind": "charge", "A": 4.0},     # docked: 4 A
           {"from": "xt30_chg", "to": "xt60", "gauge": "18AWG", "length_mm": 12, "kind": "charge", "A": 4.0}]  # J28 -> D4 -> VIN
ELECTRICAL = {"components": _comps, "wires": _wires}
BOARDS = {"battery": {"allow": {"leads": ["lead_batt"]}},
          "pi": {"use": ["camera ribbon"], "allow": {"camera ribbon": ["ribbon_l", "ribbon_r"]}},
          "esp32": {"waive": {"micro-usb": "flashed over Wi-Fi (OTA); the port is reached with the lid off"}}}
THERMAL = {"ambient_c": 35, "zones": [{"name": "bay", "walls": ["chassis", "lid"], "vent_mm2": 0}],
           "heat_w": {"main_pcb": 1.5}}
result = Compound(children=list(parts.values()))
