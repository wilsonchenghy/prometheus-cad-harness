# DESIGN SPEC — 7-DOF leader arm for STS3215 servos (the SO-100 / LeRobot servo), printable links.
# Kinematic chain (rest pose: arm pointing straight up, joint axes):
#   J1 shoulder yaw (Z) -> J2 shoulder pitch (Y) -> J3 shoulder roll (Z, along the upper arm)
#   -> J4 elbow pitch (Y) -> J5 forearm roll (Z) -> J6 wrist pitch (Y) -> J7 parallel gripper
#   (servo pinion driving two opposed racks, each carrying a jaw).
# Every servo sits in a printed cradle (0.3 mm clearance, 2.5 mm walls) on the proximal link; the distal
# link bolts to the servo horn at the horn's mounting plane (4 x M2 on a 9.8 mm square, centre clearance).
# Pitch joints are laid out so everything the joint swings stays outside the fixed side's swept radius.
# Pitch joints are supported on both sides: horn plate on +Y, and on -Y a boss through the cap that bears on the
# servo's passive (idler) horn. Servos slide into open-bottom cradles (horn through the top hole) and are closed by a cap with 4 x M2;
# a slot at the connector end lets the bus cable out. Horn screws are not modelled.
import math
from build123d import *
from pcad import *

WALL, CLR = 4.0, 0.3            # cradle wall (fits an M2 pilot with 1.2 mm each side), servo pocket clearance
PLATE_T = 4.0                   # horn plate thickness
UPPER_ARM = 150.0               # J2 -> J4
FOREARM = 130.0                 # J4 -> J6
BASE_L, BASE_W, BASE_T = 110.0, 80.0, 5.0
MOUNT_HOLE = 4.5
SWING_MARGIN = 0.5              # extra clearance beyond a cradle's swept radius
PINION_M, PINION_Z, PINION_W = 1.0, 20, 12.0
RACK_W, RACK_H = 5.8, 5.0
MIN_JAW_GAP = 4.0               # jaw gap when fully closed
JAW_OPEN = 30.0                 # jaw centre offset from the gripper axis when open
FINGER_T, FINGER_H = 6.0, 45.0

MZ = STS3215["mount_z"]
# gripper racks (derived from the pinion): tooth spaces at integer multiples of pi*m so both racks mesh the
# pinion's top/bottom teeth at x = 0; 12 teeth cover the pinion over the whole travel
P = 3.14159265 * PINION_M
x0_up = -6 * P
x0_lo = -6 * P
RACK_L = 12 * P + 2.3
PD = PINION_M * PINION_Z               # pinion pitch diameter
IDLER_R = 8.0                   # boss bearing on the passive horn (must stay < 13.1: connector pins)
IDLER_HOLE_R = IDLER_R + 1.5    # derived: the cap hole clears the boss
TOP_WALL = 2.5                     # the horn-side wall must stay below the horn's mounting plane (z = 1.2)
C_TOP = -2.5 + CLR + TOP_WALL - 0.01   # cradle top face: 0.9 mm below the plane the next link bolts to
C_BOT = -38.1 - CLR - WALL
C_X0, C_X1 = -35.2 - CLR - WALL, 10.2 + CLR + WALL
C_Y = 12.4 + CLR + WALL
SWING_R = math.hypot(C_X0, C_Y) + SWING_MARGIN    # derived: swept radius of a cradle about its own axis

CAP_Z1 = -38.1 - CLR                 # cradle opening (servo slides in from below, horn through the top hole)
CAP_HOLES = [(x, sy * (C_Y - WALL / 2)) for x in (C_X0 + 9, C_X1 - 9) for sy in (-1, 1)]   # on the long walls

def cradle():
    outer = Pos((C_X0 + C_X1) / 2, 0, CAP_Z1) * Box(C_X1 - C_X0, 2 * C_Y, C_TOP - CAP_Z1, align=C_MIN)
    outer = safe_fillet(outer, outer.edges().filter_by(Axis.Z), 2.0)
    c = outer - sts3215(clearance=CLR)
    c -= Pos((C_X0 + C_X1) / 2, 0, CAP_Z1 - 1) * Box(C_X1 - C_X0 - 2 * WALL, 2 * C_Y - 2 * WALL, 1 + (-34.6 - CLR) - CAP_Z1 + 1, align=C_MIN)
    for x, y in CAP_HOLES:                                        # M2 self-tapping holes for the cap
        c -= Pos(x, y, CAP_Z1 - 1) * Cylinder(0.8, 9, align=C_MIN)
    # cable exit at the connector end (connector pins sit at x = -14.1 in the joint frame)
    c -= Pos(C_X0 - 1, 0, CAP_Z1 + 1.5) * Box(WALL + 2, 12, 5, align=(Align.MIN, Align.CENTER, Align.MIN))
    return c

def cap():
    """Bottom cover, 4 x M2 into the cradle walls; clears the passive horn and connector."""
    c = Pos((C_X0 + C_X1) / 2, 0, C_BOT) * Box(C_X1 - C_X0, 2 * C_Y, CAP_Z1 - C_BOT, align=C_MIN)
    c = safe_fillet(c, c.edges().filter_by(Axis.Z), 2.0)
    for x, y in CAP_HOLES:
        c -= Pos(x, y, C_BOT - 1) * Cylinder(1.1, 5, align=C_MIN)
    c -= Pos(0, 0, C_BOT - 1) * Cylinder(IDLER_HOLE_R, 10, align=C_MIN)   # the distal link's idler boss passes through
    return c

def horn_plate(d=26.0, t=PLATE_T):
    p = Pos(0, 0, MZ) * Cylinder(d / 2, t, align=C_MIN)
    p -= Pos(0, 0, MZ - 1) * Cylinder(3.2, t + 2, align=C_MIN)
    for x, y in STS3215["horn_holes"]:
        p -= Pos(x, y, MZ - 1) * Cylinder(1.1, t + 2, align=C_MIN)
    return p

HALF_AX = -C_BOT                                     # cradle depth along its axis
Y_SIDE = (C_BOT + C_TOP) / 2                        # offset that centres a Y-axis cradle on y=0
PITCH = lambda x, z: Location((x, -Y_SIDE, z), (-90, 0, 0))   # servo axis +Y, body toward -X, centred on y=0
YAW = lambda z: Location((0, 0, z))                            # servo axis +Z at x=y=0

# ---- joint frames (rest pose) ----
Z1 = BASE_T - C_BOT                                   # base cradle floor on the base plate
L1 = YAW(Z1)
Z2 = Z1 + MZ + PLATE_T + C_Y                          # J2 cradle sits on the J1 horn plate
L2 = PITCH(0, Z2)
Z3 = Z2 + SWING_R + HALF_AX                           # J3 cradle clear of J2's swept radius
L3 = YAW(Z3)
Z4 = Z2 + UPPER_ARM
L4 = PITCH(0, Z4)
Z5 = Z4 + SWING_R + HALF_AX
L5 = YAW(Z5)
Z6 = Z4 + FOREARM
L6 = PITCH(0, Z6)
Z7 = Z6 + SWING_R + C_Y
L7 = Location((0, Y_SIDE, Z7), (90, 0, 0))            # gripper servo axis -Y, pinion on the -Y side

SIDE_Y0 = -Y_SIDE + MZ                                 # side plates start at the pitch horn plane
SIDE_T = PLATE_T

def side_plate(z0, z1, x0=-13, x1=13):
    """Plate in the XZ plane on the +Y side (bolted to a pitch servo's horn)."""
    pl = Pos((x0 + x1) / 2, SIDE_Y0, z0) * Box(x1 - x0, SIDE_T, z1 - z0, align=(Align.CENTER, Align.MIN, Align.MIN))
    return safe_fillet(pl, pl.edges().filter_by(Axis.Y), 4.0)

def bridge(z0, z1):
    """Block from a centred cradle (|y| <= C_Y) out to the side plate."""
    return Pos(0, C_Y - 0.5, z0) * Box(26, SIDE_Y0 - C_Y + 0.5 + SIDE_T, z1 - z0, align=(Align.CENTER, Align.MIN, Align.MIN))

def idler_side(z_pitch, z_top, bridge_z0=None):
    """Second side plate on -Y with a boss that bears on the pitch servo's passive horn: the joint is
    supported on both sides (horn + idler) instead of cantilevered on the horn."""
    plate = side_plate(z_pitch - 13, z_top).mirror(Plane.XZ)
    y_face = -Y_SIDE + STS3215["passive_face"]                  # passive horn face (world y) for a PITCH frame
    y_plate = -SIDE_Y0
    boss = Pos(0, y_face, z_pitch) * (Rot(90, 0, 0) * Cylinder(IDLER_R, y_face - y_plate + 0.01, align=C_MIN))
    boss -= Pos(0, y_face + 0.01, z_pitch) * (Rot(90, 0, 0) * Cylinder(3.5, 0.8, align=C_MIN))   # clears the idler hub
    part = plate + boss
    if bridge_z0 is not None:
        part += bridge(bridge_z0, z_top).mirror(Plane.XZ)
    return part

def pitch_horn_holes(z):
    tool = None
    for x, y in [(0, 0)] + list(STS3215["horn_holes"]):
        r = 3.2 if (x, y) == (0, 0) else 1.1
        h = Pos(x, SIDE_Y0 - 1, z + y) * (Rot(-90, 0, 0) * Cylinder(r, SIDE_T + 2, align=C_MIN))
        tool = h if tool is None else tool + h
    return tool

# ---- links ----
plate = Pos(-12.5, 0, 0) * Box(BASE_L, BASE_W, BASE_T, align=C_MIN)
for sx in (-1, 1):
    for sy in (-1, 1):
        plate -= Pos(-12.5 + sx * (BASE_L / 2 - 8), sy * (BASE_W / 2 - 8), -1) * Cylinder(MOUNT_HOLE / 2, BASE_T + 2, align=C_MIN)
def base_cradle():
    """J1's pocket stands on the base plate: open at the top (the servo drops in, horn up), bottom closed by the
    plate, screwed from below into the case's mounting bosses (at (-29, +-10.2) and (-8.3, +-10.2) in the joint frame)."""
    outer = Pos((C_X0 + C_X1) / 2, 0, C_BOT) * Box(C_X1 - C_X0, 2 * C_Y, -2.5 - C_BOT, align=C_MIN)
    outer = safe_fillet(outer, outer.edges().filter_by(Axis.Z), 2.0)
    c = outer - sts3215(clearance=CLR)
    c -= Pos(C_X0 - 1, 0, CAP_Z1 + 1.5) * Box(WALL + 2, 12, 5, align=(Align.MIN, Align.CENTER, Align.MIN))
    return c

BASE_SCREWS = [(-29.0, 10.2), (-29.0, -10.2), (-8.3, 10.2), (-8.3, -10.2)]
base = plate + L1 * base_cradle()
for x, y in BASE_SCREWS:                      # M2 x 12 from below into the servo case
    base -= Pos(x, y, -1) * Cylinder(1.2, Z1 + C_BOT + 1 + (C_BOT * -1 - 38.1 - CLR) + 1, align=C_MIN)

turret = L1 * horn_plate() + L2 * cradle()                               # J1 -> holds J2

def pitch_to_yaw(z_pitch, z_yaw):
    """Link bolted to a pitch horn (side plate) carrying the next yaw servo's cradle above."""
    top = z_yaw + C_TOP
    link = side_plate(z_pitch - 13, top) - pitch_horn_holes(z_pitch)
    link += Location((0, 0, z_yaw)) * cradle()
    link += bridge(z_yaw + CAP_Z1, top)       # stays above the cradle cap
    link += idler_side(z_pitch, top, bridge_z0=z_yaw + CAP_Z1)
    return link

def yaw_to_pitch(z_yaw, z_pitch):
    """Link bolted to a yaw (roll) horn: strut up to the next pitch cradle."""
    z0 = z_yaw + MZ
    z1 = z_pitch - C_Y + 0.01
    strut = Pos(0, 0, z0) * Box(26, 26, z1 - z0, align=C_MIN)
    strut = safe_fillet(strut, strut.edges().filter_by(Axis.Z), 5.0)
    strut -= Pos(0, 0, z0 - 1) * Cylinder(3.2, 4, align=C_MIN)
    for x, y in STS3215["horn_holes"]:
        strut -= Pos(x, y, z0 - 1) * Cylinder(1.1, 8, align=C_MIN)
    return strut + PITCH(0, z_pitch) * cradle()

shoulder = pitch_to_yaw(Z2, Z3)          # J2 -> holds J3
upper_arm = yaw_to_pitch(Z3, Z4)          # J3 -> holds J4
elbow = pitch_to_yaw(Z4, Z5)              # J4 -> holds J5
forearm = yaw_to_pitch(Z5, Z6)            # J5 -> holds J6

# ---- gripper (J6 -> holds J7; J7 pinion drives two racks) ----
# J7's axis runs along Y and its cap closes the +Y end, so the side plate joins over the cradle's top face
TOP_T = 4.0
g_top = Z7 + C_Y + TOP_T
gripper_body = side_plate(Z6 - 13, g_top) - pitch_horn_holes(Z6)
gripper_body += L7 * cradle()
gripper_body += Pos(0, -12.0, Z7 + C_Y - 0.01) * Box(26, SIDE_Y0 + SIDE_T + 12.0, TOP_T, align=(Align.CENTER, Align.MIN, Align.MIN))
# idler side for the wrist: the plate stays below the pinion/racks (top at Z7 - 15), then a column on the far -X
# side (where the jaws never travel) climbs to the gripper cradle's -Y face and fuses to it
Y_OUT0, Y_OUT1 = -(SIDE_Y0 + SIDE_T), -SIDE_Y0
X_COL0, X_COL1 = C_X0, x0_lo - FINGER_T - 1.0      # left of the -X jaw at its open position
COL_TOP = Z7 + PD / 2 - PINION_M - 1.0              # below the upper rack's tooth tips
gripper_body += idler_side(Z6, Z7 - 15)
gripper_body += Pos(X_COL0, Y_OUT0, Z7 - 25) * Box(-12.75 - X_COL0, SIDE_T, 10, align=(Align.MIN, Align.MIN, Align.MIN))
gripper_body += Pos(X_COL0, Y_OUT0, Z7 - 25) * Box(X_COL1 - X_COL0, SIDE_T, COL_TOP - (Z7 - 25), align=(Align.MIN, Align.MIN, Align.MIN))
gripper_body += Pos(X_COL0, Y_OUT1 - 0.01, Z7 - 10) * Box(X_COL1 - X_COL0, (Y_SIDE + 0.15) - (Y_OUT1 - 0.01), COL_TOP - (Z7 - 10), align=(Align.MIN, Align.MIN, Align.MIN))

pinion = L7 * (Pos(0, 0, MZ) * spur_gear(PINION_M, PINION_Z, PINION_W, bore=0, backlash=0.1))
# recess for the servo's spline hub, which rises 0.3 mm above the mounting plane
pinion -= L7 * (Pos(0, 0, MZ - 0.01) * Cylinder(STS3215["hub_d"] / 2 + 0.3, STS3215["hub_h"] - MZ + 0.31, align=C_MIN))
Y_PIN0 = -(-Y_SIDE) - MZ          # pinion face on the servo side (world y), pinion extends toward -Y
y_up = (Y_PIN0 - RACK_W / 2 - 0.1)                    # upper rack band (near the servo)
y_lo = (Y_PIN0 - RACK_W * 1.5 - 0.3)                  # lower rack band (outer)

def rack_part(z_pitch_line, y_c, teeth_up, x_start):
    r = rack(PINION_M, RACK_L, RACK_W, RACK_H, backlash=0.1)          # along +X from 0, teeth +Z, width centred y=0
    if not teeth_up:
        r = Rot(180, 0, 0) * r                                            # teeth -Z
        return Pos(x_start, y_c, z_pitch_line + (RACK_H - PINION_M)) * r
    return Pos(x_start, y_c, z_pitch_line - (RACK_H - PINION_M)) * r

# upper rack: above the pinion, teeth down; lower rack: below, teeth up. Phase: the pinion has teeth at
# 90 and 270 deg (top/bottom), so each rack needs a SPACE over x=0; rack teeth sit at start + (k+.5)*pi*m,
# so a start at -6*pi*m puts spaces at integer multiples of pi*m, including x=0.
rack_up = rack_part(Z7 + PD / 2, y_up, False, x0_up)
rack_lo = rack_part(Z7 - PD / 2, y_lo, True, x0_lo)
# jaws: the upper rack carries the +X jaw, the lower rack the -X jaw. The lower jaw would have to cross the
# pinion's plane while closing, so its finger drops below the pinion, steps out past the pinion face (-Y) and
# rises outside it. Above the racks both fingers widen to a common jaw band so the pads meet face to face.
GRIP_TRAVEL = ((x0_up + RACK_L) - x0_lo - MIN_JAW_GAP) / 2   # derived: open gap -> MIN_JAW_GAP
Y_PIN_OUT = Y_PIN0 - PINION_W                        # pinion's outer face (world y)
y_band0, y_band1 = Y_PIN_OUT - 0.3 - 4.0, Y_PIN0 - 0.1   # common jaw band (y range)
z_wide = Z7 + PD / 2 + RACK_H + 2.0                  # fingers widen above the upper rack
z_top = z_wide + FINGER_H
x_up_end = x0_up + RACK_L
x_lo_start = x0_lo
jaw_up = Pos(x_up_end - 0.01, y_up - RACK_W / 2, Z7 + PD / 2 + 1.25) * Box(FINGER_T, RACK_W, z_wide - (Z7 + PD / 2 + 1.25), align=(Align.MIN, Align.MIN, Align.MIN))
jaw_up += Pos(x_up_end - 0.01, y_band0, z_wide) * Box(FINGER_T, y_band1 - y_band0, FINGER_H, align=(Align.MIN, Align.MIN, Align.MIN))
z_tab0, z_tab1 = Z7 - PD / 2 - (RACK_H - PINION_M) - 3.0, Z7 - PD / 2 - (RACK_H - PINION_M) + 0.5
jaw_lo = Pos(x_lo_start - FINGER_T + 0.01, y_band0, z_tab0) * Box(FINGER_T, (y_lo + RACK_W / 2) - y_band0, z_tab1 - z_tab0, align=(Align.MIN, Align.MIN, Align.MIN))
jaw_lo += Pos(x_lo_start - FINGER_T + 0.01, y_band0, z_tab0) * Box(FINGER_T, 4.0, z_wide - z_tab0, align=(Align.MIN, Align.MIN, Align.MIN))
jaw_lo += Pos(x_lo_start - FINGER_T + 0.01, y_band0, z_wide) * Box(FINGER_T, y_band1 - y_band0, FINGER_H, align=(Align.MIN, Align.MIN, Align.MIN))
jaw_right = rack_up + jaw_up
jaw_left = rack_lo + jaw_lo

parts = {
    "base": base, "turret": turret, "shoulder": shoulder, "upper_arm": upper_arm,
    "elbow": elbow, "forearm": forearm, "gripper_body": gripper_body,
    "pinion": pinion, "jaw_left": jaw_left, "jaw_right": jaw_right,
    "servo_1": L1 * sts3215(), "servo_2": L2 * sts3215(), "servo_3": L3 * sts3215(), "servo_4": L4 * sts3215(),
    "servo_5": L5 * sts3215(), "servo_6": L6 * sts3215(), "servo_7": L7 * sts3215(),
}
for i, L in enumerate((L2, L3, L4, L5, L6, L7), start=2):     # J1 sits in the base, no cap
    parts[f"cap_{i}"] = L * cap()
result = Compound(children=list(parts.values()))

DISTAL = ["servo_7", "cap_7", "gripper_body", "pinion", "jaw_left", "jaw_right"]
JOINTS = [
    {"part": "turret", "about": "servo_1", "range": [-90, 90],
     "carry": ["servo_2", "cap_2", "shoulder", "servo_3", "cap_3", "upper_arm", "servo_4", "cap_4", "elbow", "servo_5", "cap_5", "forearm", "servo_6", "cap_6"] + DISTAL},
    {"part": "shoulder", "about": "servo_2", "range": [-60, 60],
     "carry": ["servo_3", "cap_3", "upper_arm", "servo_4", "cap_4", "elbow", "servo_5", "cap_5", "forearm", "servo_6", "cap_6"] + DISTAL},
    {"part": "upper_arm", "about": "servo_3", "range": [-90, 90],
     "carry": ["servo_4", "cap_4", "elbow", "servo_5", "cap_5", "forearm", "servo_6", "cap_6"] + DISTAL},
    {"part": "elbow", "about": "servo_4", "range": [-90, 90], "carry": ["servo_5", "cap_5", "forearm", "servo_6", "cap_6"] + DISTAL},
    {"part": "forearm", "about": "servo_5", "range": [-90, 90], "carry": ["servo_6", "cap_6"] + DISTAL},
    {"part": "gripper_body", "about": "servo_6", "range": [-60, 60], "carry": ["servo_7", "cap_7", "pinion", "jaw_left", "jaw_right"]},
    # J7: pinion about the servo-7 axis (-Y); the racks translate by the pitch-circle arc per degree
    {"part": "pinion", "axis": [[L7.position.X, L7.position.Y, L7.position.Z], [0, -1, 0]], "range": [0, GRIP_TRAVEL / (PD / 2) * 57.2958],
     "coupled": [{"part": "jaw_right", "slide": [-(PD / 2) * 3.14159265 / 180, 0, 0]},
                 {"part": "jaw_left", "slide": [(PD / 2) * 3.14159265 / 180, 0, 0]}]},
]
SPEC = {"size": [BASE_L, BASE_W, z_top]}
PURCHASED = [f"servo_{i}" for i in range(1, 8)]
