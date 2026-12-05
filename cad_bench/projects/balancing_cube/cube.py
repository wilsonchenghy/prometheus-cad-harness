# DESIGN SPEC: BALANCING_CUBE - "Pioneer Cube", a 150 mm self-balancing cube in the manner of ETH's Cubli: three
# reaction wheels on three orthogonal faces let it balance on any edge (one wheel) or on its corner (all three).
# World: the cube's centre at the origin, faces normal to X / Y / Z; it balances on the (-,-,-) corner bumper (the
# wheels' corner, (+,+,+), points up). Every dimension in mm.
#   frame  : six 2 mm carbon-fibre plates (laser / CNC cut from the DXF) inset 2 mm inside eight printed PETG corner
#            bumpers. Each bumper fills its corner (R6 round: the contact point when balancing) and carries a 5 mm
#            flange under each of its three plates with an M3 x 4 heat-set insert; one M3 x 6 button screw per plate
#            per corner (24). The plates butt along the edges: +-X plates full size, +-Y plates inside them, +-Z
#            plates inside both.
#   wheels : per axis (+X, +Y, +Z) a CubeMars GL30 KV290 gimbal motor with its encoder (pcad.gl30, 0.28 N m peak),
#            its base held by 3 x M3 x 8 button screws through the plate and a printed motor mount; the mount's
#            channel (on the plate side) carries the motor lead out past the wheel. On the rotor face a printed cup
#            hub (4 x M3 x 5, spigot in the 6 mm bore) reaches back over the motor and carries a 3 mm laser-cut steel
#            flywheel (OD 110, rim 9 mm) on 4 x M3 x 6 into heat-set inserts. The wheel turns on the motor's own
#            bearings; the drive is the four screws (DRIVE).
#   power  : 3S 650 mAh LiPo strapped to the inside of the -Y plate (velcro strap through two slots), XT30 lead to
#            the main board; on / off = plug in the XT30 (a loop key, not a switch: 22 A peak).
#   brain  : one main board on the -Z plate (4 x M3 standoffs): ESP32 DevKit V1 in sockets (USB through a hole in the
#            -X plate for programming and tuning), three SimpleFOC Mini v2.3 (DRV8316) drivers soldered on, a GY-521
#            MPU-6050 IMU, a Pololu 5 V buck, an MR30 phase connector and a JST-XH encoder connector per motor.
#   checked: interference and the wheels' sweep (JOINTS), fastening, electrics (ELECTRICAL), the boards' ports, and
#            BALANCE: the reaction-wheel balance on the edge and the corner from this CAD's own mass properties (LQR,
#            a nonlinear 3-D simulation with the motors' torque-speed line, the drivers' current limit, IMU noise, the
#            loop's delay and a push; see occ_services/balance.py).
#   ASSUMED: the GL30 encoder's interface (SPI, AS5048A-class) and lead (one bundle, OD 3), the GY-521's outline,
#            the D24V10F5 pin order, the LiPo's size (57 x 31 x 22): check the parts you buy against them.

import math
import os
import sys
import pcad
from build123d import *
from pcad import *
from boards import board, elec

SHOW_ON_CORNER = 0       # renders only (pbr_render --set SHOW_ON_CORNER=1): the cube turned onto its balance corner
C = (Align.CENTER, Align.CENTER, Align.MIN)
CC = (Align.CENTER, Align.CENTER, Align.CENTER)

# ---------------------------------------------------------------- frame
A = 75.0                 # half size over the bumpers (150 mm cube)
T_P = 2.0                # carbon-fibre plate
INSET = 2.0              # plates sit this far inside the bumpers' faces
A_O = A - INSET          # plate outer face (73)
A_I = A_O - T_P          # plate inner face (71)
C_B = 16.0               # bumper size along each edge
R_C = 6.0                # bumper corner / edge round: the balancing contact
NOTCH = A - C_B          # plates are notched beyond this (59)
T_F = 5.0                # bumper flange under each plate
F_IN = 49.0              # flange reaches in to here
SCREW_C = 53.0           # corner screw, in the plate's own coordinates (+-53, +-53)
INS_L = 4.0              # M3 x 4 short heat-set insert
SCREW_HOLE = 3.2

# ---------------------------------------------------------------- reaction-wheel module (u = along the wheel axis, outward)
T_M = 6.0                         # printed motor mount
U_MOUNT = A_I - T_M               # mount inner face (65)
SEAT = 2.5                        # motor base pocket depth in the mount
U_BASE = U_MOUNT + SEAT           # motor base face (67.5)
U_ROTOR = U_BASE - GL30["length"]  # rotor face (39.3)
T_CAP = 3.0                       # hub cap on the rotor face
SKIRT_R = (GL30["od"] / 2 + 1.5, GL30["od"] / 2 + 4.0)    # hub skirt clears the motor by 1.5
U_FLANGE = 53.5                   # hub flange inner face (u)
T_HF = 4.0                        # hub flange (the wheel inserts)
U_WHEEL = U_FLANGE + T_HF         # wheel seat (57.5)
T_W = 3.0                         # steel flywheel
WHEEL_R = 55.0                    # = U_WHEEL - 2.5: clears the next wheel's plane by 2.5
RIM_W = 9.0
HUB_FL_R = 31.0
WHEEL_PCD_R = 26.0
CH_W, CH_D = 7.4, 3.4             # lead channel in the mount (plate side): the phase and encoder cables side by side
CABLE_OD = 3.0                    # (no bundle: kept for reference)
LEAD_R = 66.0                     # the lead turns inward here, outside the wheel (55)
ARM_END = 56.0                    # the mount's arm stops short of the turn
PSI = {"x": -90.0, "y": 0.0, "z": 180.0}                   # motor turn about its axis: the lead toward the board
AX = {"x": Rot(0, 90, 0), "y": Rot(-90, 0, 0), "z": Location()}   # u-frame -> world
AXIS = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}

# ---------------------------------------------------------------- electronics
PCB_T = 1.6
STANDOFF_H = 6.0
PCB_Z0 = -A_I + STANDOFF_H        # main board underside (-65)
PCB_TOP = PCB_Z0 + PCB_T
SOCKET_H = 8.5                    # female header under the DevKit
SPACER_H = 2.5                    # header spacer under the drivers / IMU / buck
BAT = (57.0, 31.0, 22.0)
BAT_X1, BAT_Z0 = -4.5, -46.0          # battery on the -Y plate's inner face, x from BAT_X1 - 57 to BAT_X1


def at(loc, p):
    q = (loc * Location(p)).position
    return (q.X, q.Y, q.Z)


# ================================================================ corner bumpers
def bumper():
    """the (+,+,+) bumper; the others are its mirror images"""
    core = Pos(NOTCH, NOTCH, NOTCH) * Box(C_B, C_B, C_B, align=(Align.MIN,) * 3)
    outer = [e for e in core.edges() if sum(abs(v - A) < 1e-6 for v in (e.center().X, e.center().Y, e.center().Z)) == 2]
    core = safe_fillet(core, outer, R_C)
    fl = []
    for ax in range(3):
        lo, hi = [F_IN] * 3, [A_I] * 3
        lo[ax], hi[ax] = A_I - T_F, A_I
        fl.append(Pos(*lo) * Box(*(h - l for h, l in zip(hi, lo)), align=(Align.MIN,) * 3))
    body = core + fl[0] + fl[1] + fl[2]
    for ax in range(3):                             # insert pockets, one per plate
        p = [SCREW_C] * 3
        p[ax] = A_I
        d = [0, 0, 0]
        d[ax] = -1
        body = body - Location(Plane(origin=p, z_dir=[-c for c in d])) * Pos(0, 0, -INS_L - 1.0) * \
            Cylinder(INSERTS["M3"][0] / 2, INS_L + 1.0 + 0.01, align=C)
    return body


SIGNS = [(sx, sy, sz) for sx in (1, -1) for sy in (1, -1) for sz in (1, -1)]


def cname(s):
    return "".join("p" if v > 0 else "n" for v in s)


def mirrored(shape, s):
    if all(v < 0 for v in s):     # three mirrors leave an inside-out solid (volume 0); the bumper is symmetric under
        return shape.rotate(Axis((0, 0, 0), (1, -1, 0)), 180)   # x <-> y, so the opposite corner is this turn of it
    for ax, v in enumerate(s):
        if v < 0:
            shape = mirror(shape, about=(Plane.YZ, Plane.XZ, Plane.XY)[ax])
    return shape


_B = edge_break(bumper(), 1.0)                 # the corner bumper: one shape, mirrored to the 8 corners
bumpers = {f"bumper_{cname(s)}": mirrored(_B, s) for s in SIGNS}

# ================================================================ plates
PLATE_EXT = {0: (A_O, A_O), 1: (A_I, A_O), 2: (A_I, A_I)}      # plate on axis k: half extents of its in-plane coords


def plate_frame(k, sgn):
    """plane of the plate on axis k (0 x, 1 y, 2 z), sign sgn: local z outward, outer face at local z = 0"""
    n = [0, 0, 0]
    n[k] = sgn
    o = [0, 0, 0]
    o[k] = sgn * A_O
    xd = {0: (0, 1, 0), 1: (1, 0, 0), 2: (1, 0, 0)}[k]
    return Plane(origin=o, x_dir=xd, z_dir=n)


def plate_coords(k):
    """which world axes a plate's local x, y are"""
    return {0: (1, 2), 1: (0, 2), 2: (0, 1)}[k]


def plate(k, sgn, cuts=()):
    e1, e2 = {0: (A_O, A_O), 1: (A_I, A_O), 2: (A_I, A_I)}[k]
    sk = Rectangle(2 * e1, 2 * e2)
    for sx in (1, -1):                                  # corner notches for the bumpers
        for sy in (1, -1):
            sk -= Pos(sx * (NOTCH + 10.0), sy * (NOTCH + 10.0)) * Rectangle(20.0, 20.0)
    for sx in (1, -1):
        for sy in (1, -1):
            sk -= Pos(sx * SCREW_C, sy * SCREW_C) * Circle(SCREW_HOLE / 2)
    for c in cuts:
        sk -= c
    body = extrude(sk, T_P)
    return plate_frame(k, sgn).location * Pos(0, 0, -T_P) * body


def sector(r0, r1, a_mid, half, rr=3.0):
    pts = []
    n = 16
    for i in range(n + 1):
        a = math.radians(a_mid - half + 2 * half * i / n)
        pts.append((r1 * math.cos(a), r1 * math.sin(a)))
    for i in range(n + 1):
        a = math.radians(a_mid + half - 2 * half * i / n)
        pts.append((r0 * math.cos(a), r0 * math.sin(a)))
    return offset(offset(Polygon(*pts), -rr), rr)


WINDOWS = [sector(27.0, 50.0, 45.0 + 90.0 * i, 30.0) for i in range(4)]

# ================================================================ reaction-wheel modules
G_ROT = {k: Pos(0, 0, U_ROTOR) * Rot(0, 0, PSI[k]) * Rot(180, 0, 0) for k in "xyz"}   # GL30 frame -> u frame
Z_PLATE_OUT = -(A_O - U_ROTOR)      # plate outer face in the GL30 frame (-33.7)
Z_MOUNT = (-(A_I - U_ROTOR), -(U_MOUNT - U_ROTOR))      # mount in the GL30 frame (-31.7 .. -25.7)
Z_BASE = -GL30["length"]
Z_FLANGE = -(U_FLANGE - U_ROTOR)    # flange's cap-side face (-14.2)
Z_WSEAT = -(U_WHEEL - U_ROTOR)      # wheel seat (-18.2)
Z_LEAD = (Z_MOUNT[0] + Z_MOUNT[0] + CH_D) / 2   # lead centre in the channel


def motor_mount():
    """printed PETG mount in the GL30 frame: disc + arm toward the lead (-Y), base pocket, lead slot, channel"""
    z0, z1 = Z_MOUNT
    m = Pos(0, 0, z0) * Cylinder(24.0, z1 - z0, align=C)
    m += Pos(0, -ARM_END / 2, z0) * Box(13.0, ARM_END, z1 - z0, align=C)
    m = m - Pos(0, 0, Z_BASE) * Cylinder(GL30["od"] / 2 + 0.2, z1 - Z_BASE + 0.1, align=C)          # base pocket
    m = m - Pos(0, -14.5, z0 - 0.1) * Box(9.0, 7.0, z1 - z0 + 0.2, align=C)                         # lead slot
    m = m - Pos(0, -(18.0 + ARM_END) / 2, z0 - 0.1) * Box(CH_W, ARM_END - 18.0 + 0.2, CH_D + 0.1, align=C)  # channel
    for x, y in gl30_holes("base"):
        m = m - Pos(x, y, z0 - 0.1) * Cylinder(SCREW_HOLE / 2, z1 - z0 + 0.2, align=C)
    return m


def hub():
    """printed PETG cup hub in the GL30 frame: cap on the rotor face (z 0..3), skirt back over the motor, wheel flange"""
    r0, r1 = SKIRT_R
    h = Pos(0, 0, 0) * Cylinder(r1, T_CAP, align=C)
    h += Pos(0, 0, Z_FLANGE) * Cylinder(r1, -Z_FLANGE, align=C) - Pos(0, 0, Z_FLANGE - 0.1) * Cylinder(r0, -Z_FLANGE + 0.1, align=C)
    h += Pos(0, 0, Z_WSEAT) * Cylinder(HUB_FL_R, T_HF, align=C) - Pos(0, 0, Z_WSEAT - 0.1) * Cylinder(r0, T_HF + 0.2, align=C)
    h += Pos(0, 0, -2.0) * Cylinder(GL30["bore"] / 2 - 0.1, 2.0, align=C)              # spigot in the rotor bore
    h = h - Pos(0, 0, Z_WSEAT - 0.1) * Cylinder(GL30["bore"] / 2 - 0.1 + 0.0, 0.0001, align=C) if False else h
    for x, y in gl30_holes("rotor"):
        h = h - Pos(x, y, -0.1) * Cylinder(SCREW_HOLE / 2, T_CAP + 0.2, align=C)
    for i in range(4):
        a = math.radians(45.0 + 90.0 * i)
        h = h - Pos(WHEEL_PCD_R * math.cos(a), WHEEL_PCD_R * math.sin(a), Z_WSEAT) * \
            Cylinder(INSERTS["M3"][0] / 2, INS_L, align=C)
    top = h.edges().filter_by(GeomType.CIRCLE).group_by(Axis.Z)[-1].sort_by(SortBy.RADIUS)[-1:]
    return safe_fillet(h, top, 1.0)


def wheel():
    """3 mm steel flywheel (laser cut) in the GL30 frame, seated on the hub flange: z = Z_WSEAT - T_W .. Z_WSEAT"""
    sk = Circle(WHEEL_R) - Circle(SKIRT_R[1] + 0.1)
    for i in range(4):
        sk -= sector(SKIRT_R[1] + 10.5, WHEEL_R - RIM_W, 90.0 * i, 30.0, rr=3.0)
        a = math.radians(45.0 + 90.0 * i)
        sk -= Pos(WHEEL_PCD_R * math.cos(a), WHEEL_PCD_R * math.sin(a)) * Circle(SCREW_HOLE / 2)
    return Pos(0, 0, Z_WSEAT - T_W) * extrude(sk, T_W)


_MOUNT, _HUB, _WHEEL = motor_mount(), hub(), wheel()
_MOUNT, _HUB = edge_break(_MOUNT, 0.8), edge_break(_HUB, 0.6)        # printed: outside edges broken, in the motor frame
_STATOR, _ROTOR = gl30("stator"), gl30("rotor")

parts = {**bumpers}
WHEEL_SETS = {}
for k in "xyz":
    W = AX[k] * G_ROT[k]                                   # GL30 frame -> world
    parts[f"stator_{k}"] = W * _STATOR
    parts[f"rotor_{k}"] = W * _ROTOR
    parts[f"mount_{k}"] = W * _MOUNT
    parts[f"hub_{k}"] = W * _HUB
    parts[f"wheel_{k}"] = W * _WHEEL
    for i, (x, y) in enumerate(gl30_holes("base")):
        parts[f"screw_motor_{k}_{i + 1}"] = W * Pos(x, y, Z_PLATE_OUT) * Rot(180, 0, 0) * button_head_screw("M3", 8)
    turning = [f"hub_{k}", f"wheel_{k}"]
    for i, (x, y) in enumerate(gl30_holes("rotor")):
        n = f"screw_hub_{k}_{i + 1}"
        parts[n] = W * Pos(x, y, T_CAP) * button_head_screw("M3", 5)
        turning.append(n)
    for i in range(4):
        a = math.radians(45.0 + 90.0 * i)
        x, y = WHEEL_PCD_R * math.cos(a), WHEEL_PCD_R * math.sin(a)
        parts[f"screw_wheel_{k}_{i + 1}"] = W * Pos(x, y, Z_WSEAT - T_W) * Rot(180, 0, 0) * button_head_screw("M3", 6)
        parts[f"insert_wheel_{k}_{i + 1}"] = W * Pos(x, y, Z_WSEAT) * Rot(180, 0, 0) * heat_set_insert("M3", INS_L)
        turning += [f"screw_wheel_{k}_{i + 1}", f"insert_wheel_{k}_{i + 1}"]
    WHEEL_SETS[k] = turning

# plate cuts: motor screws, lead slot and windows on the motor plates (in each plate's own 2-D coordinates)
def plate_xy(k, sgn, p):
    """world point -> the plate's local (x, y)"""
    pl = plate_frame(k, sgn)
    q = pl.to_local_coords(Vector(*p))
    return (q.X, q.Y)


plate_cuts = {(k, s): list(WINDOWS) for k in range(3) for s in (1, -1)}
for ki, k in enumerate("xyz"):
    W = AX[k] * G_ROT[k]
    for x, y in gl30_holes("base"):
        plate_cuts[(ki, 1)].append(Pos(*plate_xy(ki, 1, at(W, (x, y, 0)))) * Circle(SCREW_HOLE / 2))
    lx, ly = plate_xy(ki, 1, at(W, (0, -13.5, 0)))
    a = math.degrees(math.atan2(ly, lx))
    plate_cuts[(ki, 1)].append(Pos(lx, ly) * Rot(0, 0, a) * Rectangle(7.0, 9.0))

# ================================================================ electronics (main board + modules)
HERE = os.path.join(os.path.dirname(os.path.abspath(pcad.__file__)), "..", "cad_bench", "projects", "balancing_cube")
sys.path.insert(0, HERE)
import cube_board as CB  # noqa: E402

MAIN, PCB_ROUTE_PROBLEMS = CB.routed(store=os.path.join(HERE, "..", "routes"))
PCBS = {"main": MAIN}
CU_T = 2 * 0.0347                                 # 2 oz outer copper
ON_PCB = PCB_TOP + CU_T
PCB_PARTS = MAIN.parts(PCB_Z0)
parts.update(PCB_PARTS)
for i, (x, y) in enumerate(CB.HOLES):
    parts[f"standoff_{i + 1}"] = Pos(x, y, -A_I) * tube(5.5, 2.5, STANDOFF_H)
    parts[f"screw_pcb_{i + 1}"] = Pos(x, y, ON_PCB) * button_head_screw("M3", 5)
    parts[f"screw_standoff_{i + 1}"] = Pos(x, y, -A_O) * Rot(180, 0, 0) * button_head_screw("M3", 4)
    plate_cuts[(2, -1)].append(Pos(*plate_xy(2, -1, (x, y, 0))) * Circle(SCREW_HOLE / 2))

DEV = CB.DEV                                      # DevKit's (0, 0) corner: USB toward -X, through the -X plate
parts["esp32"] = Pos(DEV[0], DEV[1], ON_PCB + SOCKET_H) * board("esp32_devkit")
for k, (o, r) in CB.DRV.items():
    parts[f"driver_{k}"] = Pos(o[0], o[1], ON_PCB + SPACER_H) * Rot(0, 0, r) * board("simplefoc_mini_v23")
parts["imu"] = Pos(*CB.IMU[0], ON_PCB + SPACER_H) * Rot(0, 0, CB.IMU[1]) * board("gy521_mpu6050")
for _s in parts["imu"].solids():                          # its header's pins pass through the board (the catalogue
    _bb = _s.bounding_box()                               # draws the row as one bar: one slot where the holes are)
    if _bb.min.Z < ON_PCB - 1.0 and _bb.max.Z > ON_PCB - 0.01:
        parts["cube_main_pcb"] -= Pos(_bb.center().X, _bb.center().Y, ON_PCB) * Box(_bb.size.X + 0.3, _bb.size.Y + 0.3, 2 * PCB_T + 2, align=CC)
parts["buck"] = Pos(*CB.BUCK[0], ON_PCB + SPACER_H) * Rot(0, 0, CB.BUCK[1]) * board("pololu_d24v10f5")
BAT_LOC = Location(Plane(origin=(BAT_X1, -A_I, BAT_Z0), x_dir=(-1, 0, 0), z_dir=(0, 1, 0)))   # leads toward +X
parts["battery"] = BAT_LOC * board("lipo_3s_650")
BAT_PORT = at(BAT_LOC, (0.0, 15.5, 11.0))
USB_AT = (DEV[0] - 1.0, DEV[1] + 14.15, ON_PCB + SOCKET_H + PCB_T + 1.4)
plate_cuts[(0, -1)].append(Pos(*plate_xy(0, -1, USB_AT)) * RectangleRounded(16.0, 14.0, 3.0))
# velcro strap round the battery, through two slots in the -Y plate (outside the plate it runs in the bumpers' 2 mm)
STRAP_W, STRAP_T = 15.0, 1.2
STRAP_X = BAT_X1 - BAT[0] / 2
_bz = (BAT_Z0, BAT_Z0 + BAT[1])
parts["strap_battery"] = Pos(STRAP_X, (-A_O - (A_I - BAT[2])) / 2, sum(_bz) / 2) * strap(
    A_O - (A_I - BAT[2]), _bz[1] - _bz[0], STRAP_W, STRAP_T, r=STRAP_T + 0.5)   # (tight corners: it passes the plate's slots)
for z in (_bz[0] - STRAP_T / 2, _bz[1] + STRAP_T / 2):
    plate_cuts[(1, -1)].append(Pos(*plate_xy(1, -1, (STRAP_X, 0, z))) * Rectangle(STRAP_W + 1.0, STRAP_T + 1.0))

# ================================================================ plugs and cables
# mating plugs on the board's connectors (bodies from the makers' outlines, ASSUMED to +-0.5 mm): MR30 female
# (15.6 x 6.6, ~11 beyond the receptacle's mouth), JST XHP-6 housing (17.5 x 5.75, 9.8 long), XT30U-F (10.2 x 5.2)
def _plug_box(lo, hi):
    return Pos(*[(a + b) / 2 for a, b in zip(lo, hi)]) * Box(*[b - a for a, b in zip(lo, hi)], align=CC)


Z_PLUG = (ON_PCB + 0.2, ON_PCB + 6.6)
plug_geo = {   # (MR30 plug lo, hi), (XH plug lo, hi), the cable entry point of each, pointing away from the board
    "x": (((52.2, -26.3, Z_PLUG[0]), (63.2, -10.7, Z_PLUG[1])), ((53.2, -8.5, Z_PLUG[0]), (63.0, 9.0, ON_PCB + 5.9))),
    "y": (((9.7, 52.2, Z_PLUG[0]), (25.3, 63.2, Z_PLUG[1])), ((27.0, 54.2, Z_PLUG[0]), (44.5, 64.0, ON_PCB + 5.9))),
    "z": (((-37.3, -61.2, Z_PLUG[0]), (-21.7, -50.2, Z_PLUG[1])), ((-56.0, -63.5, Z_PLUG[0]), (-38.5, -53.7, ON_PCB + 5.9))),
}
for k, (mrb, xhb) in plug_geo.items():
    _cab = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, -1, 0)}[k]          # the wires leave away from the board
    parts[f"plug_mr30_{k}"] = plug(*mrb, cable=_cab, pins=3)          # drawn as the plugs, in the same envelopes
    parts[f"plug_xh_{k}"] = plug(*xhb, cable=_cab, pins=6)
J1 = CB.J_BAT

PHASE_OD, ENC_OD, BAT_OD = 2.6, 2.4, 4.2   # GL30 leads ASSUMED: 3 x 24 AWG phases in one sleeve, a 6-core encoder cable
LANE = {"phase": -1.95, "enc": 1.95}        # side by side in the channel (GL30 frame x)


def _entry(lo, hi, axis, sign):
    """the middle of a plug's back face (where its cable leaves), axis 0 / 1 / 2, sign = +-1 away from the board"""
    c = [(a + b) / 2 for a, b in zip(lo, hi)]
    c[axis] = hi[axis] if sign > 0 else lo[axis]
    return tuple(c)


def _seg_dist(r1, r2):
    """least distance between two polylines (sampled), for picking which side of the channel each lead takes"""
    import numpy as np

    def pts(r):
        out = []
        for a, b in zip(r, r[1:]):
            a, b = np.asarray(a, float), np.asarray(b, float)
            n = max(2, int(np.linalg.norm(b - a) / 0.5))
            out += [a + (b - a) * t for t in np.linspace(0, 1, n)]
        return np.array(out)
    p1, p2 = pts(r1), pts(r2)
    return float(np.min(np.linalg.norm(p1[:, None, :] - p2[None, :, :], axis=2)))


def lead_route(k, which, lanes=None):
    """one GL30 lead: out of the motor's lead exit, along the mount's channel (between mount and plate), round the
    channel's end outside the wheel's rim, then low along under the mount to its plug and straight up into it. The
    phase lead runs on the inner lane, the encoder lead on the outer one (it goes on past the phases to the plug
    beyond them), so they never cross."""
    W = AX[k] * G_ROT[k]
    x = (lanes or LANE)[which]
    (mrb, xhb) = plug_geo[k]
    ax, sg = {"x": (0, 1), "y": (1, 1), "z": (1, -1)}[k]
    entry = _entry(*(mrb if which == "phase" else xhb), ax, sg)
    lr = LEAD_R + (1.5 if k == "z" else 0.0)       # (z: clear of the battery lead's bend)
    r = [at(W, (x, -15.2, Z_LEAD)), at(W, (x, -lr + 3.0, Z_LEAD))]
    if k == "z":                                   # down the -Y side, under the battery, along the board's -Y edge
        r.append(at(W, (x, -lr, Z_LEAD + 3.0)))
        xw = r[-1][0]
        y_lane = -62.6 if which == "phase" else -66.0
        square = list(entry)
        square[ax] += sg * 2.0
        r += [(xw, -lr, ON_PCB + 12.0), (xw, y_lane, ON_PCB + 4.0), (entry[0], y_lane, ON_PCB + 4.0),
              tuple(square), entry]
        return r
    if k == "x" and which == "enc":                # its plug is level with the channel's end: straight in, no U-turn
        p_ = at(W, (x, -57.6, Z_LEAD))             # (clear of the phases coming down the other lane, then over)
        return [r[0], p_, (p_[0] - 2.8, p_[1], entry[2]), (entry[0] + 2.0, entry[1], entry[2]), entry]
    u_run = 66.0 if which == "phase" else U_ROTOR - Z_LEAD   # inner lane / straight down the channel's line
    corner = at(W, (x, -lr, -(u_run - U_ROTOR)))
    r.append(corner)
    if k == "y":                                   # along +X under the mount, up, into the plug's back (+Y face)
        r += [(entry[0], corner[1], corner[2]), (entry[0], corner[1], entry[2]), entry]
    else:                                          # along -Y (phases) / straight (encoder), up, into the +X face
        r += [(corner[0], entry[1], corner[2]), (corner[0], entry[1], entry[2]), entry]
    return r


ROUTES = {}
LANES = {}
for k in "xyz":                                    # the side of the channel each lead takes: the one where they never cross
    swapped = {"phase": LANE["enc"], "enc": LANE["phase"]}
    LANES[k] = max((LANE, swapped), key=lambda ln: _seg_dist(lead_route(k, "phase", ln), lead_route(k, "enc", ln)))
    for w_ in ("phase", "enc"):
        ROUTES[f"cable_{w_}_{k}"] = lead_route(k, w_, LANES[k])
        parts[f"cable_{w_}_{k}"] = cable(ROUTES[f"cable_{w_}_{k}"], PHASE_OD if w_ == "phase" else ENC_OD)
XT_IN = (J1[0] + 2.5, J1[1], ON_PCB + CB.XT30_H)          # into the top of the mated XT30 (drawn with the board)
ROUTES["cable_battery"] = [BAT_PORT, (BAT_PORT[0] + 7.0, BAT_PORT[1], BAT_PORT[2]),
                           (BAT_PORT[0] + 7.0, -40.0, -40.0), (XT_IN[0], XT_IN[1], XT_IN[2] + 6.0), XT_IN]
parts["cable_battery"] = cable(ROUTES["cable_battery"], BAT_OD)

# ================================================================ plates (now that every cut is known)
for ki, k in enumerate("xyz"):
    for s in (1, -1):
        parts[f"plate_{'p' if s > 0 else 'n'}{k}"] = plate(ki, s, plate_cuts[(ki, s)])

# corner screws and inserts: 3 per bumper (one per plate)
for s in SIGNS:
    for ax in range(3):
        p = [s[0] * SCREW_C, s[1] * SCREW_C, s[2] * SCREW_C]
        po, pi_ = list(p), list(p)
        po[ax], pi_[ax] = s[ax] * A_O, s[ax] * A_I
        d = [0, 0, 0]
        d[ax] = s[ax]
        n = f"{cname(s)}_{'xyz'[ax]}"
        parts[f"screw_corner_{n}"] = Location(Plane(origin=po, z_dir=d)) * button_head_screw("M3", 6)
        parts[f"insert_corner_{n}"] = Location(Plane(origin=pi_, z_dir=d)) * heat_set_insert("M3", INS_L)

# ================================================================ declarations
SCREWS = [n for n in parts if n.startswith(("screw_", "insert_", "standoff_"))]
PURCHASED = [*(f"{p}_{k}" for k in "xyz" for p in ("stator", "rotor")), *SCREWS, *PCB_PARTS, "strap_battery",
             *(n for n in parts if n.startswith(("plug_", "cable_")))]
PROCESS = {**{n: "print" for n in bumpers}, **{f"{p}_{k}": "print" for k in "xyz" for p in ("mount", "hub")},
           **{f"wheel_{k}": "sheet" for k in "xyz"}, **{f"plate_{s}{k}": "sheet" for k in "xyz" for s in "pn"}}
MATERIALS = {**{n: "PETG" for n in bumpers}, **{f"{p}_{k}": "PETG" for k in "xyz" for p in ("mount", "hub")},
             **{f"wheel_{k}": "steel" for k in "xyz"}, **{f"plate_{s}{k}": "carbon fibre" for k in "xyz" for s in "pn"},
             "cube_main_pcb": "FR4", "strap_battery": "nylon hook and loop"}
DENSITY = {**{n: 1.27 * 0.55 for n in bumpers}, **{f"mount_{k}": 1.27 * 0.6 for k in "xyz"},
           **{f"hub_{k}": 1.27 for k in "xyz"},                       # hubs printed 100 % infill (balance, stiffness)
           **{f"wheel_{k}": 7.85 for k in "xyz"}, **{f"plate_{s}{k}": 1.55 for k in "xyz" for s in "pn"},
           "cube_main_pcb": 1.9, "strap_battery": 0.5,
           **{n: 7.9 for n in SCREWS if n.startswith("screw_")}, **{n: 8.5 for n in SCREWS if n.startswith("insert_")},
           **{n: 8.5 for n in SCREWS if n.startswith("standoff_")}}
MASSES = {**{f"stator_{k}": GL30["mass_g"] - 18.0 for k in "xyz"}, **{f"rotor_{k}": 18.0 for k in "xyz"}}   # 50 g; rotor ASSUMED 18
COLORS = {**{n: "#f2f0eb" for n in bumpers}, **{f"plate_{s}{k}": "#1c1d20" for k in "xyz" for s in "pn"},
          **{f"wheel_{k}": "#9aa0a6" for k in "xyz"}, **{f"hub_{k}": "#e8622c" for k in "xyz"},
          **{f"mount_{k}": "#f2f0eb" for k in "xyz"}, **{f"stator_{k}": "#2b2d31" for k in "xyz"},
          **{f"rotor_{k}": "#3a3d42" for k in "xyz"}, "strap_battery": "#202124",
          **{n: "#2d2f33" for n in SCREWS if n.startswith("screw_")}, **{n: "#c9a24a" for n in SCREWS if n.startswith("insert_")},
          **{n: "#c9a24a" for n in SCREWS if n.startswith("standoff_")}}
JOINTS = [{"name": f"wheel_{k}", "part": f"rotor_{k}", "axis": [[0, 0, 0], list(AXIS[k])], "range": [0, 360],
           "carry": WHEEL_SETS[k]} for k in "xyz"]
DRIVE = [{"name": f"GL30 rotor to flywheel {k}", "path": [f"rotor_{k}", f"hub_{k}", f"wheel_{k}"],
          "torque_Nm": GL30["stall_Nm"], "ratio": 1,
          "via": "4 x M3 into the rotor face, 4 x M3 into inserts in the hub flange (bolted faces, not a round bore)"}
         for k in "xyz"]
JOINS = [*([f"rotor_{k}", f"stator_{k}", "bearing (the motor's own pair)"] for k in "xyz"),
         *([n, f"bumper_{n.split('_')[2]}", "heat-set insert (melted in)"] for n in parts if n.startswith("insert_corner_")),
         *([n, f"hub_{n.split('_')[2]}", "heat-set insert (melted in)"] for n in parts if n.startswith("insert_wheel_")),
         ["esp32", "cube_main_parts", "press fit (header sockets)"],
         *([f"driver_{k}", "cube_main_pcb", "weld (soldered headers)"] for k in "xyz"),
         ["imu", "cube_main_pcb", "weld (soldered header)"], ["buck", "cube_main_pcb", "weld (soldered header)"],
         ["cube_main_parts", "cube_main_pcb", "weld (soldered)"],
         ["cable_battery", "cube_main_parts", "weld (soldered into the XT30 plug)"],
         ["cable_battery", "battery", "weld (the pack's own lead)"],
         *([f"plug_mr30_{k}", "cube_main_parts", "press fit (mated MR30)"] for k in "xyz"),
         *([f"plug_xh_{k}", "cube_main_parts", "snap-fit (XH friction lock)"] for k in "xyz"),
         *([f"cable_phase_{k}", f"plug_mr30_{k}", "weld (soldered)"] for k in "xyz"),
         *([f"cable_enc_{k}", f"plug_xh_{k}", "press fit (crimped XH contacts)"] for k in "xyz"),
         *([f"cable_{w}_{k}", f"stator_{k}", "weld (the motor's own lead)"] for k in "xyz" for w in ("phase", "enc"))]

C_CTR = A - R_C                     # the bumpers' round centres
CHOICES = {"reaction wheels": {"needs": "no backlash and a smooth torque the controller sets directly, ~0.03 N m to catch a "
                                       "corner lean, its own encoder for FOC, inside a 150 mm cube",
                               "pick": "CubeMars GL30 KV290 gimbal motor (0.28 N m peak, magnetic encoder) direct on a "
                                       "110 mm laser-cut steel flywheel",
                               "over": "a brushed gearmotor with a printed wheel (1-3 deg of gear play makes it hunt) or a "
                                       "2204 drone motor (no encoder, cogging)"},
           "power": {"needs": "22 A peak for three drivers, ~20 min of balancing, small enough for one face",
                     "pick": "3S 650 mAh LiPo under a hook-and-loop strap, the XT30 as the loop key",
                     "over": "18650 cells (too long for a face at 150 mm) or a 2S pack (too little headroom for FOC)"},
           "controller": {"needs": "three FOC drivers at 1 kHz, an IMU on the same board, WiFi for tuning",
                          "pick": "ESP32 DevKit V1 on one main board with three SimpleFOC Mini (DRV8316) and a GY-521",
                          "over": "an Arduino Uno (one FOC loop at most) or three separate driver boards on wires"}}
BALANCE = {"wheels": [{"name": k, "part": [f"rotor_{k}"] + WHEEL_SETS[k], "axis": [[0, 0, 0], list(AXIS[k])],
                       "motor": "gl30", "driver_A": 8.0} for k in "xyz"],
           "contacts": {"corner": {"points": [[-C_CTR] * 3], "radius": R_C},
                        "edge x": {"points": [[-C_CTR] * 3, [C_CTR, -C_CTR, -C_CTR]], "radius": R_C},
                        "edge y": {"points": [[-C_CTR] * 3, [-C_CTR, C_CTR, -C_CTR]], "radius": R_C},
                        "edge z": {"points": [[-C_CTR] * 3, [-C_CTR, -C_CTR, C_CTR]], "radius": R_C}},
           "v_bus": 10.5, "loop_hz": 500, "delay_steps": 1, "angle_noise_deg": 0.05, "gyro_noise_dps": 0.1,
           "bias_deg": 0.5, "tilt0_deg": 2.0, "push_Ns": 0.02, "mu": 0.4,
           "contact_parts": list(bumpers)}

# ---------------------------------------------------------------- electrics
GL30_PEAK_A = (10.5 / GL30["ohm"])            # voltage-limited stall current at the 3S cut-off (6.9 A < 7.4 peak)
BAL_AVG_A = 0.4                                # steady balancing ~0.01 N m RMS per wheel (BALANCE) -> ~0.3 A; margin
_comps = {"battery": elec("lipo_3s_650", part="battery"),
          "xt30": {"kind": "connector", "type": "XT30", "part": "cube_main_parts"},
          "fuse": {"kind": "connector", "type": "15 A mini blade fuse", "part": "cube_main_parts", "cont_A": 15.0,
                   "burst_A": 25.0},
          "buck": elec("pololu_d24v10f5", part="buck"),
          "esp32": {"kind": "load", "part": "esp32", "v_in": [4.75, 5.25], "A": 0.25},
          "esp32_3v3": {"kind": "regulator", "part": "esp32", "v_in": [4.5, 5.5], "v_out": 3.3, "max_A": 0.8, "eff": 0.6},
          "imu": {"kind": "load", "part": "imu", "v_in": [3.0, 5.5], "A": 0.004}}
_wires = [{"from": "battery", "to": "xt30", "gauge": "18AWG", "length_mm": cable_length(ROUTES["cable_battery"]),
           "route": ROUTES["cable_battery"], "cable": "cable_battery", "od_mm": BAT_OD},
          {"from": "xt30", "to": "fuse", "gauge": "14AWG", "length_mm": 25, "kind": "trace"},      # 2 oz, 4.5 mm track
          {"from": "fuse", "to": "buck", "gauge": "20AWG", "length_mm": 40, "kind": "trace"},
          {"from": "buck", "to": "esp32", "gauge": "22AWG", "length_mm": 60, "kind": "trace"},
          {"from": "esp32", "to": "esp32_3v3", "gauge": "24AWG", "length_mm": 5, "kind": "trace"},
          {"from": "esp32_3v3", "to": "imu", "gauge": "24AWG", "length_mm": 50, "kind": "trace"},
          {"from": "esp32", "to": "imu", "kind": "signal", "pcb": "main", "length_mm": 50}]
for k in "xyz":
    _comps[f"driver_{k}"] = elec("simplefoc_mini_v23", part=f"driver_{k}")
    _comps[f"mr30_{k}"] = {"kind": "connector", "type": "MR30", "part": "cube_main_parts"}
    _comps[f"motor_{k}"] = {"kind": "motor", "part": f"stator_{k}", "v_in": [5.0, 12.6], "avg_A": BAL_AVG_A,
                            "max_A": round(GL30_PEAK_A, 2)}             # commanded through its driver (FOC)
    _comps[f"encoder_{k}"] = {"kind": "load", "part": f"stator_{k}", "v_in": [3.0, 3.6], "A": 0.015}
    _wires += [{"from": "fuse", "to": f"driver_{k}", "gauge": "16AWG", "length_mm": 90, "kind": "trace"},   # 2 oz, 2.4 mm
               {"from": f"driver_{k}", "to": f"mr30_{k}", "gauge": "18AWG", "length_mm": 15, "kind": "trace"},
               {"from": f"mr30_{k}", "to": f"motor_{k}", "gauge": "24AWG", "kind": "phase",               # GL30 lead ASSUMED
                "length_mm": cable_length(ROUTES[f"cable_phase_{k}"]), "route": ROUTES[f"cable_phase_{k}"],
                "cable": f"cable_phase_{k}", "od_mm": PHASE_OD, "through": [f"mount_{k}", f"plate_p{k}", f"plug_mr30_{k}"]},
               {"from": "esp32_3v3", "to": f"encoder_{k}", "gauge": "28AWG",
                "length_mm": cable_length(ROUTES[f"cable_enc_{k}"]), "route": ROUTES[f"cable_enc_{k}"],
                "cable": f"cable_enc_{k}", "od_mm": ENC_OD, "through": [f"mount_{k}", f"plate_p{k}", f"plug_xh_{k}"]},
               {"from": "esp32", "to": f"driver_{k}", "kind": "signal", "pcb": "main", "length_mm": 60},
               {"from": f"encoder_{k}", "to": "esp32", "kind": "signal", "length_mm": cable_length(ROUTES[f"cable_enc_{k}"]),
                "route": ROUTES[f"cable_enc_{k}"], "cable": f"cable_enc_{k}", "od_mm": ENC_OD,
                "through": [f"mount_{k}", f"plate_p{k}", f"plug_xh_{k}"]}]
ELECTRICAL = {"components": _comps, "wires": _wires}
# the battery comes out with the -Y plate it is strapped to: its 4 corner screws out, the plate off, unplug the XT30
BOARDS = {"battery": {"allow": {"leads": ["cable_battery"]}, "remove": [0, -1, 0],
                      "retainers": ["strap_battery", "plate_ny",
                                    *(n for n in parts if n.startswith("screw_corner_") and n.endswith("_y")
                                      and n.split("_")[2][1] == "n")]},
          **{f"driver_{k}": {"allow": {"motor pads": [n for n in parts if n.startswith("cube_main")]}} for k in "xyz"}}
FLEX = []

DRAWING_NOTES = {**{f"cable_phase_{k}": [f"GL30 {k.upper()} PHASES: CUT {cable_length(ROUTES[f'cable_phase_{k}']):g} mm FROM THE MOTOR",
                                             "SOLDER INTO AN MR30 FEMALE, A B C IN THE MOTOR'S ORDER"] for k in "xyz"},
                 **{f"cable_enc_{k}": [f"GL30 {k.upper()} ENCODER: CUT {cable_length(ROUTES[f'cable_enc_{k}']):g} mm FROM THE MOTOR",
                                       "JST XHP-6: 1 3V3, 2 GND, 3 SCK, 4 MISO, 5 MOSI, 6 CS"] for k in "xyz"},
                 "wheel_x": ["3 mm MILD STEEL, LASER CUT (cut/wheel_x.dxf), DEBURR", "4 x M3 x 6 + THREADLOCKER INTO THE HUB"],
                 "hub_x": ["PETG 100 % INFILL", "RUNS TRUE ON THE ROTOR BEFORE THE WHEEL GOES ON"]}

FEATURE_PURPOSE = {**{f"plate_{sg}{k}": [{"cuts": "all", "for": "windows: ~20 % off each plate's mass (less to balance), "
                                                               "the flywheels on show, air past the drivers"}]
                       for k in "xyz" for sg in "pn"},
                   **{f"wheel_{k}": [{"cuts": "all", "for": "spokes: the steel at the rim, where it adds spin inertia "
                                                            "(the spinning set: 258 g cm2, the wheel 135 g)"}] for k in "xyz"}}

# what to buy, for the manufacturing pack (python -m cad_bench.fab_pack): fnmatch on part names -> description, source
BOM = {"stator_*": ("CubeMars GL30 KV290 gimbal motor WITH encoder (rotor included)", "cubemars.com - GL30 KV290"),
       "rotor_*": ("(the GL30's rotor: comes with the motor above)", ""),
       "screw_corner_*": ("M3 x 6 button head ISO 7380, A2 stainless", "e.g. McMaster 92095A179"),
       "screw_motor_*": ("M3 x 8 button head ISO 7380, A2", "e.g. McMaster 92095A181"),
       "screw_hub_*": ("M3 x 5 button head ISO 7380, A2", "e.g. McMaster 92095A178"),
       "screw_wheel_*": ("M3 x 6 button head ISO 7380, A2 + a drop of medium threadlocker", "e.g. McMaster 92095A179"),
       "screw_pcb_*": ("M3 x 5 button head ISO 7380, A2", ""), "screw_standoff_*": ("M3 x 4 button head ISO 7380, A2", ""),
       "insert_*": ("M3 x 4 short heat-set insert (4.0 mm hole)", "Ruthex RX-M3x4.0 / CNC Kitchen short"),
       "standoff_*": ("M3 x 6 brass hex standoff, female-female", ""),
       "strap_battery": ("hook-and-loop strap 15 x 200 mm", ""),
       "battery": ("3S 650 mAh 75C LiPo, XT30 lead (57 x 31 x 22 max)", "e.g. Tattu R-Line 650 3S, GNB 650 3S"),
       "esp32": ("ESP32 DevKit V1 (DOIT, 30 pin)", ""), "driver_*": ("SimpleFOC Mini v2.3 (DRV8316)", "makerfabs.com"),
       "imu": ("GY-521 MPU-6050 breakout", ""), "buck": ("Pololu D24V10F5 5 V 1 A", "pololu.com #2831"),
       "plug_mr30_*": ("AMASS MR30 female plug: solder the motor's 3 phases into it", "AMASS MR30-F"),
       "plug_xh_*": ("JST XHP-6 housing + 6 x SXH-001T-P0.6 crimps: the encoder lead", "JST XHP-6"),
       "cable_battery": ("(the battery's own XT30 lead)", ""),
       "cable_*": ("(the motor's own leads, cut to length: see DRAWING_NOTES)", ""),
       "pcb_cube_main": (1, "main board, 2 layers, 2 oz, 112 x 98 mm, 1.6 mm FR4: order docs/pcb/cube_main/gerbers.zip",
                         "JLCPCB / PCBWay"),
       "fuse_15a": (1, "15 A ATM mini blade fuse (in F1)", ""),
       "threadlocker": (1, "medium threadlocker (wheel and hub screws: they see 3000 rpm)", "")}

if SHOW_ON_CORNER:                       # (not for the checks: every declaration above is in the cube's own frame)
    _h = C_CTR * math.sqrt(3.0) + R_C        # the (-,-,-) bumper's lowest point when its round is under the centre
    _up = Vector(1, 1, 1).normalized()        # the CG's direction from the corner: this goes to +Z
    _R = Plane(origin=(0, 0, 0), x_dir=(1 / math.sqrt(2), -1 / math.sqrt(2), 0), z_dir=tuple(_up))   # cube -> view
    _SHOW = Location((0, 0, _h)) * _R.location.inverse()
    RENDER_POSE = _SHOW                      # pbr_render applies it to everything (boards' parts and models too)

print("parts:", len(parts))
result = Compound(children=list(parts.values()))
