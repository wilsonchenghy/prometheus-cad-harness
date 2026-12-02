# DESIGN SPEC: RIPPLE - a wheeled biped for social spaces (lobbies, classrooms, cafes): it balances on two wheels at
# the ends of two legs, greets people with a 7 inch touch face that shows a fluid you stir with a finger (and that
# sloshes when the robot leans), and can bow / crouch to a child's eye level. Turquoise and black.
# World: X forward, Y left, Z up, ground z = 0; modelled pose: standing, each wheel axle under its hip, hips 370 up.
# ---- architecture ----
#   legs   : per side, the Pioneer QDD leg (quadruped_qdd.py): CubeMars AK60-6 hip in the pelvis side wall (axis Y),
#            the knee AK60-6 coaxial inside the thigh cup driving the knee through a 2:1 HTD-3M belt, 15 mm wide
#            (16T -> 32T, 375 mm: L1 = 151.2), tensioned by an idler (3 x 625) slotted across the slack span; shank
#            L2 = 150, a TPU knee cap over the knee axis. At the shank's end a third AK60-6 drives the wheel directly:
#            its rear housing face bolts to the shank's end disc, its output boss carries an aluminium hub and the
#            wheel. The wheel lead runs in a conduit along the belt cover's upper edge.
#   wheels : 200 x 37 TPU 95A tyre (40 transverse grooves: tile, wood and carpet) on a PA-CF rim with bead lips;
#            the rim's solid dish (no spoke windows: fingers stay out) bolts to the hub, 2 dowels carry the torque.
#   body   : black PA-CF pelvis tray (the power / CAN board on posts, the hip motors' bulkheads), a lid carrying the
#            Pi's 5 V BEC; on the pelvis's back a dock for a Kobalt 24V MAX drill pack (6S, its own BMS: swapped in a
#            second, charged in its own charger) with a TPU parking foot; a turquoise PETG torso shell in two halves,
#            a red E-stop high on its back; a black neck; the head (a black TPU bumper round its face): a
#            turquoise shell, a black bezel holding the Raspberry Pi Touch Display 2 (7") tilted up 10 deg toward
#            faces, a Pi 5 (active cooler) on the display's back, a Pi camera above the screen to see who is there.
# ---- joint angles (deg; one MOTION parameter per joint, both legs) ----
#   HIP 0 = thigh horizontal forward, + = down;  KNEE 0 = shank straight on, + = folds back;  WHEEL = wheel turn.
#   standing (axle STAND_D under the hip): HIP 63.8, KNEE 52.7. Crouch / bow: KNEE up to 110 (hips down 97 mm);
#   parked: KNEE 150, HIP 16, then a lean back onto the dock's foot (PARK_* below, in OUTPUTS).
# ---- actuators: CubeMars AK60-6 V1.1 KV80 (24 V): 3 N m rated, 9 N m peak, 320 rpm, 13.5 A peak, 368 g.
#   Wheel: 9 N m on R100 = 90 N per wheel, 320 rpm = 3.35 m/s top speed (firmware limit 1.2 m/s among people).
# ---- balance: a wheeled inverted pendulum. It does not stand unpowered: SUPPORT is not declared (two wheels make
#   a line); parked, it sits back onto the TPU foot under the battery dock (PARK_* below, checked in OUTPUTS).
# ---- materials: PA-CF printed pelvis, lid, thighs, covers, shanks, rims (~0.9 g/cm3 as printed); PETG torso and
#   head shells (0.62); 6061 hub, wheel hubs and knee flanges; TPU 95A tyres (35 % infill), foot, knee caps and
#   bumper; steel axles.
# ASSUMED: the Kobalt pack's and its adapter's envelopes (measure yours: the dock's pocket follows them); the
#   Touch Display 2's depth, back standoffs and connector positions (boards.py says which); the AK60-6
#   cable gland (pcad); the wheel motor's output bearing taking the wheel load (no datasheet rating found).

import math
import os
import re
import sys

import pcad
from build123d import *
from pcad import *
from boards import board, elec

HERE = os.path.join(os.path.dirname(os.path.abspath(pcad.__file__)), "..", "cad_bench", "projects", "social_wheelbot")
sys.path.insert(0, HERE)
import ripple_pcb as RP  # noqa: E402

C = (Align.CENTER, Align.CENTER, Align.MIN)

# ---- stance and leg -------------------------------------------------------------------------------------------------
R_WHEEL = 100.0
STAND_D = 270.0                            # hip axis -> wheel axle, standing
L1 = 151.157                               # hip -> knee: HTD-3M 375 mm belt on 16T / 32T pulleys, 0.15 short of the
                                           # bare 375 so the slack-side idler takes up -0.3 .. +0.5 mm (IDLER_* below)
L2 = 150.0                                 # knee -> wheel axle
ZH = R_WHEEL + STAND_D                     # hip axis height
Y0 = 85.0                                  # hip motor rear face |y|: the leg stack's local z = 0
_ck = (STAND_D ** 2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
KNEE0 = math.degrees(math.acos(_ck))      # standing
HIP0 = 90.0 - math.degrees(math.atan2(L2 * math.sin(math.radians(KNEE0)), L1 + L2 * math.cos(math.radians(KNEE0))))
HIP = 63.7724                              # modelled pose = standing (MOTION re-runs set these; literals for it)
KNEE = 52.7014
WHEEL = 0.0
# per-leg pose and the whole body's (x, y, z mm, quaternion w x y z) for showcase renders driven by the simulation
HIP_L = 63.7724
KNEE_L = 52.7014
WHEEL_L = 0.0
HIP_R = 63.7724
KNEE_R = 52.7014
WHEEL_R = 0.0
BODY_X = 0.0
BODY_Y = 0.0
BODY_Z = 0.0
BODY_QW = 1.0
BODY_QX = 0.0
BODY_QY = 0.0
BODY_QZ = 0.0
BODY = (BODY_X, BODY_Y, BODY_Z, BODY_QW, BODY_QX, BODY_QY, BODY_QZ)
if (HIP, KNEE, WHEEL) != (63.7724, 52.7014, 0.0):   # a MOTION re-run moves both legs
    HIP_L = HIP_R = HIP
    KNEE_L = KNEE_R = KNEE
    WHEEL_L = WHEEL_R = WHEEL
LEG = lambda s: (HIP_L, KNEE_L, WHEEL_L) if s > 0 else (HIP_R, KNEE_R, WHEEL_R)
SIDES = {"l": 1, "r": -1}

# leg stack, local z from the hip motor's rear face, outward (+s y) (as the QDD leg)
Z_HB = 38.0                                # hip motor output boss face
WALL_Y = (5.0, 10.5)                       # pelvis side wall (the hip motor's rear housing face on its outer face)
HUB_Z = (38.0, 43.0)
Z_KB = 82.0
FL_Z = (43.0, 47.0)
SHELL_R = (40.0, 43.0)
PLATE_Z = (80.5, 86.0)
WALL_Z = (86.0, 107.0)                     # (15 mm belt: holding the body at a crouch pulls the belt ~220 N, past a
COVER_Z = (107.0, 110.0)                   #  9 mm HTD-3M's rating on a 16T pulley; the 15 mm one has ~1.7 x)
SHANK_Z = (112.5, 122.5)
R_HIP, R_KNEE = 45.0, 22.0
P16, P32 = 16 * 3.0 / math.pi, 32 * 3.0 / math.pi
BELT_Z = (87.5, 102.5)
# wheel stack (local z): the wheel motor's can rear face on the shank's outer face, its boss 27.5 further out
Z_WB = SHANK_Z[1] + 27.5                   # wheel motor output boss face
WHUB_Z = (0.0, 5.0)                        # wheel hub, in the wheel motor's frame
RIM_R = (70.0, 74.0)                       # rim barrel
RIM_Z = (SHANK_Z[1] + 1.5 - Z_WB, 14.0)    # barrel ends (wheel-motor frame): 1.5 off the shank's face
LIP_T, LIP_R = 1.5, 77.0
DISH_Z = (5.0, 9.0)
TYRE_W = RIM_Z[1] - RIM_Z[0] - 2 * LIP_T
SHANK_END_R = 41.0                         # the shank's end disc: the wheel motor's PCD 68 bolt circle + heads

M3_CLR, M3_PILOT = 3.4, 2.5
KNEE_CB = 3.2                              # the knee motor screws' counterbore in the thigh plate
M4_CLR, M4_PILOT = 4.5, 3.3

# ---- body -----------------------------------------------------------------------------------------------------------
PX, PY = 105.0, Y0 + WALL_Y[1]             # pelvis half length, half width (its side walls carry the hip motors)
PZ = (295.0, 445.0)                        # pelvis tray underside, rim
P_R = 40.0                                 # pelvis plan corner radius
WALL = 3.0
LID_T = 3.0
Z_LID = PZ[1] + LID_T
TORSO = [(Z_LID, 2 * PX, 2 * PY, P_R), (530.0, 236.0, 204.0, 62.0), (640.0, 250.0, 210.0, 72.0),
         (725.0, 222.0, 192.0, 70.0), (765.0, 150.0, 130.0, 55.0)]          # (z, length x, width y, corner r)
SHELL_T = 3.0
NECK_R = (36.0, 22.0)                      # neck tube outer, bore (cables)
HEAD_TILT = 10.0                           # the face looks up toward people standing and sitting
HEAD = (130.0, 280.0, 220.0)               # depth x, width y, height z
HEAD_R, HEAD_EDGE = 65.0, 12.0
OPEN = (236.0, 186.0, 40.0)                # face opening in the head shell: width, height, corner r
BEZEL_T, FLANGE_T, FLANGE_W = 3.0, 3.0, 4.0
DISP = (189.32, 120.24, 6.42)              # boards.rpi_touch_display_2_7 (glass face to the tray back)
NECK_X, NECK_H = 10.0, 25.0                # neck axis x (the torso top is flat round it), height at its axis
_hb = HEAD[2] / 2
HEAD_AT = (NECK_X - _hb * math.sin(math.radians(HEAD_TILT)), 0.0,
           TORSO[-1][0] + NECK_H + _hb * math.cos(math.radians(HEAD_TILT)))   # head centre: underside on the neck


def ring(r_out, r_in, z0, z1):
    return Pos(0, 0, z0) * (Cylinder(r_out, z1 - z0, align=C) - Cylinder(r_in, z1 - z0, align=C))


def zcyl(r, z0, z1, x=0.0, y=0.0):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=C)


def polar(r, n, a0):
    return [(r * math.cos(math.radians(a0 + 360.0 * k / n)), r * math.sin(math.radians(a0 + 360.0 * k / n)))
            for k in range(n)]


def at(loc, p):
    q = (loc * Location(p)).position
    return (q.X, q.Y, q.Z)


def frames(s, hip=HIP, knee=KNEE, wheel=WHEEL):
    """hip motor frame (fixed, at its rear face), thigh, shank (at the knee), wheel motor (boss face), wheel"""
    H0 = joint_frame((0.0, s * Y0, ZH), (0, s, 0), (-1, 0, 0))
    H = H0 * Rot(0, 0, s * hip)
    K = H * Pos(L1, 0, 0) * Rot(0, 0, s * knee)
    W = K * Pos(L2, 0, Z_WB) * Rot(0, 0, WHEEL_GLAND)
    Wr = W * Rot(0, 0, s * wheel)
    return H0, H, K, W, Wr


def outline(z0, z1, inset=0.0):
    return tapered_link((0, 0), R_HIP - inset, (L1, 0), R_KNEE - inset, z1 - z0, z0=z0)


def half_width(x):
    """the thigh outline's half width at x along it (its tangent lines)"""
    a = math.asin((R_HIP - R_KNEE) / L1)
    return (R_HIP - x * math.sin(a)) / math.cos(a) if 0 <= x <= L1 else R_HIP


def edge_frame(s):
    """the cover's upper edge (thigh frame): a point on it at x, its direction d and outward normal n (local xy)"""
    e0, e1 = Vector(0, -s * half_width(0.0), 0), Vector(L1, -s * half_width(L1), 0)
    d = (e1 - e0).normalized()
    n = Vector(-d.Y, d.X, 0)
    if n.Y * -s < 0:
        n = -n
    return (lambda x: Vector(x, -s * half_width(x), 0)), d, n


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


# ---- leg parts in their local frames (H: thigh, K: shank, W: wheel motor) --------------------------------------------
def knee_gland(s):
    return -135.0 * s                      # the knee motor's lead leaves the cup up and back (thigh frame)


HIP_GLAND = lambda s: 90.0 * s             # the hip motor's lead points down, inside the pelvis
WHEEL_GLAND = 180.0                        # the wheel motor's lead points back along the shank, to the knee
HIP_OUT = polar(10.0, 6, 0.0)
HUB_R = 52.5                               # hip hub / thigh flange radius
# thigh to hub: 6 x M3 just outside the thigh's outline (R_HIP 45), on the back arc (the arm covers the front one) and
# clear of both legs' knee lead slots (+-135 deg): heads and key go straight in with the knee motor already in the cup
HUB_BOLTS = [(48.5 * math.cos(math.radians(a)), 48.5 * math.sin(math.radians(a))) for a in (102, 113, 160, 200, 247, 258)]
COVER_BOSSES = [(0.0, 39.0), (0.0, -39.0), (L1 / 2, 28.5), (L1 / 2, -28.5)]
CONDUIT_X = (49.0, L1 - 34.0)              # the wheel lead's conduit on each cover's upper edge (along the thigh)
LEAD_OD = 6.5                              # AK60-6 lead: XT30 pair + CAN pair in one sleeve
CABLE_OFF = 8.0                            # the wheel lead along the thigh: centre this far outside the cover's edge
LUG = (-1.0, 12.0)                         # the conduit's web: from / to (outward from the cover's edge)
CABLE_Z = COVER_Z[1] + LEAD_OD / 2 + 0.35  # ... its axis
CONDUIT_R = (LEAD_OD / 2 + 0.6, LEAD_OD / 2 + 2.2)
KNEECAP_SCREWS = [(24.0, 10.5), (24.0, -10.5)]   # shank frame, either side of the wheel lead


def hub_part():
    h = zcyl(HUB_R, *HUB_Z)
    for (x, y) in HIP_OUT:
        h -= zcyl(M3_CLR / 2, HUB_Z[0] - 0.1, HUB_Z[1] + 0.1, x, y)
        h -= zcyl(3.25, HUB_Z[1] - 3.0, HUB_Z[1] + 0.1, x, y)                 # counterbore
    for (x, y) in HUB_BOLTS:
        h -= zcyl(M3_PILOT / 2, HUB_Z[0] - 0.1, HUB_Z[1] + 0.1, x, y)          # tapped M3
    for (x, y) in polar(29.0, 6, 30.0):
        h -= zcyl(7.5, HUB_Z[0] - 0.1, HUB_Z[1] + 0.1, x, y)                   # lightening
    h += zcyl(1.5, HUB_Z[0] - 2.5, HUB_Z[0] + 0.01, 0.0, 10.0)                  # dowel into the hip boss's hole
    return safe_fillet(h, h.edges().filter_by(GeomType.CIRCLE).group_by(Axis.Z)[-1].sort_by(SortBy.RADIUS)[-1:], 1.0)


def thigh_part(s):
    g = knee_gland(s)
    t = ring(HUB_R, SHELL_R[0], *FL_Z) + ring(SHELL_R[1], SHELL_R[0], FL_Z[0], PLATE_Z[0] + 0.01)
    t += outline(*PLATE_Z)
    t += outline(*WALL_Z) - outline(WALL_Z[0] - 0.1, WALL_Z[1] + 0.1, inset=2.5)
    for (x, y) in COVER_BOSSES:
        t += zcyl(4.0, WALL_Z[0], WALL_Z[1], x, y) - zcyl(M3_PILOT / 2, WALL_Z[1] - 8.0, WALL_Z[1] + 0.1, x, y)
    t -= zcyl(28.0, PLATE_Z[0] - 0.1, PLATE_Z[1] + 0.1)                         # the knee motor's output passes
    for (x, y) in polar(34.0, 6, 30.0 + g):                                     # knee motor housing holes
        t -= zcyl(M3_CLR / 2, PLATE_Z[0] - 0.1, PLATE_Z[1] + 0.1, x, y)
        t -= zcyl(3.25, PLATE_Z[1] - KNEE_CB, PLATE_Z[1] + 0.1, x, y)          # heads sunk below the belt
    for (x, y) in HUB_BOLTS:
        t -= zcyl(M3_CLR / 2, FL_Z[0] - 0.1, FL_Z[1] + 0.1, x, y)
    t -= zcyl(8.0, PLATE_Z[0] + 0.5, PLATE_Z[1] + 0.1, L1, 0)                   # 688 bearing seat (shoulder below)
    t -= zcyl(6.0, PLATE_Z[0] - 0.1, PLATE_Z[1] + 0.1, L1, 0)
    t -= Rot(0, 0, g) * Pos(46.0, 0, 49.5) * Box(14.0, 11.0, 13.0)             # knee motor lead slot (shell + flange)
    t -= Pos(IDLER_X, s * IDLER_Y, PLATE_Z[0] - 0.1) * \
        extrude(SlotCenterToCenter(2 * IDLER_SLOT, 5.4, rotation=90), PLATE_Z[1] - PLATE_Z[0] + 0.2)   # idler slot
    return t


def cover_part(s):
    c = outline(*COVER_Z) + zcyl(11.0, COVER_Z[0], COVER_Z[1] + 2.0, L1, 0)
    c -= zcyl(8.0, COVER_Z[0] - 0.1, COVER_Z[1] + 2.1, L1, 0)                   # 688 seat
    for (x, y) in COVER_BOSSES:
        c -= zcyl(M3_CLR / 2, COVER_Z[0] - 0.1, COVER_Z[1] + 0.1, x, y)
        c -= zcyl(3.25, COVER_Z[1] - 1.0, COVER_Z[1] + 0.1, x, y)
    c = safe_fillet(c, c.edges().group_by(Axis.Z)[-1], 1.0)
    # the wheel lead's conduit along the upper edge (the side the shank never folds over): a tube on a web, the
    # lead threaded through it (no ties, nothing to snag)
    E, d, n = edge_frame(s)
    a, b = E(CONDUIT_X[0]) + n * CABLE_OFF, E(CONDUIT_X[1]) + n * CABLE_OFF
    ax = b - a
    tube_pl = Plane(origin=(a.X, a.Y, CABLE_Z), x_dir=(n.X, n.Y, 0), z_dir=(ax.X, ax.Y, 0))
    tube = tube_pl * Cylinder(CONDUIT_R[1], ax.length, align=C)
    e0 = E((CONDUIT_X[0] + CONDUIT_X[1]) / 2) + n * LUG[0]
    web_pl = Plane(origin=(e0.X, e0.Y, COVER_Z[0]), x_dir=(n.X, n.Y, 0), z_dir=(0, 0, 1))
    web = web_pl * Box(CABLE_OFF - LUG[0], ax.length, CABLE_Z - COVER_Z[0], align=(Align.MIN, Align.CENTER, Align.MIN))
    c += tube + web
    c -= tube_pl * Pos(0, 0, -0.1) * Cylinder(CONDUIT_R[0], ax.length + 0.2, align=C)
    return c


def kneecap_part():
    """a TPU knee cap on the shank's outer face over the knee axis (shank frame): the axle's end screw and the wheel
    lead's crossing under it, held by two M3 into the shank; the lead comes in along the shank between its bosses"""
    z0 = SHANK_Z[1]
    top = (z0 + 13.0, z0 + 15.5)
    k = tapered_link((0, 0), 21.0, (30.0, 0), 13.0, top[1] - top[0], z0=top[0])
    k = safe_fillet(k, k.edges().group_by(Axis.Z)[-1], 2.0)
    for (x, y) in KNEECAP_SCREWS:
        k += zcyl(4.0, z0, top[0] + 0.01, x, y)
        k -= zcyl(M3_CLR / 2, z0 - 0.1, top[1] + 0.1, x, y) + zcyl(3.0, top[1] - 2.0, top[1] + 0.1, x, y)
    return k


# belt tensioner: a stack of three 625 bearings (16 OD, 15 wide) on an M5 bolt in a slot across the slack span (the
# +s side: the knee motor holds the body up by pulling the -s span), pressing the belt's back in IDLER_Y from the
# 16T pulley's axis; the slot moves it IDLER_SLOT either way (belt-path take-up -0.3 .. +0.5 mm)
IDLER_X, IDLER_Y, IDLER_SLOT = 60.0, 15.0, 4.0
IDLER_R = 8.0                              # bearing OD / 2 (the belt's pitch line wraps it at + 1.0)


def _tangent(P, rp, sp, Q, rq, sq, pick):
    """a tangent line to two circles: n.P - c = sp rp, n.Q - c = sq rq; (point on P, point on Q) of the solution
    pick() prefers"""
    d = (Q[0] - P[0], Q[1] - P[1])
    L = math.hypot(*d)
    phi = math.atan2(d[1], d[0])
    sols = []
    for sg in (1, -1):
        t = phi + sg * math.acos((sq * rq - sp * rp) / L)
        n = (math.cos(t), math.sin(t))
        sols.append(((P[0] - sp * rp * n[0], P[1] - sp * rp * n[1]), (Q[0] - sq * rq * n[0], Q[1] - sq * rq * n[1])))
    return pick(sols)


def belt_path(s, idler=(IDLER_X, IDLER_Y)):
    """the belt's pitch line (thigh frame, z = 0) round the 16T, 32T and the idler: a closed wire"""
    r1, r2, ri = P16 / 2, P32 / 2, IDLER_R + 1.0
    C1, C2, I = (0.0, 0.0), (L1, 0.0), (idler[0], s * idler[1])
    T1e, T2e = _tangent(C1, r1, 1, C2, r2, 1, lambda so: min(so, key=lambda t: t[0][1] * s))
    T1a, Ti1 = _tangent(C1, r1, 1, I, ri, -1, lambda so: min([t for t in so if t[0][1] * s > 0], key=lambda t: t[1][1] * s))
    Ti2, T2b = _tangent(I, ri, -1, C2, r2, 1, lambda so: min([t for t in so if t[1][1] * s > 0], key=lambda t: t[0][1] * s))

    P3 = lambda q: (q[0], q[1], 0.0)
    m1 = (-r1, 0.0)                            # the 16T's far side (round the back)
    m2 = (L1 + r2, 0.0)                        # the 32T's far side
    a_i = math.atan2(Ti1[1] - I[1], Ti1[0] - I[0]) + math.atan2(Ti2[1] - I[1], Ti2[0] - I[0])
    mi = (I[0] + ri * math.cos(a_i / 2), I[1] + ri * math.sin(a_i / 2))
    if mi[1] * s > I[1] * s:                   # the idler arc is on its belt-side (inner) half
        mi = (2 * I[0] - mi[0], 2 * I[1] - mi[1])
    edges = [Line(P3(T1e), P3(T2e)), ThreePointArc(P3(T2e), P3(m2), P3(T2b)), Line(P3(T2b), P3(Ti2)),
             ThreePointArc(P3(Ti2), P3(mi), P3(Ti1)), Line(P3(Ti1), P3(T1a)), ThreePointArc(P3(T1a), P3(m1), P3(T1e))]
    return Wire(edges)


def belt_part(s):
    f = Face(belt_path(s))
    ring_ = offset(f, 1.0, kind=Kind.ARC) - offset(f, -0.33, kind=Kind.ARC)
    return Pos(0, 0, BELT_Z[0]) * extrude(ring_, BELT_Z[1] - BELT_Z[0], dir=(0, 0, 1))


def knee_flange_part():
    """aluminium output flange on the knee motor's boss (6 x M3 counterbored, a dowel in the locating hole) with a
    D-flat spigot for the 16T pulley; in the knee motor's own frame (boss face z = 0)"""
    f = zcyl(13.5, 0.0, 4.0)
    for (x, y) in ak60_holes("output"):
        f -= zcyl(M3_CLR / 2, -0.1, 4.1, x, y) + zcyl(3.25, 1.0, 4.1, x, y)
    f += zcyl(1.5, -2.5, 0.01, 0.0, 10.0)                                        # dowel into the locating hole
    f += Pos(0, 0, 4.0) * d_shaft(8.0, BELT_Z[1] + 1.0 - Z_KB - 4.0, 0.6)
    return f


GROOVE = (40.0, L2 - 26.0, LEAD_OD + 1.0)  # wheel lead groove in the shank's inner face: x from, to, width
EXIT_X = (28.0, 40.0)                      # ... where it passes through the shank to the outer face


def shank_part(s):
    sh = tapered_link((0, 0), 13.0, (L2, 0), SHANK_END_R, SHANK_Z[1] - SHANK_Z[0], z0=SHANK_Z[0])
    sh = safe_fillet(sh, sh.edges().filter_by(Axis.Z, reverse=True), 1.5)
    sh -= Pos(0, 0, SHANK_Z[0] - 0.1) * d_bore_cut(8.0, 10.2, 0.6)
    sh -= zcyl(AK60_6["driver_r"] + 1.0, SHANK_Z[0] - 0.1, SHANK_Z[1] + 0.1, L2, 0)     # the wheel motor's driver
    for (x, y) in polar(34.0, 6, 30.0 + WHEEL_GLAND):
        sh -= zcyl(M3_CLR / 2, SHANK_Z[0] - 0.1, SHANK_Z[1] + 0.1, L2 + x, y)
        sh -= zcyl(3.25, SHANK_Z[0] - 0.1, SHANK_Z[0] + 3.0, L2 + x, y)          # counterbores (heads inboard)
    g0, g1, gw = GROOVE
    sh -= Pos((g0 + g1) / 2, 0, SHANK_Z[0] - 0.1) * Box(g1 - g0, gw, LEAD_OD + 1.0, align=C)   # lead groove
    sh -= Pos(L2 - 31.0, 0, (SHANK_Z[0] + SHANK_Z[1]) / 2) * Box(10.0, 9.0, 12.0)            # out of the driver
    for (x, y) in KNEECAP_SCREWS:
        sh -= zcyl(M3_PILOT / 2, SHANK_Z[1] - 8.0, SHANK_Z[1] + 0.1, x, y)                    # the knee cap's screws
    sh -= Pos((EXIT_X[0] + EXIT_X[1]) / 2, 0, (SHANK_Z[0] + SHANK_Z[1]) / 2) * \
        Box(EXIT_X[1] - EXIT_X[0], gw, 12.0)                                                  # through to the outside
    return sh


def wheel_hub_part():
    """aluminium hub on the wheel motor's boss (wheel motor frame): 6 x M3 counterbored into the boss + its dowel;
    the rim on 6 x M4 tapped at PCD 46 and two 4 mm dowels"""
    h = zcyl(30.0, *WHUB_Z)
    for (x, y) in ak60_holes("output"):
        h -= zcyl(M3_CLR / 2, -0.1, WHUB_Z[1] + 0.1, x, y) + zcyl(3.25, 2.0, WHUB_Z[1] + 0.1, x, y)
    h += zcyl(1.5, -2.5, 0.01, 0.0, 10.0)
    for (x, y) in polar(23.0, 6, 30.0):
        h -= zcyl(M4_PILOT / 2, -0.1, WHUB_Z[1] + 0.1, x, y)
    for (x, y) in polar(23.0, 2, 0.0):
        h += zcyl(2.0, WHUB_Z[1] - 0.01, WHUB_Z[1] + 4.0, x, y)                 # dowels into the rim
    return safe_fillet(h, h.edges().filter_by(GeomType.CIRCLE).group_by(Axis.Z)[0].sort_by(SortBy.RADIUS)[-1:], 1.0)


def rim_part():
    z0, z1 = RIM_Z
    r = ring(RIM_R[1], RIM_R[0], z0, z1)
    r += ring(LIP_R, RIM_R[1] - 0.01, z0, z0 + LIP_T) + ring(LIP_R, RIM_R[1] - 0.01, z1 - LIP_T, z1)   # bead lips
    dish = zcyl(RIM_R[0] + 0.01, *DISH_Z) - zcyl(14.5, DISH_Z[0] - 0.1, DISH_Z[1] + 0.1)
    for (x, y) in polar(23.0, 6, 30.0):
        dish -= zcyl(M4_CLR / 2, DISH_Z[0] - 0.1, DISH_Z[1] + 0.1, x, y)
    for (x, y) in polar(23.0, 2, 0.0):
        dish -= zcyl(2.0, DISH_Z[0] - 0.1, DISH_Z[1] + 0.1, x, y)
    for k in range(5):                     # a shallow five-petal relief on the dish's face: the wheel's turn reads
        a = math.radians(72.0 * k + 36.0)
        dish -= Pos(47.0 * math.cos(a), 47.0 * math.sin(a), DISH_Z[1] - 1.0) * Cylinder(11.0, 1.1, align=C)
    return r + dish


def tyre_part():
    t = rc_wheel(od=2 * R_WHEEL, width=TYRE_W, rim_d=2 * RIM_R[1], tread_n=40, groove_w=4.0, groove_d=2.5,
                 shoulder_r=8.0)["tire"]
    return Pos(0, 0, RIM_Z[0] + LIP_T) * t


# the pose-independent geometry is built once per process: MOTION re-runs the program per pose and only the legs'
# placements and the leads crossing the joints change (memoised in the imported board module, which persists)
_MEMO = RP.__dict__.setdefault("_ripple_memo", {})


def memo(key, fn):
    if key not in _MEMO:
        _MEMO[key] = fn()
    return _MEMO[key]


HUB = memo("hub", hub_part)
THIGHS = memo("thighs", lambda: {s: edge_break(thigh_part(s), 1.0) for s in (1, -1)})   # (edges broken, own frame)
COVERS = memo("covers", lambda: {s: edge_break(cover_part(s), 1.0) for s in (1, -1)})
SHANKS = memo("shanks", lambda: {s: edge_break(shank_part(s), 1.0) for s in (1, -1)})
BELTS = memo("belts", lambda: {s: belt_part(s) for s in (1, -1)})
IDLER = memo("idler", lambda: Pos(0, 0, BELT_Z[0] - 0.5) * (zcyl(IDLER_R, 0.0, 15.0) - zcyl(2.5, -0.1, 15.1)))
FLANGE = memo("flange", knee_flange_part)
P16_PART = memo("p16", lambda: pulley(16, BELT_Z[0], BELT_Z[1] + 1.0, (BELT_Z[0] - 1.0, BELT_Z[0])))
P32_PART = memo("p32", lambda: pulley(32, BELT_Z[0], BELT_Z[1] + 1.0, (BELT_Z[1] + 1.0, BELT_Z[1] + 2.0)))
AXLE = Pos(0, 0, PLATE_Z[0] + 0.5) * d_shaft(8.0, SHANK_Z[1] - PLATE_Z[0] - 0.5, 0.6, flat_from=BELT_Z[0] - PLATE_Z[0] - 1.0) - \
    zcyl(M3_PILOT / 2, SHANK_Z[1] - 9.0, SHANK_Z[1] + 0.1)                   # tapped M3 for the end screw
BRG = ball_bearing("688")
WHUB, RIM, TYRE = memo("wheel", lambda: (edge_break(wheel_hub_part(), 0.8), edge_break(rim_part(), 0.8), tyre_part()))
KNEECAP = memo("kneecap", kneecap_part)
# each AK60-6 as its stator and its turning output (the vendor STEP is one solid): the rotor goes with what it drives,
# so the screws into its output holes turn with them (any angle fits its round seat)
ROTOR_R, ROTOR_Z = AK60_6["boss_r"] + 0.1, -6.0
AK_STATOR, AK_ROTOR = memo("ak60", lambda: (ak60_6() - zcyl(ROTOR_R + 0.2, ROTOR_Z - 0.2, 0.01),   # a running gap
                                             ak60_6(lead=False) & zcyl(ROTOR_R, ROTOR_Z, 0.01)))

parts = {}
for side, s in SIDES.items():
    H0, H, K, W, Wr = frames(s, *LEG(s))
    HM = H0 * Pos(0, 0, Z_HB) * Rot(0, 0, HIP_GLAND(s))
    KM = H * Pos(0, 0, Z_KB) * Rot(0, 0, knee_gland(s))
    parts[f"motor_hip_{side}"] = HM * AK_STATOR
    parts[f"rotor_hip_{side}"] = H * Pos(0, 0, Z_HB) * AK_ROTOR
    parts[f"hub_{side}"] = H * HUB
    parts[f"thigh_{side}"] = H * THIGHS[s]
    parts[f"motor_knee_{side}"] = KM * AK_STATOR
    parts[f"rotor_knee_{side}"] = KM * AK_ROTOR
    parts[f"flange_{side}"] = KM * FLANGE
    parts[f"pulley16_{side}"] = H * Rot(0, 0, knee_gland(s)) * P16_PART
    parts[f"belt_{side}"] = H * BELTS[s]
    parts[f"idler_{side}"] = H * Pos(IDLER_X, s * IDLER_Y, 0) * IDLER
    parts[f"washer_idler_{side}_1"] = H * Pos(IDLER_X, s * IDLER_Y, BELT_Z[0] - 0.5) * Rot(180, 0, 0) * washer("M5")
    parts[f"washer_idler_{side}_2"] = H * Pos(IDLER_X, s * IDLER_Y, PLATE_Z[0]) * Rot(180, 0, 0) * washer("M5")
    parts[f"screw_idler_{side}"] = H * Pos(IDLER_X, s * IDLER_Y, BELT_Z[0] + 14.5) * button_head_screw("M5", 30, thread="cosmetic")
    parts[f"nut_idler_{side}"] = H * Pos(IDLER_X, s * IDLER_Y, PLATE_Z[0] - 1.0) * Rot(180, 0, 0) * hex_nut("M5")
    parts[f"cover_{side}"] = H * COVERS[s]
    parts[f"pulley32_{side}"] = K * P32_PART
    parts[f"axle_{side}"] = K * AXLE
    parts[f"brg_a_{side}"] = K * Pos(0, 0, PLATE_Z[0] + 0.5) * BRG
    parts[f"brg_b_{side}"] = K * Pos(0, 0, COVER_Z[0]) * BRG
    parts[f"shank_{side}"] = K * SHANKS[s]
    parts[f"motor_wheel_{side}"] = W * AK_STATOR
    parts[f"rotor_wheel_{side}"] = Wr * AK_ROTOR
    parts[f"wheel_hub_{side}"] = Wr * WHUB
    parts[f"wheel_{side}"] = Wr * RIM
    parts[f"tire_{side}"] = Wr * TYRE
    for i, (x, y) in enumerate(polar(23.0, 6, 30.0)):
        parts[f"screw_rim_{side}_{i + 1}"] = Wr * Pos(x, y, DISH_Z[1]) * socket_head_screw("M4", 8, thread="pilot")
    # every screw the leg's holes take (lengths to 2.5-4 mm of thread in each motor's 3 / 5 mm deep holes)
    M3 = lambda L_: socket_head_screw("M3", L_, thread="pilot")
    for i, (x, y) in enumerate(ak60_holes("housing")):
        parts[f"screw_hipmot_{side}_{i + 1}"] = H0 * Rot(0, 0, HIP_GLAND(s)) * Pos(x, y, WALL_Y[0]) * Rot(180, 0, 0) * M3(8)
        parts[f"screw_kneemot_{side}_{i + 1}"] = H * Rot(0, 0, knee_gland(s)) * Pos(x, y, PLATE_Z[1] - KNEE_CB) * M3(5)
        parts[f"screw_wheelmot_{side}_{i + 1}"] = K * Pos(L2, 0, 0) * Rot(0, 0, WHEEL_GLAND) * \
            Pos(x, y, SHANK_Z[0] + 3.0) * Rot(180, 0, 0) * M3(10)
    for i, (x, y) in enumerate(HIP_OUT):
        parts[f"screw_hub_{side}_{i + 1}"] = H * Pos(x, y, HUB_Z[1] - 3.0) * M3(6)
    for i, (x, y) in enumerate(HUB_BOLTS):
        parts[f"screw_thigh_{side}_{i + 1}"] = H * Pos(x, y, FL_Z[1]) * M3(8)
    for i, (x, y) in enumerate(ak60_holes("output")):
        parts[f"screw_flange_{side}_{i + 1}"] = KM * Pos(x, y, 1.0) * M3(5)
        parts[f"screw_whub_{side}_{i + 1}"] = Wr * Pos(x, y, 2.0) * M3(6)
    for i, (x, y) in enumerate(COVER_BOSSES):
        parts[f"screw_cover_{side}_{i + 1}"] = H * Pos(x, y, COVER_Z[1] - 1.0) * M3(10)
    parts[f"screw_axle_{side}"] = K * Pos(0, 0, SHANK_Z[1]) * M3(8)
    parts[f"kneecap_{side}"] = K * KNEECAP
    for i, (x, y) in enumerate(KNEECAP_SCREWS):
        parts[f"screw_kneecap_{side}_{i + 1}"] = K * Pos(x, y, SHANK_Z[1] + 13.5) * M3(20)

# ---- pelvis: a PA-CF tray, its side walls the hip motors' bulkheads, a cowl round each hip motor -------------------
def plan(x, y, r, z0, z1):
    return Pos(0, 0, z0) * extrude(RectangleRounded(2 * x, 2 * y, r), z1 - z0)


Y_IN = Y0 + WALL_Y[0]                                  # side walls 5.5 thick (90 .. 95.5)
tray = plan(PX, PY, P_R, *PZ)
tray = safe_fillet(tray, tray.edges().group_by(Axis.Z)[0], 15.0)
tray -= plan(PX - WALL, Y_IN, P_R - WALL, PZ[0] + WALL, PZ[1] + 1.0)
for side, s in SIDES.items():
    H0 = frames(s)[0]
    tray += H0 * ring(44.0, 41.5, WALL_Y[1] - 0.01, Z_HB - 1.5)                 # cowl round the hip motor's can
    tray -= H0 * zcyl(AK60_6["driver_r"] + 1.0, -1.0, WALL_Y[1] + 0.1)          # bore for its driver
    for (x, y) in ak60_holes("housing"):
        tray -= H0 * Rot(0, 0, HIP_GLAND(s)) * zcyl(M3_CLR / 2, -1.0, WALL_Y[1] + 0.1, x, y)
    tray -= H0 * Rot(0, 0, HIP_GLAND(s)) * Pos(39.0, 0, 4.0) * Box(26.0, 9.0, 14.0)   # the hip lead's notch
parts["pelvis"] = tray

for (x, y) in [(x, y) for x in (-70.0, 0.0, 70.0) for y in (-(Y_IN - 4.0), Y_IN - 4.0)]:
    parts["pelvis"] = parts["pelvis"] + zcyl(4.5, PZ[1] - 24.0, PZ[1], x, y) - zcyl(M3_PILOT / 2, PZ[1] - 10.0, PZ[1] + 0.1, x, y)
LID_SCREWS = [(x, y) for x in (-70.0, 0.0, 70.0) for y in (-(Y_IN - 4.0), Y_IN - 4.0)]   # (bosses 0.5 into the wall)

# ---- the power / CAN board (ripple_pcb.py) on four posts on the pelvis floor; the ESP32 DevKit on its sockets -------
BOARD_DY = -23.0                           # board y -56 .. 102 -> robot -79 .. 79
PCB_Z = PZ[0] + WALL + 12.0
PCB_TOP = PCB_Z + 1.6
CU_T = 2 * 0.0347
MAIN, PCB_ROUTE_PROBLEMS = memo("board", RP.build)
PCBS = {"main": MAIN}
PCB_LOC = {MAIN.name: Pos(0, BOARD_DY, PCB_Z)}   # (renders draw the board's components where it is placed)
B = Pos(0, BOARD_DY, 0)                    # board coordinates -> robot
for n, shp in memo("board_parts", lambda: MAIN.parts(PCB_Z)).items():
    parts[n] = B * shp
for (x, y) in RP.POSTS:
    parts["pelvis"] = parts["pelvis"] + zcyl(4.0, PZ[0] + WALL - 0.5, PCB_Z, x, y + BOARD_DY) - \
        zcyl(1.05, PCB_Z - 8.0, PCB_Z + 0.1, x, y + BOARD_DY)
for i, (x, y) in enumerate(RP.POSTS):
    parts[f"screw_pcb_{i + 1}"] = Pos(x, y + BOARD_DY, PCB_TOP) * socket_head_screw("M2.5", 6, thread="pilot")
parts["esp32"] = B * Pos(-60.0, 40.0, PCB_TOP + CU_T + 8.5) * board("esp32_devkit")
SW_Y = RP.PCB_Y[1] - 2.5
LEVER = B * Pos(RP.SW_X + 0.58, SW_Y + 2.37, PCB_TOP + CU_T + 0.8) * Box(1.3, 1.55, 0.8)
_sy0, _sy1 = SW_Y + BOARD_DY + 1.65, PY + 0.6
parts["switch_slider"] = Pos(RP.SW_X + 0.58, (_sy0 + _sy1) / 2, PCB_TOP + CU_T + 1.0) * Box(3.5, _sy1 - _sy0, 2.0) - LEVER
parts["pelvis"] = parts["pelvis"] - Pos(RP.SW_X + 0.58, PY - 2.75, PCB_TOP + 1.0) * Box(7.5, 7.5, 2.8)

# ---- lid: the Pi's 5 V BEC (taped), holes for the leads -------------------------------------------------------------
lid = plan(PX, PY, P_R, PZ[1], Z_LID)
for (x, y) in LID_SCREWS:
    lid -= zcyl(M3_CLR / 2, PZ[1] - 0.1, Z_LID + 0.1, x, y)
BEC_AT = (-72.0, 14.0)                     # BEC x -72 .. -27, y 14 .. 38, input at its -x end
LID_HOLES = {"bec": (-86.0, 8.0, 3.5), "uart": (-40.0, -8.0, 3.0), "estop": (-60.0, -45.0, 2.5)}
for (x, y, r) in LID_HOLES.values():
    lid -= zcyl(r, PZ[1] - 0.1, Z_LID + 0.1, x, y)
parts["lid"] = lid
for i, (x, y) in enumerate(LID_SCREWS):
    parts[f"screw_lid_{i + 1}"] = Pos(x, y, Z_LID) * socket_head_screw("M3", 10, thread="pilot")
parts["bec_pi"] = Pos(BEC_AT[0], BEC_AT[1], Z_LID) * board("ubec_5v5a")
# the regen brake's 10 R 50 W resistor (aluminium housed, on the lid's top inside the torso; ripple_pcb J30)
BRAKE_AT, BRAKE = (-15.0, 64.0), (50.0, 28.0, 15.0)      # centre; length, width, height (a typical 50 W case)
_br = Pos(*BRAKE_AT, Z_LID) * (Box(BRAKE[0] - 12.0, BRAKE[1], BRAKE[2], align=C) + Box(BRAKE[0], 20.0, 2.5, align=C))
for sx in (-1, 1):
    _br -= Pos(BRAKE_AT[0] + sx * (BRAKE[0] / 2 - 3.0), BRAKE_AT[1], Z_LID - 0.1) * Cylinder(M3_CLR / 2, 3.0, align=C)
    lid -= Pos(BRAKE_AT[0] + sx * (BRAKE[0] / 2 - 3.0), BRAKE_AT[1], PZ[1] - 0.1) * Cylinder(M3_PILOT / 2, LID_T + 0.2, align=C)
    parts[f"screw_brake_{sx + 2}"] = Pos(BRAKE_AT[0] + sx * (BRAKE[0] / 2 - 3.0), BRAKE_AT[1], Z_LID + 2.5) * \
        socket_head_screw("M3", 6, thread="pilot")
lid -= zcyl(2.5, PZ[1] - 0.1, Z_LID + 0.1, -50.0, 64.0)                    # its lead down to J30
parts["lid"] = lid
parts["brake_res"] = _br

# ---- battery: a Kobalt 24V MAX drill pack (6S, its own BMS) slides down into a bought slide-on adapter on a printed
# dock bolted to the pelvis's back wall; the dock's shelf under the pack carries a TPU foot Ripple parks on ----------
DOCK_T, DOCK_W = 8.0, 94.0                 # back plate thickness, width
ADAPT = (100.0, 82.0, 30.0, 8.0)           # adapter: length (slide), width, depth, base thickness (ASSUMED generic)
Z_A0 = 250.0                               # the adapter's lower end (its contacts); the pack rests on them
X_DOCK = -PX - DOCK_T                      # the dock's face (the adapter's back)
SHELF = (6.0, X_DOCK - 99.0)               # shelf thickness, its rear end x (under the pack)
FOOT = (12.0, 62.0)                        # TPU foot: height, length (from the shelf's rear end forward)
DOCK_SCREWS = [(y, z) for y in (-30.0, 30.0) for z in (390.0, 430.0)]   # M4 from inside the pelvis (above the board)
_dz = (Z_A0 - SHELF[0] - 6.0, PZ[1] - 5.0)
dock = Pos(X_DOCK, -DOCK_W / 2, _dz[0]) * Box(DOCK_T, DOCK_W, _dz[1] - _dz[0], align=(Align.MIN, Align.MIN, Align.MIN))
dock += Pos(SHELF[1], -DOCK_W / 2, Z_A0 - SHELF[0]) * Box(X_DOCK + DOCK_T - SHELF[1], DOCK_W, SHELF[0],
                                                       align=(Align.MIN, Align.MIN, Align.MIN))
for sy in (-1, 1):                         # side gussets: back plate to shelf
    dock += Pos(0, sy * (DOCK_W / 2 - 2.5), 0) * extrude(Plane.XZ * Polygon((X_DOCK + 0.5, Z_A0 - 0.5), (X_DOCK - 40.0, Z_A0 - 0.5),
                                                                           (X_DOCK + 0.5, Z_A0 + 40.0), align=None), 2.5, both=True)
for (y, z) in DOCK_SCREWS:
    dock -= Pos(-PX + 0.1, y, z) * Rot(0, -90, 0) * Cylinder(M4_PILOT / 2 + 0.05, 7.0, align=C)
dock -= Pos(-PX + 0.1, 0, Z_A0 + 4.0) * Rot(0, -90, 0) * Cylinder(5.0, DOCK_T + 0.2, align=C)   # the battery lead out
dock = safe_fillet(dock, dock.edges().filter_by(Axis.Y).group_by(Axis.X)[0], 2.0)
ADAPT_LOC = Location(Plane(origin=(X_DOCK, ADAPT[1] / 2, Z_A0 + ADAPT[0]), x_dir=(0, 0, -1), z_dir=(-1, 0, 0)))
ADAPT_HOLES = [(25.0, ADAPT[1] / 2), (75.0, ADAPT[1] / 2)]
for (hx, hy) in ADAPT_HOLES:
    dock -= ADAPT_LOC * Pos(hx, hy, 0.1) * Cylinder(M3_PILOT / 2, 7.0, align=(Align.CENTER, Align.CENTER, Align.MAX))
parts["dock"] = dock


def adapter_part():
    """the slide-on adapter in its own frame (x along the slide from its top, y across, z out of its base): a base,
    two rails, a contact block at the lower end (x 92 .. 100), counterbored holes for 2 x M3"""
    L, W, D, T = ADAPT
    a = Box(L, W, T, align=(Align.MIN, Align.MIN, Align.MIN))
    a += Pos(0, 0, T) * Box(L, 13.5, D - T, align=(Align.MIN, Align.MIN, Align.MIN))
    a += Pos(0, W - 13.5, T) * Box(L, 13.5, D - T, align=(Align.MIN, Align.MIN, Align.MIN))
    a += Pos(L - 8.0, 13.5, T) * Box(8.0, W - 27.0, 6.0, align=(Align.MIN, Align.MIN, Align.MIN))
    for (hx, hy) in ADAPT_HOLES:
        a -= Pos(hx, hy, -0.1) * Cylinder(M3_CLR / 2, T + 0.2, align=C) + Pos(hx, hy, 4.0) * Cylinder(3.1, T, align=C)
    a -= Pos(L - 4.0, W / 2, -0.1) * Cylinder(4.5, T + 0.2, align=C)      # its lead out of the back, at the lower end
    return a


parts["batt_adapter"] = ADAPT_LOC * adapter_part()
for i, (hx, hy) in enumerate(ADAPT_HOLES):
    parts[f"screw_adapter_{i + 1}"] = ADAPT_LOC * Pos(hx, hy, 4.0) * socket_head_screw("M3", 10, thread="pilot")
for i, (y, z) in enumerate(DOCK_SCREWS):   # from inside the pelvis, through the back wall into the dock
    parts["pelvis"] = parts["pelvis"] - Pos(-PX - 0.1, y, z) * Rot(0, 90, 0) * Cylinder(M4_CLR / 2, WALL + 0.2, align=C)
    parts[f"screw_dock_{i + 1}"] = Pos(-PX + WALL, y, z) * Rot(0, 90, 0) * socket_head_screw("M4", 10, thread="pilot")
# the pack: stem up against the adapter's base, its front end (contacts) down on the adapter's contact block
_stem = X_DOCK - ADAPT[3] - 0.5            # the stem's top face x
PACK_LOC = Location(Plane(origin=(_stem - 85.0, -40.0, Z_A0 + 8.0 + 125.0), x_dir=(0, 0, -1), z_dir=(1, 0, 0)))
parts["battery"] = PACK_LOC * board("kobalt_24v_4ah")
parts["foot"] = Pos(SHELF[1], -DOCK_W / 2 + 6.0, Z_A0 - SHELF[0] - FOOT[0]) * \
    Box(FOOT[1], DOCK_W - 12.0, FOOT[0], align=(Align.MIN, Align.MIN, Align.MIN))
parts["foot"] = safe_fillet(parts["foot"], parts["foot"].edges().group_by(Axis.Z)[0], 3.0)
# the floor hole the battery lead comes up through, beside the board's back edge
BATT_FLOOR = (-96.0, -30.0)
parts["pelvis"] = parts["pelvis"] - zcyl(5.0, PZ[0] - 0.1, PZ[0] + WALL + 0.1, *BATT_FLOOR)

# ---- torso: one lofted shell (rounded-rectangle sections), hollowed by the same lofts inset, split front / back ----
def torso_solid(inset=0.0, top_cut=0.0):
    secs = []
    for k, (z, lx, wy, r) in enumerate(TORSO):
        zz = z - 0.1 if (inset and k == 0) else (z - top_cut if k == len(TORSO) - 1 else z)
        secs.append(Plane.XY.offset(zz) * RectangleRounded(lx - 2 * inset, wy - 2 * inset, r - inset))
    return safe_loft(secs)


shell = memo("torso", lambda: torso_solid() - torso_solid(SHELL_T, SHELL_T))
shell -= zcyl(NECK_R[1] + 0.5, TORSO[-1][0] - SHELL_T - 1.0, TORSO[-1][0] + 1.0, NECK_X, 0.0)   # cables to the head
FRONT = Pos(150.0, 0, TORSO[0][0] - 10.0) * Box(300.0, 400.0, 1200.0, align=C)   # (the whole height: x > 0)
# held at the bottom by four tabs rising from the lid inside its side walls (an M3 thread-forming screw through the
# wall into each), at the top by the neck's three M4 screws: the halves need no seam joint
TAB_X, TAB_Z, TAB_H = 50.0, Z_LID + 10.0, 20.0
SPOT = 0.8                                 # a flat seat for each screw head on the flaring wall
T_OUTER, T_INNER = memo("torso_solids", lambda: (torso_solid(), torso_solid(SHELL_T, SHELL_T)))
NECK_SCREWS = [(NECK_X + 29.0 * math.cos(math.radians(a_)), 29.0 * math.sin(math.radians(a_))) for a_ in (90, 210, 330)]
for (x, y) in NECK_SCREWS:
    shell -= zcyl(4.5 / 2, TORSO[-1][0] - SHELL_T - 0.1, TORSO[-1][0] + 0.1, x, y)
TABS = {}
for sx in (1, -1):
    for sy in (1, -1):
        y_out = (Pos(sx * TAB_X, sy * 150.0, TAB_Z) * Box(0.2, 300.0, 0.2) & T_OUTER).bounding_box()
        y_out = y_out.max.Y if sy > 0 else -y_out.min.Y
        tab = (Pos(sx * TAB_X, sy * (PY - 12.0), Z_LID) * Box(20.0, 16.0, TAB_H, align=C)) & T_INNER
        tab = safe_fillet(tab, tab.edges().group_by(Axis.Z)[-1], 2.0)
        tab -= Pos(sx * TAB_X, sy * (y_out - SHELL_T - 7.0), TAB_Z) * Rot(90, 0, 0) * Cylinder(M3_PILOT / 2, 14.0)
        shell -= Pos(sx * TAB_X, sy * y_out, TAB_Z) * Rot(90, 0, 0) * Cylinder(M3_CLR / 2, 10.0)
        shell -= Pos(sx * TAB_X, sy * (y_out - SPOT), TAB_Z) * Rot(-90 * sy, 0, 0) * Cylinder(3.2, 3.0, align=C)  # spot face
        TABS[(sx, sy)] = (tab, y_out)
parts["torso_front"] = shell & FRONT
parts["torso_back"] = shell - FRONT
for i, ((sx, sy), (tab, y_out)) in enumerate(TABS.items()):
    parts["lid"] = parts["lid"] + tab
    parts[f"screw_torso_{i + 1}"] = \
        Pos(sx * TAB_X, sy * (y_out - SPOT), TAB_Z) * Rot(-90 * sy, 0, 0) * socket_head_screw("M3", 8, thread="pilot")
for i, (x, y) in enumerate(NECK_SCREWS):           # from inside the torso, up into the neck
    parts[f"screw_neck_{i + 1}"] = Pos(x, y, TORSO[-1][0] - SHELL_T) * Rot(180, 0, 0) * socket_head_screw("M4", 14, thread="pilot")

# ---- neck: a black PA-CF tube on the torso's flat top, its upper end cut to the head's tilted underside -----------
HD = Pos(*HEAD_AT) * Rot(0, -HEAD_TILT, 0)
HB_Z = -HEAD[2] / 2                        # head underside, head frame
neck = zcyl(NECK_R[0], TORSO[-1][0], TORSO[-1][0] + 80.0, NECK_X, 0.0) - zcyl(NECK_R[1], TORSO[-1][0] - 1.0,
                                                                            TORSO[-1][0] + 81.0, NECK_X, 0.0)
neck -= HD * Pos(0, 0, HB_Z) * Box(400.0, 400.0, 200.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
HEAD_SCREWS = [(29.0 * math.cos(math.radians(a_)), 29.0 * math.sin(math.radians(a_))) for a_ in (30, 150, 270)]
for (x, y) in NECK_SCREWS:                         # tapped M4 for the torso's screws
    neck -= zcyl(3.3 / 2, TORSO[-1][0] - 0.1, TORSO[-1][0] + 12.0, x, y)
for (x, y) in HEAD_SCREWS:                         # ... and for the head's, along the head's axis
    neck -= HD * Pos(x, y, HB_Z) * zcyl(3.3 / 2, -12.0, 0.1)
parts["neck"] = edge_break(neck, 1.0)

# ---- head (head frame: x out of the face, y left, z up; centre at the origin) ---------------------------------------
def head_box(dx, dy, dz, r, e):
    b = Box(dx, dy, dz)
    b = safe_fillet(b, b.edges().filter_by(Axis.X), r)
    return safe_fillet(b, b.edges().filter_by(Axis.X, reverse=True), e)


def yz_rect(w, h, r, x0, x1):
    """a rounded rectangle in the head's y-z plane, extruded over x0 .. x1"""
    return Pos(x0, 0, 0) * Rot(0, 90, 0) * extrude(RectangleRounded(h, w, r), x1 - x0)


HX = HEAD[0] / 2
h_out, h_in = memo("head", lambda: (head_box(*HEAD, HEAD_R, HEAD_EDGE), head_box(HEAD[0] - 2 * SHELL_T, HEAD[1] - 2 * SHELL_T, HEAD[2] - 2 * SHELL_T, HEAD_R - SHELL_T, HEAD_EDGE - SHELL_T)))
hshell = h_out - h_in - yz_rect(OPEN[0], OPEN[1], OPEN[2], HX - SHELL_T - 1.0, HX + 1.0)
for k in range(6):                         # rear vents: the Pi's cooler draws air through the head
    hshell -= Pos(-HX, 0, -30.0 + 12.0 * k) * Box(12.0, 90.0, 5.0)
hshell -= zcyl(NECK_R[1] + 0.5, HB_Z - 1.0, HB_Z + SHELL_T + 1.0)          # the neck's cables come in
# the head is a front frame and a rear cover: the bezel (its flange wider than the face opening) and the display go
# in from behind, then the cover closes it on four M3 screws through bosses on the side walls
X_SPLIT = 20.0
HB_IN = HEAD[1] / 2 - SHELL_T                      # inner side wall |y|
JOINT_PTS = [(sy, sz * 40.0) for sy in (1, -1) for sz in (1, -1)]       # (side, z) of the four joint tabs
JTAB_X, JTAB = X_SPLIT - 6.0, (12.0, 7.0, 14.0)    # tab centre x, its (x behind the split, depth in from the wall, height)
for (sy, z) in JOINT_PTS:                          # clearance through the rear cover's side wall
    hshell -= Pos(JTAB_X, sy * (HB_IN + SHELL_T + 0.2), z) * Rot(90 * sy, 0, 0) * Cylinder(M3_CLR / 2, SHELL_T + 0.4, align=C)
for (x, y) in HEAD_SCREWS:                         # down through the floor into the neck
    hshell -= zcyl(4.5 / 2, HB_Z - 0.1, HB_Z + SHELL_T + 0.1, x, y)
LUG_PTS = [(sy * 123.0, sz * 18.0) for sy in (1, -1) for sz in (1, -1)]   # the bezel's side lugs, clamped to bosses
for (y, z) in LUG_PTS:
    hshell += Pos(HX - SHELL_T - BEZEL_T, y, z) * Rot(0, 90, 0) * Cylinder(3.0, BEZEL_T + 0.01, align=C)
    hshell -= Pos(HX - SHELL_T - BEZEL_T - 0.1, y, z) * Rot(0, 90, 0) * Cylinder(M3_PILOT / 2, BEZEL_T + 2.0, align=C)
HFRONT = Pos(X_SPLIT, 0, 0) * Box(200.0, 400.0, 400.0, align=(Align.MIN, Align.CENTER, Align.CENTER))
_tabs = []
for (sy, z) in JOINT_PTS:                          # the front frame's tabs reach back inside the rear cover's walls
    tab = Pos(X_SPLIT - JTAB[0] / 2, sy * (HB_IN - 0.15 - JTAB[1] / 2), z) * Box(JTAB[0] + 0.02, JTAB[1], JTAB[2])
    tab += Pos(X_SPLIT + 3.0, sy * (HB_IN - JTAB[1] / 2 + 0.5), z) * Box(6.0, JTAB[1] + 1.0, JTAB[2])   # into the wall
    tab -= Pos(JTAB_X, sy * HB_IN, z) * Rot(90 * sy, 0, 0) * Cylinder(M3_PILOT / 2, JTAB[1] + 0.2, align=C)
    _tabs.append(tab)
parts["head_front"] = HD * ((hshell & HFRONT) + _tabs)
parts["head_rear"] = HD * (hshell - HFRONT)
for i, (sy, z) in enumerate(JOINT_PTS):            # from outside the side walls, in through the cover into the tabs
    parts[f"screw_head_{i + 1}"] = HD * Pos(JTAB_X, sy * (HB_IN + SHELL_T), z) * Rot(-90 * sy, 0, 0) * \
        socket_head_screw("M3", 8, thread="pilot")
for i, (x, y) in enumerate(HEAD_SCREWS):
    parts[f"screw_headneck_{i + 1}"] = HD * Pos(x, y, HB_Z + SHELL_T) * socket_head_screw("M4", 14, thread="pilot")

# bezel: the face plate in the opening (flush), a flange behind the shell's front wall, the display in a pocket
X_FACE = HX
X_PLATE = (X_FACE - BEZEL_T, X_FACE)
X_FLANGE = (X_PLATE[0] - FLANGE_T, X_PLATE[0])
X_DISP = (X_PLATE[0] - DISP[2], X_PLATE[0])
bez = yz_rect(OPEN[0] - 0.6, OPEN[1] - 0.6, OPEN[2] - 0.3, *X_PLATE)
bez += yz_rect(OPEN[0] + 2 * FLANGE_W, OPEN[1] + 2 * FLANGE_W, OPEN[2] + FLANGE_W, *X_FLANGE)
for (y, z) in LUG_PTS:                             # side lugs on the flange round the front wall's bosses
    lug = Pos(X_FLANGE[0], y, z) * Rot(0, 90, 0) * Cylinder(5.0, FLANGE_T, align=C)
    lug += Pos(X_FLANGE[0], (abs(y) - 3.0) * (1 if y > 0 else -1), z) * Box(FLANGE_T, 6.0, 10.0, align=(Align.MIN, Align.CENTER, Align.CENTER))
    bez += lug
    bez -= Pos(X_FLANGE[0] - 0.1, y, z) * Rot(0, 90, 0) * Cylinder(3.2, FLANGE_T + 0.2, align=C)
bez -= yz_rect(158.0, 90.0, 4.0, X_FLANGE[0] - 0.1, X_FACE + 0.1)                 # window on the active area
bez -= Pos(X_DISP[0] - 0.1, 0, 0) * Rot(0, 90, 0) * Box(DISP[1], DISP[0], DISP[2] + 0.1, align=C)   # display pocket
CAM_Z0 = 90.5                              # the lens 14.4 below this (head z); the board's FPC edge 4.94 below it, the
CAM_X0 = X_FACE - 1.5 - 5.2                # far edge 28.8 (just above the display); the board's back face
CAM = Location(Plane(origin=(CAM_X0, -12.5, CAM_Z0 - 28.8), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))   # (FPC edge up)
bez -= Pos(CAM_X0 - 0.5, 0, CAM_Z0 - 16.9) * Box(X_PLATE[0] - CAM_X0 + 0.5, 27.0, 26.0, align=(Align.MIN, Align.CENTER, Align.CENTER))
bez -= Pos(CAM_X0 - 0.5, 0, CAM_Z0 + 1.0) * Box(X_PLATE[0] - CAM_X0 + 0.5, 19.0, 14.0, align=(Align.MIN, Align.CENTER, Align.CENTER))   # ribbon
bez -= Pos(X_PLATE[0] - 0.1, 0, CAM_Z0 - 14.4) * Rot(0, 90, 0) * Cylinder(6.5, BEZEL_T + 0.2, align=C)   # the eye
for (hx, hy) in [(2.0, 2.0), (23.0, 2.0), (2.0, 14.5), (23.0, 14.5)]:
    c = CAM * Pos(hx, hy, 1.0) * (Cylinder(2.0, X_PLATE[0] - CAM_X0 - 1.0, align=C) -
                                  Pos(0, 0, -0.1) * Cylinder(0.85, X_PLATE[0] - CAM_X0, align=C))
    bez += c
DISP_LOC = Location(Plane(origin=(X_DISP[0], -DISP[0] / 2, -DISP[1] / 2), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))
FRAME_X = (X_DISP[0] - 3.0, X_DISP[0])
FRAME_POSTS = [(sy * (DISP[0] / 2 + 5.0), sz * (DISP[1] / 2 + 5.0)) for sy in (-1, 1) for sz in (-1, 1)]
for (y, z) in FRAME_POSTS:                 # bosses on the flange's back for the display frame's screws
    bez += Pos(X_DISP[0], y, z) * Rot(0, 90, 0) * (Cylinder(4.0, X_FLANGE[0] - X_DISP[0] + 0.01, align=C) -
                                                   Pos(0, 0, -0.1) * Cylinder(M3_PILOT / 2, 6.0, align=C))
parts["bezel"] = HD * edge_break(bez, 1.0)
for i, (y, z) in enumerate(LUG_PTS):              # a washer clamps each lug to its boss
    parts[f"washer_bezel_{i + 1}"] = HD * Pos(X_FLANGE[0], y, z) * Rot(0, -90, 0) * washer("M3")
    parts[f"screw_bezel_{i + 1}"] = HD * Pos(X_FLANGE[0] - 0.5, y, z) * Rot(0, -90, 0) * socket_head_screw("M3", 5, thread="pilot")
frame = yz_rect(DISP[0] + 2 * 9.0, DISP[1] + 2 * 9.0, 8.0, *FRAME_X) - yz_rect(DISP[0] - 14.0, DISP[1] - 14.0, 4.0,
                                                                                 FRAME_X[0] - 0.1, FRAME_X[1] + 0.1)
for (y, z) in FRAME_POSTS:
    frame -= Pos(FRAME_X[0] - 0.1, y, z) * Rot(0, 90, 0) * Cylinder(M3_CLR / 2, 3.2, align=C)
parts["display_frame"] = HD * edge_break(frame, 0.8)
for i, (y, z) in enumerate(FRAME_POSTS):
    parts[f"screw_frame_{i + 1}"] = HD * Pos(FRAME_X[0], y, z) * Rot(0, -90, 0) * socket_head_screw("M3", 8, thread="pilot")
parts["display"] = HD * DISP_LOC * board("rpi_touch_display_2_7")
PI_LOC = Location(Plane(origin=(X_DISP[0] - 8.5, -DISP[0] / 2 + 70.95, -DISP[1] / 2 + 88.08), x_dir=(0, 1, 0), z_dir=(-1, 0, 0)))
parts["pi"] = HD * PI_LOC * board("rpi5", cooling="fan")
_ph = lambda x, y, z: tuple((PI_LOC * Pos(x, y, z)).position)        # a point on the Pi, head frame
_dq = lambda x, y, z: tuple((DISP_LOC * Pos(x, y, z)).position)      # a point on the display, head frame
for i, (hx, hy) in enumerate([(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]):
    parts[f"screw_pi_{i + 1}"] = HD * PI_LOC * Pos(hx, hy, 1.3) * socket_head_screw("M2.5", 5, thread="pilot")
parts["camera"] = HD * CAM * board("picam_v2")
for i, (hx, hy) in enumerate([(2.0, 2.0), (23.0, 2.0), (2.0, 14.5), (23.0, 14.5)]):
    parts[f"screw_cam_{i + 1}"] = HD * CAM * Pos(hx, hy, 0.0) * Rot(180, 0, 0) * socket_head_screw("M2", 4, thread="pilot")

# ---- safety: a soft bumper round the face, an E-stop on the back -----------------------------------------------------
# TPU 95A, stretched over the head's front edge and tacked with CA: 4 mm proud of the glass, so a face-down fall
# lands on it
bumper = yz_rect(HEAD[1] + 6.0, HEAD[2] + 6.0, HEAD_R + 3.0, HX - 16.0, HX + 4.0) - \
    yz_rect(OPEN[0] + 8.0, OPEN[1] + 8.0, OPEN[2] + 4.0, HX - 20.0, HX + 5.0)
parts["bumper"] = HD * memo("bumper", lambda: bumper - h_out)
# a 22 mm emergency stop (red mushroom on a yellow plate) high on the back, where a hand finds it: its normally closed
# contact opens the board's hot-swap switch (ripple_pcb J29)
ESTOP_Z = 690.0
_xo = lambda z: (Pos(-150.0, 0, z) * Box(300.0, 0.2, 0.2) & T_OUTER).bounding_box().min.X
_x0, _x1 = _xo(ESTOP_Z - 10.0), _xo(ESTOP_Z + 10.0)
_nrm = Vector(-20.0, 0, _x1 - _x0).normalized()          # the wall's outward normal there
ESTOP_LOC = Location(Plane(origin=(_xo(ESTOP_Z), 0.0, ESTOP_Z), x_dir=(0, 1, 0), z_dir=(_nrm.X, _nrm.Y, _nrm.Z)))
ES_SEAT = (-8.0, 2.0)                      # a flat round seat on the curved wall (its local z), 64 across
_seat = ESTOP_LOC * Pos(0, 0, ES_SEAT[0]) * Cylinder(32.0, ES_SEAT[1] - ES_SEAT[0], align=C)
parts["torso_back"] = parts["torso_back"] + _seat
parts["torso_back"] = parts["torso_back"] - ESTOP_LOC * Pos(0, 0, ES_SEAT[0] - 1.0) * Cylinder(11.25, ES_SEAT[1] - ES_SEAT[0] + 2.0, align=C)
_cap = Pos(0, 0, ES_SEAT[1] + 11.5) * Cylinder(20.0, 12.0, align=C)
# the actuator (yellow legend plate, collar, red mushroom, its threaded barrel through the wall) from outside; the
# panel nut and the contact block from inside
parts["estop"] = ESTOP_LOC * (Pos(0, 0, ES_SEAT[1]) * Cylinder(30.0, 1.5, align=C) +
                              Pos(0, 0, ES_SEAT[1] + 1.5) * Cylinder(14.0, 10.0, align=C) +
                              safe_fillet(_cap, _cap.edges().group_by(Axis.Z)[-1], 5.0) +
                              Pos(0, 0, ES_SEAT[0] - 4.0) * Cylinder(11.0, ES_SEAT[1] - ES_SEAT[0] + 4.0, align=C))
parts["estop_base"] = ESTOP_LOC * (Pos(0, 0, ES_SEAT[0] - 4.0) * (Cylinder(15.0, 4.0, align=C) - Pos(0, 0, -0.1) * Cylinder(11.05, 4.2, align=C)) +
                                   Pos(0, 0, ES_SEAT[0] - 4.0) * Cylinder(13.0, 40.0, align=(Align.CENTER, Align.CENTER, Align.MAX)))

# ---- leads: each AK60-6's own lead (XT30 pair + CAN pair, one sleeve) to its XT30 / GH pair on the board ----------
XT30_H = RP.XT30_H
Z_RUN = {k: PCB_TOP + XT30_H + dz for k, dz in ((0, 9.0), (1, 18.0), (2, 27.0))}   # each lead at its own height
XT = {(side, k): (x, y + BOARD_DY) for (side, k), (x, y) in RP.XT.items()}


_H_MODEL = {s: frames(s, HIP0, KNEE0)[1] for s in SIDES.values()}   # the pelvis's slots sit for standing
GROMMET_R = 62.0                           # leads into the pelvis: a slot in each side wall, 62 out from the hip axis
GROMMET = {}
for side, s in SIDES.items():
    g = math.radians(knee_gland(s))
    gx, _, gz = at(_H_MODEL[s], (GROMMET_R * math.cos(g), GROMMET_R * math.sin(g), 0.0))
    GROMMET[side] = (gx, min(gz, PZ[1] - 14.0))
GROM_DX = 4.5                              # the knee and wheel leads side by side (x) in the slot


def lead_routes(side, s, hip=HIP, knee=KNEE):
    H0, H, K, W, _ = frames(s, hip, knee)
    HM = H0 * Pos(0, 0, Z_HB) * Rot(0, 0, HIP_GLAND(s))
    E, d, n = edge_frame(s)
    gx, gz = GROMMET[side]
    g = math.radians(knee_gland(s))
    out = []
    for k in range(3):
        xx, yy = XT[(side, k)]
        top = [(xx, yy, Z_RUN[k]), (xx, yy, PCB_TOP + XT30_H + 0.3)]
        if k == 0:                         # hip: out of its gland (down, inside the wall's notch), inward, to the board
            r = [at(HM, (37.5, 0, -33.0)), at(HM, (49.0, 0, -33.0)), (0.0, s * 76.0, Z_RUN[0])]
        else:
            x_ = gx + (-GROM_DX if k == 1 else GROM_DX)
            wall = [(x_, s * (PY + 9.0), gz), (x_, s * (Y_IN - 6.0), gz), (x_, s * 70.0, gz - 12.0)]
            if k == 1:                     # knee: out of the thigh cup (up and back), across the hip to the wall
                r = [at(H, (37.5 * math.cos(g), 37.5 * math.sin(g), 49.0)),
                     at(H, (66.0 * math.cos(g), 66.0 * math.sin(g), 49.0)),
                     at(H, (66.0 * math.cos(g), 66.0 * math.sin(g), 30.0))] + wall
            else:                          # wheel: groove in the shank, over the knee axis, along the cover's edge
                t1, t2 = E(L1 - 30.0) + n * CABLE_OFF, E(45.0) + n * CABLE_OFF
                r = [at(K, (L2 - 37.0, 0, Z_WB - 33.0)), at(K, (L2 - 42.0, 0, SHANK_Z[0] + 3.5)),
                     at(K, (EXIT_X[1] + 2.0, 0, SHANK_Z[0] + 3.5)),
                     at(K, (EXIT_X[0] + 1.0, 0, SHANK_Z[1] + LEAD_OD / 2 + 0.5)),
                     at(K, (14.0, 0, SHANK_Z[1] + LEAD_OD / 2 + 0.5)), at(H, (L1, 0, SHANK_Z[1] + 7.0)),
                     at(H, (L1 - 20.0, -s * 24.0, SHANK_Z[1] + 7.0)), at(H, (t1.X, t1.Y, CABLE_Z)), at(H, (t2.X, t2.Y, CABLE_Z)),
                     at(H, (74.0 * math.cos(g), 74.0 * math.sin(g), CABLE_Z)),
                     at(H, (76.0 * math.cos(g), 76.0 * math.sin(g), 30.0))] + wall   # (outside the knee lead)
        out.append(r + top)
    return out


ROUTES = {}
for side, s in SIDES.items():
    for k, r in enumerate(lead_routes(side, s, *LEG(s)[:2])):
        ROUTES[f"lead_{side}_{k}"] = r
        parts[f"lead_{side}_{k}"] = cable(r, LEAD_OD)
    gx, gz = GROMMET[side]                 # the slot both leg leads pass (a TPU grommet strip lines it)
    parts["pelvis"] = parts["pelvis"] - Pos(gx, s * (Y_IN + WALL_Y[1] - WALL_Y[0]) / 1.0, gz) * Box(2 * GROM_DX + LEAD_OD + 2.0, 30.0, LEAD_OD + 2.0)

# battery, BEC, UART and the head's leads
ROUTES["lead_batt"] = [(X_DOCK - 3.0, 0.0, Z_A0 + 4.0), (X_DOCK + DOCK_T + 5.0, 0.0, Z_A0 + 4.0),
                       (-PX + 8.0, -10.0, PZ[0] - 10.0),
                       (BATT_FLOOR[0], BATT_FLOOR[1], PZ[0] - 6.0), (BATT_FLOOR[0], BATT_FLOOR[1], PZ[0] + 12.0),
                       (-80.0, -55.0, PCB_TOP + 45.0),
                       (-48.0 - 3.6, -42.0 + BOARD_DY, PCB_TOP + 30.0), (-48.0 - 3.6, -42.0 + BOARD_DY, PCB_TOP + 18.0)]
_aux = (RP.AUX_XT[0], RP.AUX_XT[1] + BOARD_DY)
_bh = LID_HOLES["bec"]
ROUTES["lead_aux"] = [(_aux[0], _aux[1], PCB_TOP + XT30_H + 0.3), (_aux[0], _aux[1], PZ[1] - 12.0),
                      (_bh[0], _bh[1], PZ[1] - 4.0), (_bh[0], _bh[1], Z_LID + 3.0),
                      (BEC_AT[0] - 8.0, BEC_AT[1] + 12.0, Z_LID + 6.0), (BEC_AT[0], BEC_AT[1] + 12.0, Z_LID + 6.0)]
_uh = LID_HOLES["uart"]
_gh = (RP.UART_GH[0], RP.UART_GH[1] + BOARD_DY)
_neck = TORSO[-1][0]
PI_PIN = lambda x: HD * PI_LOC * Pos(x, 53.0, 9.9)
_pin = lambda x: tuple(PI_PIN(x).position)
_hd = lambda x, y, z: tuple((HD * Pos(x, y, z)).position)
ROUTES["lead_pi5v"] = [(BEC_AT[0] + 45.0, BEC_AT[1] + 12.0, Z_LID + 6.0), (BEC_AT[0] + 55.0, BEC_AT[1] + 12.0, Z_LID + 6.0),
                       (-20.0, 20.0, 600.0), (NECK_X + 6.0, 5.0, _neck - 20.0), (NECK_X + 6.0, 5.0, _neck + 10.0),
                       _hd(6.0, 5.0, HB_Z + 10.0), _hd(20.0, _ph(12.0, 53.0, 0)[1] + 2.66, -60.0),
                       _hd(30.0, *_ph(12.0, 53.0, 0)[1:]), _pin(12.0)]
ROUTES["lead_uart"] = [(_gh[0], _gh[1], PCB_TOP + 3.0), (_gh[0], _gh[1], PZ[1] - 14.0), (_uh[0], _uh[1], PZ[1] - 4.0),
                       (_uh[0], _uh[1], Z_LID + 6.0), (-20.0, -10.0, 600.0), (NECK_X - 6.0, -5.0, _neck - 20.0),
                       (NECK_X - 6.0, -5.0, _neck + 10.0), _hd(-6.0, -5.0, HB_Z + 10.0), _hd(20.0, _ph(20.0, 53.0, 0)[1] + 2.66, -60.0),
                       _hd(30.0, *_ph(20.0, 53.0, 0)[1:]), _pin(20.0)]
_dp = _dq(95.5, 86.0, -3.25)                                               # the display's power socket (under
_p9 = _ph(9.0, 53.0, 0)                                                     #  the Pi's edge): round the Pi
ROUTES["lead_disp"] = [_pin(9.0), _hd(32.0, *_p9[1:]), _hd(32.0, -30.0, _p9[2]), _hd(32.0, -30.0, 36.0),
                       _hd(_dp[0], -30.0, 36.0), _hd(_dp[0], _dp[1], 36.0), _hd(*_dp)]
_es = tuple((ESTOP_LOC * Pos(0, 0, ES_SEAT[0] - 46.0)).position)
_j29 = (-46.5, -17.0 + BOARD_DY)
ROUTES["lead_estop"] = [_es, (_es[0] + 8.0, -10.0, _es[2] - 40.0), (-70.0, -40.0, 520.0),
                        (LID_HOLES["estop"][0], LID_HOLES["estop"][1], Z_LID + 8.0),
                        (LID_HOLES["estop"][0], LID_HOLES["estop"][1], PZ[1] - 10.0),
                        (_j29[0] - 8.0, _j29[1], PCB_TOP + 14.0), (_j29[0], _j29[1], PCB_TOP + 5.0)]
_j30 = (-66.0, 80.0 + BOARD_DY + 2.5)
ROUTES["lead_brake"] = [(BRAKE_AT[0] - BRAKE[0] / 2 + 6.0, BRAKE_AT[1], Z_LID + 8.0), (-50.0, 64.0, Z_LID + 6.0),
                        (-50.0, 64.0, PZ[1] - 8.0), (_j30[0], _j30[1], PCB_TOP + XT30_H + 12.0),
                        (_j30[0], _j30[1], PCB_TOP + XT30_H + 0.3)]
DECK_OD = {"lead_aux": 3.0, "lead_pi5v": 2.6, "lead_uart": 1.4, "lead_disp": 1.6, "lead_estop": 3.0, "lead_brake": 3.0}
parts["lead_batt"] = cable(ROUTES["lead_batt"], 8.0)
for _n, _d in DECK_OD.items():
    parts[_n] = cable(ROUTES[_n], _d)
# ribbons: camera (22-pin mini FPC on the Pi end) to MIPI0, the display's DSI to MIPI1
_mipi = lambda x: _hd(*tuple((PI_LOC * Pos(x, 8.5, 5.3)).position))
_m0, _m1 = _mipi(49.05), _mipi(55.25)
_c0 = tuple((CAM * Pos(12.5, 23.36, -1.25)).position)
_mh0, _mh1 = _ph(49.05, 8.5, 5.3), _ph(55.25, 8.5, 5.3)
ROUTES["ribbon_cam"] = [_hd(*_c0), _hd(_c0[0], _c0[1], CAM_Z0 + 4.5), _hd(32.0, 0.0, CAM_Z0 + 4.5),
                        _hd(32.0, _mh0[1] - 16.4, 30.0), _hd(32.0, _mh0[1] - 16.4, _mh0[2]), _hd(32.0, *_mh0[1:]), _m0]
_d0 = _dq(108.7, 60.5, -2.0)                       # the DSI connector's mouth: the ribbon out between the rails (-x),
ROUTES["ribbon_dsi"] = [_hd(*_d0), _hd(_d0[0], -36.0, _d0[2]), _hd(26.5, -36.0, _d0[2]),   # past the Pi's edge, behind it,
                        _hd(26.5, 10.0, _d0[2]), _hd(26.5, 10.0, _mh1[2]), _hd(26.5, *_mh1[1:]), _m1]   # (runs >= 15 long
# round the sideways bend: a 90 deg turn in the ribbon's own plane needs 0.6 x its width and room either side)
_hdv = lambda v: tuple((HD * Pos(*v)).position - (HD * Pos(0, 0, 0)).position)   # a head-frame direction in world
parts["ribbon_cam"] = ribbon(ROUTES["ribbon_cam"], width=11.0, flat_dir=_hdv((1, 0, 0)))
parts["ribbon_dsi"] = ribbon(ROUTES["ribbon_dsi"], width=11.0, flat_dir=_hdv((1, 0, 0)))

# the fasteners of one joint as one part each (the harness's assembly checks take up to 200 parts; bom.py counts the
# screws in each by its solids)
_groups = {}
for _n in list(parts):
    _m = re.match(r"^((?:screw|washer)_[a-z]+(?:_[lr])?)_\d+$", _n)
    if _m:
        _groups.setdefault(_m.group(1), []).append(parts.pop(_n))
for _g, _shapes in _groups.items():
    parts[_g] = Compound(children=_shapes)

# ---- function: joints, motion, actuators, drives, wheels ------------------------------------------------------------
_pt = lambda loc: [round(v, 3) for v in (loc.position.X, loc.position.Y, loc.position.Z)]
_SCR = lambda kind, l, n: [f"screw_{kind}_{l}"]          # (one part per joint: see the merge above)
_WHEEL_SET = lambda l: [f"rotor_wheel_{l}", f"wheel_hub_{l}", f"wheel_{l}", f"tire_{l}", *_SCR("rim", l, 6), *_SCR("whub", l, 6)]
_KNEE_SET = lambda l: [f"pulley32_{l}", f"axle_{l}", f"shank_{l}", f"motor_wheel_{l}", *_SCR("wheelmot", l, 6),
                       f"screw_axle_{l}", f"kneecap_{l}", f"screw_kneecap_{l}", *_WHEEL_SET(l)]
_THIGH_SET = lambda l: [f"rotor_hip_{l}", f"hub_{l}", f"motor_knee_{l}", f"rotor_knee_{l}", f"flange_{l}", f"pulley16_{l}", f"belt_{l}", f"cover_{l}",
                        f"brg_a_{l}", f"brg_b_{l}", f"idler_{l}", f"screw_idler_{l}", f"nut_idler_{l}", f"washer_idler_{l}",
                        *_SCR("hub", l, 6), *_SCR("thigh", l, 6), *_SCR("kneemot", l, 6), *_SCR("flange", l, 6),
                        *_SCR("cover", l, 4), *_KNEE_SET(l)]
JOINTS = []                                # (+ about +y on both sides: the frames turn each leg down / back by +)
for _l, _s in SIDES.items():
    _H0, _H, _K, _W, _ = frames(_s)
    JOINTS += [{"name": f"hip_{_l}", "part": f"thigh_{_l}", "axis": [[0.0, _s * Y0, ZH], [0, 1, 0]],
                "range": [15.0 - HIP, 95.0 - HIP], "carry": _THIGH_SET(_l)},
               {"name": f"knee_{_l}", "part": f"shank_{_l}", "axis": [_pt(_H * Pos(L1, 0, 0)), [0, 1, 0]],
                "range": [25.0 - KNEE, 155.0 - KNEE], "carry": [f"pulley32_{_l}", f"axle_{_l}", f"motor_wheel_{_l}", f"kneecap_{_l}",
                                                                f"screw_kneecap_{_l}",
                                                                *_SCR("wheelmot", _l, 6), f"screw_axle_{_l}",
                                                                *_WHEEL_SET(_l)]},
               {"name": f"wheel_{_l}", "part": f"wheel_{_l}", "axis": [_pt(_W), [0, 1, 0]], "range": [0.0, 72.0], "continuous": True,
                "carry": [f"rotor_wheel_{_l}", f"wheel_hub_{_l}", f"tire_{_l}", *_SCR("rim", _l, 6), *_SCR("whub", _l, 6)]}]
MOTION = [{"param": "HIP", "range": [15.0, 95.0], "steps": 3, "unit": "deg"},       # (15 / 155: parked, crouched to
          {"param": "KNEE", "range": [25.0, 155.0], "steps": 3, "unit": "deg"},      #  lean back on the dock's foot)
          {"param": "WHEEL", "range": [0.0, 60.0], "steps": 2, "unit": "deg"}]
OUTPUTS = {"hip_deg": HIP, "knee_deg": KNEE, "knee_motor_deg": 2.0 * KNEE, "wheel_deg": WHEEL,
           "hip_height_mm": round(ZH - (STAND_D - math.sqrt(L1 ** 2 + L2 ** 2 + 2 * L1 * L2 * math.cos(math.radians(KNEE)))), 1),
           "screen_centre_z_mm": round((HD * Pos(X_FACE, 0, 0)).position.Z, 1)}
# parked: crouch to KNEE_PARK (the wheel axle under the hips), then lean back about the axle until the dock's TPU foot
# meets the floor; Ripple then rests on its two tyres and the foot (the body's mass between them: balance/park_sim.py)
KNEE_PARK = 150.0
_d_park = math.sqrt(L1 ** 2 + L2 ** 2 + 2 * L1 * L2 * math.cos(math.radians(KNEE_PARK)))
_drop = STAND_D - _d_park


def _z_after(x, z, f):
    """height above the floor of a point (standing coordinates) once crouched and leaned back f deg about the axle"""
    px, pz = x, z - _drop - R_WHEEL
    a = math.radians(f)
    return px * math.sin(a) + pz * math.cos(a) + R_WHEEL     # (leaning back swings the rear, x < 0, down)


def _lean_to_floor(x, z):
    lo, hi = 0.0, 80.0                     # back lean, deg (bisection: the rear point drops monotonically)
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if _z_after(x, z, mid) > 0 else (lo, mid)
    return lo


_foot = (SHELF[1], Z_A0 - SHELF[0] - FOOT[0])
_pack = (_stem - 85.0, Z_A0 + 8.0)
PARK_LEAN = _lean_to_floor(*_foot)
OUTPUTS.update({"foot_clearance_standing_mm": round(_foot[1], 1), "park_knee_deg": KNEE_PARK, "park_lean_deg": round(PARK_LEAN, 1),
                "park_pack_clear_mm": round(_z_after(*_pack, PARK_LEAN), 1)})   # > 0: the foot lands, not the battery
STALL, SPEED = AK60_6["stall_Nm"], AK60_6["speed_dps"]
MASS_KG = 9.0                              # checked against the harness's mass
# wheels: balancing is the drive's job. Worst case per wheel: catching a 4 m/s2 push (the base accelerates under the
# CG), plus a 6 deg ramp, plus rolling resistance on carpet (Crr 0.03): torque = F R / 2 wheels
_F_WHEELS = MASS_KG * (4.0 + 9.81 * math.sin(math.radians(6.0)) + 9.81 * 0.03)
WHEEL_NM = round(_F_WHEELS * R_WHEEL / 1000.0 / 2.0, 2)
HIP_SWAY_NM = round(0.25 * MASS_KG * 9.81 / 2 * 0.06, 2)    # the body's reaction while it leans, 60 mm lever
ACTUATORS = {
    "HIP": {"output": "hip_deg", "model": "CubeMars AK60-6", "stall_Nm": STALL, "speed_dps": SPEED,
            "travel": [-720, 720], "load_Nm": HIP_SWAY_NM, "stance_joint": "hip_l", "rate_dps": 300,
            "efficiency": 1.0, "safety": 1.5, "joints": [f"thigh_{l}" for l in SIDES]},
    "KNEE": {"output": "knee_motor_deg", "model": "CubeMars AK60-6 + 2:1 belt", "stall_Nm": STALL, "speed_dps": SPEED,
             "travel": [-720, 720], "load_Nm": 0.5, "stance_joint": "knee_l", "rate_dps": 400,
             "efficiency": 0.95, "safety": 1.5, "joints": [f"shank_{l}" for l in SIDES], "ratio": 2.0},
    "WHEEL": {"output": "wheel_deg", "model": "CubeMars AK60-6 (direct)", "stall_Nm": STALL, "speed_dps": SPEED,
              "travel": [-1e6, 1e6], "load_Nm": WHEEL_NM, "rate_dps": round(1.2 / (R_WHEEL / 1000.0) * 180 / math.pi),
              "efficiency": 1.0, "safety": 1.5, "joints": [f"wheel_{l}" for l in SIDES]}}
STANCE = {"cases": {"stand": [f"tire_{l}" for l in SIDES]}, "factor": 2.0}   # (balanced: no static one-wheel case)
DRIVE = [{"name": f"knee {l}", "path": [f"rotor_knee_{l}", f"flange_{l}", f"pulley16_{l}", f"belt_{l}",
                                        f"pulley32_{l}", f"axle_{l}", f"shank_{l}"], "torque_Nm": STALL, "ratio": 2.0}
         for l in SIDES] + \
        [{"name": f"wheel {l}", "path": [f"rotor_wheel_{l}", f"wheel_hub_{l}", f"wheel_{l}"], "torque_Nm": STALL}
         for l in SIDES]
GEAR_PAIRS = [[f"pulley16_{l}", f"belt_{l}"] for l in SIDES] + [[f"belt_{l}", f"pulley32_{l}"] for l in SIDES]
TRACTION = {"surface": "mixed"}
ROLES = {f"{n}_{l}": "part" for l in SIDES for n in ("motor_wheel", "rotor_wheel", "wheel_hub")}   # (wheel-named, not wheels)            # tile, wood, carpet, the odd door sill
FLEX = [f"lead_{l}_{k}" for l in SIDES for k in (1, 2)]     # they cross the hip (and the knee)

# ---- fastening and build order ----------------------------------------------------------------------------------------
JOINS = []
for l in SIDES:
    JOINS += [[f"motor_hip_{l}", "pelvis", "screwed (6 x M3 into the rear housing face, from inside the pelvis)"],
              [f"rotor_hip_{l}", f"motor_hip_{l}", "bearing (the actuator's own output bearing)"],
              [f"rotor_knee_{l}", f"motor_knee_{l}", "bearing (the actuator's own output bearing)"],
              [f"rotor_wheel_{l}", f"motor_wheel_{l}", "bearing (the actuator's own output bearing)"],
              [f"hub_{l}", f"rotor_hip_{l}", "screwed (6 x M3 into the output boss) + dowel"],
              [f"thigh_{l}", f"hub_{l}", "screwed (6 x M3)"],
              [f"motor_knee_{l}", f"thigh_{l}", "screwed (6 x M3 into the front housing face)"],
              [f"flange_{l}", f"rotor_knee_{l}", "screwed (6 x M3 into the output boss) + dowel"],
              [f"pulley16_{l}", f"flange_{l}", "press fit (D-flat spigot + set screw)"],
              [f"belt_{l}", f"pulley16_{l}", "belt on its pulleys"],
              [f"cover_{l}", f"thigh_{l}", "screwed (4 x M3)"],
              [f"idler_{l}", f"thigh_{l}", "screwed (M5 through the plate's slot, nut under it)"],
              [f"washer_idler_{l}", f"thigh_{l}", "clamped under the idler bolt"],
              [f"nut_idler_{l}", f"thigh_{l}", "screwed (on the idler bolt)"],
              [f"kneecap_{l}", f"shank_{l}", "screwed (2 x M3)"],
              [f"brg_a_{l}", f"thigh_{l}", "press fit"], [f"brg_b_{l}", f"cover_{l}", "press fit"],
              [f"axle_{l}", f"brg_a_{l}", "press fit"], [f"pulley32_{l}", f"axle_{l}", "press fit (D-flat)"],
              [f"shank_{l}", f"axle_{l}", "screwed (D-flat + M3 end screw)"],
              [f"motor_wheel_{l}", f"shank_{l}", "screwed (6 x M3 into the rear housing face, counterbored)"],
              [f"wheel_hub_{l}", f"rotor_wheel_{l}", "screwed (6 x M3 into the output boss) + dowel"],
              [f"tire_{l}", f"wheel_{l}", "glue (bonded between the bead lips)"],
              [f"lead_{l}_0", f"motor_hip_{l}", "weld (the motor's own lead)"],
              [f"lead_{l}_1", f"motor_knee_{l}", "weld (the motor's own lead)"],
              [f"lead_{l}_2", f"motor_wheel_{l}", "weld (the motor's own lead)"],
              [f"lead_{l}_2", f"shank_{l}", "snap-fit (pressed into the shank's groove)"],
              *[[f"lead_{l}_{k}", "ripple_main_parts", "press fit (XT30 + CAN plugs)"] for k in range(3)]]
JOINS += [["lid", "pelvis", "screwed (6 x M3)"], ["torso_front", "lid", "screwed (2 x M3 into the lid's tabs)"],
          ["torso_back", "lid", "screwed (2 x M3 into the lid's tabs)"],
          ["neck", "torso_back", "screwed (3 x M4 up through the torso's top)"],
          ["head_rear", "neck", "screwed (3 x M4 down through its floor)"],
          ["head_rear", "head_front", "screwed (4 x M3 in from outside the side walls, into the front frame's tabs)"],
          ["bezel", "head_front", "screwed (4 x M3 + washers on the flange's side lugs)"],
          ["washer_bezel", "bezel", "clamped under the lug screws"],
          ["display", "bezel", "press fit (in the bezel's pocket, held by the frame)"],
          ["ripple_main_pcb", "pelvis", "screwed (4 x M2.5 into the posts)"], ["esp32", "ripple_main_pcb", "press fit (headers)"],
          ["ripple_main_parts", "ripple_main_pcb", "weld (soldered)"], ["ripple_main_copper_top", "ripple_main_pcb", "weld (plated)"],
          ["ripple_main_copper_bottom", "ripple_main_pcb", "weld (plated)"], ["ripple_main_pads_top", "ripple_main_pcb", "weld (plated)"],
          ["switch_slider", "ripple_main_parts", "press fit (on the lever)"],
          ["bec_pi", "lid", "glue (VHB tape)"], ["brake_res", "lid", "screwed (2 x M3)"],
          ["lead_brake", "brake_res", "weld (its leads)"], ["lead_brake", "ripple_main_parts", "press fit (XT30 in J30)"],
          ["dock", "pelvis", "screwed (4 x M4 from inside the pelvis)"],
          ["batt_adapter", "dock", "screwed (2 x M3 through its base)"],
          ["battery", "batt_adapter", "snap-fit (slides down its rails, latches)"],
          ["foot", "dock", "glue (CA, under the shelf)"],
          ["lead_batt", "batt_adapter", "weld (the adapter's own lead)"], ["lead_batt", "ripple_main_parts", "press fit (XT60 plug)"],
          ["bumper", "head_front", "glue (stretched over the front edge, CA tacked)"],
          ["estop", "torso_back", "screwed (its barrel through the 22 mm hole, the panel nut inside)"],
          ["estop_base", "estop", "snap-fit (the contact block on the actuator's back)"],
          ["lead_estop", "estop_base", "weld (crimped on its NC contact)"],
          ["lead_estop", "ripple_main_parts", "press fit (JST-GH in J29)"],
          ["lead_aux", "ripple_main_parts", "press fit (XT30 plug in J26)"], ["lead_aux", "bec_pi", "weld (its input lead)"],
          ["lead_pi5v", "bec_pi", "weld (its output lead)"], ["lead_pi5v", "pi", "press fit (Dupont on GPIO 4 / 6: 5 V, GND)"],
          ["lead_uart", "ripple_main_parts", "press fit (JST-GH in J27)"], ["lead_uart", "pi", "press fit (Dupont on GPIO 8 / 10)"],
          ["lead_disp", "pi", "press fit (Dupont on GPIO 2 / 14)"], ["lead_disp", "display", "press fit (its 2-pin header)"],
          ["ribbon_cam", "camera", "press fit (FFC latch)"], ["ribbon_cam", "pi", "press fit (FFC latch, MIPI0)"],
          ["ribbon_dsi", "display", "press fit (FFC latch)"], ["ribbon_dsi", "pi", "press fit (FFC latch, MIPI1)"]]
PURCHASED = [n for n in parts if n.startswith(("motor_", "rotor_", "belt_", "brg_", "axle_", "screw_", "washer_", "nut_",
                                               "pulley", "lead_", "idler_", "ribbon_", "estop"))] + \
    ["ripple_main_pcb", "ripple_main_copper_top", "ripple_main_pads_top", "ripple_main_copper_bottom", "ripple_main_parts",
     "batt_adapter", "brake_res"]
ROTOR_G = 40.0                             # the output boss + planet carrier's share of the 368 g (ASSUMED)
MASSES = {**{n: AK60_6["mass_g"] - ROTOR_G for n in parts if n.startswith("motor_")},
          **{n: ROTOR_G for n in parts if n.startswith("rotor_")},
          "batt_adapter": 70.0, "estop": 15.0, "estop_base": 45.0, "brake_res": 60.0}    # (ASSUMED: a generic adapter, a 22 mm E-stop)
PA_CF = [n for n in parts if n.startswith(("pelvis", "lid", "thigh_", "cover_", "shank_", "switch_slider", "wheel_l",
                                           "wheel_r", "neck", "dock"))]
PETG = ["torso_front", "torso_back", "head_front", "head_rear", "bezel", "display_frame"]
TPU = [n for n in parts if n.startswith(("tire_", "kneecap_", "foot", "bumper"))]
ALU = [n for n in parts if n.startswith(("hub_", "flange_", "wheel_hub_"))]
# the tyres print with 3 walls and 35 % gyroid (as printed ~0.7 g/cm3, ~450 g lighter than solid); the small TPU
# parts solid
DENSITY = {**{n: 0.9 for n in PA_CF}, **{n: 0.62 for n in PETG}, **{n: 1.15 for n in TPU},
           **{n: 0.7 for n in parts if n.startswith("tire_")},
           **{n: 2.7 for n in ALU}, **{n: 1.2 for n in parts if n.startswith("belt_")},
           **{n: 2.7 for n in parts if n.startswith("pulley")},
           **{n: 7.8 for n in parts if n.startswith(("axle_", "brg_", "screw_", "washer_", "nut_", "idler_"))},
           **{n: 1.7 for n in parts if n.startswith("lead_")},
           **{n: 1.6 for n in parts if n.startswith("ribbon_")}, "ripple_main_pcb": 1.85, "ripple_main_parts": 2.0,
           "ripple_main_copper_top": 8.96, "ripple_main_pads_top": 8.96, "ripple_main_copper_bottom": 8.96}
MATERIALS = {**{n: "PA-CF" for n in PA_CF}, **{n: "PETG" for n in PETG}, **{n: "TPU 95A" for n in TPU},
             **{n: "6061 aluminium" for n in ALU}, **{n: "neoprene rubber (fibre cord)" for n in parts if n.startswith("belt_")},
             **{n: "aluminium" for n in parts if n.startswith("pulley")},
             **{n: "steel" for n in parts if n.startswith(("axle_", "brg_", "idler_", "nut_", "washer_"))},
             "ripple_main_pcb": "FR4",
             "ripple_main_copper_top": "copper under solder mask", "ripple_main_pads_top": "copper, ENIG",
             "ripple_main_copper_bottom": "copper under solder mask",
             **{n: "silicone-jacketed copper" for n in parts if n.startswith("lead_")},
             **{n: "polyimide flat flex (FFC)" for n in parts if n.startswith("ribbon_")},
             "batt_adapter": "ABS (bought)", "estop": "PA (bought)", "estop_base": "PA (bought)",
             "brake_res": "aluminium-housed wirewound (bought)"}
PROCESS = {n: "cnc3" for n in ALU}
PRINT_BED = [350, 350, 350]                # a 350 mm class printer (Creality K2 Plus): each torso half in one piece
TURQ, TURQ_DK, BLACK, GRAPH = "#1fc8c0", "#159e98", "#141518", "#2a2c30"
COLORS = {"pelvis": BLACK, "lid": GRAPH, "torso_front": TURQ, "torso_back": TURQ, "neck": BLACK, "head_front": TURQ, "head_rear": TURQ,
          "bezel": BLACK, "display_frame": GRAPH, "switch_slider": TURQ,
          **{f"thigh_{l}": BLACK for l in SIDES}, **{f"cover_{l}": TURQ for l in SIDES}, **{f"shank_{l}": BLACK for l in SIDES},
          **{f"wheel_{l}": TURQ for l in SIDES}, **{f"tire_{l}": "#0e0f10" for l in SIDES},
          **{n: "#b8bcc2" for n in ALU}, **{n: "#1c1c1c" for n in parts if n.startswith("belt_")},
          **{n: "#c9ccd1" for n in parts if n.startswith("pulley")}, **{n: "#3a3d42" for n in parts if n.startswith(("motor_", "rotor_"))},
          **{n: "#c9ccd1" for n in parts if n.startswith(("idler_", "nut_", "washer_idler"))},
          **{n: TURQ_DK for n in parts if n.startswith("kneecap_")}, "bumper": BLACK, "foot": "#0e0f10",
          "dock": BLACK, "batt_adapter": "#3a3d42", "estop": "#d0201c", "estop_base": "#f2c200", "lead_estop": "#d0201c",
          "brake_res": "#c9a227", "lead_brake": "#1f1f1f",
          **{n: "#1f1f1f" for n in parts if n.startswith("lead_")}, "lead_batt": "#d32f2f", "lead_aux": "#c62828",
          "lead_pi5v": "#ef6c00", "lead_uart": "#fbc02d", "lead_disp": "#ef6c00",
          "ribbon_cam": "#c9a227", "ribbon_dsi": "#c9a227",
          "ripple_main_pcb": "#1d6b3a", "ripple_main_parts": "#2a2b2f", "ripple_main_copper_top": "#2f8f52",
          "ripple_main_pads_top": "#d9b44a", "ripple_main_copper_bottom": "#2f8f52"}
_LEG = lambda l: [f"motor_hip_{l}", f"rotor_hip_{l}", *_SCR("hipmot", l, 6), f"hub_{l}", *_SCR("hub", l, 6),
                  [f"thigh_{l}", f"motor_knee_{l}", f"rotor_knee_{l}", *_SCR("kneemot", l, 6)], *_SCR("thigh", l, 6),
                  f"flange_{l}", *_SCR("flange", l, 6), f"pulley16_{l}", f"brg_a_{l}", f"axle_{l}", f"pulley32_{l}",
                  f"belt_{l}", f"idler_{l}", f"washer_idler_{l}", f"screw_idler_{l}", f"nut_idler_{l}", f"brg_b_{l}",
                  f"cover_{l}", *_SCR("cover", l, 4), f"shank_{l}", f"screw_axle_{l}", f"kneecap_{l}", f"screw_kneecap_{l}",
                  f"motor_wheel_{l}", *_SCR("wheelmot", l, 6), f"rotor_wheel_{l}", f"wheel_hub_{l}", *_SCR("whub", l, 6),
                  [f"wheel_{l}", f"tire_{l}"], *_SCR("rim", l, 6)]
_N = lambda kind, n: [f"screw_{kind}"]
# (the order the assembly guide checked: each part slides in clear, each screw backs out 100 mm along its axis)
_HEAD_FRONT = ["head_front", ["bezel", "camera", *_N("cam", 4), "display", "display_frame", *_N("frame", 4), "pi",
                              *_N("pi", 4), "ribbon_cam", "ribbon_dsi", "lead_disp"], "washer_bezel", *_N("bezel", 4)]
ASSEMBLY = ["pelvis", "ripple_main_pcb", "ripple_main_copper_top", "ripple_main_pads_top", "ripple_main_copper_bottom",
            "ripple_main_parts", *_N("pcb", 4), "esp32", "switch_slider", *[x for l in SIDES for x in _LEG(l)],
            *[f"lead_{l}_{k}" for l in SIDES for k in range(3)],
            "dock", "screw_dock", "batt_adapter", "screw_adapter", "foot", "lead_batt", "lead_aux", "lead_uart",
            "lead_brake", ["lid", "bec_pi", "brake_res", "screw_brake"], "screw_lid", "lead_pi5v", "lead_estop", "torso_back", "estop", "estop_base", "neck",
            *_N("neck", 3), "torso_front", "screw_torso", "head_rear", *_N("headneck", 3), _HEAD_FRONT, *_N("head", 4),
            "bumper", "battery"]
FEATURE_PURPOSE = {}
for l in SIDES:
    FEATURE_PURPOSE[f"hub_{l}"] = [{"d": 15.0, "for": "lightening (the hub carries hip torque on its two bolt circles)"}]
    FEATURE_PURPOSE[f"thigh_{l}"] = [{"d": 12.0, "for": "inner-race clearance under the knee bearing"}]
    FEATURE_PURPOSE[f"shank_{l}"] = [{"d": 6.5, "for": "counterbores for the wheel motor's 6 x M3 heads (inboard)"}]
    FEATURE_PURPOSE[f"wheel_{l}"] = [{"d": 29.0, "for": "clearance round the hub's counterbored M3 heads"},
                                     {"d": 22.0, "for": "petal relief on the dish (the wheel's turn reads at a glance)"}]
    FEATURE_PURPOSE[f"wheel_hub_{l}"] = [{"d": 6.5, "for": "counterbores for the 6 x M3 into the wheel motor's boss"}]
FEATURE_PURPOSE["head_rear"] = [{"at": [-HX, 0.0, 0.0], "for": "rear vents: the Pi 5's active cooler draws air in"}]
PASS_THROUGH = [["switch_slider", "pelvis", "the power switch's slider stands 0.6 mm proud of the side wall"]]

# ---- electrical ---------------------------------------------------------------------------------------------------
MOTOR_A, MOTOR_MAX_A = 1.0, AK60_6["A_peak"]                  # per motor: rolling / balancing average (ASSUMED), peak
_comps = {"battery": {**elec("kobalt_24v_4ah"), "part": "battery", "limit_A": 40},     # (the adapter's 40 A fuse)
          "xt60": {"kind": "connector", "type": "XT60", "part": "ripple_main_parts"},
          "switch": {"kind": "connector", "cont_A": 60.0, "burst_A": 120.0, "part": "ripple_main_pcb"},
          "buck_5v": {"kind": "regulator", "part": "ripple_main_pcb", "v_in": [6.0, 30.0], "v_out": 5.0, "max_A": 2.0, "eff": 0.9},
          "esp32": {**elec("esp32_devkit"), "part": "esp32"}}
_wires = [{"from": "battery", "to": "xt60", "gauge": "12AWG", "length_mm": cable_length(ROUTES["lead_batt"]),
           "route": ROUTES["lead_batt"], "cable": "lead_batt", "od_mm": 8.0,
           "through": ["batt_adapter", "dock", "pelvis", "ripple_main_parts"]},
          {"from": "xt60", "to": "switch", "gauge": "12AWG", "length_mm": 20},
          {"from": "switch", "to": "buck_5v", "gauge": "24AWG", "length_mm": 10},
          {"from": "buck_5v", "to": "esp32", "gauge": "24AWG", "length_mm": 10}]
for l in SIDES:
    for k, a in enumerate(("hip", "knee", "wheel")):
        n, c = f"motor_{a}_{l}", f"xt30_{l}_{k}"
        _comps[c] = {"kind": "connector", "type": "XT30", "part": "ripple_main_parts"}
        _comps[n] = {"kind": "load", "part": n, "v_in": [18.0, 30.0], "A": MOTOR_A, "max_A": MOTOR_MAX_A, "actuator": True}
        _wires.append({"from": "switch", "to": c, "gauge": "14AWG", "length_mm": 120, "kind": "trace"})
        _wires.append({"from": c, "to": n, "gauge": "16AWG", "length_mm": cable_length(ROUTES[f"lead_{l}_{k}"]),
                       "route": ROUTES[f"lead_{l}_{k}"], "cable": f"lead_{l}_{k}", "od_mm": LEAD_OD,
                       "through": ["pelvis", f"thigh_{l}", f"shank_{l}", f"cover_{l}", f"kneecap_{l}",
                                   "ripple_main_parts"]})
        _wires.append({"from": "esp32", "to": n, "kind": "signal"})     # CAN (one bus, through the transceiver)
_comps.update({"xt30_aux": {"kind": "connector", "type": "XT30", "part": "ripple_main_parts"},
               "bec_pi": {**elec("ubec_5v5a"), "part": "bec_pi"}, "pi": {**elec("rpi5"), "part": "pi"},
               "display": {**elec("rpi_touch_display_2_7"), "part": "display"},
               "pi_3v3": {"kind": "regulator", "part": "pi", "v_in": [4.75, 5.25], "v_out": 3.3, "max_A": 1.0, "eff": 0.85},
               "camera": {**elec("picam_v2"), "part": "camera"},
               "estop": {"kind": "connector", "part": "estop_base", "cont_A": 3.0, "burst_A": 6.0},
               "brake_res": {"kind": "load", "part": "brake_res", "v_in": [18.0, 30.0], "A": 0.0, "max_A": 2.7}})
_wires += [{"from": "switch", "to": "xt30_aux", "gauge": "14AWG", "length_mm": 60, "kind": "trace"},
           {"from": "xt30_aux", "to": "bec_pi", "gauge": "18AWG", "length_mm": cable_length(ROUTES["lead_aux"]),
            "route": ROUTES["lead_aux"], "cable": "lead_aux", "od_mm": DECK_OD["lead_aux"], "through": ["lid", "ripple_main_parts"]},
           {"from": "bec_pi", "to": "pi", "gauge": "20AWG", "length_mm": cable_length(ROUTES["lead_pi5v"]),
            "route": ROUTES["lead_pi5v"], "cable": "lead_pi5v", "od_mm": DECK_OD["lead_pi5v"],
            "through": ["torso_front", "torso_back", "neck", "head_rear"]},
           {"from": "pi", "to": "display", "gauge": "22AWG", "length_mm": cable_length(ROUTES["lead_disp"]),
            "route": ROUTES["lead_disp"], "cable": "lead_disp", "od_mm": DECK_OD["lead_disp"]},
           {"from": "esp32", "to": "pi", "kind": "signal", "gauge": "28AWG", "route": ROUTES["lead_uart"],
            "cable": "lead_uart", "od_mm": DECK_OD["lead_uart"],
            "through": ["lid", "ripple_main_parts", "torso_front", "torso_back", "neck", "head_rear"]},
           {"from": "pi", "to": "pi_3v3", "gauge": "24AWG", "length_mm": 10, "kind": "trace"},
           {"from": "pi_3v3", "to": "camera", "gauge": "30AWG", "length_mm": cable_length(ROUTES["ribbon_cam"]),
            "route": ROUTES["ribbon_cam"], "cable": "ribbon_cam", "od_mm": 1.0},
           {"from": "pi", "to": "display", "kind": "signal", "gauge": "30AWG", "route": ROUTES["ribbon_dsi"],
            "cable": "ribbon_dsi", "od_mm": 1.0}]
_wires.append({"from": "estop", "to": "switch", "kind": "signal", "gauge": "22AWG", "route": ROUTES["lead_estop"],
               "cable": "lead_estop", "od_mm": DECK_OD["lead_estop"], "through": ["torso_back", "lid", "ripple_main_parts"]})
_wires.append({"from": "switch", "to": "brake_res", "gauge": "18AWG", "length_mm": cable_length(ROUTES["lead_brake"]),
               "route": ROUTES["lead_brake"], "cable": "lead_brake", "od_mm": DECK_OD["lead_brake"],
               "through": ["lid", "ripple_main_parts"]})
ELECTRICAL = {"components": _comps, "wires": _wires}
BOARDS = {"battery": {"allow": {"terminals": ["batt_adapter"]}},
          "pi": {"use": ["camera ribbon"], "allow": {"camera ribbon": ["ribbon_cam"]},
                 "waive": {"usb-c power": "powered on its GPIO 5 V pins from the 5 A BEC (lead_pi5v)",
                           "microSD": "swapped with the head's rear cover off (the finger envelope grazes the display's "
                                      "back by < 1 mm), or boot from USB"}},
          "display": {"allow": {"dsi ribbon": ["ribbon_dsi"], "power": ["lead_disp"]}, "see_through": []},
          "camera": {"allow": {"ribbon": ["ribbon_cam"]}},
          "bec_pi": {"allow": {"input": ["lead_aux"], "output": ["lead_pi5v"]}},
          "esp32": {"waive": {"micro-usb": "flashed over Wi-Fi (OTA); the port is reached with the lid off"}}}
THERMAL = {"ambient_c": 30, "zones": [{"name": "pelvis", "walls": ["pelvis", "lid"], "vent_mm2": 0},
                                      {"name": "head", "walls": ["head_front", "head_rear", "bezel"], "vent_mm2": 6 * 90.0 * 5.0}],
           "heat_w": {"ripple_main_pcb": 1.0, "pi": 5.0}}


# ---- showcase renders (pbr_render --numeric): each frame's pose from the balance simulation (balance/showcase.py) ----
def _m4(loc):
    t = loc.wrapped.Transformation()
    return [[t.Value(i, j) for j in range(1, 5)] for i in range(1, 4)] + [[0.0, 0.0, 0.0, 1.0]]


def _body_m4(b):
    import numpy as np
    x, y, z, w, i, j, k = b
    Rq = np.array([[1 - 2 * (j * j + k * k), 2 * (i * j - k * w), 2 * (i * k + j * w)],
                   [2 * (i * j + k * w), 1 - 2 * (i * i + k * k), 2 * (j * k - i * w)],
                   [2 * (i * k - j * w), 2 * (j * k + i * w), 1 - 2 * (i * i + j * j)]])
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = Rq, [x, y, z]
    return M


def _loc(M):
    from OCP.gp import gp_Trsf
    t = gp_Trsf()
    t.SetValues(*[float(M[r][c]) for r in range(3) for c in range(4)])
    return Location(t)


_GROUP = {}                                    # part -> which frame carries it
for _l, _s in SIDES.items():
    for _n in ("rotor_hip", "hub", "thigh", "motor_knee", "rotor_knee", "flange", "pulley16", "belt", "cover"):
        _GROUP[f"{_n}_{_l}"] = ("H", _s)
    for _n in ("idler", "nut_idler", "screw_idler", "washer_idler"):
        _GROUP[f"{_n}_{_l}"] = ("H", _s)
    _GROUP[f"kneecap_{_l}"] = ("K", _s)
    _GROUP[f"screw_kneecap_{_l}"] = ("K", _s)
    for _n in ("pulley32", "axle", "brg_a", "brg_b", "shank", "motor_wheel"):
        _GROUP[f"{_n}_{_l}"] = ("K", _s)
    for _n in ("rotor_wheel", "wheel_hub", "wheel", "tire"):
        _GROUP[f"{_n}_{_l}"] = ("W", _s)
    for _k, _f in (("rim", "W"), ("whub", "W"), ("wheelmot", "K"), ("axle", "K"), ("hub", "H"), ("thigh", "H"),
                   ("kneemot", "H"), ("flange", "H"), ("cover", "H")):
        _GROUP[f"screw_{_k}_{_l}"] = (_f, _s)
_BUILT = {"body": _body_m4(BODY), **{s_: frames(s_, *LEG(s_)) for s_ in SIDES.values()}}


def RENDER_POSE(pose):
    """{"moves": {part: 4x4}, "shapes": {the leads across the joints}} for a frame's HIP_L ... BODY, relative to
    this build"""
    import numpy as np
    g = lambda k, d: float(pose.get(k, d))
    leg = {1: (g("HIP_L", HIP_L), g("KNEE_L", KNEE_L), g("WHEEL_L", WHEEL_L)),
           -1: (g("HIP_R", HIP_R), g("KNEE_R", KNEE_R), g("WHEEL_R", WHEEL_R))}
    Bn = _body_m4([g(k, v) for k, v in zip(("BODY_X", "BODY_Y", "BODY_Z", "BODY_QW", "BODY_QX", "BODY_QY", "BODY_QZ"), BODY)])
    Bmove = Bn @ np.linalg.inv(_BUILT["body"])
    fr = {s_: frames(s_, *leg[s_]) for s_ in SIDES.values()}
    idx = {"H": 1, "K": 2, "W": 4}
    moves = {}
    for n in parts:
        if n in FLEX:
            continue
        if n in _GROUP:
            kind, s_ = _GROUP[n]
            now, was = np.array(_m4(fr[s_][idx[kind]])), np.array(_m4(_BUILT[s_][idx[kind]]))
            moves[n] = (Bmove @ _BUILT["body"] @ now @ np.linalg.inv(was) @ np.linalg.inv(_BUILT["body"])).tolist()
        else:
            moves[n] = Bmove.tolist()
    shapes = {}
    for side, s_ in SIDES.items():
        for k, r in enumerate(lead_routes(side, s_, *leg[s_][:2])):
            if f"lead_{side}_{k}" in FLEX:
                shapes[f"lead_{side}_{k}"] = _loc(Bn) * cable(r, LEAD_OD)
    return {"moves": moves, "shapes": shapes}


if any(abs(v - i) > 1e-9 for v, i in zip(BODY, (0, 0, 0, 1, 0, 0, 0))):
    _B = _loc(_body_m4(BODY))
    parts = {n: _B * shp for n, shp in parts.items()}
    PCB_LOC = {k: _B * v for k, v in PCB_LOC.items()}

result = Compound(children=list(parts.values()))
