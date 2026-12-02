# DESIGN SPEC: DESK_ARM_4DOF - a 4-DOF desktop robot arm (base yaw, shoulder, elbow, wrist pitch) with a 2-finger servo
# gripper, ~350 mm reach, lifting 150 g at full reach, built with a 3D printer only for ~$150 of bought parts.
# The owner could not be asked (overnight run): common hobby assumptions, stated here so they can be corrected:
#   - builder has a 3D printer (PETG) and nothing else; every structural part is printed, the rest is bought;
#   - indoor desk use, a hobbyist / student learning manipulation; payload a 150 g object up to ~25 mm across;
#   - power from a 12 V wall adapter into a barrel jack on the base; a USB serial-bus servo adapter board.
# Requirements first (REQUIRE below): reach to the payload's centre >= 340 mm; holds 150 g at full reach with every
# joint at <= half the servo's stall torque; the base does not tip with the arm stretched out holding the payload; the
# gripper closes on a 25 mm object and opens >= 40 mm.
# World: x forward, y left, z up, desk z = 0; the yaw axis is the z axis; the arm works in the x-z plane (yaw 0).
#   base    : printed PETG plate (r 100) on 4 rubber feet, a 150 x 8 mm steel ballast disc in a pocket underneath,
#             a pedestal holding the yaw servo upright; barrel jack in a tab at the back, bus adapter board at the side.
#   joints  : 5 x Feetech STS3215 12 V serial-bus servos. Yaw: the turret is screwed to the upright servo's horn.
#             Shoulder, elbow, wrist, gripper: each servo sits in a printed U-holder on the link before it, and the
#             next link grips it with a printed fork screwed to both horns (pcad.sts3215_holder / sts3215_fork).
#   links   : printed PETG: upper arm 120 mm axis to axis, forearm 100 mm, wrist 75 mm to the gripper servo.
#   gripper : a parallel-jaw gripper like the UMI gripper: the gripper servo lies along the wrist with its horn
#             forward, a printed m 1.5 / 20 T pinion on the horn (its front end pinned in a bushing in the housing:
#             held both sides) drives two racks, one above and one below it, each part of a jaw that rides an MGN7
#             rail on its own carriage; the jaws move apart symmetrically. All of it is inside one enclosed, rounded
#             housing (R5 outside, printed with the wrist); each jaw's neck runs out through a slot in its front face
#             to a rounded dark jaw block holding a TPU fin-ray finger (pcad.fin_ray_finger, 2 x M3). The +z end is a
#             cover on 6 countersunk M3: the servo, the rail and the jaws (each on its carriage) go in from there.
#             Stroke 0 to 82 mm.
#   wiring  : the servo bus daisy-chains adapter -> yaw -> shoulder -> elbow -> wrist -> gripper; each cable leaves
#             a servo's plug under its case, crosses the next joint close to the axis (its length barely changes),
#             lies along the link's underside, held by a zip tie threaded through a slot pair in it; the yaw cable
#             runs up the pedestal's side (tied the same way) and round the
#             turret in a loose loop (FLEX).
#   not modelled: the 12 V adapter (external, in the BOM), the USB cable to the PC, holder end caps.

import math
from build123d import *
from pcad import *

Q1 = 0.0           # deg: base yaw
Q2 = -90.0         # deg: shoulder (-90 = upper arm horizontal, forward)
Q3 = 0.0           # deg: elbow (0 = straight)
Q4 = 0.0           # deg: wrist pitch (0 = straight)
G = 0.0            # deg: gripper servo (pinion) angle from closed on the 25 mm test object; + opens

L2, L3, LW = 120.0, 100.0, 84.0          # axis-to-axis: shoulder-elbow, elbow-wrist; wrist axis to the gripper servo's horn
Z1 = 75.0                                # yaw servo's horn mount plane
Z2 = Z1 + 52.0                           # shoulder axis height
AXY = -18.5                              # the chain's axis origin sits 18.5 mm to -y: the links centre on y = 0
AX = (0, -1, 0)                          # every pitch axis points -y (+angle lifts the next link)
FEET_H, PLATE_T = 4.0, 12.0
PLATE_Z1 = FEET_H + PLATE_T              # 16: top of the base plate
CABLE_OD, CABLE_Z = 2.6, -50.0           # bus cable; its run sits 50 mm along the axis (under every fork's idler arm)
STALL_NM = 2.94                          # STS3215 12 V stall torque, 30 kgf cm (Feetech data, ASSUMED unverified)
SAFETY = 2.0
PAYLOAD_KG = 0.150


def dvec(phi):
    a = math.radians(phi)
    return Vector(math.cos(a), 0, math.sin(a))


def frame(origin, phi):
    """a pitch joint's frame in the arm plane: x along the link at angle phi from horizontal, z = the axis (-y)"""
    return Location(Plane(origin=Vector(*origin), x_dir=dvec(phi), z_dir=Vector(*AX)))


def pt(origin, phi, p):
    return (frame(origin, phi) * Pos(*p)).position


YAW = Rot(0, 0, Q1)
yaw = lambda shape: YAW * shape
ywp = lambda v: (YAW * Pos(v)).position


# ---- the chain's joint positions (turret frame, before the yaw) ------------------------------------------------------
PHI0 = 90.0
P2 = Vector(0, AXY, Z2)
PHI1 = PHI0 + Q2
P3 = P2 + dvec(PHI1) * L2
PHI2 = PHI1 + Q3
P4 = P3 + dvec(PHI2) * L3
PHI3 = PHI2 + Q4
P5 = P4 + dvec(PHI3) * LW

parts = {}
SERVOS = ["servo_yaw", "servo_shoulder", "servo_elbow", "servo_wrist", "servo_gripper"]   # base to gripper

LINK_FACE = -34.6                          # the links' underside (joint frame z): mid-span the bus cable lies on it
CABLE_ON = LINK_FACE - CABLE_OD / 2 - 0.2  # the cable's centre there
TIE_WEB = (2.6, 1.5)                       # the web between a tie's two slots: half-width across the cable, thickness


def tie_slots(x, u_axis, v_face, v_in):
    """a cable-tie slot pair through a face at x along the cable, joined by a tunnel behind the web: the tie goes
    down one slot, along the tunnel, out the other and round the cable lying on the face. (u across the cable,
    v into the part from the face at v_face; v_in = +1 or -1, the direction into the part)"""
    w, t = TIE_WEB
    out = []
    for u0, u1, v0, v1 in ((-w - 1.3, -w, -0.1, t), (w, w + 1.3, -0.1, t), (-w - 1.3, w + 1.3, t, t + 1.3)):
        a, b = sorted((v_face + v_in * v0, v_face + v_in * v1))
        out.append((u0, u1, a, b))
    return [u_axis(x, u0, u1, a, b) for u0, u1, a, b in out]


# ---- base ------------------------------------------------------------------------------------------------------------
HOLDER = sts3215_holder(edge_r=1.5)
BX = lambda *a, **k: edge_break(Box(*a, **k), 0.5, chamfer=True)    # a printed block, its edges broken before it is fused
FORK = sts3215_fork()
SERVO = sts3215(plug=True)
J1 = Location(Plane(origin=(0, 0, Z1), x_dir=(1, 0, 0), z_dir=(0, 0, 1)))
PED_TOP = Z1 - 34.6
base = Pos(0, 0, FEET_H) * Cylinder(100, PLATE_T, align=(Align.CENTER, Align.CENTER, Align.MIN))
base -= Pos(0, 0, FEET_H - 0.01) * Cylinder(76, 8.01, align=(Align.CENTER, Align.CENTER, Align.MIN))   # ballast pocket
base += Pos(-14.0, 0, PLATE_Z1 - 1) * Box(52.8, 31.2, PED_TOP - PLATE_Z1 + 1, align=(Align.CENTER, Align.CENTER, Align.MIN))
base += J1 * HOLDER
base -= Pos(0, 0, PED_TOP - 3.4) * Cylinder(11.0, 3.5, align=(Align.CENTER, Align.CENTER, Align.MIN))  # passive horn
base -= Pos(-14.1, 0, 22.0) * Box(10.0, 80.0, PED_TOP - 22.0 + 0.01, align=(Align.CENTER, Align.CENTER, Align.MIN))  # plug, cables
base -= Pos(-25.0, 0, PED_TOP - 2.4) * Box(13.0, 20.0, 2.41, align=(Align.CENTER, Align.CENTER, Align.MIN))         # case boss
base += Pos(-95.0, 0, PLATE_Z1 - 1) * Box(6.0, 24.0, 24.0, align=(Align.CENTER, Align.CENTER, Align.MIN))  # jack tab
base -= Pos(-95.0, 0, 30.0) * Rot(0, 90, 0) * Cylinder(6.0, 10.0)
PED_Y = 31.2 / 2                         # the pedestal's +y face: the bus cable runs up it, tied through a slot pair
BASE_CABLE = (-24.0, PED_Y + CABLE_OD / 2 + 0.2)
BASE_TIE_Z = 31.0
for c in tie_slots(BASE_TIE_Z, lambda z, u0, u1, a, b: Pos(BASE_CABLE[0] + u0, a, z - 1.6) * Box(u1 - u0, b - a, 3.2, align=(Align.MIN, Align.MIN, Align.MIN)),
                   PED_Y, -1):
    base -= c
parts["base"] = unify(edge_break(base, 0.5, chamfer=True))      # (static: broken once)
parts["ballast"] = Pos(0, 0, FEET_H) * Cylinder(75, 8, align=(Align.CENTER, Align.CENTER, Align.MIN))
for k in range(6):
    a = math.radians(60 * k)
    parts[f"foot_{k}"] = Pos(92 * math.cos(a), 92 * math.sin(a), 0) * Cylinder(7, FEET_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["servo_yaw"] = J1 * SERVO
parts["barrel_jack"] = Pos(-88.0, 0, 30.0) * Rot(0, 90, 0) * Cylinder(6.0, 20.0)                # x -98..-78: flush with the tab
parts["bus_adapter"] = Pos(-14.0, -47.0, PLATE_Z1) * Box(36.0, 30.0, 12.0, align=(Align.CENTER, Align.CENTER, Align.MIN))

# ---- turret: screwed to the yaw servo's horn, carries the shoulder servo's holder ----------------------------------
turret = Pos(0, 0, Z1 + 1.2) * Cylinder(22, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
turret += Pos(0, 0, Z1 + 1.2) * BX(32, 32, Z2 - 38.4 - (Z1 + 1.2), align=(Align.CENTER, Align.CENTER, Align.MIN))
turret -= Pos(0, 0, Z1) * Cylinder(3.1, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))            # horn hub
for hx, hy in STS3215["horn_holes"]:
    turret -= Pos(hx, hy, Z1) * Cylinder(1.6, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
turret += frame(P2, PHI0) * HOLDER
parts["turret"] = yaw(turret)
parts["servo_shoulder"] = yaw(frame(P2, PHI0) * SERVO)


# ---- links: each grips the servo before it with a fork and holds the next servo ------------------------------------
def link(length, tie_x=None):
    s = FORK + Pos(30.0, -10.0, LINK_FACE) * BX(length - 38.4 - 30.0, 20.0, 32.1, align=(Align.MIN, Align.MIN, Align.MIN))
    s += Pos(length, 0, 0) * HOLDER
    if tie_x is not None:                     # the bus cable's tie: a slot pair through the underside
        for c in tie_slots(tie_x, lambda x, u0, u1, a, b: Pos(x - 1.6, u0, a) * Box(3.2, u1 - u0, b - a, align=(Align.MIN, Align.MIN, Align.MIN)),
                           LINK_FACE, +1):
            s -= c
    return s


TIE1, TIE2 = 56.0, 46.0
LINK_UP, LINK_FORE = link(L2, TIE1), link(L3, TIE2)
parts["upper_arm"] = yaw(frame(P2, PHI1) * LINK_UP)
parts["servo_elbow"] = yaw(frame(P3, PHI1) * SERVO)
parts["forearm"] = yaw(frame(P3, PHI2) * LINK_FORE)
parts["servo_wrist"] = yaw(frame(P4, PHI2) * SERVO)

# ---- gripper (its own frame GF: origin on the gripper servo's axis at its horn plane, x forward along the wrist, y in
# the arm plane, z = the pitch axes' direction; the jaws move along z) ------------------------------------------------
GF = frame(P5, PHI3) * Pos(0, 0, -18.5)                  # on the links' centre line
gf = lambda shape: yaw(GF * shape)
SF = Location(Plane(origin=(0, 0, 0), x_dir=(0, 0, 1), z_dir=(1, 0, 0)))   # servo frame: axis forward, case toward -z
M_P, Z_P, PIN_T = 1.5, 20, 8.0                          # pinion: module, teeth, face width (stall-proof in PETG)
R_P = M_P * Z_P / 2                                      # 15 pitch radius
RACK_H, N_RACK = 7.0, 17                                 # rack height (back at y = R_P + RACK_H - M_P), teeth
X_P0 = STS3215["mount_z"]                                # pinion's back face on the horn's mounting plane
BEAM_X = (10.2, 16.0)                                    # rail beam (the rail on its front face)
RAIL_L = 136.0
S_MIN = 11.25 + 0.5                                      # jaw centre (carriage centre) when the fingers touch
G0 = 25.0 / (2 * R_P)                                    # rad of pinion from fingers touching to the 25 mm object
G_OPEN = 108.0                                           # deg past the object: fully open
S_JAW = S_MIN + R_P * (G0 + math.radians(G))             # this pose's jaw centre
GAP = 2 * (S_JAW - S_MIN)                                # between the finger faces
XF = 40.0                                                # fingers' mounting face
FINGER = dict(length=70.0, base_w=22.0, depth=20.0, n_ribs=7)
CH0 = FINGER["depth"] / 2 + 0.1                         # the jaw cheeks' inner faces (each side of the finger)
JW = 2 * (CH0 + 2.9)                                    # jaw width across the finger
K_RACK = 13                                              # rack phase: a gap on the pinion's +y tooth when the fingers touch
C_RACK = -K_RACK * math.pi * M_P - S_MIN

# housing: one enclosed, rounded body printed with the wrist: the servo pod behind, the head in front covering the
# pinion, the racks and the rail; the jaws come out through a slot in its front face. The +z end is a screwed cover
# (head cap + pod cap + the tongue closing the servo's slide-in slot): the servo, the rail and the jaws go in from there.
POD_X0, POD_Y = -47.0, 16.8                              # the servo pod: just round the seat's walls
R_SKIN, T_SKIN = 5.0, 2.0                                # one radius family for the gripper's outside; wall
CAR_TOP = BEAM_X[1] + MGN["MGN7"]["h"]
HX0 = -0.4                                               # head: back face (the servo's face is at -0.6)
F_X = CAR_TOP + 4.0 + 0.6 + T_SKIN                       # head: front face
CON_Y = (R_P + RACK_H - M_P - 0.5, R_P + RACK_H - M_P + 3.75)   # a jaw's bar over the beam to its rack
HY = CON_Y[1] + 3.0 + T_SKIN                             # head half-width: the jaws' bars run 3 mm inside its side walls
HZ = RAIL_L / 2 + 1.0 + T_SKIN                           # head half-length along the stroke
POD_ZT = 42.0                                            # pod top (its cap above COVER_Z_POD)
COVER_Z, COVER_Z_POD = HZ - T_SKIN, POD_ZT - T_SKIN      # the cover's split planes
NECK_Y = 3.4                                             # half-width of a jaw's neck through the front slot
SLOT_Y = NECK_Y + 0.6
BACK_CUT_Y = POD_Y - 1.5                                 # the back wall's opening where the pod meets the head
C_MIN3 = (Align.MIN, Align.MIN, Align.MIN)
wrist = FORK + Pos(30.0, -10.0, -30.5) * BX(LW + POD_X0 - 30.0 + 0.5, 20.0, 28.0, align=C_MIN3)
pod = Pos(POD_X0, -POD_Y, -41.5) * rounded_box(HX0 + 0.2 - POD_X0, 2 * POD_Y, POD_ZT + 41.5, R_SKIN, vertical_only=False, align=C_MIN3)
head = Pos(HX0, -HY, -HZ) * rounded_box(F_X - HX0, 2 * HY, 2 * HZ, R_SKIN, vertical_only=False, align=C_MIN3)
shell = head - Pos(HX0 + 1.2, -HY + T_SKIN, -HZ + T_SKIN) * Box(F_X - T_SKIN - HX0 - 1.2, 2 * (HY - T_SKIN), 2 * HZ, align=C_MIN3)
shell -= Pos(HX0 - 0.1, -BACK_CUT_Y, -39.5) * Box(1.6, 2 * BACK_CUT_Y, 2 * HZ, align=C_MIN3)       # into the pod
J_ZMAX = S_MIN + R_P * (G0 + math.radians(G_OPEN)) + 11.25 + 0.75     # the jaws' necks travel within +-J_ZMAX
shell -= Pos(F_X - T_SKIN - 0.1, -SLOT_Y, -J_ZMAX) * Box(T_SKIN + 0.2, 2 * SLOT_Y, 2 * J_ZMAX, align=C_MIN3)   # jaw slot
for hx, hy in STS3215["horn_holes"]:                     # driver access to the pinion's 4 horn screws, through the front
    shell -= Pos(F_X - T_SKIN - 0.1, -hy, hx) * Rot(0, 90, 0) * Cylinder(3.0, T_SKIN + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
BOSSES = [(HX0 + 1.2, 1), (F_X - T_SKIN, -1)]           # cover screw bosses in the head's +z corners (x at the wall, into it)
BOSS_Z0 = S_MIN + R_P * (G0 + math.radians(G_OPEN)) + 11.25 + 0.75   # just above the open jaw's carriage plate
for bx, d in BOSSES:
    for sy in (1, -1):
        shell += Pos(bx if d > 0 else bx - 6.0, sy * (HY - T_SKIN) - (6.5 if sy > 0 else 0), BOSS_Z0) * \
            Box(6.0, 6.5, COVER_Z - BOSS_Z0, align=C_MIN3)
BR_Z = R_P + M_P + 1.0                                   # the centre bridge stays clear of the pinion's tips
hb = pod + shell
hb += Pos(-1.0, -7.0, -41.5) * Box(BEAM_X[0] + 1.0 + 0.5, 14.0, 41.5 - BR_Z, align=C_MIN3)     # centre bridge, pod to beam
hb += Pos(BEAM_X[0], -10.0, -RAIL_L / 2 - 1) * Box(BEAM_X[1] - BEAM_X[0], 20.0, RAIL_L + 2, align=C_MIN3)   # rail beam
for sy in (1, -1):                                       # the beam's end tabs out to the side walls
    tz0 = RAIL_L / 2 - 2.0 if sy > 0 else -RAIL_L / 2 - 1
    hb += Pos(BEAM_X[0], 9.0 if sy > 0 else -HY + T_SKIN - 0.5, tz0) * Box(BEAM_X[1] - BEAM_X[0], HY - T_SKIN + 0.5 - 9.0, 3.0, align=C_MIN3)
cover_zone = Pos(HX0 - 1, -HY - 1, COVER_Z) * Box(F_X - HX0 + 2, 2 * HY + 2, 20, align=C_MIN3) + \
    Pos(POD_X0 - 1, -POD_Y - 1, COVER_Z_POD) * Box(HX0 - POD_X0 + 1, 2 * POD_Y + 2, 20, align=C_MIN3)
cover = (head + pod) & cover_zone
tongue = Pos(HX0 - 6.0, -BACK_CUT_Y + 0.3, COVER_Z_POD) * Box(7.2, 2 * (BACK_CUT_Y - 0.3), COVER_Z - COVER_Z_POD, align=C_MIN3)
                                                         # (6 mm of it stands on the pod cap behind the head: one piece)
cover += tongue                                          # closes the back wall's opening above the pod
hb -= cover_zone
hb = sts3215_seat(hb, SF, screw_plate=False, horn_tab=False)
hb -= Pos(-37.0, -12.8, 10.0) * Box(37.0 + 1.1, 25.6, 40.0, align=C_MIN3)     # the servo slides in from +z (cover off)
hb -= Pos(POD_X0 - 1.0, -1.0, -18.2) * Box(4.5, 11.0, 8.2, align=C_MIN3)      # bus cable out the back
hb -= Pos(BEAM_X[0] - 1, 0, 0) * Rot(0, 90, 0) * Cylinder(2.6, 10.0, align=(Align.CENTER, Align.CENTER, Align.MIN))  # pin bushing
for hx, hy in STS3215["horn_holes"]:                     # driver access to the pinion's 4 horn screws
    hb -= Pos(BEAM_X[0] - 1, -hy, hx) * Rot(0, 90, 0) * Cylinder(3.0, 10.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
RAIL_HOLES = [-((int(RAIL_L // 15) - 1) * 15) / 2 + i * 15 for i in range(int(RAIL_L // 15))]
for z in RAIL_HOLES:                                     # M2 tapped holes under the rail's counterbores
    hb -= Pos(BEAM_X[0] + 1.0, 0, z) * Rot(0, 90, 0) * Cylinder(0.8, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
COVER_SCREWS = [(bx + 3.0 * d, sy * (HY - T_SKIN - 3.25)) for bx, d in BOSSES for sy in (1, -1)] + \
    [(-24.0, sy * (POD_Y - 2.0)) for sy in (1, -1)]
for cx, cy in COVER_SCREWS:                              # 6 x M3 countersunk: pilot in the body, clearance + sink in the cover
    top = HZ if cx > HX0 else POD_ZT
    hb -= Pos(cx, cy, top - 12.0) * Cylinder(1.25, 12.1, align=(Align.CENTER, Align.CENTER, Align.MIN))
    cover -= Pos(cx, cy, top - 3.0) * Cylinder(1.7, 3.1, align=(Align.CENTER, Align.CENTER, Align.MIN))
    cover -= Pos(cx, cy, top - 1.5) * Cone(1.7, 3.3, 1.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
wrist += Pos(LW, 0, -18.5) * hb
parts["wrist"] = yaw(frame(P4, PHI3) * wrist)
parts["gripper_cover"] = gf(cover)
parts["servo_gripper"] = gf(SF * SERVO)

# pinion on the horn (4 x M3), a 5 mm dowel pressed into its front turning in the beam's bushing
phi = math.degrees(G0) + G                               # pinion angle from the fingers touching
pin_loc = Location(Plane(origin=(X_P0, 0, 0), x_dir=(0, math.cos(math.radians(phi)), math.sin(math.radians(phi))), z_dir=(1, 0, 0)))
pinion = spur_gear(M_P, Z_P, PIN_T, tip_clearance=0.35, backlash=0.1)
pinion -= Pos(0, 0, -0.1) * Cylinder(3.1, 0.6, align=(Align.CENTER, Align.CENTER, Align.MIN))       # horn hub
for hx, hy in STS3215["horn_holes"]:
    pinion -= Pos(hx, hy, -0.1) * Cylinder(1.6, PIN_T + 0.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
pinion -= Pos(0, 0, PIN_T - 4.0) * Cylinder(2.5, 4.1, align=(Align.CENTER, Align.CENTER, Align.MIN))   # dowel, press fit
parts["pinion"] = gf(pin_loc * pinion)
parts["pinion_dowel"] = gf(pin_loc * Pos(0, 0, PIN_T - 4.0) * Cylinder(2.5, 4.0 + (BEAM_X[1] - X_P0 - PIN_T) - 0.5,
                                                                    align=(Align.CENTER, Align.CENTER, Align.MIN)))
parts["linear_rail"] = gf(Location(Plane(origin=(BEAM_X[1], 0, 0), x_dir=(0, 0, 1), z_dir=(1, 0, 0))) * mgn_rail(RAIL_L, "MGN7"))


def jaw_parts(s):
    """the +z jaw at jaw centre s (its rack above the pinion); the -z jaw is this turned 180 deg about x"""
    g2 = s - S_MIN                                       # its finger's contact face
    j = Pos(CAR_TOP, -10.5, s - 11.25) * BX(4.0, CON_Y[1] + 10.5, 22.5, align=(Align.MIN, Align.MIN, Align.MIN))   # carriage plate
    j += Pos(X_P0, CON_Y[0], s - 11.25) * BX(CAR_TOP + 4.0 - X_P0, CON_Y[1] - CON_Y[0], 22.5, align=(Align.MIN, Align.MIN, Align.MIN))
    rk = rack(M_P, N_RACK * math.pi * M_P, PIN_T, RACK_H, backlash=0.1)
    j += Location(Plane(origin=(X_P0 + PIN_T / 2, R_P + RACK_H - M_P, s + C_RACK), x_dir=(0, 0, 1), z_dir=(0, -1, 0))) * rk
    j += Pos(CAR_TOP + 4.0 - 0.01, -NECK_Y, s - 11.25) * Box(F_X + 0.6 - CAR_TOP - 4.0 + 0.5, 2 * NECK_Y, 22.5, align=C_MIN3)   # neck
    blk = Pos(F_X + 0.6, -JW / 2, g2 + 0.5) * rounded_box(XF + 7.0 - F_X - 0.6, JW, FINGER["base_w"] + 3.0, 3.0,
                                                           vertical_only=False, align=C_MIN3)    # the jaw block outside
    blk -= Pos(XF, -CH0, g2 - 1.0) * Box(7.1, 2 * CH0, FINGER["base_w"] + 1.5, align=C_MIN3)   # the finger's base seats in it
    j += blk
    for zf in (0.3, 0.7):                                # 2 x M3 through cheeks and finger
        j -= Pos(XF + 3.5, -JW / 2 - 1, g2 + FINGER["base_w"] * zf) * Rot(-90, 0, 0) * Cylinder(1.6, JW + 2, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for cz in (-4.0, 4.0):                               # 4 x M2 into the carriage, with driver access from the front
        for cy in (-6.0, 6.0):
            j -= Pos(CAR_TOP - 0.1, cy, s + cz) * Rot(0, 90, 0) * Cylinder(1.2, 4.2, align=(Align.CENTER, Align.CENTER, Align.MIN))
            j -= Pos(CAR_TOP + 4.0, cy, s + cz) * Rot(0, 90, 0) * Cylinder(2.5, XF - CAR_TOP, align=(Align.CENTER, Align.CENTER, Align.MIN))
    car = Location(Plane(origin=(BEAM_X[1], 0, s), x_dir=(0, 0, 1), z_dir=(1, 0, 0))) * mgn_carriage("MGN7")
    fin = Location(Plane(origin=(XF, 0, g2), x_dir=(0, 0, 1), z_dir=(-1, 0, 0))) * FIN
    return j, car, fin


FIN = edge_break(fin_ray_finger(**FINGER, side_bolt=True), 0.5)          # (static shape: broken once, in its own frame)
TURN = Rot(180, 0, 0)
ja, ca, fa = jaw_parts(S_JAW)
for tag, T in (("right", Location()), ("left", TURN)):   # (gripper +z = world -y at yaw 0: the right jaw)
    parts[f"jaw_{tag}"] = gf(T * ja)
    parts[f"carriage_{tag}"] = gf(T * ca)
    parts[f"finger_{tag}"] = gf(T * fa)
LOAD_G = (XF + 40.0, 0.0, 0.0)                           # the test object (24.8 mm, 0.1 mm clear of each finger), axis along y
parts["test_object"] = gf(Pos(*LOAD_G) * Rot(90, 0, 0) * Cylinder(12.4, 38.0))

# ---- wiring: the servo bus, plug to plug ---------------------------------------------------------------------------
PORT_IN, PORT_OUT = -4.5, 4.5           # the two bus sockets under each case (joint-frame y)


def chain_route(p_from, phi_from, p_to, phi_link, length):
    """out-socket of the servo at p_from (held by the link at phi_from) -> down to the cable level -> the joint axis ->
    along the next link -> the in-socket of the servo at its far end"""
    w = lambda o, ph, p: tuple(ywp(pt(o, ph, p)))
    return [w(p_from, phi_from, (-14.1, PORT_OUT, -45.0)), w(p_from, phi_from, (-14.1, PORT_OUT, CABLE_Z)),
            w(p_from, phi_link, (0.0, 0.0, CABLE_Z)), w(p_from, phi_link, (30.0, 0.0, CABLE_Z)),
            w(p_from, phi_link, (38.0, 0.0, CABLE_ON)), w(p_from, phi_link, (length - 48.0, 0.0, CABLE_ON)),   # on the underside
            w(p_from, phi_link, (length - 40.0, 0.0, CABLE_Z)), w(p_from, phi_link, (length - 26.0, 0.0, CABLE_Z)),
            w(p_from, phi_link, (length - 14.1, PORT_IN, CABLE_Z)), w(p_from, phi_link, (length - 14.1, PORT_IN, -45.0))]


ARC_R, ARC_Z = 48.0, 84.0
j2_in = pt(P2, PHI0, (-14.1, PORT_IN, -45.0))
a0, a1 = math.degrees(math.atan2(BASE_CABLE[1], BASE_CABLE[0])), math.degrees(math.atan2(ARC_R, j2_in.X)) + Q1
n_arc = max(2, int(abs(a1 - a0) / 15) + 1)
arc = [(ARC_R * math.cos(math.radians(a0 + (a1 - a0) * k / n_arc)), ARC_R * math.sin(math.radians(a0 + (a1 - a0) * k / n_arc)), ARC_Z)
       for k in range(n_arc + 1)]
WIRE_ROUTES = {
    "power_cable": [(-78.0, 0, 30.0), (-50.0, 0, 30.0), (-50.0, -47.0, 30.0), (-50.0, -47.0, 22.0), (-32.0, -47.0, 22.0)],
    "servo_cable_1": [(-14.1, -32.0, 25.5), (-14.1, PORT_IN, 25.5), (-14.1, PORT_IN, 30.0)],
    "servo_cable_2": [(-14.1, PORT_OUT, 30.0), (-14.1, PORT_OUT, 25.5), (-14.1, BASE_CABLE[1], 25.5), (*BASE_CABLE, 25.5),
                      (*BASE_CABLE, ARC_Z)] + arc[1:-1] +
                   [tuple(ywp(Vector(j2_in.X, ARC_R, ARC_Z))), tuple(ywp(Vector(j2_in.X, j2_in.Y + 2.5, ARC_Z))),
                    tuple(ywp(Vector(j2_in.X, j2_in.Y + 2.5, j2_in.Z))), tuple(ywp(j2_in))],
    "servo_cable_3": chain_route(P2, PHI0, P3, PHI1, L2),
    "servo_cable_4": chain_route(P3, PHI1, P4, PHI2, L3),
    "servo_cable_5": [tuple(ywp(pt(P4, PHI2, (-14.1, PORT_OUT, -45.0)))), tuple(ywp(pt(P4, PHI2, (-14.1, PORT_OUT, CABLE_Z)))),
                    *[tuple(ywp(pt(P4, PHI3, q))) for q in ((0.0, 0.0, CABLE_Z), (35.5, 4.5, CABLE_Z), (35.5, 4.5, -32.6),
                                                             (LW - 45.0, 4.5, -32.6))]],
}
for n, r in WIRE_ROUTES.items():
    parts[n] = cable(r, od=3.5 if n == "power_cable" else CABLE_OD, bend_r=3.0)


def tie(o, ph, x):
    """the tie at x along the link: through its slot pair, round the web between them and the cable on the face"""
    pl = frame(o, ph) * Location(Plane(origin=(x, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)))
    w, t = TIE_WEB
    return yaw(pl * zip_tie(Plane.XY, [("circle", (0.0, CABLE_ON), CABLE_OD / 2), ("rect", (-w, LINK_FACE), (w, LINK_FACE + t))],
                            head_at=(10.0, CABLE_ON - 3.0)))          # (the head beside the cable, against the face)


parts["zip_tie_upper_arm"] = tie(P2, PHI1, TIE1)
parts["zip_tie_forearm"] = tie(P3, PHI2, TIE2)
parts["zip_tie_base"] = Pos(0, 0, BASE_TIE_Z) * zip_tie(Plane.XY, [("circle", BASE_CABLE, CABLE_OD / 2),
                                                                     ("rect", (BASE_CABLE[0] - TIE_WEB[0], PED_Y - TIE_WEB[1]), (BASE_CABLE[0] + TIE_WEB[0], PED_Y))],
                                                       head_at=(BASE_CABLE[0] + 10.0, BASE_CABLE[1] + 3.0))

# ---- finish: outside edges broken, last, after every cut ------------------------------------------------------------

# ---- declarations ----------------------------------------------------------------------------------------------------
INTENT = "mechanism"
BOUGHT_SERVOS = list(SERVOS)
CABLES = list(WIRE_ROUTES)
PURCHASED = BOUGHT_SERVOS + CABLES + ["ballast", "barrel_jack", "bus_adapter", "test_object", "zip_tie_upper_arm", "zip_tie_forearm", "zip_tie_base",
                                     "linear_rail", "carriage_right", "carriage_left", "pinion_dowel"] + \
    [f"foot_{k}" for k in range(6)]
PLACEHOLDER = {"bus_adapter": "envelope only (36 x 30 x 12): a USB serial-bus servo adapter board, size ASSUMED",
               "barrel_jack": "envelope only: a 5.5 x 2.1 mm panel barrel jack, size ASSUMED"}
MATERIALS = {**{n: "PETG" for n in ("base", "turret", "upper_arm", "forearm", "wrist", "gripper_cover", "pinion", "jaw_right", "jaw_left")},
             "finger_right": "TPU 95A", "finger_left": "TPU 95A", "linear_rail": "steel", "carriage_right": "steel", "carriage_left": "steel",
             "pinion_dowel": "steel", "ballast": "steel", "test_object": "steel", **{f"foot_{k}": "rubber" for k in range(6)}}
MASSES = {**{n: 55 for n in BOUGHT_SERVOS}, "bus_adapter": 15, "barrel_jack": 8, "linear_rail": 0.15 * RAIL_L, "carriage_right": 9,
          "carriage_left": 9}                                 # MGN7: rail ~150 g/m, MGN7H carriage ~9 g (ASSUMED, catalogue-typical)
COLORS = {**{n: "#e9e7e2" for n in ("base", "turret", "upper_arm", "forearm", "wrist", "gripper_cover")},
          "jaw_right": "#3b3f45", "jaw_left": "#3b3f45",
          "finger_right": "#f07c1e", "finger_left": "#f07c1e", "pinion": "#3b3f45", "linear_rail": "#8d949c", "carriage_right": "#8d949c",
          "carriage_left": "#8d949c", "pinion_dowel": "#8d949c",
          "ballast": "#5b6168", "test_object": "#9aa3ad", "power_cable": "#202020",
          **{n: "#3b3f45" for n in CABLES if n != "power_cable"}, **{f"foot_{k}": "#1c1c1c" for k in range(6)}}
JOINS = [["ballast", "base", "glue (contact adhesive in the pocket)"], ["barrel_jack", "base", "screw thread (panel nut on the tab)"],
         ["bus_adapter", "base", "glue (double-sided foam tape)"], ["test_object", "finger_right", "press fit (gripped between the fin-ray fingers)"],
         *[[f"foot_{k}", "base", "glue (self-adhesive rubber foot)"] for k in range(6)],
         *[[s, h, "press fit (slid into the U-holder under its lips)"] for s, h in
           (("servo_yaw", "base"), ("servo_shoulder", "turret"), ("servo_elbow", "upper_arm"), ("servo_wrist", "forearm"), ("servo_gripper", "wrist"))],
         ["turret", "servo_yaw", "screw thread (4 x M3 self-tapping into the horn)"],
         *[[l, s, "screw thread (4 x M3 into the horn, 4 into the passive horn)"] for l, s in
           (("upper_arm", "servo_shoulder"), ("forearm", "servo_elbow"), ("wrist", "servo_wrist"))],
         ["pinion", "servo_gripper", "screw thread (4 x M3 into the horn)"], ["pinion_dowel", "pinion", "press fit (5 mm dowel)"],
         ["linear_rail", "wrist", "screw thread (9 x M2 into the beam)"],
         ["gripper_cover", "wrist", "screw thread (6 x M3 countersunk into pilot holes)"],
         *[[f"carriage_{t}", "linear_rail", "press fit (linear-guide carriage captive on its rail)"] for t in ("right", "left")],
         *[[f"jaw_{t}", f"carriage_{t}", "screw thread (4 x M2 into the carriage)"] for t in ("right", "left")],
         *[[f"finger_{t}", f"jaw_{t}", "screw thread (2 x M3 x 30 through the cheeks, with nuts)"] for t in ("right", "left")],
         ["power_cable", "barrel_jack", "weld (soldered)"], ["power_cable", "bus_adapter", "screw thread (screw terminal)"],
         ["servo_cable_1", "bus_adapter", "press fit (3-pin bus plug)"], ["servo_cable_1", "servo_yaw", "press fit (3-pin bus plug)"],
         *[[f"servo_cable_{k}", SERVOS[k - 2], "press fit (3-pin bus plug)"] for k in range(2, 6)],
         *[[f"servo_cable_{k}", SERVOS[k - 1], "press fit (3-pin bus plug)"] for k in range(2, 6)]]
FLEX = ["servo_cable_2", "servo_cable_3", "servo_cable_4", "servo_cable_5"]
FEATURE_PURPOSE = {**{n: [{"d": 3.2, "for": "4 x M3 self-tapping screws into the servo horn / passive horn"},
                           {"d": 6.2, "for": "clearance round the horn's spline hub"}]
                      for n in ("turret", "upper_arm", "forearm")},
                   "wrist": [{"d": 3.2, "for": "4 x M3 into the wrist servo's horn / passive horn"},
                             {"d": 6.2, "for": "clearance round the horn's spline hub"},
                             {"d": 5.2, "for": "bushing: the pinion's 5 mm dowel turns in it (pinion held both sides)"},
                             {"d": 6.0, "for": "driver access to the pinion's 4 horn screws"},
                             {"d": 1.6, "for": "M2 tapped holes for the MGN7 rail"},
                             {"d": 2.5, "for": "pilot holes for the cover's 6 x M3 countersunk screws"},
                             {"at": [0, 0, 0], "for": "the slot in the gripper's front face the jaws' necks run in; the opening at the back where the servo pod meets the head; the servo's slide-in slot under the cover"}],
                   "gripper_cover": [{"d": 3.4, "for": "6 x M3 countersunk screws into the wrist housing"}],
                   "pinion": [{"d": 3.2, "for": "4 x M3 into the gripper servo's horn"},
                              {"d": 6.2, "for": "clearance round the horn's spline hub"},
                              {"d": 5.0, "for": "the 5 mm dowel, pressed in"}],
                   **{f"jaw_{t}": [{"d": 2.4, "for": "4 x M2 into the MGN7 carriage"},
                                   {"d": 5.0, "for": "driver access to the carriage screws"},
                                   {"d": 3.2, "for": "2 x M3 through the cheeks and the finger's base"}] for t in ("right", "left")},
                   **{f"finger_{t}": [{"d": 3.4, "for": "2 x M3 from the jaw's cheeks"},
                                      {"cuts": "all", "for": "fin-ray cells: the open cells between the ribs let the contact flank wrap the object"}]
                      for t in ("right", "left")}}

# joints: the axes in the modelled pose; ranges relative to it
_w = lambda v: tuple(ywp(v))
_ax = lambda: tuple((YAW * Pos(*AX)).position)
GRIPPER = ["servo_gripper", "gripper_cover", "pinion", "pinion_dowel", "linear_rail", "jaw_right", "jaw_left", "carriage_right", "carriage_left", "finger_right", "finger_left",
           "test_object"]
ARM = ["upper_arm", "servo_elbow", "forearm", "servo_wrist", "wrist", *GRIPPER, "zip_tie_upper_arm", "zip_tie_forearm"]
JOINTS = [
    {"name": "yaw", "part": "turret", "axis": [[0, 0, Z1], [0, 0, 1]], "range": [-120, 120], "carry": ["servo_shoulder"] + ARM},
    {"name": "shoulder", "part": "upper_arm", "axis": [_w(P2), _ax()], "range": [-95 - Q2, 30 - Q2], "carry": ARM[1:]},
    {"name": "elbow", "part": "forearm", "axis": [_w(P3), _ax()], "range": [-95 - Q3, 95 - Q3], "carry": ARM[3:-2] + ["zip_tie_forearm"]},
    {"name": "wrist", "part": "wrist", "axis": [_w(P4), _ax()], "range": [-95 - Q4, 95 - Q4], "carry": GRIPPER},
]
_gw = lambda p: tuple((YAW * GF * Pos(*p)).position)
_gd = lambda d: tuple(a - b for a, b in zip(_gw(d), _gw((0, 0, 0))))
_mm_deg = R_P * math.pi / 180.0                          # jaw travel per pinion degree
JOINTS.append({"name": "gripper", "part": "pinion", "axis": [_gw((0, 0, 0)), _gd((1, 0, 0))], "range": [0 - G, G_OPEN - G],
               "carry": ["pinion_dowel"],
               "coupled": [{"part": f"jaw_{t}", "carry": [f"carriage_{t}", f"finger_{t}"],
                            "slide": [sg * _mm_deg * v for v in _gd((0, 0, 1))]} for t, sg in (("right", 1), ("left", -1))]})
GEAR_PAIRS = [("pinion", "jaw_right"), ("pinion", "jaw_left")]
_load_w = Vector(*_gw(LOAD_G))                            # the test object's centre
TORQUE_LIMIT = {j: round(STALL_NM / SAFETY, 3) for j in ("shoulder", "elbow", "wrist", "gripper", "yaw")}
# (half the stall torque; the joint-torque check already carries the 150 g test object, a part of the arm)
SUPPORT = {"feet": [f"foot_{k}" for k in range(6)], "margin": 10}
MOTION = [{"param": "Q2", "range": [-95, 30], "steps": 3}, {"param": "Q3", "range": [-95, 95], "steps": 3},
          {"param": "Q4", "range": [-95, 95], "steps": 3}, {"param": "Q1", "range": [-120, 120], "steps": 3},
          {"param": "G", "range": [0, G_OPEN], "steps": 3}]


TORQUE_SET = 0.3                                         # N m: the gripper servo's firmware torque limit (STS3215 register)
GRIP_N = TORQUE_SET / (2 * R_P / 1000.0)                 # normal force per finger: the pinion drives two racks
GRIP_NEED = PAYLOAD_KG * 9.81 * SAFETY / (2 * 0.5)       # two contacts, mu 0.5 (TPU on a dry part)
OUTPUTS = {"reach_mm": round(math.hypot(_load_w.X, _load_w.Y), 1), "jaw_gap_mm": round(GAP, 1),
           "closes_to_mm": round(2 * (S_MIN - S_MIN), 1), "grip_N": round(GRIP_N, 1),
           "rack_overlap_mm": round(min(S_MIN + C_RACK + N_RACK * math.pi * M_P, -(S_MIN + R_P * (G0 + math.radians(G_OPEN)) + C_RACK)), 1),
           "pinion_stress_stall_MPa": round(gear_bending_stress(M_P, Z_P, PIN_T, STALL_NM, meshes=2), 1)}
REQUIRE = [{"output": "reach_mm", "min": 340, "any": True, "why": "reaches ~350 mm across the desk"},
           {"output": "jaw_gap_mm", "min": 24.9, "max": 25.1, "when": {"G": 0}, "why": "closes on the 25 mm test object"},
           {"output": "jaw_gap_mm", "min": 80, "when": {"G": G_OPEN}, "why": "opens round an 80 mm object"},
           {"output": "closes_to_mm", "max": 0.5, "why": "the fingers meet: picks up thin parts too"},
           {"output": "grip_N", "min": round(GRIP_NEED, 2), "why": "holds the 150 g payload by friction (mu 0.5, safety 2)"},
           {"output": "rack_overlap_mm", "min": 10, "why": "both racks stay in mesh over the whole stroke"},
           {"output": "pinion_stress_stall_MPa", "max": 25, "why": "printed PETG teeth survive the servo's stall torque"}]
ELECTRICAL = {
    "components": {
        # a 12 V 10 A wall adapter at the jack (ELECTRICAL knows batteries only: a 3S pack spans 10.5-12.6 V)
        "psu": {"kind": "supply", "v_out": 12.0, "max_A": 10.0, "burst_A": 12.0, "part": "barrel_jack"},
        "bus_adapter": {"kind": "connector", "cont_A": 10, "burst_A": 12, "part": "bus_adapter"},
        **{s: {"kind": "load", "part": s, "v_in": [6.0, 12.6], "A": 0.2, "max_A": 1.5, "actuator": True} for s in BOUGHT_SERVOS},
    },
    "wires": [
        {"from": "psu", "to": "bus_adapter", "gauge": "20AWG", "length_mm": cable_length(WIRE_ROUTES["power_cable"]),
         "route": WIRE_ROUTES["power_cable"], "cable": "power_cable", "od_mm": 3.5},
        {"from": "bus_adapter", "to": "servo_yaw", "gauge": "20AWG", "length_mm": cable_length(WIRE_ROUTES["servo_cable_1"]),
         "route": WIRE_ROUTES["servo_cable_1"], "cable": "servo_cable_1", "od_mm": CABLE_OD},
        *[{"from": SERVOS[k - 2], "to": SERVOS[k - 1], "gauge": "20AWG", "length_mm": cable_length(WIRE_ROUTES[f"servo_cable_{k}"]),
           "route": WIRE_ROUTES[f"servo_cable_{k}"], "cable": f"servo_cable_{k}", "od_mm": CABLE_OD} for k in range(2, 6)],
        {"from": "bus_adapter", "to": "servo_yaw", "kind": "signal"},
        *[{"from": SERVOS[k - 2], "to": SERVOS[k - 1], "kind": "signal"} for k in range(2, 6)],
    ],
}
BOARDS = {}
BOM = {"servo_*": ("Feetech STS3215 12 V serial-bus servo, with its bus cable", "$14 each"),
       "servo_cable_*": ("3-pin bus cable (comes with each servo)", "$0"),
       "power_cable": ("20 AWG twin lead, 150 mm", "$1"),
       "bus_adapter": ("USB serial-bus servo adapter board (Waveshare class)", "$9"),
       "barrel_jack": ("5.5 x 2.1 mm panel barrel jack, 8 A", "$2"),
       "ballast": ("150 x 8 mm mild steel disc (or 1.1 kg of steel washers)", "$8"),
       "foot_*": ("14 mm self-adhesive rubber foot", "$2 for 8"),
       "zip_tie_*": ("2.5 x 100 mm cable tie", "$2 for 100"),
       "test_object": ("150 g test object (not part of the kit)", "$0"),
       "linear_rail": ("MGN7 rail cut to 136 mm", "$9"),
       "carriage_*": ("MGN7H carriage", "$5 each"),
       "pinion_dowel": ("5 x 14 mm steel dowel pin", "$1"),
       "M2 screws": (17, "M2 x 6 (rail and carriages)", "$2"),
       "M3 countersunk": (6, "M3 x 12 countersunk screws (gripper cover)", "$1"),
       "M3 x 30": (4, "M3 x 30 screws with nuts (fingers)", "$1"),
       "TPU": (1, "about 20 g of TPU 95A filament (fingers)", "$2"),
       "PSU": (1, "12 V 10 A wall adapter, 5.5 x 2.1 plug", "$18"),
       "M3 screws": (40, "M3 x 8 self-tapping screws for the horns", "$4"),
       "PETG": (1, "about 350 g of PETG filament", "$8")}
# bought parts about $146: servos 70, adapter 9, PSU 18, rail + carriages 19, ballast 8, screws 7, jack 2, feet 2, ties 2,
# filament 10
REFERENCES = {"upper_arm": {"like": "SO-100 / SO-101 open-source arm: STS3215 servos in printed holders, forks on both horns"},
              "jaw_right": {"like": "the UMI (Universal Manipulation Interface) gripper: two jaws on one rail moving together, soft fin-ray fingers"},
              "finger_right": {"like": "Festo FinRay / UMI fingers: a TPU wedge whose ribs make it wrap the object"},
              "base": {"like": "hobby desk arms with a weighted base and the yaw servo standing under a turntable"}}
ASSEMBLY = ["base", "ballast", *[f"foot_{k}" for k in range(6)], "barrel_jack", "bus_adapter", "power_cable", "servo_yaw", "servo_cable_1",
            "turret", "servo_shoulder", "servo_cable_2", "zip_tie_base", "upper_arm", "servo_elbow", "servo_cable_3", "zip_tie_upper_arm",
            "forearm", "servo_wrist", "servo_cable_4", "zip_tie_forearm", "wrist", "servo_gripper", "servo_cable_5", "pinion", "pinion_dowel",
            "linear_rail", ["carriage_right", "jaw_right"], ["carriage_left", "jaw_left"], "gripper_cover",   # (each jaw on its
            "finger_right", "finger_left", "test_object"]                    #  carriage on the bench, slid on from +z)
CHOICES = {"joint actuators": {"needs": "~1.5 N m at the shoulder with 150 g at 350 mm (half of stall), position read-back, one cable through 5 joints",
                               "pick": "Feetech STS3215 12 V serial-bus servos (2.94 N m stall, 12-bit encoder, daisy-chained)",
                               "over": "MG996R PWM servos: cheaper but no feedback, a wire per servo and sloppy gears"},
           "gripper drive": {"needs": "parallel jaws (the grip point does not move as it closes), 0-80 mm stroke, a few N of grip, held both sides",
                             "pick": "rack and pinion on the gripper servo, both jaws on one MGN7 rail, TPU fin-ray fingers (like the UMI gripper)",
                             "over": "a jaw swinging on the servo horn: arcs into the part, grips at one line, the horn takes the side load"},
           "power": {"needs": "12 V for the STS3215s, ~6 A when all five move under load", "pick": "12 V 10 A wall adapter on a barrel jack",
                     "over": "a 3S LiPo: portable, but a desk arm needs no battery to charge"}}
IMPROVE = [{"what": "add a wrist roll joint", "why": "with pitch only the gripper cannot turn to an object lying across it", "parts": ["wrist"]},
           {"what": "a lighter gripper (thinner housing walls with ribs, a hollowed pod)",
            "why": "the enclosed gripper leaves the shoulder only 5 % under its limit (1.40 of 1.47 N m): every gram at the tip costs it",
            "parts": ["wrist", "gripper_cover"]},
           {"what": "a slot cover or brush strip on the jaw slot", "why": "the rail and carriages still show through the 8 mm slot and it takes dust",
            "parts": ["wrist"]},
           {"what": "blend the servo pod into the gripper head", "why": "the pod and the head meet at a step: one lofted body would read as one product",
            "parts": ["wrist"]},
           {"what": "a camera on the wrist", "why": "UMI-style learning needs a wrist view of the fingers", "parts": ["wrist"]},
           {"what": "route the bus cable inside the links", "why": "it runs on their undersides and crosses the joints in the open",
            "parts": ["servo_cable_3", "servo_cable_4", "servo_cable_5"]}]
result = Compound(children=list(parts.values()))
