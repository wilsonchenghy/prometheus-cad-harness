# DESIGN SPEC: CORDLESS_DRILL - an 18 V (5S) compact drill / driver whose housing is a styled freeform shell.
# World: x forward (the chuck at +x), y left, z up; the battery's underside on z = 0, the motor axis at z = ZA (200).
#   housing : two PC/ABS clamshell halves split on y = 0. Outer skin = three lofts (barrel, grip, battery foot), each
#             one fair B-spline face, joined by two tangent blends (occ_services/freeblend.united): shell.py. Hollowed
#             to a 2.2 mm wall, with motor cradle ribs, gearbox lug pockets, 7 screw bosses (M3 x through the left
#             half into pilot holes in the right), rear cooling vents, a trigger window, the FWD/REV slot, the LED
#             window and the battery pocket with its two rail grooves. A TPE overmould on the grip's back and sides.
#   drive   : RS-550 class brushed motor (ASSUMED datasheet-typical dims: can 35.8 x 57, shaft 3.175 with a D-flat)
#             -> 2-stage planetary: stage 1 m 0.6 sun 10 / 3 planets 17 / ring 44 (5.4 : 1), stage 2 m 0.7 sun 12
#             (on carrier 1) / 3 planets 18 / ring 48 (5 : 1), total 27 : 1 -> carrier 2 hex-drives the spindle (6000
#             bearing + sintered bushing) -> 3/8-24 thread -> 10 mm keyless chuck -> a 6 mm twist drill.
#   clutch  : the stage-2 ring is free to turn in the case; six 5 mm balls, pushed by six springs in the case's front
#             wall, sit between twelve ridges on its front face. The collar threads on the case's nose and presses the
#             spring plate: more preload, more torque before the ring slips (drive mode at full preload).
#   control : a variable-speed trigger switch (brushed-motor PWM, ASSUMED generic dims) in the top of the grip, its
#             plunger capped by the trigger (7 mm travel), a FWD/REV shuttle through both sides above it.
#   power   : 5S1P 18650 pack (Samsung 25R class: 2.5 Ah, 20 A) slid on from the front on two rails, a spring latch,
#             two blade terminals in the foot; 16 AWG silicone leads up the grip, motor leads under and round the motor,
#             a 5 mm LED in the foot's nose lighting the bit tip.
#   ASSUMED : motor, switch, chuck, terminal block and LED dimensions (datasheet-typical, no STEP checked); cell
#             ratings (25R class); clutch spring rate; motor stall torque 0.5 N m at 18 V.
import math
import os
import sys

from build123d import *
from pcad import *
from boards import board

import step_assembly as _sa

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__import__("pcad").__file__)), "..", "cad_bench",
                                "projects", "cordless_drill"))
import shell as sh  # noqa: E402

C = (Align.CENTER, Align.CENTER, Align.MIN)
ZA = sh.ZA
MOTOR = 0.0          # deg, motor shaft angle (MOTION: the gear train turns)
TRIGGER = 0.0        # mm, trigger pulled in (MOTION 0 .. 7)
FWD = 0.0            # mm, FWD/REV shuttle (+2.5 forward / -2.5 reverse); 0 = centre, the trigger locked


def AX(part):
    """a part built along +Z (the drive axis, z = world x) placed on the motor axis: local x -> world -z, y -> y"""
    return Pos(0, 0, ZA) * Rot(0, 90, 0) * part


def rz(deg, part):
    return Rot(0, 0, deg) * part


# ======================================== motor (RS-550 class, ASSUMED) ===========================================
M_R, M_REAR, M_FRONT = 17.9, -90.0, -33.0          # can radius, rear and front faces (x)
SHAFT_D, SHAFT_END = 3.175, -20.2
motor = Pos(0, 0, M_REAR) * Cylinder(M_R, M_FRONT - M_REAR, align=C)
motor = safe_fillet(motor, motor.edges(), 1.0)
motor += Pos(0, 0, M_FRONT) * Cylinder(6.25, 2.5, align=C)                     # front bearing boss
motor += Pos(0, 0, M_REAR - 4.0) * Cylinder(5.0, 4.0, align=C)                 # rear bushing boss
motor += Pos(0, 0, M_REAR - 5.0) * Cylinder(SHAFT_D / 2, 5.0 + 0.1, align=C)   # shaft stub at the rear
motor += Pos(0, 0, M_FRONT) * Rot(0, 0, MOTOR) * d_shaft(SHAFT_D, SHAFT_END - M_FRONT, flat_depth=0.4, flat_from=4.0)   # the rotor's shaft turns
for s in (1, -1):                                                              # mounting holes, M3 on a 25 PCD
    motor -= Pos(0, s * 12.5, M_FRONT - 5.0) * Cylinder(1.25, 5.1, align=C)
motor = AX(motor)
for s in (1, -1):                                                              # brush terminals at the rear face
    motor += Pos(M_REAR - 3.5, s * 9.0, ZA) * Box(3.6, 0.5, 4.8, align=(Align.MIN, Align.CENTER, Align.CENTER))
    motor -= Pos(M_REAR - 2.5, s * 9.0, ZA) * Rot(90, 0, 0) * Cylinder(0.8, 2.0)

# ======================================== gear train (local: z = world x) =========================================
M1, SUN1, PL1, RING1, W1 = 0.6, 10, 17, 44, 6.0
M2, SUN2, PL2, RING2, W2 = 0.7, 12, 18, 48, 7.5
CD1, CD2 = M1 * (SUN1 + PL1) / 2, M2 * (SUN2 + PL2) / 2
RATIO1, RATIO2 = 1 + RING1 / SUN1, 1 + RING2 / SUN2
RATIO = RATIO1 * RATIO2
GB = dict(backlash=0.05)
th_c1 = MOTOR / RATIO1                                    # carrier 1 (and sun 2)
th_c2 = th_c1 / RATIO2                                    # carrier 2, spindle, chuck
Z_SUN1, Z_PL1, Z_C1, Z_SUN2, Z_PL2, Z_C2 = -26.5, -26.0, -19.7, -17.2, -17.0, -9.3


def gear(part, z, deg=0.0, at=(0.0, 0.0)):
    return AX(Pos(at[0], at[1], z) * rz(deg, part))


sun_1 = spur_gear(M1, SUN1, 6.5, **GB) - Pos(0, 0, -1) * d_bore_cut(SHAFT_D + 0.02, 9.0, 0.4)
sun_1 = gear(sun_1, Z_SUN1, MOTOR)
planet1 = spur_gear(M1, PL1, W1, bore=3.1, **GB)
planet2 = spur_gear(M2, PL2, W2, bore=4.85, **GB)
planets_1, planets_2 = {}, {}
for k in range(3):
    psi1 = th_c1 + 120.0 * k
    a1 = math.radians(psi1)
    planets_1[f"planet_1_{k + 1}"] = gear(planet1, Z_PL1, planet_angle(SUN1, PL1, psi1, MOTOR),
                                          (CD1 * math.cos(a1), CD1 * math.sin(a1)))
    psi2 = th_c2 + 120.0 * k
    a2 = math.radians(psi2)
    planets_2[f"planet_2_{k + 1}"] = gear(planet2, Z_PL2, planet_angle(SUN2, PL2, psi2, th_c1),
                                          (CD2 * math.cos(a2), CD2 * math.sin(a2)))
ring_1 = Pos(0, 0, -26.3) * ring_gear(M1, RING1, 6.4, rim_width=15.55 - (M1 * RING1 / 2 + 1.25 * M1), **GB)
ring_1 = AX(ring_1 + Pos(15.0, 0, -26.3) * Box(2.2, 3.0, 6.4, align=(Align.MIN, Align.CENTER, Align.MIN)))  # key
# stage-2 ring: free to turn in the case (the clutch), twelve ridges on its front face between which the balls sit
R2_OUT, R2_Z0, R2_Z1 = 20.5, -17.9, -8.6
ring_2 = Pos(0, 0, R2_Z0) * ring_gear(M2, RING2, R2_Z1 - R2_Z0, rim_width=R2_OUT - (M2 * RING2 / 2 + 1.25 * M2), **GB)
RIDGE_H = 0.45                                           # the ridges stand this far off the face (the gap to the case is 0.6)
for k in range(12):
    ridge = Rot(0, 0, 15.0 + 30.0 * k) * Pos(18.4, 0, R2_Z1 - (0.9 - RIDGE_H)) * Rot(0, 90, 0) * Cylinder(0.9, 4.0)
    ring_2 += ridge & Pos(0, 0, R2_Z1 - 0.01) * Cylinder(25.0, 2.0, align=C)
ring_2 = AX(rz(180.0 / RING2 if PL2 % 2 == 0 else 0.0, ring_2))   # an even-toothed planet meets the ring half a tooth on

carrier_1 = Pos(0, 0, Z_C1) * Cylinder(12.5, 2.5, align=C)
carrier_1 += Pos(0, 0, Z_SUN2) * spur_gear(M2, SUN2, 7.9, **GB)
for k in range(3):
    carrier_1 += Rot(0, 0, 120.0 * k) * Pos(CD1, 0, -26.5) * Cylinder(1.5, Z_C1 - (-26.5) + 0.1, align=C)
carrier_1 = AX(rz(th_c1, carrier_1))
carrier_2 = Pos(0, 0, Z_C2) * Cylinder(14.5, 3.0, align=C)
carrier_2 -= Pos(0, 0, Z_C2 - 0.1) * extrude(RegularPolygon(8.0 / math.sqrt(3) + 0.05, 6), 3.2)
for k in range(3):
    carrier_2 += Rot(0, 0, 120.0 * k) * Pos(CD2, 0, -17.0) * Cylinder(2.4, Z_C2 - (-17.0) + 0.1, align=C)
carrier_2 = AX(rz(th_c2, carrier_2))

# ======================================== gearbox case, clutch, collar ============================================
CASE_R, NOSE_R = 22.7, 15.0
case = revolve_profile([(15.6, -30.0), (17.6, -30.0), (17.6, -20.5), (CASE_R, -20.5), (CASE_R, 9.0), (NOSE_R, 9.0),
                        (NOSE_R, 34.0), (7.05, 34.0), (7.05, 28.0), (11.0, 28.0), (11.0, 5.0), (13.0, 5.0),
                        (13.0, -4.0), (15.2, -4.0), (15.2, -8.0), (20.7, -8.0), (20.7, -18.0), (15.6, -18.0),
                        (15.6, -30.0)])
for s in (1, -1):                                       # reaction lugs top and bottom (local x = -world z)
    case += Pos(s * (CASE_R - 1.0), 0, -16.0) * Box(3.3, 6.0, 8.0, align=(Align.MIN if s > 0 else Align.MAX, Align.CENTER, Align.MIN))
case -= Pos(15.6 - 0.05, 0, -27.0) * Box(1.75, 3.1, 8.0, align=(Align.MIN, Align.CENTER, Align.MIN))   # ring 1 key
BALL_R, BALL_PCD = 2.5, 19.0
BALL_ANG = [30.0 + 60.0 * k for k in range(6)]
for a in BALL_ANG:
    case -= Rot(0, 0, a) * Pos(BALL_PCD, 0, -8.1) * Cylinder(2.6, 17.2, align=C)  # ball + spring bores
case = AX(case)
# the motor plate: screwed to the motor's face first (from the front, the case not yet on), the case's tube spigots onto it
motor_plate = Cylinder(17.6, 3.0, align=C) - Cylinder(6.6, 3.0, align=C)
motor_plate += Cylinder(15.55, 3.5, align=C) - Cylinder(6.6, 3.5, align=C)       # the spigot inside the case's tube
for s in (1, -1):
    motor_plate -= Pos(0, s * 12.5, 0) * Cylinder(1.7, 5.0, align=C)
motor_plate = AX(Pos(0, 0, -33.0) * motor_plate)
BALL_Z = R2_Z1 + BALL_R                                  # ball centre: on the ring face between two ridges
balls = {f"ball_{k + 1}": AX(Rot(0, 0, a) * Pos(BALL_PCD, 0, BALL_Z) * Sphere(BALL_R)) for k, a in enumerate(BALL_ANG)}
SPRING_Z0, SPRING_Z1 = BALL_Z + BALL_R, 9.0
spring_part = compression_spring(0.7, 4.2, SPRING_Z1 - SPRING_Z0, turns=6)
springs = {f"spring_{k + 1}": AX(Rot(0, 0, a) * Pos(BALL_PCD, 0, SPRING_Z0) * spring_part) for k, a in enumerate(BALL_ANG)}
spring_plate = AX(Pos(0, 0, 9.0) * (Cylinder(22.4, 2.0, align=C) - Cylinder(15.3, 2.0, align=C)))
collar = revolve_profile([(15.1, 11.5), (22.4, 11.5), (22.4, 14.2), (24.0, 14.2), (24.6, 16.0), (24.6, 28.0),
                          (23.0, 30.0), (15.1, 30.0)])
for k in range(24):                                                            # grip ribs
    collar += Rot(0, 0, 7.5 + 15.0 * k) * Pos(24.6, 0, 17.0) * Box(1.6, 2.2, 10.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
collar = AX(collar)

# ======================================== spindle, bearing, chuck, bit ============================================
spindle = Pos(0, 0, Z_C2) * extrude(RegularPolygon(8.0 / math.sqrt(3), 6), 3.0)
spindle += Pos(0, 0, Z_C2 + 3.0) * Cylinder(7.0, 3.3, align=C)                # collar on the bearing's inner race
spindle += Pos(0, 0, -3.0) * Cylinder(5.0, 37.0, align=C)
spindle += Pos(0, 0, 34.0) * threaded_rod(9.525, 12.0, 25.4 / 24)             # 3/8-24 UNF, modelled: it drives the chuck
spindle -= Pos(0, 0, 40.0) * Cylinder(1.25, 6.1, align=C)                      # M5 LH retaining screw pilot (in the chuck)
spindle = AX(rz(th_c2, spindle))
bearing = AX(Pos(0, 0, -3.0) * ball_bearing("6000"))
bushing = AX(Pos(0, 0, 28.0) * tube(14.1, 10.05, 6.0))
CH0, CH1 = 34.5, 96.0
JAW_ANG = 12.0
chuck_body = revolve_profile([(4.7625, 34.5), (13.0, 36.0), (13.0, 84.0), (8.5, 96.0), (3.3, 96.0), (3.3, 46.0),
                              (4.7625, 46.0)])
jaw = Pos(0, 0, 0) * Cylinder(2.4, 34.0, align=C)
jaw = safe_fillet(jaw, jaw.edges().group_by(Axis.Z)[0], 0.8)
jaws, jaw_cut = {}, []
JAW_TIP = 95.0
for k in range(3):
    # each jaw slides along an axis leaning JAW_ANG in toward the centre line; its tip face meets the bit at r 3
    tip_r = 3.0 + 2.4 / math.cos(math.radians(JAW_ANG)) - 8.0 * math.tan(math.radians(JAW_ANG))   # a gripping face 8 long
    loc = Rot(0, 0, 120.0 * k) * Pos(tip_r, 0, JAW_TIP) * Rot(0, -JAW_ANG, 0) * Pos(0, 0, -34.0)
    j = loc * jaw
    j -= Pos(0, 0, 0) * Cylinder(3.0, 200.0, align=C)                         # its face round the bit's shank
    j = j & Pos(0, 0, 40.0) * Cylinder(12.6, JAW_TIP - 40.0, align=C)               # inside the body
    jaws[f"jaw_{k + 1}"] = j
    jaw_cut.append(loc * Pos(0, 0, -10.0) * Cylinder(2.45, 60.0, align=C))     # its bore: it bears on the walls
for jc in jaw_cut:
    chuck_body -= jc
chuck_sleeve = revolve_profile([(13.05, 38.0), (16.2, 38.0), (17.0, 40.0), (17.0, 78.0), (15.0, 86.0), (13.05, 86.0)])
for k in range(18):
    chuck_sleeve += Rot(0, 0, 10.0 + 20.0 * k) * Pos(16.8, 0, 44.0) * Box(1.4, 2.6, 30.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
BIT_D, BIT_Z0, BIT_FLUTE, BIT_TIP = 6.0, 62.0, 112.0, 168.0


def _twist_bit():
    """a 6 mm two-flute twist drill: the shank, a 30 deg helix (lofted sections, each turned), a 118 deg point"""
    r = BIT_D / 2
    prof = Circle(r) - Pos(0, 1.65 * r, 0) * Circle(1.05 * r) - Pos(0, -1.65 * r, 0) * Circle(1.05 * r)
    lead = math.pi * BIT_D / math.tan(math.radians(30.0))
    n = 40
    secs = []
    for i in range(n + 1):
        z = BIT_FLUTE + (BIT_TIP - BIT_FLUTE) * i / n
        secs.append(Pos(0, 0, z) * Rot(0, 0, 360.0 * (z - BIT_FLUTE) / lead) * prof.face())
    flutes = loft(secs)
    shank = Pos(0, 0, BIT_Z0) * Cylinder(r, BIT_FLUTE - BIT_Z0 + 0.5, align=C)
    shank = safe_fillet(shank, shank.edges().group_by(Axis.Z)[0], 0.5)
    point = Pos(0, 0, BIT_TIP - r * math.tan(math.radians(31.0))) * Cone(r + 0.01, 0.0, r * math.tan(math.radians(31.0)) + 0.01, align=C)
    body = flutes & (Pos(0, 0, BIT_FLUTE) * Cylinder(r + 0.1, BIT_TIP - BIT_FLUTE - r * math.tan(math.radians(31.0)), align=C) + point)
    return shank + body


bit = _sa.memo(("drill_bit", 2, BIT_D, BIT_Z0, BIT_FLUTE, BIT_TIP), _twist_bit)
chuck_body, chuck_sleeve = AX(rz(th_c2, chuck_body)), AX(rz(th_c2, chuck_sleeve))
jaws = {n: AX(rz(th_c2, j)) for n, j in jaws.items()}
bit = AX(rz(th_c2, bit))
motor_screws = {f"screw_motor_{i + 1}": AX(Pos(0, s * 12.5, -29.5) * socket_head_screw("M3", 7, thread="pilot"))
                for i, s in enumerate((1, -1))}

# ======================================== trigger, switch, FWD/REV ================================================
# grip frame: s down the grip, u forward across it, y left (shell.gpt); GL = a part placed in that frame (local x = u,
# y = y, z = -s)
GL = sh.GRIP_LOC
SW_S, SW_U, SW_Y = (35.0, 64.0), (-17.5, 8.0), 10.0
switch = Pos((SW_U[0] + SW_U[1]) / 2, 0, -(SW_S[0] + SW_S[1]) / 2) * Box(SW_U[1] - SW_U[0], 2 * SW_Y, SW_S[1] - SW_S[0])
switch = safe_fillet(switch, switch.edges(), 1.2)
switch -= Pos(SW_U[1] + 0.1, 0, -49.0) * Rot(0, -90, 0) * Cylinder(2.7, 13.0, align=C)   # plunger bore
for yy in (5.0, -5.0):                                                         # quick-connect tabs, top and bottom
    switch += Pos(-12.0, yy, -SW_S[0]) * Box(4.8, 0.8, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    switch += Pos(-12.0, yy, -SW_S[1]) * Box(4.8, 0.8, 4.0, align=(Align.CENTER, Align.CENTER, Align.MAX))
switch += Pos(-2.0, 0, -SW_S[1]) * Box(2.0, 0.8, 3.0, align=(Align.CENTER, Align.CENTER, Align.MAX))   # LED tab
switch = GL * switch
TRIG_S = (38.0, 62.0)
trig_prof = Spline((17.0, -37.5), (27.0, -36.5), (34.5, -38.5), tangents=((1, 0), (0.6, -1)))
trig = make_face(Wire([Line((17.0, -63.0), (17.0, -37.5)), trig_prof,
                       Spline((34.5, -38.5), (30.5, -50.0), (34.5, -62.0)),
                       Line((34.5, -62.0), (17.0, -63.0))]))
trigger = extrude(Plane.XZ * trig, amount=6.5, both=True)
trigger = safe_fillet(trigger, [e for e in trigger.edges().filter_by(Axis.Y, reverse=True) if e.center().X > 22.0], 1.5)   # the finger face's edges
trigger += Pos(SW_U[1] - 4.0, 0, -49.0) * Rot(0, 90, 0) * Cylinder(2.5, 17.0 - (SW_U[1] - 4.0) + 0.5, align=C)  # plunger
trigger = GL * Pos(-TRIGGER, 0, 0) * trigger
FWD_S, FWD_U = 29.5, 14.0
_fx, _, _fz = sh.gpt(FWD_S, FWD_U)
FWD_HW = round(sh.half_width(sh.skin(), _fx, _fz), 2)                        # the skin's half width there
fwd_lever = Pos(FWD_U, FWD, -FWD_S) * Box(7.0, 2 * FWD_HW - 2.0, 5.0)
fwd_lever = safe_fillet(fwd_lever, fwd_lever.edges().filter_by(Axis.Y), 1.5)
for s in (1, -1):                                                            # the buttons: 2 mm proud each side, so
    btn = Pos(FWD_U, FWD + s * FWD_HW, -FWD_S) * Box(10.0, 4.0, 8.0)          # pushing one in by 2.5 puts the other out
    fwd_lever += safe_fillet(btn, btn.edges().filter_by(Axis.Y), 1.5)
fwd_lever = GL * fwd_lever

# ======================================== battery pack (5S1P 18650) ===============================================
PACK = [(-87.0, 10.0, 66.0, 0.0, 34.0, 5.0, 8.0),
        (-84.0, 30.0, 66.0, 0.0, 34.0, 5.0, 8.0),
        (-76.0, 37.0, 66.0, 0.0, 34.0, 5.0, 8.0),
        (30.0, 37.5, 66.0, 0.0, 34.0, 5.0, 8.0),
        (42.0, 32.0, 66.0, 0.0, 34.0, 5.0, 8.0),
        (47.0, 14.0, 66.0, 0.0, 34.0, 5.0, 8.0)]
PACK_TOP = sh.FOOT_Z0 - 0.5
LATCH_BTN = (44.0, 0.0, 50.0)                            # the release button's centre (in a recess in the pack's nose)
TONGUE = (-67.5, 43.0, 25.6, 75.0)                       # x0, x1, half width, top
RAIL = (29.1, 70.3, 73.2)                                # half width over the rails, bottom, top
LATCH_X = 10.0                                           # the latch, on the tongue's roof
CELL_X = [-64.0, -45.0, -26.0, -7.0, 12.0]
CELL_Z = 15.0


def _pack_case():
    out = sh.loft_along(PACK, sh.FOOT_F, n=20)
    out = out & Pos(0, 0, 0) * Box(400, 200, PACK_TOP, align=(Align.CENTER, Align.CENTER, Align.MIN))
    inner = sh.loft_along(sh.shrink(PACK, 2.2), sh.FOOT_F, n=20, s_range=(-84.5, 44.5))
    inner = inner & Pos(0, 0, 2.2) * Box(400, 200, PACK_TOP - 2.2 - 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    out = out - inner
    x0, x1, hw, top = TONGUE
    tongue = Pos((x0 + x1) / 2, 0, PACK_TOP - 0.1) * Box(x1 - x0, 2 * hw, top - PACK_TOP + 0.1, align=C)
    tongue += Pos((x0 + x1) / 2, 0, RAIL[1]) * Box(x1 - x0, 2 * RAIL[0], RAIL[2] - RAIL[1], align=C)
    tongue = safe_fillet(tongue, tongue.edges().filter_by(Axis.X), 0.6)
    hollow = Pos((x0 + x1) / 2, 0, PACK_TOP - 2.2) * Box(x1 - x0 - 6.0, 2 * hw - 4.0, top - PACK_TOP, align=C)   # closed both ends
    for yy in (7.0, -7.0):                                                      # the blades' slots, rear face
        tongue -= Pos(x0 - 0.1, yy, 69.0) * Box(14.0, 2.0, 7.0, align=(Align.MIN, Align.CENTER, Align.CENTER))
    tongue -= Pos(LATCH_X, 0, top - 2.5) * Box(8.0, 14.0, 5.0, align=C)       # the latch's window
    out = out + tongue - hollow
    out -= Pos(*LATCH_BTN) * Box(9.0, 17.0, 11.0, align=C)                     # the release button's recess
    return out


pack_case = _sa.memo(("drill_pack", 8, repr(PACK), PACK_TOP, TONGUE, RAIL, LATCH_X, LATCH_BTN), _pack_case)
cells = {f"cell_{i + 1}": Pos(x - 9.2, 32.6, CELL_Z - 9.2) * Rot(90, 0, 0) * board("cell_18650") for i, x in enumerate(CELL_X)}
# nickel strips joining the cells in series (alternate ends), and the pack's two terminal clips in the tongue
strips = {}
for i in range(4):
    yy = 32.85 if i % 2 == 0 else -32.85
    strips[f"strip_{i + 1}"] = Pos((CELL_X[i] + CELL_X[i + 1]) / 2, yy, CELL_Z) * Box(26.0, 0.3, 7.0)
pack_clips = {f"pack_clip_{n}": Pos(TONGUE[0] + 3.0, yy, 69.0) * (Box(9.0, 3.0, 7.0, align=(Align.MIN, Align.CENTER, Align.CENTER))
                                                                   - Pos(-1.0, 0, 0) * Box(8.0, 0.8, 6.3, align=(Align.MIN, Align.CENTER, Align.CENTER)))
              for n, yy in (("pos", 7.0), ("neg", -7.0))}                     # a U: the foot's blade slides between its legs
# the pack's own leads leave from nickel tabs folded up off the two end cells' free ends
tabs = {"tab_neg": Pos(CELL_X[0], -32.85, 7.0) * Box(7.0, 0.3, 22.5, align=C),
        "tab_pos": Pos(CELL_X[4], 32.85, 7.0) * Box(7.0, 0.3, 22.5, align=C)}
pack_latch = Pos(LATCH_X, 0, 70.2) * Box(7.0, 12.0, 6.8, align=C)               # rises 2.0 into the foot's notch
pack_latch += Pos(LATCH_X + 3.0, 0, 70.2) * Box(9.0, 10.0, 2.4, align=(Align.MIN, Align.CENTER, Align.MIN))   # the spring arm
# (the release button on the pack's nose pulls the latch down through a lever inside: drawn as the button alone)
pack_button = edge_break(Pos(LATCH_BTN[0] + 1.0, 0, LATCH_BTN[2]) * Box(4.0, 16.0, 10.0, align=C), 1.0)   # 0.5 below the recess's mouth

# ======================================== housing (cached: the blends take minutes) ===============================
TERM = (-79.0, -68.0)                                    # terminal block, x span (at the pocket's rear wall)
POCKET = (-68.6, 60.0)
SCREWS = [(-84.0, ZA + 22.5), (-84.0, ZA - 22.5), (-38.0, ZA + 22.5), (-3.0, ZA - 28.5),
          tuple(sh.gpt(85.0, 14.0)[0::2]), (-64.0, 84.0), (16.0, 87.0)]
LED_DIR = (math.cos(math.radians(45)), 0.0, math.sin(math.radians(45)))  # aimed at the bit's tip
_hit = sh.skin_hit(sh.skin(), (30.0, 0.0, 80.0), LED_DIR)
LED_AT = tuple(round(_hit[i] - 7.0 * LED_DIR[i], 3) for i in range(3))   # the lens's face flush with the skin
OVERMOLD_T = 1.6                                         # TPE outer face over the skin
OM_GAP = 0.5      # its inner face off the skin: the check meshes curved faces to ~0.2 mm, and a bond line closer reads as overlap
HOUSING_KEY = ("drill_housing", 15, repr(SCREWS), POCKET, TERM, LED_AT, SW_S, SW_U, SW_Y, TRIG_S, FWD_S, FWD_U,
               repr(sh.BARREL), repr(sh.GRIP), repr(sh.FOOT), CASE_R, OVERMOLD_T)


def _housing():
    outer = sh.skin()
    barrel_in = sh.loft_along([r for r in sh.shrink(sh.BARREL, sh.WALL) if r[0] >= -97.0] +
                              [(22.0, 25.0 - sh.WALL, 26.0 - sh.WALL, -27.0 + sh.WALL, -0.5, 2.3, 2.4)], sh.BARREL_F, n=22)
    grip_in = sh.loft_along(sh.shrink(sh.GRIP, sh.WALL), sh.GRIP_F, n=10, s_range=(6.0, 132.0))
    foot_in = sh.loft_along(sh.shrink(sh.FOOT, sh.WALL), sh.FOOT_F, n=20)
    foot_in = foot_in & Pos(0, 0, 76.5) * Box(400, 200, 100, align=C)          # floor over the battery pocket
    shell_ = outer - barrel_in - grip_in - foot_in
    # ribs: the motor cradled at three stations, the gearbox case held by its lugs (the reaction torque)
    inner = barrel_in
    adds = []
    for x in (-86.0, -62.0, -40.0):
        rib = Pos(x, 0, ZA) * Box(1.6, 60.0, 70.0) & inner
        rib -= Pos(x, 0, ZA) * Rot(0, 90, 0) * Cylinder(M_R + 0.15, 4.0)
        rib -= Pos(x, 0, ZA - M_R + 1.0) * Box(4.0, 16.0, 16.0, align=(Align.CENTER, Align.CENTER, Align.MAX))   # the motor leads pass under
        for s in (1, -1):
            rib -= Pos(x, s * 22.0, ZA - 1.0) * Box(4.0, 10.0, 14.0)                    # ... and up the sides
        adds.append(rib)
    for x in (-16.85, -7.15):                                                   # either end of the case's lugs
        rib = Pos(x, 0, ZA) * Box(1.6, 60.0, 70.0) & inner
        rib -= Pos(x, 0, ZA) * Rot(0, 90, 0) * Cylinder(CASE_R + 0.15, 4.0)
        adds.append(rib)
    for s in (1, -1):                                                           # and either side: the reaction torque
        blk = Pos(-12.0, 0, ZA + s * (CASE_R + 3.0)) * Box(8.1, 14.0, 6.0) & inner
        blk -= Pos(-12.0, 0, ZA + s * (CASE_R + 1.0)) * Box(8.2, 6.1, 7.4)
        blk -= Pos(-12.0, 0, ZA) * Rot(0, 90, 0) * Cylinder(CASE_R + 0.15, 10.0)
        adds.append(blk)
    for (x, z) in SCREWS:
        adds.append(Pos(x, 0, z) * Rot(90, 0, 0) * Cylinder(3.6, 120.0) & outer)
    shell_ = shell_.fuse(*adds)
    # cuts
    cuts = [Pos(0, 0, ZA) * Rot(0, 90, 0) * Pos(0, 0, -16.5) * Cylinder(CASE_R + 0.2, 40.0, align=C),   # case + spigot
            Pos(-20.0, 0, ZA) * Rot(0, 90, 0) * Cylinder(17.8, 14.0)]                                  # stage-1 tube
    for z in (-10.5, -5.25, 0.0, 5.25, 10.5):                                   # rear vents, both sides: slots
        slot = Pos(-81.0, 0, ZA + z) * Rot(90, 0, 0) * extrude(SlotOverall(16.0 - abs(z) * 0.3, 2.4), 40.0, both=True)
        cuts.append(slot - Pos(-81.0, 0, ZA + z) * Box(30.0, 34.0, 4.0))
    cuts.append(GL * Pos(24.0, 0, -(TRIG_S[0] + TRIG_S[1]) / 2) * Box(32.0, 15.0, TRIG_S[1] - TRIG_S[0] + 5.0))   # trigger
    cuts.append(GL * Pos(FWD_U, 0, -FWD_S) * Box(10.6, 80.0, 8.6))                                   # FWD/REV slot
    cuts.append(Plane(origin=LED_AT, z_dir=LED_DIR) * Cylinder(3.2, 30.0, align=C))                # LED window
    pocket = Pos((POCKET[0] + POCKET[1]) / 2, 0, sh.FOOT_Z0 - 2.0) * Box(POCKET[1] - POCKET[0], 2 * 26.0, 75.5 - sh.FOOT_Z0 + 2.0, align=C)
    pocket += Pos((POCKET[0] + POCKET[1]) / 2, 0, 70.0) * Box(POCKET[1] - POCKET[0], 2 * 29.5, 3.5, align=C)
    pocket += Pos(LATCH_X, 0, 75.0) * Box(8.0, 13.0, 2.6, align=C)    # the latch's notch
    cuts.append(pocket)
    cuts.append(Pos(TERM[0] - 0.3, 0, sh.FOOT_Z0 - 2.0) * Box(TERM[1] - TERM[0] + 1.0, 25.0, 15.0, align=(Align.MIN, Align.CENTER, Align.MIN)))  # terminal block recess
    cuts.append(Pos(-73.5, 0, 75.0) * Box(6.0, 18.0, 6.0, align=C))           # the leads up out of the terminal block
    shell_ = shell_.cut(*cuts)
    # screws: clearance + counterbore from the left, a pilot in the right
    left = shell_ & Pos(0, 100, 0) * Box(600, 200, 600)
    right = shell_ & Pos(0, -100, 0) * Box(600, 200, 600)
    seats = []
    for (x, z) in SCREWS:
        yw = sh.half_width(outer, x, z)
        y_seat = yw - 3.6
        left -= Pos(x, 0, z) * Rot(-90, 0, 0) * Cylinder(1.75, 200.0, align=C)
        left -= Pos(x, y_seat, z) * Rot(-90, 0, 0) * Cylinder(3.1, 50.0, align=C)
        right -= Pos(x, 0, z) * Rot(90, 0, 0) * Cylinder(1.25, sh.half_width(outer, x, z) - 1.2, align=C)
        seats.append((x, y_seat, z, yw))
    halves = []
    for h in (left, right):
        so = sorted(h.solids(), key=lambda q: -q.volume)
        if len(so) > 1:                                  # a rib cut loose by a notch would float: say so
            print(f"housing: {len(so) - 1} loose piece(s) dropped, {sum(q.volume for q in so[1:]):.0f} mm3")
        halves.append(so[0])
    return Compound(children=halves), seats


def _overmold():
    outer = sh.skin()
    grow = lambda d: [(s, a + d, ut + d, ub - d, uc, nu, nd) for s, a, ut, ub, uc, nu, nd in sh.GRIP]
    big = sh.loft_along(grow(OVERMOLD_T), sh.GRIP_F, n=12, s_range=(50.0, 88.0))   # between the two blends
    big -= sh.loft_along(grow(OM_GAP), sh.GRIP_F, n=12)     # 0.1 off the skin (a bond line)
    band = Box(68.0, 80.0, 44.0)
    band = GL * Pos(-34.0, 0, -69.0) * fillet(band.edges().filter_by(Axis.Y), 12.0)   # the back and the sides, rounded corners
    return big & band


def _bumper():
    """a TPE bumper over the barrel's rear dome (it takes the knocks when the drill is put down on its back)"""
    outer = sh.skin()
    big = sh.loft_along([(x, a + 2.2, ut + 2.2, ub - 2.2, uc, nu, nd) for x, a, ut, ub, uc, nu, nd in sh.BARREL],
                        sh.BARREL_F, n=26)                                     # (sampled as the skin is: an even wall)
    big -= sh.loft_along([(x, a + 0.9, ut + 0.9, ub - 0.9, uc, nu, nd) for x, a, ut, ub, uc, nu, nd in sh.BARREL], sh.BARREL_F, n=26)
    cut = Pos(-94.0, 0, ZA) * Rot(0, -10.0, 0) * Box(30.0, 120.0, 120.0, align=(Align.MAX, Align.CENTER, Align.CENTER))
    return (big & cut) - outer - hs


hs, SEATS = _sa.memo(HOUSING_KEY, lambda: (lambda r: (r[0], r[1]))(_housing()), disk=True)
housing_l, housing_r = (hs.solids()[0], hs.solids()[1]) if len(hs.solids()) == 2 else (hs, None)
if housing_l.center().Y < 0:
    housing_l, housing_r = housing_r, housing_l
overmold = _sa.memo(("drill_overmold", 12, OVERMOLD_T, HOUSING_KEY), _overmold, disk=True)
bumper = _sa.memo(("drill_bumper", 8, OVERMOLD_T, HOUSING_KEY), _bumper, disk=True)
case_screws = {}
for i, (x, y_seat, z, yw) in enumerate(SEATS):
    L = max(l for l in (8, 10, 12, 16, 20, 25, 30, 35, 40, 45) if l <= y_seat + yw - 3.0)
    case_screws[f"screw_case_{i + 1}"] = along(socket_head_screw("M3", L, thread="pilot"), "+Y", (x, y_seat, z))

# terminal block (two 6.3 mm blades pointing forward into the pack's tongue) and the LED
# a moulded two-pole block (glass-filled nylon): the body rounded R1, a divider rib between the poles, the two
# brass 6.3 x 0.8 blades out of its front, their solder tails out of its back
term_block = Pos(TERM[0], 0, sh.FOOT_Z0 + 0.5) * Box(TERM[1] - TERM[0], 24.0, 12.0, align=(Align.MIN, Align.CENTER, Align.MIN))
term_block -= Pos(TERM[1] - 2.0, 0, sh.FOOT_Z0 + 0.5 + 7.0) * Box(2.5, 13.0, 4.0, align=(Align.MIN, Align.CENTER, Align.CENTER))   # the gap round the blades
term_block = edge_break(term_block, 1.0)
term_block += Pos(TERM[1] - 2.0, 0, sh.FOOT_Z0 + 0.5 + 7.0) * Box(2.0, 1.6, 4.0, align=(Align.MIN, Align.CENTER, Align.CENTER))    # the divider rib
for yy in (7.0, -7.0):
    term_block += Pos(TERM[1] - 2.0, yy, 69.0) * Box(11.4, 0.8, 6.3, align=(Align.MIN, Align.CENTER, Align.CENTER))
    term_block += Pos(TERM[0] - 3.0, yy, 69.0) * Box(3.5, 0.8, 3.0, align=(Align.MIN, Align.CENTER, Align.CENTER))        # solder tails
led = Plane(origin=LED_AT, z_dir=LED_DIR) * (Pos(0, 0, -5.0) * Cylinder(2.5, 7.6, align=C) + Pos(0, 0, 2.6) * Sphere(2.5)
                                             + Pos(0, 0, -5.0) * Cylinder(2.9, 1.0, align=C))
led_lens = Plane(origin=LED_AT, z_dir=LED_DIR) * Pos(0, 0, 5.2) * Cylinder(3.15, 2.0, align=C)

parts = {"housing_l": housing_l, "housing_r": housing_r, "overmold": overmold, "bumper": bumper, **case_screws,
         "motor": motor, **motor_screws, "motor_plate": motor_plate, "gearbox_case": case, "ring_1": ring_1, "ring_2": ring_2,
         "sun_1": sun_1, **planets_1, "carrier_1": carrier_1, **planets_2, "carrier_2": carrier_2,
         **balls, **springs, "spring_plate": spring_plate, "collar": collar, "spindle": spindle, "bearing": bearing,
         "bushing": bushing, "chuck_body": chuck_body, "chuck_sleeve": chuck_sleeve, **jaws, "bit": bit,
         "switch": switch, "trigger": trigger, "fwd_lever": fwd_lever,
         "pack_case": pack_case, **cells, **strips, **tabs, **pack_clips, "pack_latch": pack_latch, "pack_button": pack_button,
         "term_block": term_block, "led": led, "led_lens": led_lens}
parts = {k: v for k, v in parts.items() if v is not None}

# ======================================== wiring ==================================================================
# 16 AWG silicone (OD 2.6) for the power leads, a 2 x 26 AWG pair (OD 2.0) for the LED. Each route is checked against
# the CAD (ELECTRICAL) and modelled as a part along the same points.
OD_P, OD_L = 2.6, 2.0
gp = sh.gpt
LED_BACK = tuple(LED_AT[i] - 5.5 * LED_DIR[i] for i in range(3))
ROUTES = {}
for n, sy in (("pos", 1.0), ("neg", -1.0)):
    ROUTES[f"bat_{n}"] = [(-73.5, sy * 7.0, 75.6), (-73.5, sy * 7.0, 78.3), (-46.0, sy * 5.0, 78.3), gp(110.0, -15.0, sy * 5.0),
                          gp(74.0, -15.0, sy * 5.0), gp(69.5, -12.0, sy * 5.0), gp(68.2, -12.0, sy * 5.0)]
    ROUTES[f"mot_{n}"] = [gp(30.8, -12.0, sy * 5.0), gp(27.5, -12.0, sy * 5.0), gp(22.0, -14.0, sy * 5.0),
                          (-74.0, sy * 5.0, 177.5), (-80.0, sy * 20.0, 192.0), (-92.5, sy * 19.5, 199.0),
                          (-92.2, sy * 10.6, 200.0)]
    ROUTES[f"pack_{n}"] = ([(CELL_X[0], -31.4, 28.2), (CELL_X[0], -28.0, 34.0), (-62.0, -7.0, 56.0), (-60.0, -7.0, 64.4)] if n == "neg" else
                           [(CELL_X[4], 31.4, 28.2), (CELL_X[4], 28.0, 34.0), (-20.0, 20.0, 45.0), (-58.0, 7.0, 58.0), (-58.0, 7.0, 64.4)])
ROUTES["led"] = [gp(67.2, -2.0, 0.0), gp(70.0, -2.0, 0.0), gp(76.0, 6.0, 0.0), gp(116.0, 10.0, 0.0), (12.0, 0.0, 79.5),
                 (LED_BACK[0] - 3.0, 0.0, LED_BACK[2] + 0.2), LED_BACK]
# each hop's two conductors are one cable part (and one ELECTRICAL wire: the pair carries the current out and back)
cables = {"cable_led": cable(ROUTES["led"], OD_L)}
for hop in ("bat", "mot", "pack"):
    cables[f"cable_{hop}"] = Compound(children=[cable(ROUTES[f"{hop}_pos"], OD_P), cable(ROUTES[f"{hop}_neg"], OD_P)])
parts.update(cables)

# ======================================== how it is held, driven, powered ========================================
I_STALL_ = 32.0                                     # A, motor stall at 18 V (ASSUMED)
EFF_ = 0.92 ** 2                                    # two planetary stages
T_STALL_ = 0.5                                       # N m, motor stall at 18 V (ASSUMED)
GEARS = ["sun_1", *planets_1, "carrier_1", *planets_2, "carrier_2"]
JOINS = [["bumper", "housing_l", "overmoulded (TPE bonded in the mould)"], ["bumper", "housing_r", "overmoulded (TPE bonded in the mould)"],
         ["overmold", "housing_l", "overmoulded (TPE bonded in the mould)"], ["overmold", "housing_r", "overmoulded (TPE bonded in the mould)"],
         ["motor", "housing_l", "press fit (clamped in the rib cradles between the halves)"],
         ["motor", "housing_r", "press fit (clamped in the rib cradles between the halves)"],
         ["gearbox_case", "housing_l", "press fit (lugs captured in the rib pockets)"],
         ["gearbox_case", "housing_r", "press fit (lugs captured in the rib pockets)"],
         ["ring_1", "gearbox_case", "press fit (keyed)"], ["gearbox_case", "motor_plate", "press fit (spigot; clamped between the housing ribs)"],
         ["ring_2", "gearbox_case", "press fit (clutch: detents in its ridges; slips past them over the set torque)"],
         ["sun_1", "motor", "press fit (D-flat)"], ["carrier_1", "ring_1", "press fit (centred by its planets, thrust face on ring 1)"],
         *[[p_, "carrier_1", "press fit (turns on its pin)"] for p_ in planets_1],
         *[[p_, "carrier_2", "press fit (turns on its pin)"] for p_ in planets_2],
         ["carrier_2", "spindle", "press fit (hex)"],
         *[[b_, "gearbox_case", "press fit (in its bore, on its spring)"] for b_ in balls],
         *[[sp_, "gearbox_case", "press fit (in its bore)"] for sp_ in springs],
         ["spring_plate", "gearbox_case", "press fit (keyed, floats on the springs)"],
         ["collar", "gearbox_case", "press fit (threaded on the nose, detented)"],
         ["chuck_body", "spindle", "press fit (3/8-24 thread + M5 left-hand screw)"],
         ["chuck_sleeve", "chuck_body", "press fit"], *[[j_, "chuck_body", "press fit (jaw thread)"] for j_ in jaws],
         ["bit", "jaw_1", "press fit (clamped by the jaws)"],
         ["switch", "housing_l", "press fit (located in housing ribs)"], ["switch", "housing_r", "press fit (located in housing ribs)"],
         ["trigger", "switch", "snap-fit (on the switch plunger)"], ["fwd_lever", "housing_l", "snap-fit (detented shuttle)"],
         ["term_block", "housing_l", "press fit (in its pocket)"], ["term_block", "housing_r", "press fit (in its pocket)"],
         ["led", "housing_l", "press fit (in its boss)"], ["led_lens", "housing_l", "glue"],
         ["pack_case", "housing_l", "snap-fit (rails + spring latch)"], ["pack_latch", "pack_case", "snap-fit (spring latch)"],
         ["pack_button", "pack_case", "snap-fit"],
         *[[c_, "pack_case", "press fit (cell cradle)"] for c_ in cells],
         *[[st_, f"cell_{i + 1}", "weld (spot-welded nickel)"] for i, st_ in enumerate(strips)],
         *[[st_, f"cell_{i + 2}", "weld (spot-welded nickel)"] for i, st_ in enumerate(strips)],
         ["cable_bat", "term_block", "weld (soldered)"], ["cable_bat", "switch", "press fit (6.3 quick-connects)"],
         ["cable_mot", "switch", "press fit (6.3 quick-connects)"], ["cable_mot", "motor", "weld (soldered to the brush tabs)"],
         ["cable_led", "switch", "weld (soldered)"], ["cable_led", "led", "weld (soldered)"],
         ["tab_neg", "cell_1", "weld (spot-welded)"], ["tab_pos", "cell_5", "weld (spot-welded)"],
         ["cable_pack", "tab_neg", "weld (soldered)"], ["cable_pack", "tab_pos", "weld (soldered)"],
         ["cable_pack", "pack_clip_pos", "weld (soldered)"], ["cable_pack", "pack_clip_neg", "weld (soldered)"]]
ROOT = "housing_l"
GEAR_PAIRS = [("sun_1", p_) for p_ in planets_1] + [(p_, "ring_1") for p_ in planets_1] + \
             [("carrier_1", p_) for p_ in planets_2] + [(p_, "ring_2") for p_ in planets_2]
DRIVE = [{"name": "motor to bit", "path": ["motor", "sun_1", "planet_1_1", "carrier_1", "planet_2_1", "carrier_2", "spindle",
                                            "chuck_body", "jaw_1", "bit"], "torque_Nm": T_STALL_, "ratio": RATIO}]
MOTION = [{"param": "MOTOR", "range": [0.0, 40.0], "steps": 3, "unit": "deg"},
          {"param": "TRIGGER", "range": [0.0, 7.0], "steps": 2, "unit": "mm"}]
def _pair(hop, frm, to, kind="power"):
    return {"from": frm, "to": to, "gauge": "16AWG", "kind": kind, "length_mm": cable_length(ROUTES[f"{hop}_pos"]),
            "route": ROUTES[f"{hop}_pos"], "cable": f"cable_{hop}", "od_mm": OD_P,
            "through": ["pack_case"] if hop == "pack" else ["housing_l", "housing_r"]}


ELECTRICAL = {
    "components": {
        "battery": {"kind": "battery", "part": "cell_1", "cells": 5, "chem": "liion", "capacity_mAh": 2500, "c_cont": 8.0,
                    "c_burst": 40.0},                    # 25R class: 20 A continuous, 100 A for a few seconds
        "pack_terminals": {"kind": "connector", "part": "term_block", "cont_A": 30.0, "burst_A": 60.0},
        "switch": {"kind": "esc", "part": "switch", "v_in": [10.0, 22.0], "channels": 1, "cont_A": 20.0, "burst_A": 40.0},
        "motor": {"kind": "motor", "part": "motor", "max_A": I_STALL_, "avg_A": 9.0},
        "led": {"kind": "load", "part": "led", "v_in": [14.0, 21.0], "A": 0.02},
        "pot_5v": {"kind": "regulator", "part": "switch", "v_in": [10.0, 22.0], "v_out": 5.0, "max_A": 0.02, "eff": 0.5},
        "speed_pot": {"kind": "load", "part": "switch", "v_in": [4.5, 5.5], "A": 0.0005},   # the trigger's wiper, in the switch
    },
    "wires": [_pair("pack", "battery", "pack_terminals"), _pair("bat", "pack_terminals", "switch"),
              _pair("mot", "switch", "motor", "phase"),
              {"from": "switch", "to": "led", "gauge": "26AWG", "length_mm": cable_length(ROUTES["led"]), "route": ROUTES["led"],
               "cable": "cable_led", "od_mm": OD_L, "through": ["housing_l", "housing_r"]},
              {"from": "switch", "to": "pot_5v", "gauge": "28AWG", "length_mm": 4, "kind": "trace"},
              {"from": "pot_5v", "to": "speed_pot", "gauge": "28AWG", "length_mm": 4, "kind": "trace"},
              {"from": "speed_pot", "to": "switch", "kind": "signal", "length_mm": 8}],
}
# the housing in use: held at the grip, the bit stalled at full clutch (the case's lugs put the reaction torque into the
# ribs) while the user leans 150 N on it
STRUCTURE = [{"part": "housing_l+housing_r", "material": {"E": 2300.0, "yield": 50.0},          # PC/ABS
              "fixed": [{"box": [[-62.0, -40.0, 108.0], [-22.0, 40.0, 152.0]]}],
              "loads": [{"at": [-12.0, 0.0, ZA], "r": 26.0, "force": [-150.0, 0.0, 0.0],
                         "moment": [round(T_STALL_ * RATIO * EFF_, 2), 0.0, 0.0]}],
              "safety": 2.0, "max_deflection_mm": 1.0}]
# how it goes together: the gearbox and motor on the bench (the motor screws driven from inside the empty case, then
# the gears dropped in), the pack on its own line; then everything laid into the right half and the left half closed
ASSEMBLY = [["motor_plate", "motor", *motor_screws, "gearbox_case", "ring_1", "sun_1", *planets_1, "carrier_1", "ring_2", *planets_2,
             "carrier_2", "spindle", "bearing", "bushing", *balls, *springs, "spring_plate", "collar", "chuck_body",
             *jaws, "chuck_sleeve", "bit"],
            ["pack_case", *cells, *strips, *tabs, *pack_clips, "cable_pack", "pack_latch", "pack_button"],
            "housing_r", "term_block", "switch", "trigger", "fwd_lever", "led", "led_lens", "cable_bat", "cable_mot",
            "cable_led", "housing_l", *case_screws, "overmold", "bumper"]
PURCHASED = ["motor", *motor_screws, *case_screws, "bearing", "bushing", *balls, *springs, "switch", *cells, *strips, *tabs,
             *pack_clips, "term_block", "led", "bit", *cables, "chuck_body", "chuck_sleeve", *jaws]
PROCESS = {"housing_l": "molded", "housing_r": "molded", "overmold": "molded", "bumper": "molded", "gearbox_case": "molded", "motor_plate": "sheet", "ring_1": "molded",
           "ring_2": "sintered", "sun_1": "sintered", **{p_: "sintered" for p_ in [*planets_1, *planets_2]},
           "carrier_1": "sintered", "carrier_2": "sintered", "spindle": "turned", "spring_plate": "sheet",
           "collar": "molded", "trigger": "molded", "fwd_lever": "molded", "pack_case": "molded", "pack_latch": "molded",
           "pack_button": "molded", "led_lens": "molded"}
MATERIALS = {"housing_l": "PC/ABS", "housing_r": "PC/ABS", "overmold": "TPE rubber", "bumper": "TPE rubber", "gearbox_case": "PA66-GF30 nylon", "motor_plate": "steel",
             "ring_1": "PA66-GF30 nylon", "ring_2": "sintered steel", "sun_1": "sintered steel", "carrier_1": "sintered steel",
             "carrier_2": "sintered steel", **{p_: "sintered steel" for p_ in [*planets_1, *planets_2]},
             "spindle": "steel", "spring_plate": "steel", "collar": "PA6 nylon", "trigger": "PA6 nylon", "fwd_lever": "PA6 nylon",
             "pack_case": "PC/ABS", "pack_latch": "POM", "pack_button": "PA6 nylon", "led_lens": "clear PC",
             "chuck_body": "steel", "chuck_sleeve": "PA6 nylon", **{j_: "steel" for j_ in jaws}, "bit": "HSS steel (TiN)",
             **{c_: "silicone-jacketed copper" for c_ in cables}}
DENSITY = {"housing_l": 1.15, "housing_r": 1.15, "overmold": 1.1, "bumper": 1.1, "gearbox_case": 1.36, "ring_1": 1.36, "collar": 1.14,
           "trigger": 1.14, "fwd_lever": 1.14, "pack_case": 1.15, "pack_latch": 1.41, "pack_button": 1.14, "led_lens": 1.2,
           "chuck_sleeve": 1.14, "switch": 1.6, "term_block": 2.0, "motor": 4.4, **{c_: 2.6 for c_ in cables}}

# a section for renders (DRILL_SECTION=1): the near half (y < 0) of the gearbox's casings cut away to show the gears
if os.environ.get("DRILL_SECTION") == "1":
    for _n in ("gearbox_case", "ring_1", "ring_2", "motor_plate", "spring_plate", "collar"):
        parts[_n] = parts[_n] & Pos(0, 100.0, 0) * Box(600.0, 200.0, 600.0)

# ======================================== numbers =================================================================
V_NOM, I_STALL, T_STALL, RPM_NL = 18.0, 32.0, T_STALL_, 19000.0       # motor at 18 V (ASSUMED 550-class drill motor)
EFF = 0.92 ** 2                                                    # two planetary stages
OUTPUTS = {"ratio": round(RATIO, 2), "chuck_rpm_no_load": round(RPM_NL / RATIO), "chuck_stall_Nm": round(T_STALL * RATIO * EFF, 1),
           "sun2_root_MPa": round(gear_bending_stress(M2, SUN2, W2, T_STALL * RATIO1 * 0.92, meshes=3), 0),
           "sun1_root_MPa": round(gear_bending_stress(M1, SUN1, W1, T_STALL, meshes=3), 0),
           "trigger_mm": TRIGGER}
COLORS = {"housing_l": "#0f5964", "housing_r": "#0f5964", "overmold": "#25272b", "bumper": "#25272b", "trigger": "#e8742a",
          "fwd_lever": "#25272b", "collar": "#25272b", "chuck_sleeve": "#1c1d20", "chuck_body": "#55585e",
          "bit": "#c9a24a", "pack_case": "#2d3035", "pack_button": "#e8742a", "pack_latch": "#25272b",
          "motor": "#9aa0a6", "gearbox_case": "#3a3d42", "sun_1": "#d9b44a", "carrier_1": "#6b7078", "carrier_2": "#6b7078",
          **{p_: "#c4c8ce" for p_ in [*planets_1, *planets_2]}, "ring_1": "#4a4e55", "ring_2": "#8a8f96", "spindle": "#b8bcc2",
          **{b_: "#e6e8ea" for b_ in balls}, **{sp_: "#b0b4ba" for sp_ in springs}, "motor_plate": "#8d9399", "switch": "#202124", "led_lens": "#f4f4f0",
          "term_block": "#202124", "led": "#fafafa", "spring_plate": "#8d9399",
          **{n: "#2d6fb3" for n in cells}, **{n: "#b8bcc2" for n in case_screws}}
def RENDER_POSE(pose):
    """For pbr_render --numeric: the gear train at another MOTOR angle without running the program again. Every
    turning part moves rigidly about the drive axis; each planet about the axis with its carrier and about its own pin
    (pcad.planet_angle). {"moves": {part: 4x4 from where this run built it}}."""
    import numpy as np

    def place(px, py, deg):                             # local (drive frame) placement -> world 4x4
        a = math.radians(deg)
        m = np.eye(4)
        m[:3, :3] = np.array([[0, 0, 1.0], [0, 1.0, 0], [-1.0, 0, 0]]) @ np.array(
            [[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])
        m[:3, 3] = np.array([0, 0, ZA]) + np.array([[0, 0, 1.0], [0, 1.0, 0], [-1.0, 0, 0]]) @ np.array([px, py, 0.0])
        return m

    def rel(new, old):
        return (new @ np.linalg.inv(old)).tolist()
    m1 = float(pose.get("MOTOR", MOTOR))
    c1, c1_0 = m1 / RATIO1, th_c1
    c2, c2_0 = c1 / RATIO2, th_c2
    moves = {"sun_1": rel(place(0, 0, m1), place(0, 0, MOTOR)), "carrier_1": rel(place(0, 0, c1), place(0, 0, c1_0))}
    for n in ("carrier_2", "spindle", "chuck_body", "chuck_sleeve", *jaws, "bit"):
        moves[n] = rel(place(0, 0, c2), place(0, 0, c2_0))
    for k in range(3):
        for nm, cd, zs, zp, cc, cc0, sun, sun0 in ((f"planet_1_{k + 1}", CD1, SUN1, PL1, c1, c1_0, m1, MOTOR),
                                                   (f"planet_2_{k + 1}", CD2, SUN2, PL2, c2, c2_0, c1, c1_0)):
            pn, po = cc + 120.0 * k, cc0 + 120.0 * k
            new = place(cd * math.cos(math.radians(pn)), cd * math.sin(math.radians(pn)), planet_angle(zs, zp, pn, sun))
            old = place(cd * math.cos(math.radians(po)), cd * math.sin(math.radians(po)), planet_angle(zs, zp, po, sun0))
            moves[nm] = rel(new, old)
    return {"moves": moves}


print("ratio", round(RATIO, 2), "| chuck rpm", round(RPM_NL / RATIO), "| stall N m", round(T_STALL * RATIO * EFF, 1))
result = Compound(children=list(parts.values()))

# ---- system requirements -> parts (CHOICES) ----
CHOICES = {"drive motor and gearbox": {"needs": "drill a 6 mm hole and drive screws: ~10 N m at the chuck, ~500 rpm, a slip clutch",
                                       "pick": "RS-550 brushed motor into a 27:1 two-stage planetary with a ball-detent clutch on the ring",
                                       "over": "brushless: longer run time and life but needs an ESC; spur gears: bulkier at this ratio"},
           "battery": {"needs": "18 V, 20 A bursts at stall, a slide-on pack", "pick": "5S1P 18650 (25R class, 2.5 Ah, 20 A)",
                       "over": "LiPo pouch: higher burst but fragile in a tool; 2P pack: longer run, heavier"}}
