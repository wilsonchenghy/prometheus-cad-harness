"""Compact cycloidal-drive robot joint actuator, ~92 mm OD x 53 mm long.

Frameless BLDC (12-slot / 14-pole stator pressed into the rear housing, magnet rotor on a D-flat on the input shaft)
drives an eccentric shaft with two 6803 eccentric bearings. They carry TWO cycloid discs 180 deg out of phase (the
second disc's profile is turned half a lobe so both mesh), 14 lobes each, against 15 steel ring pins half buried in
the front housing: 14 : 1. Six output pins pressed into the output flange pass through oversize holes in both discs.
The flange runs in a crossed-roller bearing (RA6008-class) clamped by a retainer ring; the front end of the input shaft
runs in a 6801 inside the flange, the rear end in a 6801 in the rear housing. A diametric magnet in the shaft end faces
an AS5047P-class magnetic encoder board in a recess in the back face. Two housing halves: 6 x M2.5 + 2 dowels.

Axis Z; back face z = 0, output face toward +Z. INPUT_ANGLE is the motor (input) angle; the output turns -1/14 of it.
"""
from build123d import *
from pcad import *
import math
import numpy as np
import step_assembly as _sa

# ---------------- parameters ----------------
N_PINS = 15                 # ring pins -> 14 lobes -> 14 : 1
LOBES = N_PINS - 1
PIN_R_CIRCLE = 36.0         # ring-pin pitch radius
PIN_D = 5.0                 # ring pin (hardened dowel) diameter
ECC = 1.5                   # eccentricity
PROFILE_CLR = 0.06          # equidistant profile modification (running clearance at the ring pins)
DISC_T = 5.5
DISC_GAP = 0.5              # between the two discs
N_OUT = 6                   # output pins
OUT_PIN_D = 6.0
OUT_R = 21.0                # output pin pitch radius
HOLE_CLR = 0.05             # radial clearance of the output pin holes beyond pin + 2 e
ECC_BRG = "6803"            # 17 x 26 x 5, one per disc
SHAFT_BRG = "6801"          # 12 x 21 x 5, rear (housing) and front (inside the output flange)
SHAFT_D = 12.0
CRB = (60.0, 76.0, 8.0)     # crossed roller bearing d, D, B  (THK RA6008-class) ASSUMED from catalogue memory
CRB_IN_OD, CRB_OUT_ID = 66.4, 69.6

HOUSING_R = 46.0            # 92 mm OD
STATOR_OD, STATOR_ID, STACK = 72.0, 46.0, 10.0   # frameless 12-slot stator ASSUMED (no vendor STEP)
SLOTS, POLES = 12, 14
AIR_GAP = 0.5
BACK_WALL = 6.4             # back wall thickness at the rim
PCB_RECESS_R, PCB_RECESS_D = 19.0, 4.6
PCB_D, PCB_T = 36.0, 1.6
MAG_D, MAG_T = 6.0, 2.5     # diametric NdFeB encoder magnet
ENC_GAP = 1.0               # chip face to magnet face

HOUSING_SCREW, HS_R, HS_L, N_HS = "M2.5", 41.5, 20.0, 6
RET_SCREW, RS_L, N_RS = "M2.5", 8.0, 6
OUT_TAP, OUT_TAP_R, N_OUT_TAP = "M3", 26.0, 8

INPUT_ANGLE = 0.0           # motor / input shaft angle (deg): swept by MOTION

# ---------------- derived stack (z) ----------------
sb_d, sb_D, sb_w = BEARINGS[SHAFT_BRG]
eb_d, eb_D, eb_w = BEARINGS[ECC_BRG]
Z_RB0 = BACK_WALL                              # rear 6801
Z_RB1 = Z_RB0 + sb_w
BOSS_R, Z_BOSS1 = 15.0, Z_RB1 + 0.5
Z_COLLAR1 = Z_BOSS1                            # shaft collar (rear bearing inner-ring shoulder) inside the seat
Z_ROT0 = Z_BOSS1 + 0.6                         # rotor hub, clear of the bearing boss
Z_ST0 = Z_ROT0                                 # stator stack (rear end turns run outside the rotor web)
Z_ST1 = Z_ST0 + STACK
END_TURN = 2.5
Z_LIP0 = Z_ST1 + END_TURN
Z_SPLIT = Z_LIP0 + 2.0                         # housing split plane
Z_D1 = Z_SPLIT + 0.5                           # disc 1
Z_D2 = Z_D1 + DISC_T + DISC_GAP                # disc 2
Z_PINS1 = Z_D2 + DISC_T + 0.5                  # ring pins end; flange rear face
Z_FL0 = Z_PINS1
Z_CRB0 = Z_FL0 + 2.0                           # housing lip in front of the ring pins (holds their front ends)
Z_FRONT = Z_CRB0 + CRB[2]                      # housing front face
Z_RET1 = Z_FRONT + 2.0                         # retainer ring top
Z_FL1 = Z_RET1 + 3.0                           # flange front face: 3 mm proud of the retainer
Z_FB0 = Z_FL0 + 1.5                            # front 6801 inside the flange
Z_FB1 = Z_FB0 + sb_w
Z_SHAFT0 = Z_RB0 + 0.1                         # shaft rear end (magnet face)
R = PIN_R_CIRCLE
RR = PIN_D / 2
HALF_LOBE = 180.0 / LOBES
HOLE_D = OUT_PIN_D + 2 * ECC + 2 * HOLE_CLR
ROTOR_OR = STATOR_ID / 2 - AIR_GAP
CAV_R = R + 1.0                                # disc cavity: the lobe tips reach R + 0.44 between the pins
PIN_Z0, PIN_Z1 = Z_SPLIT - 1.5, Z_PINS1 + 1.2  # ring pins: full bores at both ends, a groove between
_KEY = repr((N_PINS, R, PIN_D, ECC, PROFILE_CLR, DISC_T, N_OUT, OUT_R, HOLE_CLR, STATOR_OD, STACK, BACK_WALL, Z_SPLIT, Z_FL1))


def memo(name, fn):
    return _sa.memo(("cycloidal_actuator", name, _KEY), fn)

a = INPUT_ANGLE
out_a = -a / LOBES                             # discs and output turn -1/14 of the input
c1 = (ECC * math.cos(math.radians(a)), ECC * math.sin(math.radians(a)))
c2 = (-c1[0], -c1[1])

assert R / (ECC * N_PINS) > 1.0
assert OUT_R + HOLE_D / 2 < R - RR - ECC - 2.0, "output holes must stay inside the lobe roots"
assert OUT_R - HOLE_D / 2 > eb_D / 2 + 2.0


def ring_pin_xy(k):
    t = 2 * math.pi * k / N_PINS
    return R * math.cos(t), R * math.sin(t)


def at_angles(n, r, phase=0.0):
    return [(r * math.cos(math.radians(phase + 360 * k / n)), r * math.sin(math.radians(phase + 360 * k / n)))
            for k in range(n)]


# ---------------- cycloid profile (also used numerically for the mesh check) ----------------
def profile_pts(n=60 * LOBES):
    rc = RR + PROFILE_CLR
    pts = []
    for k in range(n):
        t = 2 * math.pi * k / n
        psi = math.atan2(math.sin((1 - N_PINS) * t), R / (ECC * N_PINS) - math.cos((1 - N_PINS) * t))
        pts.append((R * math.cos(t) - rc * math.cos(t + psi) - ECC * math.cos(N_PINS * t),
                    -R * math.sin(t) + rc * math.sin(t + psi) + ECC * math.sin(N_PINS * t)))
    return pts


PROFILE = profile_pts()


def make_disc(phase_deg, lip_at_back):
    """One cycloid disc in its own frame (centre at the origin, z 0..DISC_T): profile turned phase_deg (half a lobe
    for disc 2), 6803 seat with a 1 mm lip, output-pin holes at the standard angles."""
    face = make_face(Polyline(*PROFILE, close=True))
    disc = Rot(0, 0, phase_deg) * extrude(face, DISC_T)
    seat_z = DISC_T - eb_w if lip_at_back else 0.0
    disc -= Pos(0, 0, seat_z - (0.01 if not lip_at_back else 0)) * Cylinder(eb_D / 2, eb_w + 0.01, align=C_MIN)
    disc -= Cylinder(eb_D / 2 - 1.0, 3 * DISC_T, align=C_CEN)
    for x, y in at_angles(N_OUT, OUT_R):
        disc -= Pos(x, y, 0) * Cylinder(HOLE_D / 2, 3 * DISC_T, align=C_CEN)
    for x, y in at_angles(N_OUT, OUT_R, 30):                        # lightening holes between the pins
        disc -= Pos(x * 1.05, y * 1.05, 0) * Cylinder(3.2, 3 * DISC_T, align=C_CEN)
    return disc


def crossed_roller():
    """Crossed roller bearing, axis Z, z 0..B: inner / outer ring and alternating 45 deg rollers (a visual set)."""
    d, D, B = CRB
    part = tube(CRB_IN_OD, d, B) + tube(D, CRB_OUT_ID, B)
    pr = (CRB_IN_OD + CRB_OUT_ID) / 4
    n = 40
    for k in range(n):
        tilt = 45 if k % 2 else -45
        roller = Rot(0, 0, 360 * k / n) * Pos(pr, 0, B / 2) * Rot(0, 90 + tilt, 0) * Cylinder(0.55, 1.1)
        part = part + roller
    return part


# ---------------- housing_rear: motor half, back wall with encoder recess ----------------
HS_PTS = at_angles(N_HS, HS_R, 0)
HS_HEAD_Z = Z_SPLIT + 6.0 - HS_L                # head bearing face; 6 mm of thread in the front half
DOWEL_PTS = at_angles(2, HS_R, 90)
DOWEL_D = 5.0                                   # ISO 8734 5 x 8 locating dowels across the split
MOUNT_PTS = at_angles(6, 27.0, 0)               # robot-side M3 mounts in the back face
LEAD_PT = (25.0 * math.cos(math.radians(30)), 25.0 * math.sin(math.radians(30)))
PCB_SCREW_PTS = [(12.6, 0.0), (-12.6, 0.0)]
RS_PTS = at_angles(N_RS, 41.5, 30)


def _housing_rear():
    hr = revolve_profile([(PCB_RECESS_R, 0), (HOUSING_R - 1.0, 0), (HOUSING_R, 1.0), (HOUSING_R, Z_SPLIT - 0.6),
                          (HOUSING_R - 0.6, Z_SPLIT), (32.0, Z_SPLIT), (32.0, Z_LIP0), (STATOR_OD / 2, Z_LIP0), (STATOR_OD / 2, Z_ST0),
                          (31.0, Z_ST0), (31.0, BACK_WALL), (BOSS_R, BACK_WALL), (BOSS_R, Z_BOSS1),
                          (sb_D / 2, Z_BOSS1), (sb_D / 2, Z_RB0), (9.0, Z_RB0), (9.0, PCB_RECESS_D),
                          (PCB_RECESS_R, PCB_RECESS_D)])
    for x, y in HS_PTS:
        hr -= Pos(x, y, -0.01) * Cylinder(2.6, HS_HEAD_Z + 0.01, align=C_MIN)                     # counterbore
        hr -= Pos(x, y, 0) * Cylinder(clearance_hole_d(HOUSING_SCREW) / 2, Z_SPLIT + 1, align=C_MIN)
    for x, y in DOWEL_PTS:
        hr -= Pos(x, y, Z_SPLIT - 4.0) * Cylinder(DOWEL_D / 2, 4.01, align=C_MIN)
    for x, y in MOUNT_PTS:
        hr -= Pos(x, y, -0.01) * Cylinder(tap_drill_d("M3") / 2, 4.5, align=C_MIN)
    hr -= Pos(*LEAD_PT, -1) * Cylinder(2.5, BACK_WALL + 2, align=C_MIN)                           # phase-lead exit
    for x, y in PCB_SCREW_PTS:
        hr -= Pos(x, y, PCB_RECESS_D - 0.01) * Cylinder(tap_drill_d("M2") / 2, 3.5, align=C_MIN)
    for k in range(N_PINS):                                                                       # ring-pin rear ends
        x, y = ring_pin_xy(k)
        hr -= Pos(x, y, PIN_Z0) * Cylinder(RR, Z_SPLIT - PIN_Z0 + 0.01, align=C_MIN)
    for zg in (9.0, 13.0, 17.0, 21.0):                                                            # styling grooves on the motor can
        hr -= Pos(0, 0, zg) * tube(2 * HOUSING_R + 2, 2 * (HOUSING_R - 0.5), 1.0, align=C_CEN)
    hr -= Pos(0, -(PCB_RECESS_R + HOUSING_R) / 2, -0.01) * Box(5.0, HOUSING_R - PCB_RECESS_R + 2, 2.6, align=(Align.CENTER, Align.CENTER, Align.MIN))  # encoder cable slot

    return hr


housing_rear = memo("housing_rear", _housing_rear)

# ---------------- housing_front: ring pins, crossed-roller seat ----------------


def _housing_front():
    hf = revolve_profile([(CAV_R, Z_SPLIT), (HOUSING_R - 0.6, Z_SPLIT), (HOUSING_R, Z_SPLIT + 0.6), (HOUSING_R, Z_FRONT - 1.2), (HOUSING_R - 1.2, Z_FRONT),
                          (CRB[1] / 2, Z_FRONT), (CRB[1] / 2, Z_CRB0), (33.0, Z_CRB0), (33.0, Z_PINS1), (CAV_R, Z_PINS1)])
    for k in range(N_PINS):
        x, y = ring_pin_xy(k)
        hf -= Pos(x, y, PIN_Z0) * Cylinder(RR, PIN_Z1 - PIN_Z0, align=C_MIN)
    for x, y in HS_PTS:
        hf -= Pos(x, y, Z_SPLIT - 0.01) * Cylinder(tap_drill_d(HOUSING_SCREW) / 2, 7.0, align=C_MIN)
    for x, y in DOWEL_PTS:
        hf -= Pos(x, y, Z_SPLIT - 0.01) * Cylinder(DOWEL_D / 2, 4.01, align=C_MIN)
    for x, y in RS_PTS:
        hf -= Pos(x, y, Z_FRONT + 0.01) * Cylinder(tap_drill_d(RET_SCREW) / 2, 7.0, align=(Align.CENTER, Align.CENTER, Align.MAX))

    return hf


housing_front = memo("housing_front", _housing_front)
ring_pins = {f"ring_pin_{k + 1}": Pos(*ring_pin_xy(k), PIN_Z0) * Cylinder(RR, PIN_Z1 - PIN_Z0, align=C_MIN) for k in range(N_PINS)}
dowels = {f"dowel_{i + 1}": Pos(x, y, Z_SPLIT - 4.0) * Cylinder(DOWEL_D / 2, 8.0, align=C_MIN) for i, (x, y) in enumerate(DOWEL_PTS)}
housing_screws = {f"screw_housing_{i + 1}": Pos(x, y, HS_HEAD_Z) * Rot(180, 0, 0) * socket_head_screw(HOUSING_SCREW, HS_L, thread="pilot")
                  for i, (x, y) in enumerate(HS_PTS)}

# ---------------- crossed roller + retainer ----------------
CSK_DK, CSK_DEPTH = 4.4, 1.1      # ISO 7046-style M2.5 countersunk head (flush: the output link passes over it)


def csk_screw(length):
    """M2.5 countersunk screw, head top at z = 0, shank down (pilot diameter), hex socket."""
    head = revolve_profile([(0, 0), (CSK_DK / 2, 0), (1.25, -CSK_DEPTH), (0, -CSK_DEPTH)])
    head -= extrude(RegularPolygon(0.8, 6, major_radius=False), -0.9)
    return head + Pos(0, 0, -CSK_DEPTH) * Cylinder(tap_drill_d(RET_SCREW) / 2, length - CSK_DEPTH, align=(Align.CENTER, Align.CENTER, Align.MAX))


def _retainer():
    ret = Pos(0, 0, Z_FRONT) * tube(2 * HOUSING_R - 2.4, 70.0, Z_RET1 - Z_FRONT)
    ret = chamfer(ret.edges().filter_by(GeomType.CIRCLE).group_by(Axis.Z)[-1].sort_by(SortBy.RADIUS)[-1:], 0.8)
    for x, y in RS_PTS:
        ret -= Pos(x, y, 0) * Cylinder(clearance_hole_d(RET_SCREW) / 2, 200, align=C_CEN)
        ret -= Pos(x, y, Z_RET1 + 0.01) * revolve_profile([(0, 0), (CSK_DK / 2 + 0.1, 0), (1.35, -CSK_DEPTH - 0.1), (0, -CSK_DEPTH - 0.1)])
    return ret


crb = memo("crb", lambda: Pos(0, 0, Z_CRB0) * crossed_roller())
retainer = memo("retainer", _retainer)
retainer_screws = {f"screw_retainer_{i + 1}": Pos(x, y, Z_RET1 - 0.05) * csk_screw(RS_L) for i, (x, y) in enumerate(RS_PTS)}

# ---------------- stator + windings (fixed) ----------------
def _stator():
    st = tube(STATOR_OD, STATOR_OD - 10.0, STACK)
    tips = tube(STATOR_ID + 2.0, STATOR_ID, STACK)
    for k in range(SLOTS):
        tips -= Rot(0, 0, 360 * k / SLOTS + 180 / SLOTS) * Pos(STATOR_ID / 2 + 1, 0, STACK / 2) * Box(4, 2.2, STACK + 1)
    st += tips
    for k in range(SLOTS):
        st += Rot(0, 0, 360 * k / SLOTS) * Pos((STATOR_ID / 2 + 1.0 + STATOR_OD / 2 - 5.0 + 0.5) / 2, 0, STACK / 2) * \
            Box(STATOR_OD / 2 - 5.0 + 0.5 - STATOR_ID / 2 - 1.0 + 0.5, 5.0, STACK)
    coil = Pos((24.3 + 30.4) / 2, 0, STACK / 2) * Box(30.4 - 24.3, 9.0, STACK + 2 * END_TURN)
    coil -= Pos((24.3 + 30.4) / 2, 0, STACK / 2) * Box(30.4 - 24.3 + 1, 5.0, STACK)
    return Pos(0, 0, Z_ST0) * st, Pos(0, 0, Z_ST0) * Compound(children=[Rot(0, 0, 360 * k / SLOTS) * coil for k in range(SLOTS)])


stator, windings = memo("stator", _stator)

# ---------------- input shaft (eccentric), rotor, magnets ----------------
Z_LOBE0 = Z_D1 - 0.25
Z_LOBE_MID = Z_D1 + DISC_T + DISC_GAP / 2
Z_LOBE1 = Z_D2 + DISC_T + 0.25
FLAT = 0.6
L_ROT = Z_ST1 - Z_ROT0


def _shaft():
    sh = revolve_profile([(0, Z_SHAFT0), (SHAFT_D / 2, Z_SHAFT0), (SHAFT_D / 2, Z_RB1), (7.5, Z_RB1), (7.5, Z_COLLAR1),
                          (SHAFT_D / 2, Z_COLLAR1), (SHAFT_D / 2, Z_FB1), (0, Z_FB1)])
    sh += Pos(ECC, 0, Z_LOBE0) * Cylinder(eb_d / 2, Z_LOBE_MID - Z_LOBE0, align=C_MIN)
    sh += Pos(-ECC, 0, Z_LOBE_MID) * Cylinder(eb_d / 2, Z_LOBE1 - Z_LOBE_MID, align=C_MIN)
    sh -= Pos(SHAFT_D / 2 - FLAT, -10, Z_SHAFT0 - 1) * Box(10, 20, Z_ST1 - Z_SHAFT0 + 1,        # D-flat, out of the rear
                                                          align=(Align.MIN, Align.MIN, Align.MIN))   # end: the rotor slides on
    sh -= Pos(0, 0, Z_SHAFT0 - 0.01) * Cylinder(MAG_D / 2, MAG_T + 0.01, align=C_MIN)                                   # magnet pocket
    return sh


def _rotor():
    d_hole = Pos(0, 0, Z_ROT0 - 1) * Cylinder(SHAFT_D / 2, L_ROT + 2, align=C_MIN)
    d_hole -= Pos(SHAFT_D / 2 - FLAT, -10, Z_ROT0 - 2) * Box(10, 20, L_ROT + 4, align=(Align.MIN, Align.MIN, Align.MIN))
    ro = Pos(0, 0, Z_ROT0) * (tube(2 * (ROTOR_OR - 2.0), 36.0, L_ROT) + tube(36.0, 17.0, 2.0) + Cylinder(9.0, L_ROT, align=C_MIN))
    ro -= d_hole
    return ro


def _magnets():
    mags = []
    for k in range(POLES):
        seg = Pos(0, 0, Z_ST0) * tube(2 * ROTOR_OR, 2 * (ROTOR_OR - 2.0), STACK)
        seg -= Rot(0, 0, 360 * k / POLES + 180 / POLES) * Pos(ROTOR_OR, 0, Z_ST0 + STACK / 2) * Box(8, 1.2, STACK + 2)
        seg = seg & (Rot(0, 0, 360 * k / POLES) * Pos(ROTOR_OR, 0, Z_ST0 + STACK / 2) * Box(8, 2 * ROTOR_OR * math.sin(math.pi / POLES), STACK + 2))
        mags.append(seg)
    return Compound(children=mags)


input_shaft = Rot(0, 0, a) * memo("shaft", _shaft)
rotor = Rot(0, 0, a) * memo("rotor", _rotor)
rotor_magnets = Rot(0, 0, a) * memo("magnets", _magnets)
encoder_magnet = Rot(0, 0, a) * Pos(0, 0, Z_SHAFT0) * Cylinder(MAG_D / 2, MAG_T, align=C_MIN)

brg_rear = Pos(0, 0, Z_RB0) * ball_bearing(SHAFT_BRG)
brg_front = Pos(0, 0, Z_FB0) * ball_bearing(SHAFT_BRG)

# ---------------- cycloid discs + eccentric bearings ----------------
DISC_1 = memo("disc_1", lambda: make_disc(0.0, lip_at_back=True))
DISC_2 = memo("disc_2", lambda: make_disc(-HALF_LOBE, lip_at_back=False))
disc_1 = Pos(c1[0], c1[1], Z_D1) * Rot(0, 0, out_a) * DISC_1
disc_2 = Pos(c2[0], c2[1], Z_D2) * Rot(0, 0, out_a) * DISC_2
brg_ecc_1 = Pos(c1[0], c1[1], Z_D1 + DISC_T - eb_w) * Rot(0, 0, out_a) * ball_bearing(ECC_BRG)
brg_ecc_2 = Pos(c2[0], c2[1], Z_D2) * Rot(0, 0, out_a) * ball_bearing(ECC_BRG)

# ---------------- output flange, pins, snap ring ----------------
PIN_TOP = Z_FL0 + 6.0


def _flange():
    fl = revolve_profile([(sb_D / 2, Z_FL0), (CRB[0] / 2, Z_FL0), (CRB[0] / 2, Z_FRONT), (33.0, Z_FRONT),
                          (33.0, Z_FL1 - 0.8), (32.2, Z_FL1), (9.0, Z_FL1), (9.0, Z_FB1), (sb_D / 2, Z_FB1)])
    fl -= Pos(0, 0, Z_FL0 + 0.2) * tube(2 * (CRB[0] / 2 + 1), 2 * 28.8, 0.8)                     # snap-ring groove
    for x, y in at_angles(N_OUT, OUT_R):
        fl -= Pos(x, y, Z_FL0 - 0.01) * Cylinder(OUT_PIN_D / 2, PIN_TOP - Z_FL0 + 0.01, align=C_MIN)
    for x, y in at_angles(N_OUT_TAP, OUT_TAP_R, 22.5):
        fl -= Pos(x, y, Z_FL1 + 0.01) * Cylinder(tap_drill_d(OUT_TAP) / 2, 5.0, align=(Align.CENTER, Align.CENTER, Align.MAX))
    return fl


output_flange = Rot(0, 0, out_a) * memo("flange", _flange)
snap_ring = Rot(0, 0, out_a) * Pos(0, 0, Z_FL0 + 0.2) * (tube(64.0, 2 * 28.8, 0.8) -
                                                         Pos(31, 0, 0) * Box(6, 3, 4))
PIN_BOT = Z_D1 + 0.2
output_pins = {f"output_pin_{i + 1}": Rot(0, 0, out_a) * Pos(x, y, PIN_BOT) * Cylinder(OUT_PIN_D / 2, PIN_TOP - PIN_BOT, align=C_MIN)
               for i, (x, y) in enumerate(at_angles(N_OUT, OUT_R))}

# ---------------- encoder board (AS5047P-class) in the back recess ----------------
Z_PCB0 = PCB_RECESS_D - PCB_T
pcb = Pos(0, 0, Z_PCB0) * Cylinder(PCB_D / 2, PCB_T, align=C_MIN)
for x, y in PCB_SCREW_PTS:
    pcb -= Pos(x, y, 0) * Cylinder(1.1, 100, align=C_CEN)
encoder_pcb = pcb
encoder_chip = Pos(0, 0, PCB_RECESS_D) * Box(5.0, 4.4, Z_SHAFT0 - ENC_GAP - PCB_RECESS_D, align=C_MIN)  # TSSOP-14
encoder_conn = Pos(0, -10.5, Z_PCB0) * Box(7.0, 4.25, 2.9, align=(Align.CENTER, Align.CENTER, Align.MAX))  # JST-SH 4P side entry (ASSUMED 7 x 4.25 x 2.9), plug toward the cable slot
pcb_screws = {f"screw_pcb_{i + 1}": Pos(x, y, Z_PCB0) * Rot(180, 0, 0) * socket_head_screw("M2", 5.0, thread="pilot")
              for i, (x, y) in enumerate(PCB_SCREW_PTS)}

parts = {"housing_rear": housing_rear, "housing_front": housing_front, "bearing_retainer": retainer,
         "crossed_roller": crb, "stator": stator, "windings": windings, "input_shaft": input_shaft, "rotor": rotor,
         "rotor_magnets": rotor_magnets, "encoder_magnet": encoder_magnet, "brg_rear": brg_rear, "brg_front": brg_front,
         "cyclo_disc_1": disc_1, "cyclo_disc_2": disc_2, "brg_ecc_1": brg_ecc_1, "brg_ecc_2": brg_ecc_2,
         "output_flange": output_flange, "snap_ring": snap_ring, "encoder_pcb": encoder_pcb,
         "encoder_chip": encoder_chip, "encoder_conn": encoder_conn,
         **ring_pins, **output_pins, **dowels, **housing_screws, **retainer_screws, **pcb_screws}
result = Compound(children=list(parts.values()))

# ---------------- function: mesh clearance, ratio, torque, backlash ----------------
_P = np.array(PROFILE)
_pins = np.array([ring_pin_xy(k) for k in range(N_PINS)])


def _rot(X, deg):
    t = math.radians(deg)
    return X @ np.array([[math.cos(t), math.sin(t)], [-math.sin(t), math.cos(t)]])


def _min_gap(phase, centre):
    W = _rot(_rot(_P, phase), out_a) + np.array(centre)
    A, B = W, np.roll(W, -1, 0)
    AB = B - A
    best = 1e9
    for p in _pins:
        t = np.clip(((p - A) * AB).sum(1) / (AB * AB).sum(1), 0, 1)
        best = min(best, np.hypot(*(A + AB * t[:, None] - p).T).min() - RR)
    return best


RING_GAP = min(_min_gap(0.0, c1), _min_gap(-HALF_LOBE, c2))
OUT_HOLE_GAP = HOLE_D / 2 - OUT_PIN_D / 2 - ECC
MOTOR_PEAK_NM = 0.45        # ASSUMED: 72 x 10 mm 12N14P frameless stator at ~20 A peak (no datasheet)
EFF = 0.85                  # ASSUMED cycloid efficiency
OUT_PEAK_NM = MOTOR_PEAK_NM * LOBES * EFF
# lost motion: each side, the ring-pin clearance over the largest contact moment arm (pitch radius e * z_c), plus the
# output-hole clearance over the output-pin radius
BACKLASH_ARCMIN = math.degrees(2 * PROFILE_CLR / (ECC * LOBES) + 2 * HOLE_CLR / OUT_R) * 60
OUTPUTS = {"input_deg": a, "output_deg": out_a, "ratio": LOBES, "ring_pin_gap_mm": round(RING_GAP, 4),
           "output_hole_gap_mm": round(OUT_HOLE_GAP, 4), "output_peak_Nm": round(OUT_PEAK_NM, 2),
           "backlash_arcmin": round(BACKLASH_ARCMIN, 1)}
OUTPUT_UNITS = {"output_deg": "deg", "input_deg": "deg"}
ACTUATOR_TORQUE = {"INPUT_ANGLE": MOTOR_PEAK_NM}
REQUIRE = [{"output": "ring_pin_gap_mm", "min": 0.02, "max": 0.1, "why": "both discs mesh with every ring pin: touching, never overlapping"},
           {"output": "output_hole_gap_mm", "min": 0.02, "max": 0.1, "why": "output pins roll round their holes without binding"},
           {"output": "ratio", "min": 14, "max": 14, "why": "15 pins / 14 lobes"},
           {"output": "output_peak_Nm", "min": 5.0, "why": "robot joint peak torque"},
           {"output": "backlash_arcmin", "max": 40, "why": "modelled clearances (prototype grind)"}]

# Most of a motor turn (the wobble repeats every 360 / 14 deg of disc turn).
MOTION = {"param": "INPUT_ANGLE", "range": [0, 300], "steps": 6}
# The discs and eccentric bearings orbit AND spin, which no fixed-axis joint expresses: MOTION poses and checks them;
# the rigid joint sweep (output joint + motor coupled at -14x) leaves them out.
FLEX = ["cyclo_disc_1", "cyclo_disc_2", "brg_ecc_1", "brg_ecc_2", "brg_front"]   # brg_front: its rings turn at two speeds
_OUT_SET = ["snap_ring"] + list(output_pins)
JOINTS = [{"name": "output", "part": "output_flange", "axis": [[0, 0, 0], [0, 0, 1]], "range": [0, 360.0 / LOBES],
           "carry": _OUT_SET,
           "coupled": [{"part": ["input_shaft", "rotor", "rotor_magnets", "encoder_magnet"], "rotate": -float(LOBES),
                        "axis": [[0, 0, 0], [0, 0, 1]]}],
           "rating": {"axial_N": 4000, "radial_N": 4000, "moment_Nm": 60}}]   # RA6008-class, derated; ASSUMED
GEAR_PAIRS = [(d, p) for d in ("cyclo_disc_1", "cyclo_disc_2") for p in list(ring_pins) + list(output_pins)]
DRIVE = [{"name": "rotor to eccentric shaft", "path": ["rotor", "input_shaft"], "torque_Nm": MOTOR_PEAK_NM, "ratio": 1}]

FEATURE_PURPOSE = {"housing_rear": [{"d": 5.0, "for": "motor phase-lead exit (3 leads, grommet; leads not modelled)"},
                                    {"d": tap_drill_d("M3"), "for": "6 x M3 robot-side mounting (back face)"},
                                    {"at": [0, -(PCB_RECESS_R + HOUSING_R) / 2, 1.3], "for": "encoder cable slot to the JST-SH plug"}],
                   "cyclo_disc_1": [{"d": 6.4, "for": "lightening / balance holes"}],
                   "cyclo_disc_2": [{"d": 6.4, "for": "lightening / balance holes"}],
                   "output_flange": [{"d": 18.0, "for": "hollow output: cable pass-through and front-bearing access"},
                                     {"d": tap_drill_d(OUT_TAP), "for": "8 x M3 output-link mounting"}]}

ROOT = "housing_rear"
JOINS = [["stator", "housing_rear", "press fit + Loctite 648"], ["windings", "stator", "varnished on the teeth"],
         ["rotor", "input_shaft", "D-flat + Loctite 638"], ["rotor_magnets", "rotor", "bonded (Loctite 326)"],
         ["encoder_magnet", "input_shaft", "bonded in the end pocket"],
         ["brg_rear", "housing_rear", "press fit"], ["brg_rear", "input_shaft", "press fit"],
         ["brg_front", "output_flange", "press fit"], ["brg_front", "input_shaft", "slip fit"],
         ["brg_ecc_1", "input_shaft", "press fit"], ["brg_ecc_2", "input_shaft", "press fit"],
         ["brg_ecc_1", "cyclo_disc_1", "press fit"], ["brg_ecc_2", "cyclo_disc_2", "press fit"],
         ["crossed_roller", "housing_front", "seat + retainer ring"], ["crossed_roller", "output_flange", "shoulder + snap ring"],
         ["snap_ring", "output_flange", "snap ring in groove"],
         ["encoder_chip", "encoder_pcb", "soldered"], ["encoder_conn", "encoder_pcb", "soldered"]] + \
        [[p, "housing_front", "press fit (half-buried)"] for p in ring_pins] + \
        [[p, "output_flange", "press fit"] for p in output_pins] + \
        [[d, "housing_rear", "press fit"] for d in dowels]

PURCHASED = (["crossed_roller", "stator", "windings", "rotor_magnets", "encoder_magnet", "brg_rear", "brg_front",
              "brg_ecc_1", "brg_ecc_2", "snap_ring", "encoder_chip", "encoder_conn"] + list(ring_pins) +
             list(output_pins) + list(dowels) + list(housing_screws) + list(retainer_screws) + list(pcb_screws))
PROCESS = {"housing_rear": "turned", "housing_front": "turned", "bearing_retainer": "turned", "output_flange": "turned",
           "input_shaft": "turned", "rotor": "turned", "cyclo_disc_1": "cnc3", "cyclo_disc_2": "cnc3",
           "encoder_pcb": "pcb"}
_steel = [*ring_pins, *output_pins, *dowels, *housing_screws, *retainer_screws, *pcb_screws, "input_shaft", "rotor",
          "brg_rear", "brg_front", "brg_ecc_1", "brg_ecc_2", "crossed_roller", "snap_ring", "stator"]
DENSITY = {**{n: 7.85 for n in _steel}, "housing_rear": 2.7, "housing_front": 2.7, "bearing_retainer": 2.7,
           "output_flange": 2.8, "cyclo_disc_1": 2.8, "cyclo_disc_2": 2.8, "windings": 6.0, "rotor_magnets": 7.5,
           "encoder_magnet": 7.5, "encoder_pcb": 1.85, "encoder_chip": 2.0, "encoder_conn": 1.4}
MATERIALS = {"housing_rear": "6061-T6, hard anodised dark grey", "housing_front": "6061-T6, hard anodised dark grey",
             "bearing_retainer": "6061-T6, anodised", "output_flange": "7075-T6, clear anodised",
             "cyclo_disc_1": "7075-T6, hard anodised orange (prototype; 4140 hardened for production)",
             "cyclo_disc_2": "7075-T6, hard anodised orange (prototype; 4140 hardened for production)",
             "input_shaft": "4140 steel", "rotor": "1018 steel (back iron)", "stator": "0.2 mm silicon-steel laminations",
             "windings": "enamelled copper", "rotor_magnets": "N52 NdFeB, Ni plated", "encoder_magnet": "NdFeB diametric",
             **{p: "hardened steel dowel (ISO 8734)" for p in ring_pins},
             **{p: "hardened steel dowel, TiN" for p in output_pins}}
COLORS = {"housing_rear": "#2b2e33", "housing_front": "#2b2e33", "bearing_retainer": "#3a3e44",
          "output_flange": "#a3a8af", "cyclo_disc_1": "#e0662a", "cyclo_disc_2": "#c4521c",
          "input_shaft": "#a9adb3", "rotor": "#3c3f44", "rotor_magnets": "#8d939b", "stator": "#5b6068",
          "windings": "#b5652d", "encoder_magnet": "#7d838b", "snap_ring": "#1d1e20", "crossed_roller": "#c4c8cd",
          "encoder_pcb": "#1f6e3d", "encoder_chip": "#1a1a1a", "encoder_conn": "#efe9dc",
          **{p: "#cfd3d8" for p in ring_pins}, **{p: "#c9a24a" for p in output_pins},
          **{d: "#cfd3d8" for d in dowels}, **{s: "#18191b" for s in list(housing_screws) + list(retainer_screws) + list(pcb_screws)}}
DRAWING_NOTES = {"cyclo_disc_1": [f"CYCLOID DISC: {N_PINS} pins on R{R:g}, pin d{PIN_D:g}, e = {ECC:g}, {LOBES} lobes",
                                  f"equidistant modification +{PROFILE_CLR} mm; holes d{HOLE_D:.2f} on R{OUT_R:g}",
                                  "disc 2: same profile turned half a lobe, 180 deg eccentric phase"]}
# overall: 92 mm OD x Z_FL1 long (about 55 mm)

# ---- system requirements -> parts (CHOICES) ----
CHOICES = {"motor and reduction": {"needs": "a robot joint: high torque density, low backlash, back-drivable, compact (~92 mm OD)",
                                   "pick": "frameless BLDC (12N14P) into a 14:1 two-disc cycloidal drive, AS5047P encoder",
                                   "over": "planetary: more backlash per stage at this ratio; harmonic drive: lower backlash but costly and not back-drivable"}}
