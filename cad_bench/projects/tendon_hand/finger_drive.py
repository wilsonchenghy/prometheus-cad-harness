"""Tendon drive for the owner's hand (hand_and_upper_forearm.step, from Onshape): each of its four fingers driven by
four CubeMars GL30 gimbal motors in the forearm through four tendons (N + 1 for three joint motions). The middle
finger is described here; the index, ring and little fingers are the same (rigid copies: FINGER_XF).

Joints (deg, all 0 in the modelled pose: the finger straight, the wrist neutral):
    ABD   spread about the palm normal at the finger base (+ toward the little finger)
    MCP   the lowest finger joint (+ curls toward the palm)
    PIP   and DIP = DIP_RATIO x PIP: the last two joints, coupled through the tendons (one tendon curls both, one
          straightens both, as the owner asked); the split between them is set by the moment arms and by contact
    WRIST_FLEX, WRIST_DEV: the wrist, driven elsewhere: the tendons cross both axes at the centre

Tendons (Dyneema 0.8 mm), each from its own GL30 + 4:1 spur stage + 10 mm spool in the forearm motor pack:
    T1  palm side, thumb edge of the finger: crosses ABD (pulls -) and MCP (curls), ends on the proximal link
    T2  palm side, little-finger edge: ABD (pulls +) and MCP (curls), ends on the proximal link
    T3  palm side, centre: MCP, PIP and DIP (curls them), ends on the distal link
    T4  back of the finger, centre: MCP, PIP and DIP (straightens them), ends on the distal link
T1 + T2 together curl the MCP, against each other they spread the finger; T3 against T4 curls / straightens PIP + DIP.
Any joint torque in either direction is a positive tension set (the harness checks force closure in every pose).

The forearm is the motor pack: 16 GL30s (four per finger: middle, index, ring, little) standing on end in four
layers of a 2 x 2 square, each driving its spool through a pinwheeled spur stage; the tendons go over idlers into a
central channel, down through the wrist centre and into all four fingers. The pack stands on the owner's wrist frame
(trimmed to the stub of its U channel; the 20 x 40 rail, the front plate and the back-shell mount are left out).

The hand parts are the owner's, imported from the STEP as they are, except for the tendon channels this design cuts
through them (listed in TENDON_CHANNELS: copy them into the Onshape parts) and the wrist frame's trim (above
Z_U_TOP) and four screw holes. The dummy forearm shell is left out (a bare surface with no volume).
"""
import json
import math
import os

import numpy as np
from build123d import *
from pcad import *
from boards import board
import step_assembly as _sa

# Two options for a shorter forearm (Oct 10; the defaults are the checked design):
#   TENDON_HAND_PACK=ring5   five motors a layer in a ring, four layers (not four a layer in five), a round shell
#   TENDON_HAND_MOTOR=3216   a shorter motor in the GL30's place: Faulhaber 3216 BXT H, 32 x 16.8 mm, 38 mNm
#                            continuous (reseller listings, no datasheet read). ASSUMED: its peak torque (3 x
#                            continuous), speed, mass, and that it mounts and carries an encoder as the GL30 does:
#                            the model is the GL30's, shortened. A study of size until those are checked.
PACK_STYLE = os.environ.get("TENDON_HAND_PACK", "quad")
if os.environ.get("TENDON_HAND_MOTOR") == "3216":
    GL30.update(length=16.8, rotor_len=7.7, od=32.0, rated_Nm=0.038, stall_Nm=0.114, mass_g=42.0)

HAND_STEP = os.path.join(os.path.dirname(os.path.abspath(_sa.__file__)), "..", "cad_bench", "projects", "tendon_hand",
                         "hand_and_upper_forearm.step.xz")

# ---------------------------------------------------------------------------------------------------- pose (deg)
ABD = 0.0
MCP = 0.0
PIP = 0.0
DIP_RATIO = 1.0                 # DIP = DIP_RATIO x PIP (equal flexor / extensor arm ratios at PIP and DIP keep it)
WRIST_FLEX = 0.0
WRIST_DEV = 0.0
# the index, ring and little fingers: the same joints, named with their letter
I_ABD = 0.0
I_MCP = 0.0
I_PIP = 0.0
R_ABD = 0.0
R_MCP = 0.0
R_PIP = 0.0
L_ABD = 0.0
L_MCP = 0.0
L_PIP = 0.0
TH_C = 0.0                      # the thumb: circumduction (its root BLDC), root flexion (its second BLDC), MCP, IP
TH_F = 0.0
TH_MCP = 0.0
TH_IP = 0.0

# ------------------------------------------------------------- joint axes in the modelled pose (from the STEP)
# Measured from the bearing seats and shafts of the imported parts: wrist deviation = wrist_frame / Part10 bore,
# wrist flexion = Part5 bearing housings / Part3 journals, finger joints = shaft2 (MCP), shaft-1 (PIP, DIP) and the
# abduction bearings. Directions make + the flexion (toward the palm, -Y) and the spread toward +X.
AXES = {
    "WRIST_DEV": ((268.2, 898.1, -118.4), (0.0, 1.0, 0.0)),
    "WRIST_FLEX": ((268.2, 898.1, -142.4), (-1.0, 0.0, 0.0)),
    "ABD": ((258.0, 905.8, -275.5), (0.0, -1.0, -0.02)),
    "MCP": ((259.36, 905.77, -283.2), (-1.0, 0.0, -0.04)),
    "PIP": ((259.79, 906.54, -319.46), (-1.0, 0.0, -0.04)),
    "DIP": ((261.11, 907.24, -352.59), (-1.0, 0.0, -0.04)),
    # the thumb, from the axes its parts share: circumduction = the root BLDC's rotor disk (palm -> root), root
    # flexion = the second BLDC's seat in the lattice bracket (root -> bracket), MCP = bracket -> intermediate, IP =
    # intermediate -> distal (both pins along the same direction)
    # (directions make + the opposition / flexion: the tip toward the palm and the fingers)
    "TH_C": ((239.9, 901.2, -183.4), (-0.2292, -0.0207, 0.9732)),
    "TH_F": ((222.9, 878.9, -207.8), (-0.6883, 0.7104, -0.147)),
    "TH_MCP": ((200.559, 878.039, -227.71), (-0.5942, -0.4359, 0.6759)),
    "TH_IP": ((185.11, 853.884, -257.016), (-0.5942, -0.4359, 0.6759)),
}
# The index, ring and little fingers are rigid copies of the middle finger's sub-assembly (finger_assem-12), placed
# x -> R x + t (fitted to their pieces' centroids: residual 0.000 mm). Their joints are the middle finger's moved so;
# a joint is named with the finger's letter (I_MCP), its links likewise (P_I: index proximal); the middle finger
# keeps the plain names. Their joints default to straight (0).
FINGER_XF = {
    "T": None,
    "I": ([[0.999199, -0.00085, 0.040011], [0.00085, 1.0, 1.7e-05], [-0.040011, 1.7e-05, 0.999199]],
          [-16.7124, -0.476, 22.4112]),                                   # finger_assem-8
    "R": ([[0.997851, 0.001391, -0.065502], [-0.001391, 0.999999, 4.6e-05], [0.065502, 4.6e-05, 0.997852]],
          [6.9285, 0.0719, -3.3868]),                                     # finger_assem-9
    "L": ([[0.977244, 0.004505, -0.212072], [-0.004505, 0.99999, 0.000483], [0.212072, 0.000483, 0.977254]],
          [-11.7694, 0.5361, -25.2402]),                                  # finger_assem-11
}
FINGER_STEP = {"T": "finger_assem-12", "I": "finger_assem-8", "R": "finger_assem-9", "L": "finger_assem-11"}
PREFIX = {"T": "mid", "I": "idx", "R": "rng", "L": "lit"}
FINGER_JOINTS = ("ABD", "MCP", "PIP", "DIP")


def jn(f, j):
    return j if f == "T" else f"{f}_{j}"


def bn(f, b):
    return b if f == "T" else f"{b}_{f}"


def fxf(f, pt, direction=False):
    """a point (or a direction) of the middle finger moved onto finger f"""
    if FINGER_XF[f] is None:
        return tuple(float(v) for v in pt)
    R, t = np.asarray(FINGER_XF[f][0]), np.asarray(FINGER_XF[f][1])
    v = R @ np.asarray(pt, float) + (0.0 if direction else t)
    return tuple(round(float(x), 4) for x in v)


for _f in FINGER_XF:
    if _f != "T":
        for _j in FINGER_JOINTS:
            AXES[jn(_f, _j)] = (fxf(_f, AXES[_j][0]), fxf(_f, AXES[_j][1], direction=True))
CHAIN = {"F": [], "W": ["WRIST_DEV"], "H": ["WRIST_DEV", "WRIST_FLEX"]}
for _f in FINGER_XF:
    CHAIN[bn(_f, "U")] = CHAIN["H"] + [jn(_f, "ABD")]
    CHAIN[bn(_f, "P")] = CHAIN[bn(_f, "U")] + [jn(_f, "MCP")]
    CHAIN[bn(_f, "I")] = CHAIN[bn(_f, "P")] + [jn(_f, "PIP")]
    CHAIN[bn(_f, "D")] = CHAIN[bn(_f, "I")] + [jn(_f, "DIP")]
CHAIN["TC"] = CHAIN["H"] + ["TH_C"]             # thumb root (the circumduction joint), bracket, intermediate, distal
CHAIN["TF"] = CHAIN["TC"] + ["TH_F"]
CHAIN["TP"] = CHAIN["TF"] + ["TH_MCP"]
CHAIN["TD"] = CHAIN["TP"] + ["TH_IP"]


def joint_angles(pose=None):
    p = dict(ABD=ABD, MCP=MCP, PIP=PIP, WRIST_FLEX=WRIST_FLEX, WRIST_DEV=WRIST_DEV, TH_C=TH_C, TH_F=TH_F, TH_MCP=TH_MCP,
             TH_IP=TH_IP)
    for f in FINGER_XF:
        if f != "T":
            p.update({jn(f, j): globals()[jn(f, j)] for j in ("ABD", "MCP", "PIP")})
    p.update(pose or {})
    for f in FINGER_XF:
        p[jn(f, "DIP")] = DIP_RATIO * p[jn(f, "PIP")]
    return p


def _rotm(axis, deg):
    (p, d) = axis
    d = np.asarray(d, float) / np.linalg.norm(d)
    a = math.radians(deg)
    K = np.array([[0, -d[2], d[1]], [d[2], 0, -d[0]], [-d[1], d[0], 0]])
    R = np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K
    p = np.asarray(p, float)
    return R, p - R @ p


def body_xform(body, pose=None):
    """(R, t): a point of ``body`` in the modelled pose goes to R @ x + t in ``pose``"""
    ang = joint_angles(pose)
    R, t = np.eye(3), np.zeros(3)
    for j in CHAIN[body]:                       # proximal first: x' = T_prox(T_dist(x))
        Rj, tj = _rotm(AXES[j], ang[j])
        R, t = R @ Rj, R @ tj + t
    return R, t


def at(body, pt, pose=None):
    R, t = body_xform(body, pose)
    return (R @ np.asarray(pt, float) + t).tolist()


def place(shape, body, pose=None):
    """the shape (modelled pose) moved with its body into ``pose``"""
    ang = joint_angles(pose)
    for j in reversed(CHAIN[body]):             # distal joint first, about its modelled-pose axis
        if abs(ang[j]) > 1e-9:
            shape = shape.rotate(Axis(AXES[j][0], AXES[j][1]), ang[j])
    return shape


# ------------------------------------------------------------------------------------- the motor pack layout
# Sixteen GL30s standing on end (axes along the forearm), four per layer in a square, one layer per finger (the middle
# finger's nearest the wrist). Each turns a 15:60 m0.4 steel spur stage onto a gear + spool unit beside it, under
# the motor: a layer's four units sit pinwheeled round the pack's axis (each 15 mm from its motor, toward the next
# motor round) so their gears clear by 1.8. A unit turns on two 683 bearings on a steel pin pressed into the deck under
# it; its tendon leaves the drum level, runs over an idler pulley in the deck and drops down the central channel.
XC = 268.16
YC = 900.0                      # the pack's axis (x, y): over the wrist's tendon passage
# The owner's 20x40 rail, front plate and back-shell mount are left out: the pack stands on the wrist frame, trimmed
# to the stub of its U channel (the rail's old socket) just above the wrist's deviation joint.
Z_U_TOP = -80.0                 # wrist frame trimmed here: above the deviation yoke's sweep (to z -89 at 30 deg)
Z_END_PLATE = -100.5            # the wrist frame's end plate (the old rail end sat on it)
U_IN = (247.7, 288.7, 904.6)    # the U's inner faces: x left, x right, y of its back web
U_OUT = (244.35, 292.05)       # its outer faces (the screw heads bear here; the faces are not quite flat)
MOD = 0.4                       # gear module (steel gears: m0.4 carries the 176 N peak pull)
PINION_T = 15
GEAR_T = 60
RATIO = GEAR_T / PINION_T
CDIST = MOD * (PINION_T + GEAR_T) / 2           # 15
SPOOL_R = 5.0                   # drum radius
TENDON_OD = 0.8                 # Dyneema SK99 0.8 mm braid, ~600 N break (ASSUMED: typical for 0.8 mm UHMWPE)
R_EFF = SPOOL_R + TENDON_OD / 2
GEAR_W, FLANGE_T, DRUM_L = 4.0, 0.8, 3.5        # a 41 mm pull is 1.2 turns: 1 mm of drum
UNIT_L = GEAR_W + 2 * FLANGE_T + DRUM_L          # 9.1
HUB_T = 3.0
DECK_T = 4.0                                     # 4: the idler pulleys turn in slots inside it
UNIT_GAP = 0.3                                   # deck to the unit's lower bearing
HUB_GAP = 1.5                                    # gear top to the hub: the pin clip clears the turning hub by 0.9
PINION_W = GEAR_W + HUB_GAP                      # the pinion spans the gear face
CLIP_T = 0.6
FINGERS = {"T": "middle", "I": "index", "R": "ring", "L": "little"}
LAYERS = {**FINGERS, "X": "thumb"}               # the pack's motor layers: a finger each, the thumb's on top
MOTOR_P = GL30["od"] / 2 + 1.25                  # 18.5: motor axes at (+-, +-) MOTOR_P from the pack axis (2.5 apart:
#                                                  the central channel stays clear of their tops by 1)
QUADS = {"NE": (1, 1), "SE": (1, -1), "SW": (-1, -1), "NW": (-1, 1)}     # N = +y (the back of the hand)
if PACK_STYLE == "quad":
    N_LAYERS = len(LAYERS)
    SLOT_XY = {q: (sx * MOTOR_P, sy * MOTOR_P) for q, (sx, sy) in QUADS.items()}    # motor axes from the pack axis
    UNIT_OFF = {"NE": (0.0, -CDIST), "SE": (-CDIST, 0.0), "SW": (0.0, CDIST), "NW": (CDIST, 0.0)}   # the pinwheel
    LEAD_DIR = {"NE": (1, 0), "SE": (0, -1), "SW": (-1, 0), "NW": (0, 1)}  # each motor's leads to its wiring channel
    WIRE_GAPS = {"NE": 0, "SE": 1, "SW": 2, "NW": 3}       # each quadrant's motor leads go to one channel (COLS order)
    COL_R = 34.0                                           # tie rods + spacer tubes, in the gaps between the motors
    COLS = [(XC + COL_R * c, YC + COL_R * s) for c, s in ((1, 0), (0, -1), (-1, 0), (0, 1))]
    GAP_NAMES = "esnw"
    WIRE_SIDE = (1, 1, 1, 1)                               # the leads run up on this side of each gap's rod
    THUMB_NOTCH = (XC - 35.5, YC + 6.0)
else:
    # five motors a layer on a ring, their spools turned in between them (a pinwheel again), the tie rods and the
    # wiring channels in the gaps outside the spools
    N_LAYERS = 4
    _N = 5
    R_MOTOR = (GL30["od"] + 2.5) / (2 * math.sin(math.pi / _N))           # 2.5 between neighbours, as in the square
    R_UNIT = (MOD * (GEAR_T + 2) + 1.0) / (2 * math.sin(math.pi / _N))    # the spool gears' tips 1.0 apart
    _phi = math.acos((R_MOTOR ** 2 + R_UNIT ** 2 - CDIST ** 2) / (2 * R_MOTOR * R_UNIT))   # spool axis CDIST from its motor's
    _A = {s_: math.radians(90.0 + 72.0 * i) for i, s_ in enumerate("ABCDE")}     # A at the back of the hand (+y)
    SLOT_XY = {s_: (R_MOTOR * math.cos(a_), R_MOTOR * math.sin(a_)) for s_, a_ in _A.items()}
    UNIT_OFF = {s_: (R_UNIT * math.cos(a_ + _phi) - R_MOTOR * math.cos(a_),
                     R_UNIT * math.sin(a_ + _phi) - R_MOTOR * math.sin(a_)) for s_, a_ in _A.items()}
    GAP_DEG = tuple(90.0 + 72.0 * i - 36.0 for i in range(_N))            # gap i: on slot i's side away from its spool
    # a rod and its 5 mm spacer tube 1.0 clear of both motors beside it, and of the spool gear that fills the gap
    # (each spool sits toward the next motor: its gear's tips reach R_UNIT + 12.4 there, so the rods stand outside it)
    _c = GL30["od"] / 2 + 2.5 + 1.0
    _cg = MOD * (GEAR_T + 2) / 2 + 2.5 + 1.0
    _b = math.pi / _N - _phi
    COL_R = round(max(R_MOTOR * math.cos(math.pi / _N) + math.sqrt(_c ** 2 - (R_MOTOR * math.sin(math.pi / _N)) ** 2),
                      R_UNIT * math.cos(_b) + math.sqrt(_cg ** 2 - (R_UNIT * math.sin(_b)) ** 2)), 1)
    COLS = [(XC + COL_R * math.cos(math.radians(a_)), YC + COL_R * math.sin(math.radians(a_))) for a_ in GAP_DEG]
    WIRE_GAPS = {s_: i for i, s_ in enumerate("ABCDE")}
    LEAD_DIR = {}
    for i, (s_, a_) in enumerate(_A.items()):                             # the leads leave toward the motor's own gap
        g_ = math.radians(GAP_DEG[i])
        v_ = np.array([(COL_R + 1.5) * math.cos(g_), (COL_R + 1.5) * math.sin(g_)]) - np.array(SLOT_XY[s_])
        LEAD_DIR[s_] = tuple(v_ / np.linalg.norm(v_))
    GAP_NAMES = "abcde"
    WIRE_SIDE = (1,) * _N                                                 # the leads run up on their motor's side of each rod
    _g = math.radians(GAP_DEG[2])                                         # the gap on the thumb's side (-x): the
    _t = -6.0 * WIRE_SIDE[2]                                              # thumb motors' cable on its rod's other side
    THUMB_NOTCH = (XC + (COL_R + 1.5) * math.cos(_g) - _t * math.sin(_g),
                   YC + (COL_R + 1.5) * math.sin(_g) + _t * math.cos(_g))
LAYER_P = DECK_T + UNIT_GAP + UNIT_L + HUB_GAP + HUB_T + GL30["length"]   # 46.1
Z_GUIDE = Z_U_TOP + 8.0                          # top of the base block (the first deck): the tendons leave the pack


def deck_top(k):
    return Z_GUIDE + k * LAYER_P


def layer_z(k):
    """z of layer k's unit bottom, gear top, rotor face and motor base face"""
    u0 = deck_top(k) + UNIT_GAP
    gt = u0 + UNIT_L
    rf = gt + HUB_GAP + HUB_T
    return {"unit": u0, "gear_top": gt, "rotor": rf, "base": rf + GL30["length"], "drum": u0 + FLANGE_T + DRUM_L / 2,
            "idler": deck_top(k) - 1.0}                  # the idler pins, inside the deck


def motor_xy(q):
    return np.array([XC + SLOT_XY[q][0], YC + SLOT_XY[q][1]])


def unit_xy(q):
    return motor_xy(q) + np.array(UNIT_OFF[q])


# Which motor pulls which tendon: (layer, quadrant). Tendon roles as the middle finger's: 1 / 2 the palm-side edges
# (MCP + spread), 3 palm-side centre (curls PIP + DIP), 4 the back (straightens). Assignment searched for the widest
# gap from the pack's base to the wrist.
PACK = {"T1": (0, "SW"), "T2": (0, "NE"), "T3": (0, "SE"), "T4": (0, "NW"),
        "I1": (1, "NE"), "I2": (1, "SE"), "I3": (1, "SW"), "I4": (1, "NW"),
        "R1": (2, "SE"), "R2": (2, "NE"), "R3": (2, "SW"), "R4": (2, "NW"),
        "L1": (3, "NE"), "L2": (3, "SE"), "L3": (3, "NW"), "L4": (3, "SW"),
        "X1": (4, "SW"), "X2": (4, "NE"), "X3": (4, "NW"), "X4": (4, "SE")}


# ------------------------------------------------------------------------------------------ tendons: routes
BUNDLE = {"T1": (266.9, 896.8), "T2": (269.5, 896.8), "T3": (266.9, 899.4), "T4": (269.5, 899.4)}   # wrist passage
Z_WRIST_GUIDE = -112.8          # forearm side: the wrist_frame end plate's far face
Z_HAND_GUIDE = -156.9           # hand side: the wrist hub (Part3) plate's far face
# The other fingers' cells in the wrist passage (searched with the motor assignment for the widest gap in the palm)
CELLS = {"I1": (261.7, 899.4), "I2": (266.9, 904.6), "I3": (261.7, 896.8), "I4": (261.7, 902.0),
         "R1": (261.7, 891.6), "R2": (274.7, 889.0), "R3": (261.7, 889.0), "R4": (274.7, 896.8),
         "L1": (274.7, 891.6), "L2": (274.7, 899.4), "L3": (274.7, 902.0), "L4": (269.5, 904.6), **BUNDLE,
         "X1": (256.5, 891.6), "X2": (256.5, 894.2), "X3": (256.5, 902.0), "X4": (256.5, 904.6)}         # thumb
Z_STUB = Z_WRIST_GUIDE - 1.5
# In the pack: off the drum (sloping 10 deg down), over its idler (radius RP to the tendon's centre), dropping off
# it RD from the axis; the tendons from higher layers then drop down a ring (R_RING, inside the gears' tips) past the
# layers below. Per (layer, quadrant): (drop angle, ring slot angle) from the unit's own direction (deg), which side of
# the drum it leaves, and its own ring and drop radii if searched.
RD, RP, R_RING = 4.8, 2.4, 3.5                   # drop radius, idler radius (to the tendon's centre), ring
Z_FAN = Z_GUIDE - 4.5                            # in the base block, under the first layer's idlers: the fan starts
IDLER = {(0, "NE"): (-12.6, -236.9, True, 1.00, 6.40), (0, "SE"): (23.9, 391.4, False, 3.49, 5.71),
         (0, "SW"): (43.4, 252.2, False, 1.00, 6.40), (0, "NW"): (-34.6, 180.6, True, 4.00, 6.40),
         (1, "NE"): (-51.5, -48.6, True, 4.00, 6.40), (1, "SE"): (-6.3, -53.3, False, 2.60, 5.91),
         (1, "SW"): (-26.7, -35.4, True, 4.00, 6.13), (1, "NW"): (-26.3, -18.4, True, 4.00, 5.94),
         (2, "NE"): (-33.5, -21.7, True, 4.00, 6.40), (2, "SE"): (-12.9, 17.7, False, 4.00, 5.30),
         (2, "SW"): (2.7, -11.7, True, 3.26, 5.64), (2, "NW"): (-44.8, -60.7, False, 4.00, 5.35),
         (3, "NE"): (25.5, 6.0, True, 2.06, 5.79), (3, "SE"): (-17.5, -185.8, False, 1.27, 5.30),
         (3, "SW"): (-20.9, -0.5, False, 1.24, 5.37), (3, "NW"): (-21.6, -38.3, False, 2.62, 6.40),
         (4, "NE"): (15.6, -40.5, False, 2.20, 5.53), (4, "SE"): (40.6, -149.8, False, 4.00, 5.94),
         (4, "SW"): (31.4, 22.9, True, 4.00, 5.68), (4, "NW"): (-42.0, 2.5, True, 2.87, 5.30)}

if PACK_STYLE != "quad":
    # the ring's own assignment and idler table: searched by ring_search.py (kept beside this file, with its result)
    _rt = os.path.join(os.path.dirname(os.path.abspath(_sa.__file__)), "..", "cad_bench", "projects", "tendon_hand",
                       "pack_ring5.json")
    _rt = os.environ.get("TENDON_HAND_RING_TABLE", _rt)
    if os.path.exists(_rt):
        _rt = json.load(open(_rt))
        PACK = {n: (int(v[0]), v[1]) for n, v in _rt["pack"].items()}
        IDLER = {(int(k.split(":")[0]), k.split(":")[1]): tuple(v) for k, v in _rt["idler"].items()}
    else:                                            # no table yet: any assignment, every idler alike (it builds)
        PACK = {n: (i // 5, "ABCDE"[i % 5]) for i, n in enumerate(PACK)}
        IDLER = {(k, s_): (-30.0, 20.0 + 24.0 * k, True, 2.0 + k, 6.4) for k in range(N_LAYERS) for s_ in "ABCDE"}


def _idler(n):
    """(tangent point on the drum, idler centre, the tendon's direction onto it, ring slot angle): the idler is placed
    so the tendon drops off it at RD from the axis (its own drop radius if searched)"""
    k, q = PACK[n]
    e = IDLER[(k, q)]
    doff, soff, ccw = e[:3]
    rd = e[4] if len(e) > 4 else RD
    u = unit_xy(q)
    phi = math.atan2(u[1] - YC, u[0] - XC)
    th = phi + math.radians(doff)
    D = np.array([XC + rd * math.cos(th), YC + rd * math.sin(th)])
    I = D.copy()
    for _ in range(8):                               # I = D - RP d, d along the tangent from the drum to I
        v = I - u
        a = math.acos(R_EFF / np.linalg.norm(v)) * (1 if ccw else -1)
        b = math.atan2(v[1], v[0]) + a
        T = u + R_EFF * np.array([math.cos(b), math.sin(b)])
        d = (I - T) / np.linalg.norm(I - T)
        I = D - d * RP
    return T, I, d, phi + math.radians(soff)


def spool_sign(n):
    """+1 when reeling in turns the drum about +Z"""
    k, q = PACK[n]
    T, I, d, _ = _idler(n)
    r = T - unit_xy(q)
    return 1.0 if (r[0] * -d[1] - r[1] * -d[0]) > 0 else -1.0


def pack_path(n):
    """the tendon's via points from its drum down the pack to Z_FAN in the base block, all on the forearm"""
    k, q = PACK[n]
    T, I, d, ths = _idler(n)
    h, pz = layer_z(k)["drum"], layer_z(k)["idler"]
    D = I + d * RP
    # over the idler's top and a quarter round it, every 15 deg (a coarser polyline cuts into the groove)
    pts = [(*T, h)] + [(*(I + d * RP * math.sin(math.radians(a_))), pz + RP * math.cos(math.radians(a_)))
                       for a_ in range(0, 91, 15)]
    if k > 0:
        sr = IDLER[(k, q)][3] if len(IDLER[(k, q)]) > 3 else R_RING        # its own ring radius, if searched
        S = (XC + sr * math.cos(ths), YC + sr * math.sin(ths))
        pts += [(*S, layer_z(k - 1)["gear_top"] + 1.0), (*S, Z_FAN)]
    else:
        pts.append((*D, Z_FAN))
    return [("F", tuple(float(v) for v in p)) for p in pts]


def spool_tangent(n):
    return pack_path(n)[0][1]


def wrist_cell(n):
    return CELLS[n]


# Via points, in the modelled pose: ("F"|"H"|..., point) rides that body; ("wrap", JOINT, body, p0) is the tendon
# lying over a knuckle: an arc about the joint axis from p0 (on the joint's proximal body) through the joint angle
# (none when straight or bent backward), so the length grows by radius x angle as a real extensor's does.
ROUTE = {
    "T1": [*pack_path("T1"), ("F", (*BUNDLE["T1"], Z_WRIST_GUIDE)),
           ("H", (*BUNDLE["T1"], Z_HAND_GUIDE)), ("H", (262.0, 900.0, -235.0)), ("H", (252.6, 901.6, -262.0)),
           ("H", (252.6, 901.8, -277.8)), ("P", (253.5, 902.4, -294.0))],
    "T2": [*pack_path("T2"), ("F", (*BUNDLE["T2"], Z_WRIST_GUIDE)),
           ("H", (*BUNDLE["T2"], Z_HAND_GUIDE)), ("H", (265.0, 900.0, -235.0)), ("H", (263.0, 901.6, -262.0)),
           ("H", (263.0, 901.8, -277.8)), ("P", (264.6, 902.4, -294.0))],
    "T3": [*pack_path("T3"), ("F", (*BUNDLE["T3"], Z_WRIST_GUIDE)),
           ("H", (*BUNDLE["T3"], Z_HAND_GUIDE)), ("H", (261.0, 900.8, -215.0)), ("H", (258.0, 902.3, -262.0)),
           ("H", (258.0, 902.3, -277.8)), ("P", (258.4, 902.3, -288.0)), ("P", (259.7, 902.5, -314.0)), ("I", (260.1, 902.8, -325.0)),
           ("I", (260.8, 903.3, -346.0)), ("D", (261.2, 904.2, -358.3)),
           ("D", (255.6, 906.0, -358.4))],
    "T4": [*pack_path("T4"), ("F", (*BUNDLE["T4"], Z_WRIST_GUIDE)),
           ("H", (*BUNDLE["T4"], Z_HAND_GUIDE)), ("H", (265.5, 902.8, -200.0)), ("H", (262.0, 905.0, -245.0)),
           ("H", (258.0, 916.5, -262.0)), ("H", (258.0, 919.0, -266.0)), ("U", (258.0, 919.0, -275.5)),
           ("wrap", "MCP", "U", (258.6, 917.0, -283.2)), ("P", (259.3, 914.6, -298.0)), ("P", (259.6, 912.2, -311.0)),
           ("wrap", "PIP", "P", (259.8, 912.0, -319.5)), ("I", (260.1, 912.0, -330.0)), ("I", (260.7, 911.8, -345.0)),
           ("wrap", "DIP", "I", (261.1, 912.4, -352.6)), ("D", (261.3, 912.0, -357.5)),
           ("D", (259.0, 911.5, -363.0))],
}
WRAP_STEPS = 8

# The index, ring and little fingers' tendons: down the pack and through the wrist like the middle finger's, then a
# palm via point each (searched with the cells for the widest gap through the palm), then the middle finger's route
# from its finger base on, moved onto their finger (FINGER_XF). PALM_VIA: tendon -> point in the palm (H).
PALM_VIA = {"I1": (259.8, 898.4, -235.5), "I2": (261.5, 906.0, -239.0), "I3": (262.5, 897.85, -237.8),
            "I4": (262.3, 902.6, -241.0),            # the index's four drop past the thumb's root before crossing
            "R3": (268.5, 893.0, -200.0)}
_BASE_FROM = 2           # entries of the middle route below the wrist before its finger-base part: guide, palm via


def _moved_entry(f, e):
    if e[0] == "wrap":
        return ("wrap", jn(f, e[1]), bn(f, e[2]), fxf(f, e[3]))
    return (bn(f, e[0]) if e[0] != "H" else "H", fxf(f, e[1]))


def _finger_route(n):
    f, role = n[0], int(n[1])
    cell = wrist_cell(n)
    mid = [e for e in ROUTE[f"T{role}"] if not (len(e) == 2 and e[0] == "F")]      # from the hand guide on
    tail = [_moved_entry(f, e) for e in mid[_BASE_FROM:]]
    via = [("H", PALM_VIA[n])] if n in PALM_VIA else []
    return (pack_path(n) + [("F", (*cell, Z_WRIST_GUIDE)), ("H", (*cell, Z_HAND_GUIDE))] + via + tail)


ROUTE.update({n: _finger_route(n) for n in PACK if n[0] in "IRL"})
ALL_ROUTES = ROUTE

# The thumb's tendons past the hand guide. Its MCP / IP axis _n (+ flexion), its intermediate's direction _u and the
# palmar side _p = _n x _u (a tendon there flexes); MCP / IP centres from the STEP.
_n = np.array([-0.5942, -0.4359, 0.6759]); _u = np.array([-0.3768, -0.5891, -0.7148]); _p = np.cross(_n, _u)
_M = np.array([200.559, 878.039, -227.71]); _I = np.array([185.11, 853.884, -257.016])
_c0, _cd = np.array(AXES["TH_C"][0]), -np.array(AXES["TH_C"][1])          # down the circumduction axis
_cd = _cd / np.linalg.norm(_cd)
_f0, _fd = np.array(AXES["TH_F"][0]), np.array(AXES["TH_F"][1]) / np.linalg.norm(AXES["TH_F"][1])
SPIN_IN = _c0 + _cd * 30.0            # the spindle's axis above its bearing: the tendons cross into the root here
F_CROSS = _f0 + _fd * 14.0            # the root-flexion axis, beyond the root's bore
_e1 = _n - _cd * (_n @ _cd); _e1 = _e1 / np.linalg.norm(_e1); _e2 = np.cross(_cd, _e1)       # round the spindle
_g1 = _cd - _fd * (_cd @ _fd); _g1 = _g1 / np.linalg.norm(_g1); _g2 = np.cross(_fd, _g1)   # round the flexion axis
# each tendon its own place round the axes where it crosses (places and radii searched: the four keep apart)
_SPOT = {1: (1, 0), 2: (0, -1), 3: (0, 1), 4: (-1, 0)}
_FSPOT = {1: (0, 1), 2: (-1, 0), 3: (1, 0), 4: (0, -1)}
SPOT_R, FSPOT_R = 2.2, 2.0
def _pt(v): return tuple(round(float(x), 3) for x in v)
def _thumb_tail(role, s):
    """after the hand guide: role 1 MCP flexor, 2 MCP extensor, 3 IP flexor, 4 IP extensor; s: lateral offset"""
    lat = _n * s
    sp = (_p if role in (1, 3) else -_p)
    off = lambda r: lat + sp * r
    a_, b_ = _SPOT[role]
    so = (_e1 * a_ + _e2 * b_) * SPOT_R                        # crossing into the spindle
    a_, b_ = _FSPOT[role]
    fo = (_g1 * a_ + _g2 * b_) * FSPOT_R                        # crossing the root-flexion axis
    ent = [("H", _pt(SPIN_IN + so)),                  # into the spindle's side, on its axis (above the bearing)
           ("TC", _pt(SPIN_IN + so)), ("TC", _pt(F_CROSS + fo)),
           ("TF", _pt(F_CROSS + fo)), ("TF", _pt(_M + off(6.5) - (9.0 if role in (1, 3) else 6.0) * _u))]
    # a flexor's guides either side of a knuckle sit far apart (+-9 along the links): curling brings them together
    # on the palm side, and once they pass each other the tendon lengthens again (guides at -5 / +4 met at ~74 deg
    # and the joint lost its flexor); apart, they meet past 110 deg and the arm grows as the joint curls
    if role == 1:
        ent += [("TP", _pt(_M + off(4.0) + 11.0 * _u))]
    elif role == 2:
        ent += [("wrap", "TH_MCP", "TF", _pt(_M + off(6.5))), ("TP", _pt(_M + off(6.5) + 4.0 * _u)),
                ("TP", _pt(_M + off(4.0) + 9.0 * _u))]
    elif role == 3:
        ent += [("TP", _pt(_M + off(6.5) + 9.0 * _u)), ("TP", _pt(_I + off(6.0) - 9.0 * _u)), ("TD", _pt(_I - 4.0 * _n + sp * 5.5 + 9.0 * _u))]
        # (the IP anchors searched in the tip's skeleton, solid round the knot's floor: its pad does not cut)
    else:
        ent += [("wrap", "TH_MCP", "TF", _pt(_M + off(6.5))), ("TP", _pt(_M + off(6.5) + 4.0 * _u)),
                ("TP", _pt(_I + off(6.0) - 5.0 * _u)), ("wrap", "TH_IP", "TP", _pt(_I + off(6.0))),
                ("TD", _pt(_I + off(6.0) + 4.0 * _u)), ("TD", _pt(_I - 4.0 * _n + sp * 4.0 + 14.0 * _u))]
    return ent

# the thumb's tendons (X1 MCP flexor, X2 MCP extensor, X3 IP flexor, X4 IP extensor): down the pack, through their
# wrist cells, down the palm to the circumduction spindle's end, up its drilled bore (on the axis: circumduction barely
# changes their length), across the root-flexion axis beyond the root's bore, through the bracket and over the MCP
# and IP (the extensors wrapping the back of the knuckles) to their anchors
_XS = {1: 1.6, 2: 1.6, 3: -1.6, 4: -1.6}
ROUTE.update({f"X{r_}": pack_path(f"X{r_}") + [("F", (*CELLS[f"X{r_}"], Z_WRIST_GUIDE)),
                                               ("H", (*CELLS[f"X{r_}"], Z_HAND_GUIDE))] + _thumb_tail(r_, _XS[r_])
              for r_ in (1, 2, 3, 4)})

# The thumb's own BLDCs (the owner's: the circumduction one's rotor flange is the 30 mm disk at the thumb's root) are
# wired to the harness board too: a 3 mm cable (3 phases + encoder) from the stator's rim through the palm, through
# the wrist in its own cell beside the tendons' grid (clear of every moving wrist part in the checked poses), then
# drilled diagonally through the base block to the W wiring notch (on the tie rod's free side) and up the pack.
# THUMB_CELL and the turn height were searched for the widest gap to the tendons' runs (3.5 mm) and the U's walls.
THUMB_CABLE_OD = 3.0
THUMB_CH_D = 3.6
THUMB_CELL = (268.6, 888.0)
# The thumb carries a second GL30 (its flexion, in the lattice bracket's 34.5 mm seat): its leads wind out round the
# thumb's structure (a 1 mm voxel A* search, >= 0.5 clear of it and of the tendons) to join the first's at its rim.
THUMB_CABLE = [("TF", (234.0, 905.0, -207.0)), ("TC", (240.0, 911.0, -201.0)), ("TC", (249.0, 911.0, -197.0)),
               ("TC", (256.0, 904.0, -190.0)),
               ("H", (258.0, 900.5, -183.0)), ("H", (260.5, 884.0, -176.0)), ("H", (*THUMB_CELL, -166.0)),
               ("H", (*THUMB_CELL, Z_HAND_GUIDE)),
               ("F", (*THUMB_CELL, Z_WRIST_GUIDE)), ("F", (*THUMB_CELL, -88.0)), ("F", (*THUMB_NOTCH, Z_GUIDE - 1.0))]


def tendon_routes(pose=None):
    """every tendon's via points in ``pose`` (dict of the joint parameters; missing ones at the modelled values)"""
    ang = joint_angles(pose)
    out = {}
    for n, entries in ALL_ROUTES.items():
        pts = []
        prev = None
        for e in entries:
            if e[0] == "wrap":
                prev = e
                _, j, body, p0 = e
                th = max(ang[j], 0.0)
                for k in range(WRAP_STEPS + 1 if th > 0.5 else 1):
                    R, t = _rotm(AXES[j], th * k / WRAP_STEPS)
                    pts.append(at(body, (R @ np.asarray(p0, float) + t).tolist(), pose))
            elif prev is not None and prev[0] != "wrap" and prev[0] != e[0] and math.dist(prev[1], e[1]) < 1e-6:
                # a crossing between two bodies at one point: posed, its two copies part (by the joint's turn times
                # the point's offset from the axis) and the tendon passes straight between them: their midpoint
                q = at(e[0], e[1], pose)
                pts[-1] = [(a_ + b_) / 2 for a_, b_ in zip(pts[-1], q)]
            else:
                pts.append(at(e[0], e[1], pose))
            prev = e
        out[n] = [p for i, p in enumerate(pts) if i == 0 or math.dist(p, pts[i - 1]) > 1e-6]
    return out


def tendon_segments():
    """the straight runs in the modelled pose with the body each end rides: (tendon, a, body_a, b, body_b)"""
    out = []
    for n, entries in ALL_ROUTES.items():
        pts =[(e[1], e[2]) if e[0] != "wrap" else (e[2], e[3]) for e in entries]
        for (ba, a), (bb, b) in zip(pts, pts[1:]):
            out.append((n, a, ba, b, bb))
    return out


# ------------------------------------------------------------------------------- the owner's hand, as parts
def _near_axis(c, axis):
    p, d = np.asarray(axis[0], float), np.asarray(axis[1], float)
    d = d / np.linalg.norm(d)
    v = np.asarray(c, float) - p
    return float(np.linalg.norm(v - (v @ d) * d))


# a link's bearings and the pin it carries are one part (the checks' part budget): joint -> (part, link)
HARDWARE = {"ABD": ("u_bearings_pin", "U"), "MCP": ("p_bearings_pin", "P"), "PIP": ("i_bearings", "I"),
            "DIP": ("d_bearings_pin", "D")}


def hand_group(leaf):
    """(part name, body) for a leaf of the STEP, or None to leave it out"""
    path, name = leaf["path"], leaf["name"]
    top = path.split("/")[0]
    f = next((k for k, v in FINGER_STEP.items() if top.split(" ")[0] == v), None)
    if f is not None:                                # a finger: one part per piece, on its body
        nm = lambda n_: f"{PREFIX[f]}_{n_}"
        sub = path.split("/")
        if "Bearing" in path:                        # each bearing on the joint it sits on
            b = leaf["bbox"]
            c = ((b[0] + b[3]) / 2, (b[1] + b[4]) / 2, (b[2] + b[5]) / 2)
            j = min(FINGER_JOINTS, key=lambda k: _near_axis(c, AXES[jn(f, k)]))
            return nm(HARDWARE[j][0]), bn(f, HARDWARE[j][1])
        if "proximal_abduction_joint" in name:
            return nm("abd_block"), "H"
        if "proximal_u_joint" in name:
            return nm("u_joint"), bn(f, "U")
        if name.startswith("shaft2"):                # MCP pin, in the U-joint
            return nm(HARDWARE["ABD"][0]), bn(f, "U")
        if name.startswith("shaft") and len(sub) == 2:   # PIP pin, in the proximal link
            return nm(HARDWARE["MCP"][0]), bn(f, "P")
        if "distal_assem" in path:
            g = {"distal_silicon_exterior-1": ("distal_skin", "D"), "distal_skeleton-1": ("distal", "D"),
                 "pressure_sensor^distal_assem-1": ("tip_sensor", "D"), "shaft-1": (HARDWARE["DIP"][0], "D")}.get(name)
            return (nm(g[0]), bn(f, g[1])) if g else None
        if "inter_assem" in path:
            return (nm("intermediate_skin") if "silicon" in name else nm("intermediate")), bn(f, "I")
        if "proximal_assem" in path:
            g = {"proximal_exoskeleton-1": "proximal", "proximal_rear-1": "proximal_rear",
                 "proximal_silicon_exterior-1": "proximal_skin"}.get(name)
            return (nm(g), bn(f, "P")) if g else None
        return None
    if name.startswith("thumb_circumduction_joint"):
        return "thumb_root", "TC"
    if name.startswith("Part9^"):
        return "thumb_bracket", "TF"
    if name.startswith("thumb_inter_silicon"):
        return "thumb_inter_skin", "TP"
    if "thumb_inter_assem" in path:
        return "thumb_inter", "TP"
    if "thumb_distal_assem" in path:                 # the tip: a skeleton (Part4) and the pad over it (Part5)
        return ("thumb_distal_skin" if name.startswith("Copy of Part5^") else "thumb_distal"), "TD"
    table = {"Part2^HandAssem_V1-1": ("palm_plate", "H"), "upper_palm_casing_v3-1": ("palm_casing", "H"),
             "upper_palm_casing_silicon-1": ("palm_skin", "H"), "lower_palm_cover-1": ("palm_cover", "H"),
             "Copy of Part3^wrist_assem-1": ("wrist_hub", "H"), "Copy of Part4^wrist_assem-1": ("wrist_yoke", "W"),
             "Copy of Part10^wrist_assem-1": ("wrist_dev_plate", "W"),
             "wrist_frame^HandAssem_V1-1": ("wrist_frame", "F")}
    # the rail (5537T705), the front plate (Part15), the back-shell mount (Part17) and its screws (91290A111) are
    # replaced by the motor pack's base and shells
    if name in table:
        return table[name]
    if name.startswith("Copy of Part5^wrist_assem"):
        return ("wrist_flex_housing_l" if leaf["bbox"][0] < 268 else "wrist_flex_housing_r"), "W"
    if name.startswith("5972K287"):
        return ("wrist_flex_bearing_l" if leaf["bbox"][0] < 268 else "wrist_flex_bearing_r"), "W"
    if name.startswith("6321K73"):
        return ("wrist_rollers_l" if leaf["bbox"][0] < 268 else "wrist_rollers_r"), "W"
    if name.startswith("Part7^"):
        return ("wrist_roller_post_l" if leaf["bbox"][0] < 268 else "wrist_roller_post_r"), "W"
    if name.startswith("7804K118"):
        return "thumb_bearings", "H"
    if name.startswith("90591A250"):
        return "nuts_hand", "H"
    return None                                      # dummy_forearm_upper_shell: a bare surface, left out


def hand_parts():
    """{name: (shape in the modelled pose, body)}"""
    groups = {}
    for leaf in _sa.step_leaves(HAND_STEP):
        g = hand_group(leaf)
        if g:
            groups.setdefault(g[0], (g[1], []))[1].append(_sa.leaf_shape(leaf))
    return {n: ((v[0] if len(v) == 1 else Compound(children=v)), body) for n, (body, v) in groups.items()}


# ------------------------------------------------------------------- tendon channels through the owner's parts
# The tendon's path relative to each body, swept over the joints it crosses (each joint alone through its range,
# the wrist both ways, and the spread with a half-curled MCP), cut from that body's printed parts at CHANNEL_D:
# straight drilled channels where both ends ride the body, flared slots where the tendon swings out of a guide.
CHANNEL_D = 1.5                 # 0.8 tendon + clearance
THUMB_SWEEP = ([{}] + [{"TH_MCP": a} for a in (40, 80)] + [{"TH_IP": a} for a in (40, 80)]
               + [{"TH_C": a} for a in (25, 50)] + [{"TH_F": a} for a in (30, 60)] + [{"TH_MCP": 80, "TH_IP": 80}])
SWEEP_POSES = ([{}] + [{"ABD": a} for a in (-15, 15)] + [{"MCP": m} for m in (30, 60, 90)] +
               [{"PIP": q} for q in (30, 60, 90)] + [{"MCP": 90, "PIP": 90}] +
               [{"ABD": a, "MCP": 45} for a in (-15, 15)] +
               [{"WRIST_FLEX": w} for w in (-60, -30, 30, 60)] + [{"WRIST_DEV": d} for d in (-20, 30)])
NO_CUT = ("bearings", "pin", "sensor", "rail", "nuts_", "screws_")


def _expanded_entries(n):
    """the tendon's via points in the modelled pose as (body, point); a knuckle wrap is its start point on the joint's
    proximal body followed by the same point riding the distal body (where the arc ends when the joint bends)"""
    distal = {"MCP": "P", "PIP": "I", "DIP": "D", "ABD": "U"}
    thumb = {"TH_C": "TC", "TH_F": "TF", "TH_MCP": "TP", "TH_IP": "TD"}
    out = []
    for e in ALL_ROUTES[n]:
        if e[0] == "wrap" and e[1] in thumb:
            out += [(e[2], e[3]), (thumb[e[1]], e[3])]
        elif e[0] == "wrap":
            f, j = (e[1].split("_") if "_" in e[1] else ("T", e[1]))
            out += [(e[2], e[3]), (bn(f, distal[j]), e[3])]
        else:
            out.append((e[0], e[1]))
    return out


def _channel_tools(body):
    """straight drilled channels where both ends of a run ride this body, and a flared cone at each guide exit where
    the tendon swings out of the body (half-angle from the swing over SWEEP_POSES)"""
    tools = []
    base = [q for q in SWEEP_POSES if not any(k.startswith("WRIST") for k in q)]    # the wrist bends the tendon over
    for n in ROUTE:                                                                 # the guide lips (TENDONS: coupling)
        poses = ([{jn(n[0], k): v for k, v in q.items()} for q in base] if n[0] != "X"   # the tendon's own finger
                 else THUMB_SWEEP)                                                           # (the thumb's) moving
        R0 = {pose_i: body_xform(body, pose) for pose_i, pose in enumerate(poses)}
        ent = _expanded_entries(n)
        runs = list(enumerate(zip(ent, ent[1:])))
        # a joint: the route changes body at one point; the run leaving it also passes the end of the body it leaves
        # (a bone reaches past its joint axis), and the run arriving the start of the body it enters
        for k_, ((ba, a), (bb, b)) in list(runs):
            if math.dist(a, b) < 0.05 and ba != bb:
                if body == ba and k_ + 2 < len(ent) and ent[k_ + 2][0] == bb:
                    runs.append((-1, ((ba, a), ent[k_ + 2])))
                if body == bb and k_ >= 1 and ent[k_ - 1][0] == ba:
                    runs.append((-1, (ent[k_ - 1], (bb, b))))
        for k_, ((ba, a), (bb, b)) in runs:
            if math.dist(a, b) < 0.05:
                continue
            if ba == bb == body:
                A, B = Vector(*a), Vector(*b)
                d = (B - A).normalized()
                # the last run stops 0.8 short of the anchor: the knotted end bears on solid material
                A, B = A - d * 0.3, (B - d * 0.8 if k_ == len(ent) - 2 else B + d * 0.3)
                tools.append(Solid.make_cylinder(CHANNEL_D / 2, (B - A).length, Plane(origin=A, z_dir=d)))
            elif body in (ba, bb):
                A, B = Vector(*a), Vector(*b)              # the run's straight line in the modelled pose: through the
                d = (B - A).normalized()                   # material it passes there (the tendon swings away from it)
                # a last run into its anchor stops 0.8 short, like a straight one: the knot bears on the floor
                L_ = (B - A).length + (-0.5 if k_ == len(ent) - 2 and ROUTE[n][-1][0] not in ("F", "H") else 0.6)
                tools.append(Solid.make_cylinder(CHANNEL_D / 2, L_, Plane(origin=A - d * 0.3, z_dir=d)))
                p, (bo, q) = (a, (bb, b)) if ba == body else (b, (ba, a))
                dirs = []
                for i, pose in enumerate(poses):
                    R, t = R0[i]
                    Ro, to = body_xform(bo, pose)
                    qw = Ro @ np.asarray(q, float) + to                       # the far end in the world
                    ql = R.T @ (qw - t)                                       # ... seen from this body
                    v = ql - np.asarray(p, float)
                    if np.linalg.norm(v) > 1e-6:
                        dirs.append(v / np.linalg.norm(v))
                m = np.mean(dirs, axis=0)
                m = m / np.linalg.norm(m)
                half = max(math.degrees(math.acos(max(-1.0, min(1.0, float(m @ d_))))) for d_ in dirs)
                L = min(8.0, 0.5 * math.dist(a, b))
                r1 = CHANNEL_D / 2 + L * math.tan(math.radians(min(half, 35.0)))
                # the flare opens from the anchor's floor (0.8 short of it) where the run ends knotted in this body
                s0 = 0.8 if (body == bb and k_ == len(ent) - 2 and ROUTE[n][-1][0] not in ("F", "H")) else -0.3
                A = Vector(*p) + Vector(*m) * s0
                pl = Plane(origin=A, z_dir=Vector(*m))
                tools.append(Solid.make_cone(CHANNEL_D / 2, r1, L - s0, pl) if r1 > CHANNEL_D / 2 + 0.05 else
                             Solid.make_cylinder(CHANNEL_D / 2, L - s0, pl))
        # a thumb knuckle's wrap: the arc the tendon lays round the joint as it bends, grooved into the proximal
        # link's knuckle (the IP extensor's arc ran through the inter link's knuckle at 40-80 deg)
        for e in ALL_ROUTES[n]:
            if e[0] == "wrap" and e[2] == body and e[1].startswith("TH_"):
                top = max([q.get(e[1], 0.0) for q in THUMB_SWEEP] + [0.0])
                arc = [(_rotm(AXES[e[1]], top * k / 8)[0] @ np.asarray(e[3], float)
                        + _rotm(AXES[e[1]], top * k / 8)[1]) for k in range(9)]
                for a, b in zip(arc, arc[1:]):
                    A, B = Vector(*a), Vector(*b)
                    d = (B - A).normalized()
                    tools.append(Solid.make_cylinder(CHANNEL_D / 2, (B - A).length + 0.6, Plane(origin=A - d * 0.3, z_dir=d)))
    ent = THUMB_CABLE                                 # the thumb motor's cable: straight drillings, both bodies at
    for (ba, a), (bb, b) in zip(ent, ent[1:]):        # the wrist (it bends there, like the tendons, over the lips)
        if body in (ba, bb) and math.dist(a, b) > 0.05:
            A, B = Vector(*a), Vector(*b)
            d = (B - A).normalized()
            tools.append(Solid.make_cylinder(THUMB_CH_D / 2, (B - A).length + 1.0, Plane(origin=A - d * 0.5, z_dir=d)))
    for (b0, p0), (b1, p1), (b2, p2) in zip(ent, ent[1:], ent[2:]):     # a pocket at each turn: the cable's bend
        if body == b1:                                                  # rounds inside the corner
            tools.append(Pos(*p1) * Sphere(THUMB_CH_D / 2 + 0.6))
    return tools


def _fuzzy_cut(shape, tool, fuzz=0.01):
    """shape - tool with a fuzzy tolerance (imported faces and drilled channels nearly coincide), or None"""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    try:
        from OCP.TopTools import TopTools_ListOfShape
    except ImportError:
        from OCP.collections import List_TopoDS_Shape as TopTools_ListOfShape
    op = BRepAlgoAPI_Cut()
    a, t = TopTools_ListOfShape(), TopTools_ListOfShape()
    a.Append(shape.wrapped)
    t.Append(tool.wrapped)
    op.SetArguments(a)
    op.SetTools(t)
    op.SetFuzzyValue(fuzz)
    op.Build()
    if not op.IsDone() or op.Shape().IsNull():
        return None
    import build123d as _bd
    return _bd.Shape.cast(op.Shape())


def _fixed(shape):
    from OCP.ShapeFix import ShapeFix_Shape
    import build123d as _bd
    fx = ShapeFix_Shape(shape.wrapped)
    fx.Perform()
    return _bd.Shape.cast(fx.Shape())


def _left_in(shape, tool, n=400):
    """the fraction of points inside ``tool`` still inside ``shape`` (a classifier, not volumes: OCC's volume of a
    channel cut through an imported skin can be off by 10x, which turned good cuts away)"""
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_IN
    bb = tool.bounding_box()
    lo, hi = np.array([*bb.min]), np.array([*bb.max])
    pts = lo + np.random.default_rng(7).random((n, 3)) * (hi - lo)
    ct, cs = BRepClass3d_SolidClassifier(tool.wrapped), BRepClass3d_SolidClassifier(shape.wrapped)
    k_t = k_s = 0
    for p_ in pts:
        q = gp_Pnt(*map(float, p_))
        ct.Perform(q, 1e-6)
        if ct.State() != TopAbs_IN:
            continue
        k_t += 1
        cs.Perform(q, 1e-6)
        k_s += cs.State() == TopAbs_IN
    return k_s / max(1, k_t)


def _kept_round(before, after, tool, n=400, grow=2.0):
    """the fraction of material round ``tool`` (in its box grown by ``grow``, outside the tool) still there after the
    cut: a bad boolean that eats more than the tool shows here (OCC's volumes of the owner's imported pad are not to
    be trusted: 2955 mm3 reads 901 after any cut)"""
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_IN
    bb = tool.bounding_box()
    lo, hi = np.array([*bb.min]) - grow, np.array([*bb.max]) + grow
    pts = lo + np.random.default_rng(11).random((n, 3)) * (hi - lo)
    cb, ca, ct = (BRepClass3d_SolidClassifier(x.wrapped) for x in (before, after, tool))
    k0 = k1 = 0
    for p_ in pts:
        q = gp_Pnt(*map(float, p_))
        ct.Perform(q, 1e-6)
        if ct.State() == TopAbs_IN:
            continue
        cb.Perform(q, 1e-6)
        if cb.State() != TopAbs_IN:
            continue
        k0 += 1
        ca.Perform(q, 1e-6)
        k1 += ca.State() == TopAbs_IN
    return k1 / k0 if k0 else 1.0


def _cut_each(shape, tool, fz):
    """shape - tool, solid by solid: only the solids the tool reaches are cut (OCC cutting a compound of the owner's
    solids wrecked the one the tool never touched: the thumb tip's pad lost 60 % round a skeleton channel)"""
    sols = shape.solids()
    if len(sols) < 2:
        return (shape - tool) if fz is None else _fuzzy_cut(shape, tool, fz)
    tb = tool.bounding_box()
    out = []
    for q in sols:
        b = q.bounding_box()
        far = (b.max.X < tb.min.X or b.min.X > tb.max.X or b.max.Y < tb.min.Y or b.min.Y > tb.max.Y
               or b.max.Z < tb.min.Z or b.min.Z > tb.max.Z)
        x = None if far else q & tool
        if far or x is None or x.volume < 1e-4:
            out.append(q)
            continue
        r = (q - tool) if fz is None else _fuzzy_cut(q, tool, fz)
        if r is None:
            return None
        out += r.solids()
    return Compound(children=out)


def _cut_channels(name, shape, body):
    def build():
        bb = shape.bounding_box()
        near = [c for c in _channel_tools(body) if not (c.bounding_box().max.X < bb.min.X or c.bounding_box().min.X > bb.max.X
                or c.bounding_box().max.Y < bb.min.Y or c.bounding_box().min.Y > bb.max.Y
                or c.bounding_box().max.Z < bb.min.Z or c.bounding_box().min.Z > bb.max.Z)]
        hit = [c for c in near if (shape & c) is not None and (shape & c).volume > 1e-3]
        if not hit:
            return shape, [0.0, 0]
        out, skipped = shape, 0
        n0 = len(shape.solids())
        for c in hit:                    # one at a time: exact, then fuzzier; a result must be one valid body that lost
            want = _left_in(out, c)                                         # the material inside the tool, now
            done = None
            # exact, then fuzzier; then the same with the tool nudged 0.01 mm (a tool face coincident with a skin face
            # can defeat every tolerance)
            for fz, tool in [(fz_, c) for fz_ in (None, 0.001, 0.01)] + [(fz_, Pos(0.011, 0.007, 0.013) * c)
                                                                        for fz_ in (None, 0.001, 0.01)]:
                try:
                    r = _cut_each(out, tool, fz)
                except Exception:
                    r = None
                if r is not None and len(r.solids()) > n0:              # a channel through a thin wall: drop slivers
                    keep = sorted(r.solids(), key=lambda q: -q.volume)
                    if sum(q.volume for q in keep[n0:]) < 5.0:
                        r = keep[0] if n0 == 1 else Compound(children=keep[:n0])
                if r is not None and not r.is_valid:
                    r = _fixed(r)
                if (r is not None and r.is_valid and len(r.solids()) == n0
                        and _left_in(r, c) <= 0.02 * want + 0.005 and _kept_round(out, r, c) >= 0.98):
                    done = r
                    break
            if done is not None:
                out = done
            else:
                skipped += 1
        if skipped:
            print(f"tendon channels: {skipped} cut(s) in {name} failed and were left out")
        return out, [round(shape.volume - out.volume, 1), skipped]
    z_top = Z_GUIDE if body == "F" else Z_WRIST_GUIDE                 # the runs above touch none of this body's parts
    below = {n: [e for e in r if not (len(e) == 2 and e[0] == "F" and e[1][2] > z_top + 0.01)]
             for n, r in ROUTE.items() if any(b_ == body for b_, _ in _expanded_entries(n))}
    return _sa.memo(("tendon_channels", 25, repr(THUMB_CABLE), THUMB_CH_D, name, _sa.file_hash(HAND_STEP), repr(below), repr(AXES), repr(SWEEP_POSES),
                     repr(THUMB_SWEEP), CHANNEL_D), build, disk=True)


# ------------------------------------------------------------------------------------------------ build it
PREVIEW = os.environ.get("TENDON_HAND_PREVIEW") == "1"   # quick look: the owner's parts without the tendon channels
TONGUE_SCREWS = [(side, 902.0, z) for side in (-1, 1) for z in (-86.0, -95.0)]   # M3 through the U walls


def _trim_wrist_frame(shape):
    out = shape & (Pos(268.0, 905.0, Z_U_TOP) * Box(300, 300, 300, align=(Align.CENTER, Align.CENTER, Align.MAX)))
    for side, y, z in TONGUE_SCREWS:
        out = out - Pos(268.0, y, z) * Rot(0, 90, 0) * Cylinder(1.7, 60.0)
    return out


parts = {}
COLORS, MATERIALS, MASSES, PROCESS = {}, {}, {}, {}
BODY = {}
TENDON_CHANNELS = {}            # part -> mm3 removed: copy these channels into the Onshape parts
HAND_COLORS = {"skin": "#d9c3ae", "skeleton": "#f2f2ee", "casing": "#3a3d44", "steel": "#c4c7cc", "sensor": "#2f6b45"}

for name, (shape, body) in _sa.memo(("hand_parts", 3, HAND_STEP), hand_parts).items():
    if not any(k in name for k in NO_CUT) and not PREVIEW:
        shape, (cut, skipped) = _cut_channels(name, shape, body)
        if cut > 0 or skipped:
            TENDON_CHANNELS[name] = {"removed_mm3": cut, "cuts_failed": skipped}
    if name == "wrist_frame":                    # trimmed to the U stub; the pack base's screws through its walls
        shape = _sa.memo(("wrist_frame_trim", 1, Z_U_TOP, U_OUT, repr(TENDON_CHANNELS.get(name)), repr(ALL_ROUTES)),
                         lambda: _trim_wrist_frame(shape))
    parts[name] = place(shape, body)
    BODY[name] = body
    kind = ("skin" if "skin" in name else "steel" if any(k in name for k in ("bearing", "pin", "rail", "nuts", "screws"))
            else "sensor" if "sensor" in name else "casing" if name == "palm_casing" else "skeleton")
    COLORS[name] = HAND_COLORS[kind]
    MATERIALS[name] = {"skin": "silicone", "steel": "stainless steel", "sensor": "PCB"}.get(kind, "PLA")
    if name == "rail":
        MATERIALS[name] = "6061-T6 aluminium"

# --------------------------------------------------------------------------------------------- motor pack
TOP_T = 6.0
Z_TOP = layer_z(N_LAYERS - 1)["base"] + TOP_T          # the top block on the last layer's motor bases
# the decks' central hole: the tendons going down (the 5 x 4 pack's drop at up to 6.4; a ring's idlers stand further out)
CHANNEL_HOLE_R = 7.4 if PACK_STYLE == "quad" else max(e[4] for e in IDLER.values()) + 1.0


def _at(loc, shape):
    """the shape placed by loc, its geometry shared with the original: Location * shape and rotate() copy the whole
    B-rep (0.1 s for a spool's gear; every pose places 20 of them), and a part that is only placed keeps one mesh
    in a render however it turns"""
    import build123d as bd
    obj = shape.wrapped.Moved(loc.wrapped)
    out = Part(obj) if isinstance(shape, Part) else bd.Shape.cast(obj)
    out.label = shape.label
    return out


def _rz(shape, xy, deg):
    return _at(Pos(xy[0], xy[1], 0) * Rot(0, 0, deg) * Pos(-xy[0], -xy[1], 0), shape) if abs(deg) > 1e-9 else shape


def _down(shape, xy, z):
    """a part built along +Z from its face at z = 0, turned to face down with that face at z"""
    return _at(Pos(xy[0], xy[1], z) * Rot(180, 0, 0), shape)


# (every joint at zero, not the middle finger's alone: the other fingers' and the thumb's spools stood still)
L0 = {n: sum(math.dist(a, b) for a, b in zip(p, p[1:])) for n, p in tendon_routes({k: 0.0 for k in joint_angles()
                                                                                   if not k.endswith("DIP")}).items()}
ROUTES_NOW = tendon_routes()


def spool_deg(pose=None):
    """each spool's turn in ``pose``: what its tendon has reeled in, about world +Z"""
    return {n: spool_sign(n) * math.degrees((L0[n] - sum(math.dist(a, b) for a, b in zip(p, p[1:]))) / R_EFF)
            for n, p in (ROUTES_NOW if pose is None else tendon_routes(pose)).items()}


SPOOL_DEG = spool_deg()


def _insert_m3(length=5.7):
    """M3 heat-set insert as installed (4.0 hole, 5.7 long; the short one 4.0), centred on the origin along Z: the
    screw threads in it"""
    return Cylinder(2.0, length) - Cylinder(1.25, length + 0.1)


def _shell_insert(z):
    """a shell screw's insert: (length, hole depth); the top block's is the short one, clear of the top motors'
    pockets"""
    return (4.0, 5.0) if z > 0 else (5.7, 7.0)


def _low_head_m3(length):
    """DIN 7984 M3 low-head cap screw (head 5.5 x 2), head bearing face at z = 0, shank down (pilot diameter)"""
    return Cylinder(2.75, 2.0, align=C_MIN) + Pos(0, 0, -length) * Cylinder(1.25, length, align=C_MIN)


def _pinion_hub():
    """spigot in the rotor bore, flange on the rotor face (4 x M3 low-head in counterbores), 15 T m0.4 pinion"""
    hub = (Pos(0, 0, -2.5) * Cylinder(GL30["bore"] / 2 - 0.05, 2.5, align=C_MIN)
           + Cylinder(13.0, HUB_T, align=C_MIN)
           + Pos(0, 0, HUB_T) * spur_gear(MOD, PINION_T, PINION_W))
    for hx, hy in gl30_holes("rotor"):
        hub = hub - Pos(hx, hy, -0.1) * Cylinder(1.65, HUB_T + 0.2, align=C_MIN) \
                  - Pos(hx, hy, 1.5) * Cylinder(2.95, HUB_T, align=C_MIN)       # counterbore: M3 x 4 low head
    return hub


def _spool_unit():
    """60 T m0.4 gear + flanged 10 mm drum in one piece (steel), two 683 seats, the tendon's anchor hole"""
    unit = (spur_gear(MOD, GEAR_T, GEAR_W, bore=0)
            + Pos(0, 0, GEAR_W) * Cylinder(SPOOL_R + 2.0, FLANGE_T, align=C_MIN)
            + Pos(0, 0, GEAR_W + FLANGE_T) * Cylinder(SPOOL_R, DRUM_L, align=C_MIN)
            + Pos(0, 0, GEAR_W + FLANGE_T + DRUM_L) * Cylinder(SPOOL_R + 2.0, FLANGE_T, align=C_MIN))
    unit = unit - Pos(0, 0, -0.1) * Cylinder(2.0, UNIT_L + 0.2, align=C_MIN)            # pin clearance
    unit = unit - Pos(0, 0, -0.1) * Cylinder(3.52, 3.1, align=C_MIN)                    # 683 seats, both ends
    unit = unit - Pos(0, 0, UNIT_L - 3.0) * Cylinder(3.52, 3.1, align=C_MIN)
    unit = unit - Pos(0, SPOOL_R - 1.2, GEAR_W + 0.2) * Cylinder(0.6, DRUM_L + 1.0, align=C_MIN)   # tendon anchor
    return unit


def _idler_pulley():
    """the idler: a grooved pulley (groove radius RP - tendon radius), 2.6 wide, on a 2 mm pin; axis Z, centred"""
    g = RP - TENDON_OD / 2 - 0.15                     # the groove: the tendon runs in it, 0.15 clear
    # 1.2 wide: a tendon arriving inclined from its spool clears the flanges (0.7 thick)
    return (Cylinder(g + 0.75, 2.6) - Cylinder(g + 0.8, 1.2) + Cylinder(g, 1.2)) - Cylinder(1.05, 3.0)


GEAR_PAIRS = []
_SETS = {}                      # fasteners, bearings, idlers of a kind: one part each (the checks' part budget)


def _to_set(name, shape, color, material="steel"):
    _SETS.setdefault(name, []).append(shape)
    COLORS[name], MATERIALS[name] = color, material


HUB = _sa.memo(("pinion_hub", 4, MOD, PINION_T, PINION_W, HUB_T), _pinion_hub)
UNIT = _sa.memo(("spool_unit", 3, MOD, GEAR_T, GEAR_W, SPOOL_R, FLANGE_T, DRUM_L), _spool_unit)
PULLEY = _idler_pulley()
HUB_AT = {}                     # each hub's (axis xy, rotor face z, phase at spool angle 0): RENDER_POSE turns it
HUB_SCREWS = Compound(children=[Pos(hx, hy, 1.52) * _low_head_m3(4.0) for hx, hy in gl30_holes("rotor")])   # 0.02 off
deck_cuts = {k: [] for k in range(N_LAYERS + 1)}     # what each deck (0 base .. 4 top) loses: tools in place
for n, (k, q) in PACK.items():
    z = layer_z(k)
    m, u = motor_xy(q), unit_xy(q)
    phi_mu = math.degrees(math.atan2(*(u - m)[::-1]))
    lead = math.degrees(math.atan2(LEAD_DIR[q][1], LEAD_DIR[q][0])) - 90.0      # the lead exit (local +Y once down)
    spool = SPOOL_DEG[n]
    rot_p = -RATIO * spool
    phase_p = phi_mu + 180.0 / PINION_T
    parts[f"motor_{n}"] = _rz(_down(gl30("stator"), m, z["rotor"]), m, lead)
    parts[f"motor_rotor_{n}"] = _rz(_down(gl30("rotor"), m, z["rotor"]), m, phase_p + rot_p)
    parts[f"pinion_hub_{n}"] = _rz(_down(HUB, m, z["rotor"]), m, phase_p + rot_p)
    HUB_AT[n] = (m, z["rotor"], phase_p)
    _to_set("screws_hub", _rz(_down(HUB_SCREWS, m, z["rotor"]), m, phase_p + rot_p), "#202124")
    parts[f"spool_{n}"] = _rz(_down(UNIT, u, z["gear_top"]), u, phi_mu + 180.0 + spool)
    GEAR_PAIRS.append((f"pinion_hub_{n}", f"spool_{n}"))
    for zb in (z["unit"], z["gear_top"] - 3.0):
        _to_set("bearings_pack", Pos(u[0], u[1], zb) * ball_bearing("683"), "#c4c7cc")
    _to_set("pin_pack", Pos(u[0], u[1], deck_top(k) - DECK_T) * Cylinder(1.5, DECK_T + UNIT_GAP + UNIT_L + CLIP_T,
                                                                          align=C_MIN), "#c4c7cc")
    _to_set("clip_pack", Pos(u[0], u[1], z["gear_top"]) * (Cylinder(3.0, CLIP_T, align=C_MIN)
                                                          - Cylinder(1.5, CLIP_T + 0.1, align=C_MIN)), "#c4c7cc")
    deck_cuts[k].append(Pos(u[0], u[1], deck_top(k) - DECK_T - 0.1) * Cylinder(1.5, DECK_T + 0.2, align=C_MIN))
    # stator: 3 x M3 x 5 low head from the deck above (counterbored), the lead exit slot through it; built in the
    # GL30's own frame (base face at z = -length, the deck beyond it) and moved exactly as the stator is
    T_, I_, d_, _ = _idler(n)
    zb = -GL30["length"]
    th = TOP_T if k + 1 == N_LAYERS else DECK_T          # the deck (or top block) over these motors
    to_place = lambda s_: _rz(_down(s_, m, z["rotor"]), m, lead)
    tool, scr = [], []
    for hx, hy in gl30_holes("base"):
        tool += [Pos(hx, hy, zb - th - 0.1) * Cylinder(1.7, th + 0.2, align=C_MIN),
                 Pos(hx, hy, zb - th - 0.1) * Cylinder(2.95, th - 1.6 + 0.2, align=C_MIN)]
        scr.append(Pos(hx, hy, zb - 1.6) * Rot(180, 0, 0) * _low_head_m3(5.0))
    lx, ly, llx, lly = GL30["lead"]
    tool.append(Pos(lx, ly + lly / 2 - 0.5, zb - th - 0.1) * Box(llx + 1.0, lly + 1.0, th + 0.2,
                                                     align=(Align.CENTER, Align.CENTER, Align.MIN)))
    tool.append(Pos(0, 0, zb - 1.0) * Cylinder(5.0, 1.1, align=C_MIN))      # the base spigot's seat
    deck_cuts[k + 1] += [to_place(t) for t in tool]
    _to_set("screws_motor", to_place(Compound(children=scr)), "#202124")
    # the idler: in a slot of this layer's deck, on a pin across it
    pz = z["idler"]
    ax = math.degrees(math.atan2(d_[1], d_[0]))
    pul = Pos(I_[0], I_[1], pz) * Rot(0, 0, ax) * Rot(90, 0, 0) * PULLEY
    _to_set(f"idlers_{n[0]}", pul, "#d8d8d2", "POM")
    _to_set("pin_idlers", Pos(I_[0], I_[1], pz) * Rot(0, 0, ax) * Rot(90, 0, 0) * Cylinder(1.0, 5.2), "#c4c7cc")
    deck_cuts[k].append(Pos(I_[0], I_[1], pz) * Rot(0, 0, ax) * Box(6.4, 3.2, 6.6))   # the pulley's slot
    deck_cuts[k].append(Pos(I_[0], I_[1], pz) * Rot(0, 0, ax) * Rot(90, 0, 0) * Cylinder(1.0, 5.4))   # its pin
    COLORS.update({f"motor_{n}": "#2b2d31", f"motor_rotor_{n}": "#1d1f22", f"pinion_hub_{n}": "#b8bcc2",
                   f"spool_{n}": "#c9a44c"})
    MATERIALS.update({f"motor_{n}": "aluminium", f"motor_rotor_{n}": "steel", f"pinion_hub_{n}": "steel",
                      f"spool_{n}": "steel"})
    MASSES.update({f"motor_{n}": GL30["mass_g"] - 14.0, f"motor_rotor_{n}": 14.0})
    PROCESS.update({f"pinion_hub_{n}": "turned", f"spool_{n}": "turned"})
for k, v in _SETS.items():
    parts[k] = v[0] if len(v) == 1 else Compound(children=v)

# ---------------------------------------------------------------------------------------------- forearm shells
# The forearm's skin: two PETG halves (front / back, split at y = Y_SPLIT), round: superellipse sections hugging the
# four motor columns, a neck tapering into the wrist below the pack, a domed elbow end. Below Z_RELIEF the back is cut
# away over the deviation yoke's sweep (its parts rise to z -89 there, measured over -20..30 deg); in front the yoke
# stays below z -106. Each half is held by M3 screws into heat-set inserts in the base and top blocks.
SHELL_T = 2.5
SE_N = 3.0 if PACK_STYLE == "quad" else 2.0       # superellipse exponent: 2 a circle, large a square
AX = 42.5 if PACK_STYLE == "quad" else round(R_MOTOR + GL30["od"] / 2 + 4.3, 1)   # outer half-width = half-depth: the motors clear inside
FLARE = 3.5                                       # the forearm swells this much toward the elbow (eased in from z -60)
GROOVES = [(-44.0, 1.6), (-39.0, 1.6)]            # (z, width) accent grooves, 0.6 deep: over the intakes, under the dome


def ax_at(z):
    """the shell's outer half-width at height z: AX at the wrist end, AX + FLARE at the elbow, eased"""
    t = min(1.0, max(0.0, (z + 60.0) / (Z_FAN0 + 64.0)))
    return AX + FLARE * t * t * (3.0 - 2.0 * t)

Y_SPLIT = YC + 2.0
Z_BACK0 = Z_FRONT0 = -98.0
Z_RELIEF = -88.0
# the harness (8 mm) rises beside the fan and leaves through the dome's shoulder along the arm, in a rubber boot,
# to a short pigtail with an inline plug: its hole straddles the halves' split, so the halves capture the cable
CABLE_X = XC + 30.0
HARNESS_R = 4.6
# Cooling: 16 GL30s give ~20 W in a sustained grasp (flexors at 25 N), which a sealed PETG tube cannot shed (THERMAL:
# ~165 C air). A 40 mm fan on a deck over the harness board blows out through slots in the dome's top; air comes in
# through slots round the first layer, rises past all four layers (the decks' centre holes and wiring notches) and
# leaves at the elbow.
FAN_DECK_T = 2.0
Z_FAN0 = Z_TOP + 16.0                             # the fan deck's top: the fan sits on it
Z_CAB = Z_TOP + 6.85                              # the harness cable's axis: level out of its connector (PCB_Z + 3.85)
Z_SHELL_TOP = Z_FAN0 + 20.0                       # outer top of the dome: 10 mm of fan, 7.5 of exhaust plenum
INTAKE = [(a_, -59.0) for a_ in list(range(30, 151, 20)) + list(range(210, 331, 20))]   # (angle deg, z): 2.5 x 14 slots
EXHAUST_DY = (-13.75, -8.25, -2.75, 2.75, 8.25, 13.75)   # a grille over the fan: 4.3 slots, 1.2 ribs, 34 long (68 % open)
EXHAUST_W, EXHAUST_L = 4.3, 34.0
# (z, half-width, half-depth front, half-depth back) of the outer surface, wrist to elbow; the straight run is pinned
# by evenly spaced equal sections (a spline loft through few sections overshoots)
GROOVES += [(Z_FAN0 - 4.0, 1.6), (Z_FAN0 - 9.0, 1.6)]
SHELL_SECTIONS = ([(Z_BACK0, 31.0, 24.0 + YC - 902.5, 10.5 - YC + 902.5), (-93.0, 35.0, 30.0, 18.0),
                   (-88.0, 39.0, 36.0, 30.0), (-83.0, AX - 0.4, AX - 0.4, AX - 0.4)]
                  + [(z_, ax_at(z_), ax_at(z_), ax_at(z_)) for z_ in
                     (round(-78.0 + k * (Z_FAN0 + 4.0 + 78.0) / 15, 3) for k in range(16))]
                  + [(Z_SHELL_TOP - dz, AX + FLARE - d, AX + FLARE - d, AX + FLARE - d)
                     for dz, d in ((8.0, 1.5), (4.0, 5.0), (1.5, 11.0), (0.0, 18.0))])


def _section(z, ax, bf, bb, inset=0.0, n_pts=72):
    pts = []
    for k in range(n_pts):
        t = 2 * math.pi * k / n_pts
        c, s_ = math.cos(t), math.sin(t)
        x = (ax - inset) * math.copysign(abs(c) ** (2 / SE_N), c)
        y = ((bb if s_ > 0 else bf) - inset) * math.copysign(abs(s_) ** (2 / SE_N), s_)
        pts.append((XC + x, YC + y, z))
    return Wire([Edge.make_spline([Vector(*q) for q in pts], periodic=True)])


def _skin_solids():
    """(outer solid, cavity): two lofts, the cavity's sections moved in by SHELL_T, its top SHELL_T lower, open at
    the wrist"""
    outer = Solid.make_loft([_section(*sec) for sec in SHELL_SECTIONS])
    last = len(SHELL_SECTIONS) - 1
    cavity = Solid.make_loft([_section(sec[0] - (1.0 if i == 0 else 0.0) - (SHELL_T if i == last else 0.0), *sec[1:],
                                       inset=SHELL_T) for i, sec in enumerate(SHELL_SECTIONS)])
    return outer, cavity


# (a round shell turns away from an insert sooner than the square one: its screws stand closer to the split)
SHELL_SCREWS = [(side, YC + dy, z) for side in (-1, 1) for dy in ((-14.0, 14.0) if PACK_STYLE == "quad" else (-6.0, 6.0))
                for z in (Z_U_TOP + 4.0, Z_TOP - TOP_T / 2)]


def shell_x(y, inset=0.0, z=None):
    """the shell's surface (outer, or moved in by inset) at y, on the +x side, at height z (the flare; None: AX)"""
    a = (ax_at(z) if z is not None else AX) - inset
    return a * (1.0 - min(abs(y - YC) / a, 1.0) ** SE_N) ** (1.0 / SE_N)


def _shells():
    outer, cavity = _skin_solids()
    body = outer - cavity
    body = body - Pos(XC, YC + 10.0, Z_RELIEF) * Box(300, 100, 50, align=(Align.CENTER, Align.MIN, Align.MAX))
    for side, y, z in SHELL_SCREWS:
        body = body - Pos(XC + side * shell_x(y, 0.0, z), y, z) * Rot(0, 90, 0) * Cylinder(1.7, 12.0)
        # a spot face: the curved skin bulges under the head off the hole's centre line, the head seats flat
        body = body - Pos(XC + side * (shell_x(y, 0.0, z) + 2.0), y, z) * Rot(0, 90, 0) * Cylinder(3.0, 4.0)
    body = body - Pos(CABLE_X, YC, Z_SHELL_TOP - 12.0) * Cylinder(HARNESS_R, 20.0, align=C_MIN)   # the harness
    for a_, z in INTAKE:                                                                  # intake slots
        t = math.radians(a_)
        r = ax_at(z) / (abs(math.cos(t)) ** SE_N + abs(math.sin(t)) ** SE_N) ** (1 / SE_N)  # the surface's radius there
        body = body - Pos(XC + (r - 1.0) * math.cos(t), YC + (r - 1.0) * math.sin(t), z) * Rot(0, 0, a_) * \
            Box(10.0, 2.5, 14.0)
    for zg, wg in GROOVES:                                                                 # accent grooves
        a_ = ax_at(zg)
        ring = (extrude(Face(_section(zg - wg / 2, a_ + 1.0, a_ + 1.0, a_ + 1.0)), wg)
                - extrude(Face(_section(zg - wg / 2, a_, a_, a_, inset=0.6)), wg))
        body = body - ring
    for dy in EXHAUST_DY:                                                                  # the exhaust grille
        body = body - Pos(XC, YC + dy, Z_SHELL_TOP - 4.0) * Box(EXHAUST_L, EXHAUST_W, 10.0)
    back = body & (Pos(XC, Y_SPLIT + 500, 0) * Box(400, 1000, 1000))
    front = body & (Pos(XC, Y_SPLIT - 500, 0) * Box(400, 1000, 1000))
    return Compound(children=[back, front, cavity])


_shell_c = _sa.memo(("forearm_shells", 15, FLARE, repr(GROOVES), EXHAUST_W, EXHAUST_L, HARNESS_R, CABLE_X, repr(INTAKE), EXHAUST_DY, repr(SHELL_SECTIONS), SE_N, SHELL_T, Y_SPLIT, Z_RELIEF, XC, YC,
                     tuple(SHELL_SCREWS)), _shells, disk=True)
_sv = sorted(_shell_c.solids(), key=lambda q: q.volume)          # the cavity is by far the largest
CAVITY = _sv[-1]
DECK_FIT = 0.6                                    # the decks slide into the shell with this clearance all round


def _deck_outline():
    """the cavity moved in by DECK_FIT: the decks' outline (a face shared with the shell would read as an overlap)"""
    return Solid.make_loft([_section(sec[0] - (1.0 if i == 0 else 0.0), *sec[1:], inset=SHELL_T + DECK_FIT)
                            for i, sec in enumerate(SHELL_SECTIONS)])


DECK_OUTLINE = _sa.memo(("deck_outline", 1, repr(SHELL_SECTIONS), SE_N, SHELL_T, DECK_FIT, XC, YC), _deck_outline,
                        disk=True)
_halves = _sv[:-1]
_shell_parts = {"forearm_front": Compound(children=[q for q in _halves if q.center().Y < Y_SPLIT]),
                "forearm_back": Compound(children=[q for q in _halves if q.center().Y >= Y_SPLIT])}
for k, v in _shell_parts.items():
    parts[k] = v
    COLORS[k], MATERIALS[k] = "#e9e9e4", "PETG"


def _slab(z0, z1):
    """the cavity's section between two heights: a deck's outline"""
    return DECK_OUTLINE & (Pos(XC, YC, z0) * Box(200, 200, z1 - z0, align=(Align.CENTER, Align.CENTER, Align.MIN)))


# ------------------------------------------------------------------------------------------- the deck stack
# Decks (PA12-CF, 4 mm) between the layers: each carries its layer's unit pins and idlers on top and the layer below's
# motors under it (3 x M3 low head each, counterbored). The base block (deck 0) plugs into the wrist frame's U stub
# like the old rail end (a tongue shaped to the U's inside, 2 x M3 per side through the U walls); the top block caps
# the stack. Four M3 tie rods through spacer tubes (6061, 5 x 0.8) clamp it all, threaded into inserts in the base.
Y_TONGUE0 = 884.5
# the tendons' runs from the base to the wrist, drilled through the base block (tongue included)
FAN = ([(a_[1], b_[1]) for n in PACK for a_, b_ in zip(pack_path(n), pack_path(n)[1:]) if b_[1][2] < Z_GUIDE + 0.1]
       + [(pack_path(n)[-1][1], (*CELLS[n], Z_WRIST_GUIDE)) for n in PACK])     # every run into the base block


def _deck_solids():
    """the five deck blocks, base first, each drilled and cut (pose-free: memoized on disk below)"""
    decks = {}
    for k in range(N_LAYERS + 1):
        if k == 0:
            d_ = _slab(Z_U_TOP, Z_GUIDE)
            d_ = d_ + Pos((U_IN[0] + U_IN[1]) / 2, (Y_TONGUE0 + U_IN[2]) / 2, Z_END_PLATE) * \
                Box(U_IN[1] - U_IN[0], U_IN[2] - Y_TONGUE0, Z_U_TOP - Z_END_PLATE,
                    align=(Align.CENTER, Align.CENTER, Align.MIN))
        elif k < N_LAYERS:
            d_ = _slab(deck_top(k) - DECK_T, deck_top(k))
        else:
            d_ = _slab(deck_top(k) - DECK_T, Z_TOP)
        z0d = d_.bounding_box().min.Z if k else Z_U_TOP
        z1d = deck_top(k) if k < N_LAYERS else Z_TOP
        tools = list(deck_cuts[k])
        if 0 < k < N_LAYERS:
            tools.append(Pos(XC, YC, z0d - 0.1) * Cylinder(CHANNEL_HOLE_R, z1d - z0d + 0.2, align=C_MIN))
        for g_, (cx, cy) in enumerate(COLS):
            tools.append(Pos(cx, cy, z0d - 0.1) * Cylinder(1.7, z1d - z0d + 0.2, align=C_MIN))
            a_ = math.atan2(cy - YC, cx - XC)
            ch = (XC + (COL_R + 1.5) * math.cos(a_), YC + (COL_R + 1.5) * math.sin(a_))
            tools.append(Pos(ch[0], ch[1], z0d - 0.1) * Rot(0, 0, math.degrees(a_)) *
                         Pos(0, -9.0 if WIRE_SIDE[g_] > 0 else -16.0, 0) *
                         Box(5.0, 25.0, z1d - z0d + 0.2, align=(Align.CENTER, Align.MIN, Align.MIN)))   # wiring notch
        for t_ in tools:
            d_ = d_ - t_
        decks[k] = d_
    for a_, b_ in FAN:
        A, B = Vector(*a_), Vector(*b_)
        dv = (B - A).normalized()
        decks[0] = decks[0] - Solid.make_cylinder(CHANNEL_D / 2, (B - A).length + 1.0, Plane(origin=A - dv * 0.5, z_dir=dv))
        decks[0] = decks[0] - Solid.make_cone(CHANNEL_D / 2 + 1.0, CHANNEL_D / 2, 1.01,
                                              Plane(origin=A - dv * 0.01, z_dir=dv))
    _tf = [e for e in THUMB_CABLE if e[0] == "F"]
    for (_, a_), (_, b_) in zip(_tf, _tf[1:]):                              # the thumb motors' cable, wrist to notch
        A, B = Vector(*a_), Vector(*b_)
        dv = (B - A).normalized()
        decks[0] = decks[0] - Solid.make_cylinder(THUMB_CH_D / 2, (B - A).length + 1.0, Plane(origin=A - dv * 0.5,
                                                                                                 z_dir=dv))
        decks[0] = decks[0] - Pos(*b_) * Sphere(THUMB_CH_D / 2 + 0.6)
    for side, y, z in TONGUE_SCREWS:
        decks[0] = decks[0] - Pos(U_IN[0] if side < 0 else U_IN[1], y, z) * Rot(0, 90, 0) * Cylinder(2.0, 16.0)
    decks[0] = decks[0] - parts["wrist_frame"]   # the tongue takes the U's inside as it is (its ribs into the rail slots)
    for side, y, z in SHELL_SCREWS:              # the shell screws' inserts in the base and top blocks
        kb = 0 if z < 0 else N_LAYERS
        x_in = XC + side * (shell_x(y, SHELL_T, z) - 0.3)
        li, hd = _shell_insert(z)
        decks[kb] = decks[kb] - Pos(x_in - side * (hd / 2 - 0.5), y, z) * Rot(0, 90, 0) * Cylinder(2.0, hd)
    for cx, cy in COLS:                          # the tie rods' inserts in the base
        decks[0] = decks[0] - Pos(cx, cy, Z_GUIDE - 6.0) * Cylinder(2.0, 6.1, align=C_MIN)
    # (the channel flares leave zero-volume slivers: the block is its largest solid)
    return Compound(children=[max(decks[k].solids(), key=lambda q_: q_.volume) for k in range(N_LAYERS + 1)])


def _fp(shape):
    """a shape's fingerprint for a memo key: volume and bounding box, rounded"""
    b = shape.bounding_box()
    return (round(shape.volume, 3), *(round(v, 3) for v in (*b.min, *b.max)))


_DECK_KEY = ("pack_decks", 4, repr(THUMB_CABLE), THUMB_CH_D, _fp(DECK_OUTLINE), _fp(parts["wrist_frame"]), PREVIEW,
             tuple(tuple(_fp(t_) for t_ in deck_cuts[k]) for k in range(N_LAYERS + 1)),
             repr(COLS), repr([(tuple(map(float, a_)), tuple(map(float, b_))) for a_, b_ in FAN]), repr(TONGUE_SCREWS),
             repr(SHELL_SCREWS), tuple(round(shell_x(y, SHELL_T, z), 4) for _, y, z in SHELL_SCREWS), Z_U_TOP, Z_GUIDE,
             Z_END_PLATE, repr(U_IN), Y_TONGUE0, DECK_T, Z_TOP, CHANNEL_HOLE_R, CHANNEL_D, XC, YC,
             tuple(round(deck_top(k), 4) for k in range(N_LAYERS + 1)))
_deck_c = sorted(_sa.memo(_DECK_KEY, _deck_solids, disk=True).solids(), key=lambda q_: q_.bounding_box().min.Z)
for side, y, z in SHELL_SCREWS:
    x_in = XC + side * (shell_x(y, SHELL_T, z) - 0.3)         # the block's edge under the shell, an insert in it
    li, _ = _shell_insert(z)
    _to_set("insert_shell", Pos(x_in - side * li / 2, y, z) * Rot(0, 90, 0) * _insert_m3(li), "#b5a642", "brass")
    _to_set(f"screws_shell_{'l' if side < 0 else 'r'}", Pos(XC + side * shell_x(y, 0.0, z), y, z) * Rot(0, 90 * side, 0) *
            socket_head_screw("M3", 8 if z < 0 else 6, thread="pilot"), "#202124")          # M3 x 6 into the short insert
for cx, cy in COLS:
    _to_set("insert_pack", Pos(cx, cy, Z_GUIDE - 2.85) * _insert_m3(), "#b5a642", "brass")
for k in range(N_LAYERS + 1):
    nm = "pack_base" if k == 0 else ("pack_top" if k == N_LAYERS else f"pack_deck_{k}")
    parts[nm] = _deck_c[k]
    COLORS[nm], MATERIALS[nm] = "#3a3d44", "PA12-CF"
# tie rods (M3 studs, nuts on the top block) and the spacer tubes between the decks
for cx, cy in COLS:
    _to_set("bolts_tie", Pos(cx, cy, Z_GUIDE - 5.7) * Cylinder(1.25, Z_TOP + 2.4 - Z_GUIDE + 5.7, align=C_MIN), "#202124")
    _to_set("nuts_tie", Pos(cx, cy, Z_TOP) * (Cylinder(3.0, 2.4, align=C_MIN) - Cylinder(1.25, 2.5, align=C_MIN)),
            "#202124")
    for k in range(N_LAYERS):
        z0s = deck_top(k)
        z1s = deck_top(k + 1) - DECK_T
        _to_set("spacers", Pos(cx, cy, z0s) * (Cylinder(2.5, z1s - z0s, align=C_MIN) - Cylinder(1.7, z1s - z0s + 0.1,
                                                                                              align=C_MIN)),
                "#9aa0a6", "6061-T6 aluminium")
for k in ("bolts_tie", "nuts_tie", "spacers", "insert_shell", "insert_pack", "screws_shell_l", "screws_shell_r"):
    parts[k] = Compound(children=_SETS[k])
parts["screws_tongue"] = Compound(children=[Pos(U_OUT[0] if side < 0 else U_OUT[1], y, z) *
                                            Rot(0, 90 * side, 0) * _low_head_m3(10.0) for side, y, z in TONGUE_SCREWS])
parts["insert_tongue"] = Compound(children=[Pos((U_IN[0] + 3.5) if side < 0 else (U_IN[1] - 3.5), y, z) *
                                            Rot(0, 90, 0) * _insert_m3() for side, y, z in TONGUE_SCREWS])
COLORS.update({"screws_tongue": "#202124", "insert_tongue": "#b5a642"})
MATERIALS.update({"screws_tongue": "steel", "insert_tongue": "brass"})

# ------------------------------------------------------------------------------------------------- wiring
# Each GL30's leads (3 phases + its encoder: a 2 mm bundle) leave its base face up through the deck above, turn out to
# one of the four channels beside the tie rods and run up them, over the top block, to a harness board under the
# elbow dome; the harness leaves through the dome's shoulder. The motor drivers are off-arm (GL30s have none).
LEAD_OD = 2.0
WIRE_SLOTS = [(COL_R + r_, t_) for r_, t_ in ((0.4, 4.3), (0.4, 6.5), (2.6, 4.3), (2.6, 6.5), (1.5, 8.7))]   # (radius, beside the rod) per layer
PCB_Z = Z_TOP + 3.0                               # board on two posts of the top block, over the nuts
PCB_W, PCB_D, PCB_T = 24.0, 30.0, 1.6
if PACK_STYLE == "quad":
    PCB_SCREWS = [(XC + sx * 9.0, YC + dy) for sx, dy in ((-1, -11.0), (1, 11.0))]   # diagonal: clear of the connector
else:
    PCB_SCREWS = [(XC, YC - 8.0), (XC, YC + 8.0)]    # where none of the five gaps' leads end (8.8 mm from the nearest)
_TOP_POSTS = [(XC + sx * 16.0, YC + sy * 16.0) for sx in (-1, 1) for sy in (-1, 1)] + PCB_SCREWS   # the fan's (FAN_HOLES) too
_wires = {g: [] for g in range(len(COLS))}
for n, (k, q) in PACK.items():
    g = WIRE_GAPS[q]
    m = motor_xy(q)
    z = layer_z(k)
    e = m + 14.5 * np.array(LEAD_DIR[q])
    a_ = math.atan2(COLS[g][1] - YC, COLS[g][0] - XC)
    tang = np.array([-math.sin(a_), math.cos(a_)])
    rr, tt = WIRE_SLOTS[k]                       # beside the tie rod, on the motor's side
    tt *= WIRE_SIDE[g]
    ch = np.array([XC + rr * math.cos(a_), YC + rr * math.sin(a_)]) + tang * tt
    zr = z["base"] + DECK_T + 1.2                # over the deck
    edge = np.array([XC + (PCB_W / 2 + 1.0) * math.cos(a_), YC + (PCB_D / 2 + 1.0) * math.sin(a_)]) + tang * tt
    # no stub ends: a 1 mm leg would force the bend under the lead's own radius and break the sweep; the lead
    # leaves the motor level over its deck and ends under the board's edge pads
    # over the top block to the board: round any of the fan's or the board's posts the straight run would meet (a
    # ring's five gaps cannot all miss the fan's four posts; the 5 x 4 pack's runs miss them)
    p0_ = e if k == N_LAYERS - 1 else ch
    over = []
    for q_ in _TOP_POSTS:
        w_ = np.array(q_) - p0_
        u_ = float(np.clip(w_ @ (edge - p0_) / ((edge - p0_) @ (edge - p0_)), 0.0, 1.0))
        off_ = w_ - u_ * (edge - p0_)
        if 0.0 < u_ < 1.0 and np.linalg.norm(off_) < 3.0 + LEAD_OD / 2 + 0.8:
            over.append((u_, tuple(np.array(q_) - off_ / np.linalg.norm(off_) * (3.0 + LEAD_OD / 2 + 1.0 + (tt - 4.3)))))
    mid = [(*w_, Z_TOP + 1.5) for _, w_ in sorted(over)]
    if k == N_LAYERS - 1:                    # the top layer: straight over the top block to the board
        pts = [(*e, Z_TOP + 1.5), *mid, (*edge, Z_TOP + 1.5)]
    else:
        pts = [(*e, zr), (*ch, zr), (*ch, Z_TOP + 1.5), *mid, (*edge, Z_TOP + 1.5)]
    _wires[g].append(cable(pts, LEAD_OD, bend_r=2.0))
for g, ws in _wires.items():
    k_ = f"cable_motors_{GAP_NAMES[g]}"
    parts[k_] = Compound(children=ws)
    COLORS[k_], MATERIALS[k_] = "#1b1b1b", "PVC"
pcb = Pos(XC, YC, PCB_Z) * Box(PCB_W, PCB_D, PCB_T, align=(Align.CENTER, Align.CENTER, Align.MIN))
for px, py in PCB_SCREWS:
    pcb = pcb - Pos(px, py, PCB_Z - 0.1) * Cylinder(1.1, PCB_T + 0.2, align=C_MIN)
    parts["pack_top"] = (parts["pack_top"] + Pos(px, py, Z_TOP) * Cylinder(3.0, PCB_Z - Z_TOP, align=C_MIN)
                         - Pos(px, py, Z_TOP - 2.5) * Cylinder(0.8, PCB_Z - Z_TOP + 2.6, align=C_MIN))  # M2 pilot, 5.5 deep
parts["harness_pcb"] = pcb
parts["screws_pcb"] = Compound(children=[Pos(px, py, PCB_Z + PCB_T) * socket_head_screw("M2", 5, thread="pilot")
                                         for px, py in PCB_SCREWS])
CONN_H = 4.5                                      # a right-angle header at the board's +x edge, the cable level
assert abs(PCB_Z + PCB_T + CONN_H / 2 - Z_CAB) < 1e-6
parts["conn_harness"] = Pos(XC + PCB_W / 2 - 3.0, YC, PCB_Z + PCB_T) * Box(6.0, 12.0, CONN_H, align=(Align.CENTER,
                                                                                                   Align.CENTER, Align.MIN))
Z_PLUG = Z_SHELL_TOP + 40.0                       # the pigtail's inline plug (12-way circular, ~14 x 26)
parts["cable_harness"] = cable([(XC + PCB_W / 2, YC, Z_CAB), (CABLE_X, YC, Z_CAB), (CABLE_X, YC, Z_PLUG + 2.0)], 8.0,
                               bend_r=8.0)
# the boot: a rubber sleeve moulded to the dome's shoulder round the hole, tapering up the cable; its nose fills the
# hole round the cable
_boot = (Pos(CABLE_X, YC, Z_SHELL_TOP - 5.0) * Cylinder(6.0, 6.0, align=C_MIN)
         + Pos(CABLE_X, YC, Z_SHELL_TOP + 1.0) * Solid.make_cone(6.0, 4.6, 12.0))
parts["boot_harness"] = (_boot - Pos(CABLE_X, YC, Z_SHELL_TOP - 6.0) * Cylinder(4.0, 20.0, align=C_MIN)
                         - parts["forearm_back"] - parts["forearm_front"])
_plug = (Pos(CABLE_X, YC, Z_PLUG - 4.0) * Solid.make_cone(4.8, 6.5, 6.0)
         + Pos(CABLE_X, YC, Z_PLUG + 2.0) * Cylinder(7.0, 24.0, align=C_MIN))
for k in range(5):                                # the coupling nut's knurl
    _plug = _plug - Pos(CABLE_X, YC, Z_PLUG + 14.0 + 2.2 * k) * (Cylinder(7.5, 1.0, align=C_MIN)
                                                                 - Cylinder(6.6, 1.0, align=C_MIN))
parts["plug_harness"] = (_plug - Pos(CABLE_X, YC, Z_PLUG - 4.5) * Cylinder(4.0, 6.5, align=C_MIN)
                         - Pos(CABLE_X, YC, Z_PLUG + 22.0) * Cylinder(5.0, 4.1, align=C_MIN))   # the mating socket
# the fan deck: a PETG plate filling the tube's section, a 37 mm hole under the fan's blades, on four posts of the top
# block at the fan's corner holes (M3 x 16 through the fan and deck into the posts); it baffles the dome off from the
# pack, so the fan draws through the pack, not round itself
FAN_HOLES = [(XC + sx * 16.0, YC + sy * 16.0) for sx in (-1, 1) for sy in (-1, 1)]
_deck_f = _slab(Z_FAN0 - FAN_DECK_T, Z_FAN0) - Pos(XC, YC, Z_FAN0 - FAN_DECK_T - 0.1) * Cylinder(18.5, FAN_DECK_T + 0.2,
                                                                                                   align=C_MIN)
_deck_f = _deck_f - Pos(CABLE_X, YC, Z_FAN0 - FAN_DECK_T - 0.1) * Cylinder(4.6, FAN_DECK_T + 0.2, align=C_MIN)  # harness
for fx, fy in FAN_HOLES:
    _deck_f = _deck_f - Pos(fx, fy, Z_FAN0 - FAN_DECK_T - 0.1) * Cylinder(1.7, FAN_DECK_T + 0.2, align=C_MIN)
    parts["pack_top"] = (parts["pack_top"] + Pos(fx, fy, Z_TOP) * Cylinder(3.0, Z_FAN0 - FAN_DECK_T - Z_TOP, align=C_MIN)
                         - Pos(fx, fy, Z_FAN0 - FAN_DECK_T - 6.0) * Cylinder(1.25, 6.1, align=C_MIN))     # M3 pilot
parts["fan_deck"] = _deck_f
parts["fan"] = Pos(XC - 20.0, YC - 20.0, Z_FAN0) * board("fan_40")
parts["screws_fan"] = Compound(children=[Pos(fx, fy, Z_FAN0 + 10.0) * socket_head_screw("M3", 16, thread="pilot")
                                         for fx, fy in FAN_HOLES])
COLORS.update({"harness_pcb": "#2e6b3a", "screws_pcb": "#202124", "conn_harness": "#1b1b1b", "cable_harness": "#1b1b1b",
               "boot_harness": "#26282b", "plug_harness": "#3c3f44", "fan_deck": "#e9e9e4", "screws_fan": "#202124"})
MATERIALS.update({"harness_pcb": "FR4", "screws_pcb": "steel", "conn_harness": "PA66", "cable_harness": "PVC",
                  "boot_harness": "rubber", "plug_harness": "PA66", "fan_deck": "PETG", "screws_fan": "steel"})
# heat: the motors' copper loss holding a sustained grasp (each finger's three flexors at 25 N, its extensor at 5 N:
# I = T r / (ratio eff kt), P = I^2 R) - the case the fan is sized for
def _hold_w(n):
    t_ = 25.0 if (n[1] in "13" if n[0] == "X" else n[1] in "123") else 5.0
    i_ = t_ * R_EFF / 1000.0 / RATIO / 0.85 / GL30["kt"]
    return round(i_ * i_ * GL30["ohm"], 3)


VENT_MM2 = 730              # as the harness measures the openings (nominal 1367: the grille's slot ends run into the dome)
THERMAL = {"ambient_c": 30, "zones": [{"name": "forearm", "walls": ["forearm_back", "forearm_front"],
                                       "vent_mm2": VENT_MM2}],
           "heat_w": {f"motor_{n}": _hold_w(n) for n in PACK}}
WIRING_JOINS = ([[f"cable_motors_{GAP_NAMES[WIRE_GAPS[q]]}", f"motor_{n}", "the motor's own leads"]
                 for n, (k, q) in PACK.items()]
                + [[f"cable_motors_{c}", "harness_pcb", "crimped into the board's connectors"] for c in GAP_NAMES]
                + [["conn_harness", "harness_pcb", "soldered"], ["cable_harness", "conn_harness", "latched plug"],
                   ["boot_harness", "cable_harness", "moulded on"],
                   ["boot_harness", "forearm_back", "its nose in the hole, captured by the halves"],
                   ["plug_harness", "cable_harness", "crimped and moulded on"],
                   ["fan", "harness_pcb", "its lead into the board's 2-pin fan header"]])


# the tendons in this pose: coloured line (Dyneema comes in colours) so each one can be told apart
TENDON_COLORS = {"T1": "#2f7fd8", "T2": "#29b8d6", "T3": "#f07a1a", "T4": "#3cba54",
                 "I1": "#6b4fd0", "I2": "#9a7be8", "I3": "#b0408f", "I4": "#d77fc0",
                 "R1": "#c9302c", "R2": "#e8706b", "R3": "#8a5a2b", "R4": "#c08a50",
                 "L1": "#d4b21a", "L2": "#efd75a", "L3": "#2a8f8a", "L4": "#6fc6bf",
                 "X1": "#e0457b", "X2": "#f29bb8", "X3": "#5a6fd8", "X4": "#a3b1f0"}
def _knot_end(n, pose=None):
    """a knotted tendon's end: 0.8 short of its anchor along the last run as modelled, on the channel's floor, in the
    anchor's body (the end moves with the body it is tied in, whatever the run before it does)"""
    ent = ALL_ROUTES[n]
    bl, pl = ent[-1]
    prev = ent[-2][3] if ent[-2][0] == "wrap" else ent[-2][1]
    d_ = np.subtract(pl, prev)
    return at(bl, (np.asarray(pl, float) - d_ / np.linalg.norm(d_) * 0.8).tolist(), pose)


def tendon_cables(pose=None):
    """{part: (route points, od, bend radius)} of the tendons and the thumb motor's cable in ``pose``"""
    out = {}
    for n, pts in (ROUTES_NOW if pose is None else tendon_routes(pose)).items():
        if ALL_ROUTES[n][-1][0] not in ("F", "H"):          # knotted in a finger: the end bears on the channel's floor
            pts = pts[:-1] + [list(_knot_end(n, pose))]
        out[f"tendon_{n}"] = (pts, TENDON_OD, 1.0)
    # the thumb motor's cable: up the W notch, over the top block to the board's edge (pads under it)
    out["cable_thumb"] = ([at(b_, p_, pose) for b_, p_ in THUMB_CABLE] + [
        (*THUMB_NOTCH, Z_TOP + 2.0), (XC - (PCB_W / 2 + 2.0), THUMB_NOTCH[1], Z_TOP + 2.0)], THUMB_CABLE_OD, 2.0)
    return out


for _n, (_pts, _od, _br) in tendon_cables().items():
    parts[_n] = cable(_pts, _od, bend_r=_br)
for n in ROUTES_NOW:
    COLORS[f"tendon_{n}"], MATERIALS[f"tendon_{n}"] = TENDON_COLORS[n], "UHMWPE"
COLORS["cable_thumb"], MATERIALS["cable_thumb"] = "#2b2b2b", "PVC"
WIRING_JOINS += [["cable_thumb", "thumb_bracket", "the flexion motor's leads"],
                 ["cable_thumb", "thumb_root", "the circumduction motor's leads, clipped to the root"],
                 ["cable_thumb", "harness_pcb", "into the board's thumb header"]]
FLEX = [f"tendon_{n}" for n in ALL_ROUTES] + ["cable_thumb"]


def RENDER_POSE(pose):
    """For pbr_render --numeric: this design in ``pose`` without running the program again (the links' placements,
    the tendons' routes and the spools' turns are all plain arithmetic here). {"moves": {part: the 4x4 that takes the
    part as this run built it to where it is in ``pose``}, "shapes": {part: its shape in ``pose``}} - the cables,
    whose shape changes, and the hub screws (one part turning about 20 axes: a list of its 20 placed pieces, which
    share one geometry and so one mesh). Every other part stays as built."""
    def m4(R, t):
        m = np.eye(4)
        m[:3, :3], m[:3, 3] = R, t
        return m

    def turn(xy, deg):                                    # about the vertical through xy
        a = math.radians(deg)
        R = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])
        c = np.array([xy[0], xy[1], 0.0])
        return m4(R, c - R @ c)
    rel = {}
    for body in set(BODY.values()):
        if CHAIN[body]:                                   # from where this run put the body to where pose puts it
            rel[body] = m4(*body_xform(body, pose)) @ np.linalg.inv(m4(*body_xform(body)))
    moves = {name: rel[body] for name, body in BODY.items() if body in rel and name in parts}
    now = spool_deg(pose)
    hubs = []
    for n, (k, q) in PACK.items():
        d = now[n] - SPOOL_DEG[n]
        moves[f"spool_{n}"] = turn(unit_xy(q), d)
        moves[f"motor_rotor_{n}"] = moves[f"pinion_hub_{n}"] = turn(motor_xy(q), -RATIO * d)
        m, zr, phase = HUB_AT[n]
        hubs.append(_rz(_down(HUB_SCREWS, m, zr), m, phase - RATIO * now[n]))
    shapes = {n_: cable(pts, od, bend_r=br) for n_, (pts, od, br) in tendon_cables(pose).items()}
    shapes["screws_hub"] = hubs
    return {"moves": moves, "shapes": shapes}

PURCHASED = [n for n in parts if any(k in n for k in ("motor_", "bearing", "clip_", "screws_", "bolts_", "nuts_", "insert_",
                                                      "harness", "grommet", "idlers_", "spacers", "cable_", "rail",
                                                      "sensor", "tendon_")) or n.startswith("pin_") or n.endswith("_pin")]
JOINS = ([[f"tendon_{n}", f"spool_{n}", "tied: wound on the drum, knotted through its anchor hole"] for n in ALL_ROUTES]
         + [[f"tendon_{n}", f"{PREFIX[n[0]]}_{'proximal' if n[1] in '12' else 'distal'}", "knotted in its anchor hole"]
            for n in ROUTE if n[0] != "X"]
         + [[f"tendon_{n}", "thumb_inter" if n[1] in "12" else "thumb_distal", "knotted in its anchor hole"]
            for n in ROUTE if n[0] == "X"] + WIRING_JOINS)
# the owner's parts as they came (their press fits, overmoulds, fasteners not in the STEP: notes, not feedback); the
# thumb and the wrist rollers are sub-assemblies here, not one printed part each
IMPORTED = [n for n in BODY]
PURCHASED += [n for n in ("wrist_rollers_l", "wrist_rollers_r", "fan")
              if n not in PURCHASED]

# ------------------------------------------------------------------------------------------- what it must do
MOTION = [{"param": "MCP", "range": [0, 90], "steps": 3}, {"param": "PIP", "range": [0, 90], "steps": 3},
          {"param": "ABD", "range": [-15, 15], "steps": 3}]
# the other three fingers, each alone (its spread swings it against a resting neighbour): ends and middle
MOTION += [{"param": f"{f_}_{j_}", "range": r_, "steps": 2} for f_ in ("I", "R", "L")
           for j_, r_ in (("MCP", [0, 90]), ("PIP", [0, 90]), ("ABD", [-15, 15]))]
MOTION += [{"param": j_, "range": r_, "steps": 2} for j_, r_ in (("TH_C", [0, 50]), ("TH_F", [0, 60]),
                                                                  ("TH_MCP", [0, 80]), ("TH_IP", [0, 80]))]
TIP_FORCE_N = 4.0               # at the fingertip, straight finger: MCP 4 N x 95 mm, PIP + DIP 4 N x (61 + 28) mm
_TENDON = {"spool_r": R_EFF, "ratio": RATIO, "eff": 0.85, "rated_Nm": GL30["rated_Nm"], "peak_Nm": GL30["stall_Nm"],
           "speed_rpm": GL30["rated_rpm"], "break_N": 600.0, "travel_mm": 2 * math.pi * R_EFF * DRUM_L / TENDON_OD * 0.8}
def _finger_dofs(f):
    J = lambda j: jn(f, j)
    return {J("ABD"): {"range": [-15, 15], "torque_Nmm": 100, "when": {J("MCP"): [0, 30]}},
            J("MCP"): {"range": [0, 90], "torque_Nmm": [TIP_FORCE_N * 95, 30]},
            # a hook grip (MCP fully curled, PIP straight) is weaker: 245 N mm peak there (the flexor's MCP pull must
            # be held by the extensor, which also opens PIP); the full grip is asked with the MCP up to 45 deg
            J("PIP"): {"range": [0, 90], "torque_Nmm": [TIP_FORCE_N * (61 + 28), 30],
                       "when": {J("MCP"): [0, 45], J("ABD"): [-5, 5]}}}


def _finger_poses(f):
    J = lambda j: jn(f, j)
    # a curled finger cannot spread (nor can a human one): spread is checked with the MCP up to 45 deg
    return ([{J("ABD"): a, J("MCP"): m, J("PIP"): q} for a in (-15, 0, 15) for m in (0, 30) for q in (0, 45, 90)]
            + [{J("ABD"): 0, J("MCP"): m, J("PIP"): q} for m in (45, 60, 75, 90) for q in (0, 45, 90)])


TENDONS = {
    "routes": tendon_routes,
    "dofs": {**{k: v for f in FINGERS for k, v in _finger_dofs(f).items()},
             # the thumb's tendon joints (its root's two are its own BLDCs): 4 N at the tip, MCP 70 mm, IP 30 mm out
             "TH_MCP": {"range": [0, 80], "torque_Nmm": [TIP_FORCE_N * 70, 30]},
             "TH_IP": {"range": [0, 80], "torque_Nmm": [TIP_FORCE_N * 30, 30]}},
    # torque-controlled spools take up the wrist's length changes: common to the middle finger's four (its tendons
    # cross the wrist axes); the other fingers' are offset from the axes, so each motor takes up its own tendon's
    # change (the controller knows the wrist angles): the wrist moves no finger joint either way
    "passive": {"WRIST_FLEX": {"range": [-60, 60], "compensated": True},
                "WRIST_DEV": {"range": [-20, 30], "compensated": True},
                # the thumb's root joints are driven by its own BLDCs; its tendons cross them on (circumduction) or
                # near (root flexion) their axes and the spools take up what is left
                "TH_C": {"range": [0, 50], "compensated": True}, "TH_F": {"range": [0, 60], "compensated": True}},
    "tendons": {n: dict(_TENDON, actuator=f"motor_{n}") for n in ROUTE},
    "min_N": 2.0,
    # the middle finger through its full set; the others are copies of it (same arms, own palm runs): a short set each
    "poses": _finger_poses("T") + [{jn(f, "ABD"): a, jn(f, "MCP"): m, jn(f, "PIP"): q} for f in FINGERS if f != "T"
                                   for a, m, q in ((0, 0, 0), (-15, 30, 0), (15, 30, 0), (0, 45, 90), (0, 90, 0),
                                                   (0, 90, 90))]
             + [{"TH_MCP": a, "TH_IP": b_} for a in (0, 40, 80) for b_ in (0, 40, 80)],
}
