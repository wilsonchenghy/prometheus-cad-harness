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
import os
import scraft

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


HS_PTS = at_angles(N_HS, HS_R, 0)
HS_HEAD_Z = Z_SPLIT + 6.0 - HS_L                # head bearing face; 6 mm of thread in the front half
DOWEL_PTS = at_angles(2, HS_R, 90)
DOWEL_D = 5.0                                   # ISO 8734 5 x 8 locating dowels across the split
MOUNT_PTS = at_angles(6, 27.0, 0)               # robot-side M3 mounts in the back face
LEAD_PT = (25.0 * math.cos(math.radians(30)), 25.0 * math.sin(math.radians(30)))
PCB_SCREW_PTS = [(12.6, 0.0), (-12.6, 0.0)]
RS_PTS = at_angles(N_RS, 41.5, 30)
CSK_DK, CSK_DEPTH = 4.4, 1.1      # ISO 7046-style M2.5 countersunk head (flush: the output link passes over it)
Z_LOBE0 = Z_D1 - 0.25
Z_LOBE_MID = Z_D1 + DISC_T + DISC_GAP / 2
Z_LOBE1 = Z_D2 + DISC_T + 0.25
FLAT = 0.6
L_ROT = Z_ST1 - Z_ROT0
PIN_TOP = Z_FL0 + 6.0
PIN_BOT = Z_D1 + 0.2
Z_PCB0 = PCB_RECESS_D - PCB_T

# ---------------- geometry: every part is a body of the SolidCraft design, posed by its INPUT_ANGLE parameter -------
import scdesign
_SC_DIR = os.path.join(os.path.dirname(scraft.__file__), "..", "cad_bench", "projects", "solidcraft")
SC_DESIGN = scdesign.from_script(os.path.join(_SC_DIR, "cycloidal_actuator_build.py"),          # rebuilt when the script, or
                                 inputs=[os.path.join(_SC_DIR, "..", "cycloidal_actuator.py")])   # the program it reads, changed
parts = scraft.parts(SC_DESIGN, INPUT_ANGLE=f"{float(INPUT_ANGLE)} deg")
_names = lambda stem: {n: parts[n] for n in parts if n.startswith(stem)}
ring_pins, output_pins, dowels = _names("ring_pin_"), _names("output_pin_"), _names("dowel_")
housing_screws, retainer_screws, pcb_screws = _names("screw_housing_"), _names("screw_retainer_"), _names("screw_pcb_")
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
