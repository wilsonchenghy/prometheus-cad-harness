# DESIGN SPEC: SG90_PARALLEL_GRIPPER - a parallel-jaw gripper for a small desktop robot arm, one SG90 driving both
# jaws through a rack and pinion.
# Requirements (no person to ask: an unattended run; assumptions marked ASSUMED, correct them at the top here):
#   - made on a hobby FDM printer: PLA housing, cover, pinion and jaws (0.4 mm nozzle); TPU 95A grip pads (ASSUMED
#     a printer that takes TPU; else cut from a 2 mm rubber sheet and glued);
#   - for a small 5 V hobby arm (an SO-100 / EEZYbotARM-class desktop arm) used indoors to pick small objects;
#     mounts on the arm's tool plate by four M3 holes on a 30 mm square (the brief), screws from the arm side;
#   - budget: one SG90 (owned by most arm builders), M3 and M2 screws, four M3 heat-set inserts: under $5 besides
#     the servo;
#   - opening 0 .. 40 mm between the pads (the brief), jaws parallel over the whole stroke;
#   - grips a 30 mm cube up to 100 g (ASSUMED: a 30 mm wooden / plastic / aluminium cube, 20-75 g, with margin) with
#     mu 0.5 (TPU pad on wood) and a safety of 2: 2.0 N per pad; the SG90 at stall delivers 11.7 N per pad
#     (0.176 N m over two racks at a 7.5 mm pitch radius);
#   - the SG90's 180 deg travel covers the 20 mm per-jaw stroke: m 1.25 z 12 pinion, 153 deg from closed to open;
#   - printed PLA pinion survives the servo's stall (Lewis bending 14 MPa against 25 MPa allowed).
# Build:
#   housing (PLA): one body, lightened from the back; the servo drops into a pocket from the back (its lead out of
#     the -x wall), its tabs screwed up into ledges with the servo's two M2 self-tappers; a cavity along x, open at
#     the top, holds the two racks and the pinion; four M3 heat-set inserts in the back face on the 30 mm square;
#   deck (PLA): the lid over the cavity (printed flat, no bridge), 4 x M3; each jaw's stem rises through a T-slot
#     that runs out of the end (the jaw slides in from there), the rack held under the lip; the pinion goes in last
#     through a window in the deck onto the spline, then its horn screw: a jaw change needs only the pinion out;
#   cover (PLA): closes the back, four counterbored M3 holes on the 30 mm square; the arm's four M3 screws go through
#     these same holes into the inserts (M3 x 10 here stand in for them);
#   pinion (PLA): m 1.25, z 12, 5.5 wide, pressed on the SG90's 21-tooth spline and held by the horn screw;
#   jaws (PLA, mirrored pair): rack (8 pitches) + stem + tapered finger, a TPU pad glued in a pocket on the inner
#     face; the two racks sit either side of the pinion so the jaws move in opposition.
# World: z = the approach axis (the arm's tool plate on z = 0, fingers toward +z), x = the jaws' travel, y across.
# GAP = the opening between the pads (the MOTION input, 0 .. 40 mm); shown here holding the 30 mm cube.

import math
from build123d import *
from pcad import *

GAP = 30.0                              # mm between the pads (MOTION input, 0 .. 40)

# ---- independent parameters --------------------------------------------------------------------------------------
GAP_MAX = 40.0                          # the brief: opens to 40 mm
CUBE = 30.0                             # the object: a 30 mm cube
PAYLOAD_KG, MU, SAFETY = 0.10, 0.5, 2.0 # grip need (ASSUMED payload)
M, Z_P, PIN_T = 1.25, 12, 5.5           # pinion: module, teeth, face width (z)
RP = M * Z_P / 2                        # 7.5 pitch radius
RK_N, RK_H, RK_W = 8, 8.0, 6.0          # rack: pitches, height (tips to outer face), width (z)
RK_L = RK_N * math.pi * M               # 31.42
BACKLASH = 0.15                         # printed gears
CL = 0.3                                # sliding clearance (printed)
HX, HY = 31.0, 22.0                     # housing half length (x), half width (y)
COVER_T = 5.0                           # back cover thickness
DECK_T = 4.0                            # the deck (lid) over the rack cavity
SLED_T = 5.0                            # the jaw's sled on the deck (the stem's cap, along the slot)
FT, FW = 7.0, 20.0                      # finger thickness (x), width (y)
FH = 34.0                               # finger height above the deck
PAD_T, PAD_W, PAD_H = 4.0, 18.0, 20.0   # TPU pad: 1 mm in its pocket, 3 mm proud of the finger
STEM_L, STEM_W = 12.0, 4.0              # jaw stem through the deck slot: along x, across y
ROOT_X = 4.0                            # the finger root's extra thickness, outboard
DECK_SX, DECK_SY = 25.0, 18.0           # the deck's four M3
MOUNT = 15.0                            # the brief: M3 holes on a 30 mm square (+-15)

# ---- derived ----------------------------------------------------------------------------------------------------
Z_S = COVER_T + 1.0 - SG90["body_z"][0]            # servo joint-frame origin: case bottom 1 mm above the cover (31.7)
Z_CAV0 = Z_S + 0.1                                 # rack cavity floor (0.1 over the gear boss)
Z_G = Z_CAV0 + 0.2                                 # racks and pinion sit here
Z_CAV1 = Z_G + RK_W + CL                           # cavity ceiling = deck underside
Z_TOP = Z_CAV1 + DECK_T                            # housing top (the deck's top face)
Y_RK_OUT = RP + RK_H - M                           # rack outer face |y| = 14.25
Y_RK_IN = Y_RK_OUT - RK_H                          # tooth tips |y| = 6.25
Y_CAV = Y_RK_OUT + CL                              # cavity half width
Y_STEM1 = Y_RK_OUT                                 # stem flush with the rack's outer face: 10.25 .. 14.25
Y_STEM0 = Y_STEM1 - STEM_W                         # (the deck's inner lip covers the rack over its teeth)
X_STEM = 10.0                                      # stem centre at the mid pose (travel 0 .. 20)
Z_F0 = Z_TOP + CL                                  # the jaw's sled above the deck
Z_PAD0 = Z_F0 + SLED_T + (FH - SLED_T - PAD_H) / 2 + 2.0   # pad vertical span (a little high: the cube clears the sled)
Z_CUBE = Z_PAD0 + PAD_H / 2                        # cube centre = pad centre
SHIFT = (GAP - GAP_MAX / 2) / 2                    # each jaw's travel from the mid pose (+ opens)
SERVO_DEG = -math.degrees(SHIFT / RP)              # pinion turn (clockwise from +z opens: the +y rack moves +x)
SX = SG90["body_x"]
TABX = SG90["tab_x"]
Z_TAB1 = Z_S + SG90["tab_z"][1]                    # tab top face (the ledge they screw up to)
Z_SHAFT1 = Z_S + SG90["shaft_top"]

# ---- housing: the servo bay, open at the back (the cover) and at the top (the deck) -----------------------------
housing = Pos(0, 0, (COVER_T + Z_CAV1) / 2) * Box(2 * HX, 2 * HY, Z_CAV1 - COVER_T)
housing = fillet(housing.edges().filter_by(Axis.Z), 4.0)
# servo pocket from the back: the case up to the cavity, the tabs up to their ledge
case_pk = Pos((SX[0] + SX[1]) / 2, 0, (COVER_T - 1 + Z_CAV0) / 2) * \
    Box(SX[1] - SX[0] + 2 * CL + 0.2, 2 * SG90["body_half_y"] + 2 * CL + 0.2, Z_CAV0 - COVER_T + 1)
tab_pk = Pos((TABX[0] + TABX[1]) / 2, 0, (COVER_T - 1 + Z_TAB1) / 2) * \
    Box(TABX[1] - TABX[0] + 2 * CL, 2 * SG90["body_half_y"] + 2 * CL + 0.2, Z_TAB1 - COVER_T + 1)
housing -= case_pk + tab_pk
for hx in SG90["tab_holes_x"]:                                        # M2 pilots up into the ledges
    housing -= Pos(hx, 0, Z_TAB1 - 0.5) * Cylinder(tap_drill_d("M2") / 2, 7.0, align=C_MIN)
# the rack / pinion cavity: through along x, open at the top (the deck closes it)
housing -= Pos(0, 0, (Z_CAV0 + Z_CAV1 + 1) / 2) * Box(2 * HX + 2, 2 * Y_CAV, Z_CAV1 - Z_CAV0 + 1)
Z_LEAD = COVER_T + 1.0 + 2.5                                                           # the lead leaves the case low
housing -= Pos((TABX[0] - CL + (-HX - 1)) / 2, 0, Z_LEAD) * Box(-TABX[0] + CL + HX + 1, 5.0, 3.4)   # lead slot
# lightened from the back (the cover closes it): 3 mm outer walls, 2.5 mm round the servo, bosses round the inserts
WALL, Z_LIGHT1 = 3.0, Z_CAV0 - 3.0
for s in (1, -1):
    housing -= Pos(0, s * (SG90["body_half_y"] + CL + 2.5 + HY - WALL) / 2, (COVER_T - 1 + Z_LIGHT1) / 2) * \
        Box(2 * (HX - WALL), HY - WALL - (SG90["body_half_y"] + CL + 2.5), Z_LIGHT1 - COVER_T + 1)
housing -= Pos((TABX[1] + CL + 2.5 + HX - WALL) / 2, 0, (COVER_T - 1 + Z_LIGHT1) / 2) * \
    Box(HX - WALL - (TABX[1] + CL + 2.5), 2 * (SG90["body_half_y"] + CL + 2.5) + 0.2, Z_LIGHT1 - COVER_T + 1)
for sx in (1, -1):
    for sy in (1, -1):
        housing += Pos(sx * MOUNT, sy * MOUNT, COVER_T) * Cylinder(4.5, INSERTS["M3"][1] + 3.0, align=C_MIN)
        housing += Pos(sx * (MOUNT + 2.0), sy * (HY - WALL / 2 - 1.0), (COVER_T + INSERTS["M3"][1] + 3.0) / 2) * \
            Box(2.0, WALL + 2.0, INSERTS["M3"][1] + 3.0 - COVER_T)                 # a rib from each boss to the wall
        housing -= Pos(sx * MOUNT, sy * MOUNT, COVER_T - 0.5) * Cylinder(INSERTS["M3"][0] / 2, INSERTS["M3"][1] + 0.5, align=C_MIN)
        housing -= Pos(sx * MOUNT, sy * MOUNT, COVER_T) * Cylinder(tap_drill_d("M3") / 2, INSERTS["M3"][1] + 2.0, align=C_MIN)
        housing -= Pos(sx * DECK_SX, sy * DECK_SY, Z_CAV1 - 7.0) * Cylinder(tap_drill_d("M3") / 2, 7.5, align=C_MIN)   # deck screw pilots

# ---- deck: the lid over the racks, two T-slots, 4 x M3 (off for a jaw change) ----------------------------------
deck = Pos(0, 0, Z_CAV1 + DECK_T / 2) * Box(2 * HX, 2 * HY, DECK_T)
deck = fillet(deck.edges().filter_by(Axis.Z), 4.0)
deck = fillet(deck.edges().group_by(Axis.Z)[-1], 1.0)
for s in (1, -1):                                                     # T-slots, out through the end: the jaw slides in
    x0, x1 = X_STEM - STEM_L / 2 - GAP_MAX / 4 - CL, HX + 1
    deck -= Pos(s * (x0 + x1) / 2, s * (Y_STEM0 + Y_STEM1) / 2, Z_CAV1 + DECK_T / 2) * Box(x1 - x0, STEM_W + 2 * CL, DECK_T + 2)
deck -= Pos(0, 0, Z_CAV1 - 1) * Cylinder(M * (Z_P + 2) / 2 + 0.3, DECK_T + 2, align=C_MIN)   # the pinion's window: it drops in last
deck = edge_break(deck, 0.8, keep=lambda e: abs(e.position_at(0.5).Y) < Y_CAV + 0.1 and e.position_at(0.5).Z > Z_CAV1 + 0.1)   # (the rims of the window and slots stay: a 0.9 mm web between them)
for sx in (1, -1):
    for sy in (1, -1):
        deck -= Pos(sx * DECK_SX, sy * DECK_SY, Z_CAV1 - 1) * Cylinder(clearance_hole_d("M3") / 2, DECK_T + 2, align=C_MIN)
        deck -= Pos(sx * DECK_SX, sy * DECK_SY, Z_CAV1 + DECK_T - 2.0) * Cylinder(3.0, 3.0, align=C_MIN)      # counterbore

# ---- cover ------------------------------------------------------------------------------------------------------
cover = Pos(0, 0, COVER_T / 2) * Box(2 * HX, 2 * HY, COVER_T)
cover = fillet(cover.edges().filter_by(Axis.Z), 4.0)
for sx in (1, -1):
    for sy in (1, -1):
        cover -= Pos(sx * MOUNT, sy * MOUNT, -1) * Cylinder(clearance_hole_d("M3") / 2, COVER_T + 2, align=C_MIN)
        cover -= Pos(sx * MOUNT, sy * MOUNT, -0.1) * Cylinder(3.0, 3.1, align=C_MIN)           # counterbore

# ---- pinion on the SG90 spline ----------------------------------------------------------------------------------
pinion = spur_gear(M, Z_P, PIN_T, backlash=BACKLASH, tip_clearance=0.35)
pinion -= Pos(0, 0, -0.1) * spline_cut(SG90["shaft_d"] + 0.1, 21, Z_SHAFT1 - Z_G + 0.1)   # the 21-tooth spline
pinion -= Cylinder(clearance_hole_d("M2") / 2, PIN_T * 3, align=C_CEN)                     # horn screw
pinion -= Pos(0, 0, PIN_T - 2.0) * Cylinder(2.0, 3.0, align=C_MIN)                         # its head
pinion = edge_break(pinion, 0.3, keep=lambda e: e.position_at(0.5).Z > 0.1 and e.position_at(0.5).Z < PIN_T - 0.1)
pinion = Pos(0, 0, Z_G) * Rot(0, 0, SERVO_DEG) * pinion


# ---- a jaw in its own frame (the +y rack, at the mid pose), then mirrored by a half turn about z ----------------
def jaw():
    rk = rack(M, RK_L, RK_W, RK_H, backlash=BACKLASH)             # along x from 0, teeth on +z
    rk = Pos(-RK_L / 2, Y_RK_OUT, Z_G + RK_W / 2) * Rot(90, 0, 0) * rk   # teeth toward -y (the pinion), a gap at x=0
    stem = Pos(X_STEM, (Y_STEM0 + Y_STEM1) / 2, (Z_G + RK_W - 0.5 + Z_F0) / 2) * Box(STEM_L, STEM_W, Z_F0 - Z_G - RK_W + 0.5)
    # the sled on the deck (the stem's cap, along the slot) and the finger: a root narrowing to FW, extruded FT along x
    xf = GAP_MAX / 4 + PAD_T - 1.0                                                # finger inner face (mid pose)
    sled = Pos((X_STEM - STEM_L / 2 + xf + FT) / 2, (Y_STEM0 + Y_STEM1) / 2, Z_F0 + SLED_T / 2) * \
        Box(xf + FT - (X_STEM - STEM_L / 2), STEM_W, SLED_T)
    y_lo, y_hi = -FW / 2 + 1.0, Y_RK_OUT                                          # (the root clears the other sled)
    prof = [(y_lo, 0.0), (y_hi, 0.0), (y_hi, SLED_T), (FW / 2, SLED_T + 7.0), (FW / 2, FH), (-FW / 2, FH), (-FW / 2, SLED_T + 7.0)]
    fin = rounded_profile(prof, [0, 0, 0, 2.0, 3.0, 3.0, 2.0], FT + ROOT_X, plane=Plane.YZ)      # grows along +x
    # its outer face: a root ROOT_X thicker, tapering up to the finger (the grip's moment goes into the sled)
    taper = rounded_profile([(xf, 0.0), (xf + FT + ROOT_X, 0.0), (xf + FT + ROOT_X, SLED_T + 4.0), (xf + FT, SLED_T + 16.0),
                             (xf + FT, FH), (xf, FH)], [0, 0, 2.0, 4.0, 0, 0], y_hi - y_lo + 2.0, plane=Plane.XZ)   # grows -y
    fin = (Pos(xf, 0, Z_F0) * fin) & (Pos(0, y_hi + 1.0, Z_F0) * taper)
    # a 45 deg gusset where the sled top meets the finger's inner face (a sharp inside corner there is the stress
    # peak; a tangent cove instead gave a part the mesh checks could not close)
    gusset = rounded_profile([(xf - 2.5, SLED_T), (xf + 0.2, SLED_T), (xf + 0.2, SLED_T + 2.7)], 0, STEM_W, plane=Plane.XZ)
    j = rk + stem + sled + fin + Pos(0, Y_STEM1, Z_F0) * gusset                   # (grows -y: over the sled strip)
    j -= Pos(xf - 0.1, 0, Z_PAD0 + PAD_H / 2) * Box(1.1, PAD_W, PAD_H, align=(Align.MIN, Align.CENTER, Align.CENTER))  # pad pocket
    return edge_break(j, 0.6, keep=lambda e: e.position_at(0.5).Z < Z_F0 - 0.1 and      # the stem (in its slot) and the
                      (e.position_at(0.5).Z > Z_G + RK_W - 0.1 or e.position_at(0.5).Y < Y_RK_IN + 2.25 * M + 0.3))   # teeth stay crisp


def pad():
    p = Pos(GAP_MAX / 4, 0, Z_PAD0 + PAD_H / 2) * Box(PAD_T, PAD_W, PAD_H, align=(Align.MIN, Align.CENTER, Align.CENTER))
    return edge_break(p, 0.5, keep=lambda e: e.position_at(0.5).X > GAP_MAX / 4 + 0.5)


JAW, PAD = jaw(), pad()
jaw_right, pad_right = Pos(SHIFT, 0, 0) * JAW, Pos(SHIFT, 0, 0) * PAD
jaw_left, pad_left = Rot(0, 0, 180) * Pos(SHIFT, 0, 0) * JAW, Rot(0, 0, 180) * Pos(SHIFT, 0, 0) * PAD

# ---- bought parts -----------------------------------------------------------------------------------------------
servo = Pos(0, 0, Z_S) * (sg90(horn=False) - Pos(0, 0, -3.0) * Cylinder(tap_drill_d("M2") / 2, 6.4, align=C_MIN))  # the shaft's M2 hole
screw_pinion = Pos(0, 0, Z_G + PIN_T - 2.0) * socket_head_screw("M2", 6, thread="pilot")                       # the horn screw
parts = {"housing": housing, "deck": deck, "cover": cover, "pinion": pinion, "jaw_right": jaw_right, "jaw_left": jaw_left,
         "pad_right": pad_right, "pad_left": pad_left, "servo": servo, "screw_pinion": screw_pinion}
for k, hx in enumerate(SG90["tab_holes_x"], 1):                      # the servo's two self-tappers, up into the ledges
    parts[f"screw_servo_{k}"] = Pos(hx, 0, Z_S + SG90["tab_z"][0]) * Rot(180, 0, 0) * socket_head_screw("M2", 8, thread="pilot")
k = 0
for sx in (1, -1):
    for sy in (1, -1):
        k += 1
        parts[f"insert_{k}"] = Pos(sx * MOUNT, sy * MOUNT, COVER_T) * Rot(180, 0, 0) * heat_set_insert("M3")   # up into the housing
        parts[f"screw_mount_{k}"] = Pos(sx * MOUNT, sy * MOUNT, 3.0) * Rot(180, 0, 0) * socket_head_screw("M3", 8, thread="pilot")   # head in the counterbore
        parts[f"screw_deck_{k}"] = Pos(sx * DECK_SX, sy * DECK_SY, Z_CAV1 + DECK_T - 2.0) * socket_head_screw("M3", 8, thread="pilot")
# the servo lead: out of the case's -x end, through the wall slot, 20 mm clear of the housing toward the arm's controller
LEAD = [(SX[0] - 0.1, 0, Z_LEAD), (TABX[0] - 2.0, 0, Z_LEAD), (-HX - 20.0, 0, Z_LEAD)]
parts["lead_servo"] = cable(LEAD, od=2.6)
if GAP >= CUBE - 1e-6:                                               # the object, held when the pads are 30 mm apart
    parts["cube"] = edge_break(Pos(0, 0, Z_CUBE) * Box(CUBE, CUBE, CUBE), 1.5)   # a beech cube, its edges rounded

PURCHASED = ["servo", "screw_pinion", "screw_servo_1", "screw_servo_2", "lead_servo"] + \
    [f"{k}_{i}" for i in range(1, 5) for k in ("insert", "screw_mount", "screw_deck")]
parts = finish(parts, PURCHASED, skip=["deck", "pinion", "jaw_right", "jaw_left", "pad_right", "pad_left", "cube"])
result = Compound(children=[p for p in parts.values()])

# ---- declarations -----------------------------------------------------------------------------------------------
INTENT = "mechanism"
MATERIALS = {"housing": "PLA", "deck": "PLA", "cover": "PLA", "pinion": "PLA", "jaw_right": "PLA", "jaw_left": "PLA",
             "pad_right": "TPU 95A", "pad_left": "TPU 95A", "cube": "wood (beech)",
             **{n: "steel" for n in parts if n.startswith("screw_")}, **{n: "brass" for n in parts if n.startswith("insert_")}}
DENSITY = {"cube": 0.7}
PROCESS = {"cube": "wood"}
MASSES = {"servo": 9.0}
COLORS = {"housing": "#2f353b", "deck": "#2f353b", "cover": "#2f353b", "pinion": "#9aa5ad", "jaw_right": "#ff7a3d", "jaw_left": "#ff7a3d",
          "pad_right": "#1b1b1b", "pad_left": "#1b1b1b", "cube": "#d9b382", "lead_servo": "#4a3b2a"}
ROOT = "housing"
JOINS = [["servo", "housing", "screwed (its two M2 self-tappers up through the tabs into the ledges)"],
         ["deck", "housing", "screwed (4 x M3 into pilot holes)"],
         ["pinion", "servo", "pressed on the 21-tooth spline, screwed (the horn screw)"],
         ["jaw_right", "housing", "slides in the rack cavity, its stem captive in the deck's T-slot"],
         ["jaw_left", "housing", "slides in the rack cavity, its stem captive in the deck's T-slot"],
         ["jaw_right", "deck", "the stem runs in its T-slot, the rack held under the lip"],
         ["jaw_left", "deck", "the stem runs in its T-slot, the rack held under the lip"],
         ["pad_right", "jaw_right", "glued (cyanoacrylate) in its pocket"],
         ["pad_left", "jaw_left", "glued (cyanoacrylate) in its pocket"],
         ["cube", "jaw_right", "grip"], ["cube", "jaw_left", "grip"],
         ["lead_servo", "servo", "the servo's own lead"]]
FLEX = ["lead_servo"]
DRIVE = [{"name": "jaws", "path": ["servo", "pinion", "jaw_right"], "torque_Nm": SG90["stall_Nm"]},
         {"name": "jaws (left)", "path": ["servo", "pinion", "jaw_left"], "torque_Nm": SG90["stall_Nm"]}]
GEAR_PAIRS = [("pinion", "jaw_right"), ("pinion", "jaw_left")]
MOTION = {"param": "GAP", "range": [0.0, GAP_MAX], "steps": 4, "unit": "mm"}
ASSEMBLY = ["housing", *[f"insert_{i}" for i in range(1, 5)], "servo", "screw_servo_1", "screw_servo_2", "lead_servo",
            "deck", *[f"screw_deck_{i}" for i in range(1, 5)], [["jaw_right", "pad_right"]], [["jaw_left", "pad_left"]],
            "pinion", "screw_pinion", "cover", *[f"screw_mount_{i}" for i in range(1, 5)], "cube"]
CONNECTORS = [{"part": "servo", "at": LEAD[-1], "dir": (-1, 0, 0), "d": 8, "length": 14, "name": "SG90 lead to the arm's servo header (JR 3-pin, 250 mm)"}]
FEATURE_PURPOSE = {"housing": [
                               {"at": [0.0, HY - WALL - 2.0, COVER_T + 2.0], "for": "lightening pocket (closed by the cover)"},
                               {"at": [0.0, -(HY - WALL - 2.0), COVER_T + 2.0], "for": "lightening pocket (closed by the cover)"},
                               {"at": [HX - WALL - 2.0, 0.0, COVER_T + 2.0], "for": "lightening pocket (closed by the cover)"},
                               {"at": [-HX, 0.0, Z_LEAD], "for": "the servo lead leaves through the -x wall"}],
                   "deck": [{"at": [0.0, 0.0, Z_TOP], "for": "the pinion goes in through it onto the spline, the horn screw after it"},
                            {"at": [HX, (Y_STEM0 + Y_STEM1) / 2, Z_TOP], "for": "the T-slot runs out of the end: the jaw slides in"},
                            {"at": [-HX, -(Y_STEM0 + Y_STEM1) / 2, Z_TOP], "for": "the T-slot runs out of the end: the jaw slides in"}],
                   "cover": [{"d": clearance_hole_d("M3"), "for": "the arm's four M3 screws on the 30 mm square (the mount screws here)"}]}
# power is the arm's 5 V servo rail (its controller's BEC, outside this model): one 3-pin lead to the gripper. The SG90
# is rated 4.8 V (~5 V) by TowerPro and 3.5-6 V by its vendors: 4.0-6.0 here covers a 5 V rail's tolerance
ELECTRICAL = {"components": {"arm_5v_rail": {"kind": "supply", "v_out": 5.0, "max_A": 3.0},
                             "servo": {"kind": "motor", "part": "servo", "v_in": [4.0, 6.0], "avg_A": 0.25, "max_A": 0.65}},
              "wires": [{"from": "arm_5v_rail", "to": "servo", "gauge": "28AWG", "length_mm": round(cable_length(LEAD) + 230), "route": LEAD, "cable": "lead_servo"}]}

# ---- function: the grip from the servo ----------------------------------------------------------------------------
grip_n = SG90["stall_Nm"] / 2 / (RP / 1000.0)                        # per pad at stall (two racks share the torque)
need_n = PAYLOAD_KG * 9.81 * SAFETY / (2 * MU)                       # friction on both pads
stress = gear_bending_stress(M, Z_P, PIN_T, SG90["stall_Nm"])
OUTPUTS = {"gap_mm": GAP, "servo_deg": SERVO_DEG, "opening_max_mm": GAP_MAX, "grip_N": round(grip_n, 1),
           "need_N": round(need_n, 2), "pinion_stall_MPa": round(stress, 1),
           "servo_travel_deg": round(2 * math.degrees(GAP_MAX / 4 / RP), 1), "pad_over_cube_mm": round(min(PAD_H, CUBE), 1)}
REQUIRE = [{"output": "opening_max_mm", "min": 40.0, "why": "the brief: opens 0 to 40 mm"},
           {"output": "grip_N", "min": round(need_n, 2), "why": "holds the 100 g cube with mu 0.5 and a safety of 2"},
           {"output": "pinion_stall_MPa", "max": 25.0, "why": "the printed PLA pinion survives the servo's stall"},
           {"output": "servo_travel_deg", "max": 170.0, "why": "the stroke fits the SG90's 180 deg with 5 deg each end"},
           {"output": "gap_mm", "min": 0.0, "max": 40.0, "why": "the pads never cross and open no wider than asked"}]
ACTUATORS = {"GAP": {"output": "servo_deg", "model": "SG90", "stall_Nm": SG90["stall_Nm"], "speed_dps": SG90["speed_dps"],
                     "travel": [-90.0, 90.0], "rate_dps": 100.0,            # 100 mm/s: full stroke in 0.4 s
                     "load_Nm": round(2 * need_n * RP / 1000.0, 4),  # the two pads' grip at the pinion
                     "safety": SAFETY}}
STRUCTURE = [{"part": "jaw_right", "material": "PLA", "build_dir": [0, 1, 0],       # printed on its outer face, teeth up
              "fixed": [{"box": [[SHIFT - RK_L / 2 - 1, Y_RK_IN - 1, Z_G - 1], [SHIFT + RK_L / 2 + 1, Y_RK_OUT + 1, Z_G + RK_W + 1]]}],
              "loads": [{"at": [SHIFT + GAP_MAX / 4 + 1.0, 0.0, Z_PAD0 + PAD_H / 2], "r": 6, "force": [grip_n, 0, 0]}],   # the stall grip on the pad
              "safety": 2, "max_deflection_mm": 0.5}]
CHOICES = {"actuator": {"needs": "one output, 0.03 N m at the pinion to grip 100 g with a safety of 2, 5 V from the arm, about 150 deg of travel",
                        "pick": "TowerPro SG90 (the brief): 0.176 N m stall, 180 deg, 9 g, under $3",
                        "over": "an MG90S: the same case with metal gears, the drop-in upgrade if the plastic gears strip"},
           "jaw drive": {"needs": "two jaws moving in opposition, parallel over 40 mm, one actuator, printable",
                         "pick": "one pinion between two racks printed into the jaws (the stroke is the pinion's 153 deg)",
                         "over": "a four-bar linkage: more parts and pins, pads only nearly parallel; a lead screw: slower, a nut per jaw"},
           "jaw guide": {"needs": "the jaws held against the pinion's separating force and the grip's moment",
                         "pick": "a T-slot in the printed deck (the stem through the slot, the rack captive under the lip)",
                         "over": "an MGN7 rail and two carriages: stiffer, $15 and 50 mm longer"},
           "grip surface": {"needs": "mu about 0.5 on wood and plastic, some compliance on a hard cube",
                            "pick": "2 mm TPU 95A pads glued in pockets", "over": "bare PLA: mu about 0.3, slips on a glossy cube"},
           "power": {"needs": "5 V for one SG90, 0.65 A at stall, 0.25 A gripping",
                     "pick": "the arm's own 5 V servo rail (its controller's BEC off a 2S LiPo), one 3-pin lead",
                     "over": "a cell on the gripper: 30 g at the wrist, a second thing to charge, for no gain"},
           "mount": {"needs": "four M3 on a 30 mm square (the brief), threads that survive repeated fitting",
                     "pick": "M3 heat-set inserts in the housing, the arm's screws through the cover",
                     "over": "printed threads or nut traps: a trap needs access from the side, printed threads strip"}}
BOM = {"servo": ("TowerPro SG90 9 g micro servo", "$3"), "screw_servo_*": ("M2 x 8 self-tappers (with the servo)", "$0"),
       "screw_pinion": ("M2 x 6 horn screw (with the servo)", "$0"), "insert_*": ("M3 x 5.7 brass heat-set inserts", "$0.1 each"),
       "screw_mount_*": ("M3 x 8 socket head (the arm's own M3 x 16 replace them when fitted)", "$0.1 each"),
       "pad_*": ("printed TPU 95A", "$0.1"), "housing": ("printed PLA, 0.2 mm layers, 4 walls", "$1"),
       "cover": ("printed PLA", "$0.3"), "deck": ("printed PLA", "$0.3"), "screw_deck_*": ("M3 x 8 socket head", "$0.1 each"), "jaw_*": ("printed PLA on its outer (rack) face, teeth up", "$0.5 each"),
       "pinion": ("printed PLA, 0.12 mm layers", "$0.1"), "cube": ("the object: a 30 mm beech cube", "$1")}
REFERENCES = {"jaw_right": {"like": "the UMI gripper: two parallel jaws on one actuator, compliant finger pads",
                            "url": "https://umi-gripper.github.io/"},
              "housing": {"like": "the common hobby SG90 rack-and-pinion parallel gripper (many printable designs; no single published source)"}}
IMPROVE = [{"what": "fin-ray fingers (TPU) instead of flat pads", "why": "wraps round cylinders and odd shapes; the flat pads only hold flat faces", "parts": ["pad_right", "pad_left"]},
           {"what": "an MG90S and a steel or nylon pinion", "why": "the SG90's plastic gears and the PLA pinion are the parts that strip under a crash", "parts": ["servo", "pinion"]},
           {"what": "a position feedback tap on the servo's pot or a current sensor on the arm's 5 V", "why": "the arm cannot tell whether the grip closed on the object or on nothing", "parts": ["servo"]},
           {"what": "lighten the housing's walls (5 mm over the racks)", "why": "mass at the wrist costs the arm's payload", "parts": ["housing"]}]
SPEC = {"size": [2 * HX + 20.0, 2 * HY, max(Z_F0 + FH, Z_CUBE + CUBE / 2 if GAP >= CUBE else 0)]}    # the lead's 20 mm stub beyond the -x wall
