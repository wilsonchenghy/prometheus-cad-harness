"""Build the SG90 parallel-jaw gripper natively in SolidCraft: ``gripper.sc`` (the SolidCraft + Prometheus mode of
``cad_bench/benchmarks/sc_parity/gripper/plain/gripper.py``, the same brief and the same design).

Every designed part (housing, deck, cover, the two jaws, the pads, the cube) is a SolidCraft body made by timeline
features (rounded profiles, boxes, cylinders, combines, fillets, moves) with the sizes that matter as parameters;
the harness's own helpers draw what they draw better (the rack teeth, the pinion) and every bought part (the SG90,
its screws, the heat-set inserts, the lead) comes in as a body with ``d.shape`` (the same pcad models as plain
Prometheus). The pose is one parameter, GAP (mm between the pads, the program's MOTION input): the jaws slide by
SHIFT = (GAP - GAP_MAX / 2) / 2 and the pinion turns by SERVO_DEG, both expressions of it.

    python cad_bench/benchmarks/sc_parity/gripper/solidcraft/gripper_build.py [OUT.sc] [-v]
"""

import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "..", "..", "occ_services"))

from build123d import Pos, Rot, Box, Cylinder, Align                              # noqa: E402
from pcad import (SG90, sg90, spur_gear, rack, spline_cut, socket_head_screw, heat_set_insert, cable,   # noqa: E402
                  clearance_hole_d, tap_drill_d, INSERTS, C_MIN, C_CEN)
from scdesign import Design                                                       # noqa: E402

# the brief's numbers (gripper.py): each becomes a SolidCraft parameter of the same name
DIMS = [
    ("GAP_MAX", 40.0, "the brief: opens to 40 mm"), ("CUBE", 30.0, "the object: a 30 mm cube"),
    ("M", 1.25, "pinion and rack module"), ("PIN_T", 5.5, "pinion face width"),
    ("RK_H", 8.0, "rack height, tips to outer face"), ("RK_W", 6.0, "rack width (z)"),
    ("CL", 0.3, "sliding clearance (printed)"),
    ("HX", 31.0, "housing half length (x)"), ("HY", 22.0, "housing half width (y)"),
    ("COVER_T", 5.0, "back cover thickness"), ("DECK_T", 4.0, "the deck (lid) over the rack cavity"),
    ("SLED_T", 5.0, "the jaw's sled on the deck"), ("FT", 7.0, "finger thickness (x)"), ("FW", 20.0, "finger width (y)"),
    ("FH", 34.0, "finger height above the deck"), ("ROOT_X", 4.0, "the finger root's extra thickness, outboard"),
    ("PAD_T", 4.0, "TPU pad: 1 mm in its pocket, 3 mm proud"), ("PAD_W", 18.0, "pad width"), ("PAD_H", 20.0, "pad height"),
    ("STEM_L", 12.0, "jaw stem along x"), ("STEM_W", 4.0, "jaw stem across y"),
    ("DECK_SX", 25.0, "the deck's four M3: x"), ("DECK_SY", 18.0, "the deck's four M3: y"),
    ("MOUNT", 15.0, "the brief: M3 holes on a 30 mm square"),
]
Z_P, RK_N, BACKLASH = 12, 8, 0.15                      # pinion teeth, rack pitches, printed-gear backlash
D = dict((n, v) for n, v, _ in DIMS)
RP = D["M"] * Z_P / 2
RK_L = RK_N * math.pi * D["M"]
# derived (the same formulas as the program; the SolidCraft parameters below carry them as expressions)
Z_S = D["COVER_T"] + 1.0 - SG90["body_z"][0]
Z_CAV0 = Z_S + 0.1
Z_G = Z_CAV0 + 0.2
Z_CAV1 = Z_G + D["RK_W"] + D["CL"]
Z_TOP = Z_CAV1 + D["DECK_T"]
Y_RK_OUT = RP + D["RK_H"] - D["M"]
Y_RK_IN = Y_RK_OUT - D["RK_H"]
Y_CAV = Y_RK_OUT + D["CL"]
Y_STEM1 = Y_RK_OUT
Y_STEM0 = Y_STEM1 - D["STEM_W"]
X_STEM = 10.0
Z_F0 = Z_TOP + D["CL"]
Z_PAD0 = Z_F0 + D["SLED_T"] + (D["FH"] - D["SLED_T"] - D["PAD_H"]) / 2 + 2.0
Z_CUBE = Z_PAD0 + D["PAD_H"] / 2
Z_TAB1 = Z_S + SG90["tab_z"][1]
Z_SHAFT1 = Z_S + SG90["shaft_top"]
Z_LEAD = D["COVER_T"] + 1.0 + 2.5
SX, TABX = SG90["body_x"], SG90["tab_x"]
XF = D["GAP_MAX"] / 4 + D["PAD_T"] - 1.0                # finger inner face at the mid pose
LEAD = [(SX[0] - 0.1, 0, Z_LEAD), (TABX[0] - 2.0, 0, Z_LEAD), (-D["HX"] - 20.0, 0, Z_LEAD)]
WALL = 3.0


def build(out_path, connect=False, log=False):
    d = Design(connect=connect, log=log)
    for name, v, why in DIMS:
        d.param(name, v, comment=why)
    d.param("GAP", f"{D['CUBE']} mm", comment="the opening between the pads: the MOTION input, 0 .. GAP_MAX")
    d.param("RP", "M * 6", comment="pinion pitch radius (12 teeth)")
    d.param("SHIFT", "(GAP - GAP_MAX / 2) / 2", comment="each jaw's travel from the mid pose (+ opens)")
    d.param("SERVO_DEG", "-(GAP - GAP_MAX / 2) / 2 / RP * 57.29578 deg", comment="pinion turn (clockwise from +z opens)")
    d.param("Z_CAV1", f"{Z_CAV1} mm", comment="rack cavity ceiling = deck underside")
    d.param("Z_TOP", "Z_CAV1 + DECK_T", comment="the deck's top face")
    d.param("Z_F0", "Z_TOP + CL", comment="the jaw's sled above the deck")
    d.param("Z_PAD0", "Z_F0 + SLED_T + (FH - SLED_T - PAD_H) / 2 + 2 mm", comment="pad bottom")
    d.param("Z_CUBE", "Z_PAD0 + PAD_H / 2", comment="cube centre = pad centre")
    d.param("XF", "GAP_MAX / 4 + PAD_T - 1 mm", comment="finger inner face at the mid pose")

    def lib(name, shape):                       # a library piece (pcad), joined into a designed part
        return d.shape(name or d.tmp("lib"), shape, probe=False)

    def box_c(name, size, center):
        return d.box(name, size, center)

    HX, HY, COVER_T, DECK_T, CL = D["HX"], D["HY"], D["COVER_T"], D["DECK_T"], D["CL"]
    M, PIN_T, RK_H, RK_W = D["M"], D["PIN_T"], D["RK_H"], D["RK_W"]
    STEM_L, STEM_W, SLED_T, FT, FW, FH, ROOT_X = D["STEM_L"], D["STEM_W"], D["SLED_T"], D["FT"], D["FW"], D["FH"], D["ROOT_X"]
    PAD_T, PAD_W, PAD_H, MOUNT, DECK_SX, DECK_SY = D["PAD_T"], D["PAD_W"], D["PAD_H"], D["MOUNT"], D["DECK_SX"], D["DECK_SY"]

    # ---- housing: the servo bay, open at the back (the cover) and at the top (the deck) -------------------------
    h = d.rounded_rect("housing", "2 * HX", "2 * HY", 4.0, "Z_CAV1 - COVER_T", z0="COVER_T")
    hy = SG90["body_half_y"]
    d.cut(h, box_c(None, (SX[1] - SX[0] + 2 * CL + 0.2, 2 * hy + 2 * CL + 0.2, Z_CAV0 - COVER_T + 1),
                   ((SX[0] + SX[1]) / 2, 0, (COVER_T - 1 + Z_CAV0) / 2)),                              # the case
          box_c(None, (TABX[1] - TABX[0] + 2 * CL, 2 * hy + 2 * CL + 0.2, Z_TAB1 - COVER_T + 1),
                ((TABX[0] + TABX[1]) / 2, 0, (COVER_T - 1 + Z_TAB1) / 2)),                              # the tabs
          *[d.cylinder(None, tap_drill_d("M2") / 2, 7.0, (hx, 0, Z_TAB1 - 0.5)) for hx in SG90["tab_holes_x"]],
          box_c(None, (2 * HX + 2, 2 * Y_CAV, Z_CAV1 - Z_CAV0 + 1), (0, 0, (Z_CAV0 + Z_CAV1 + 1) / 2)),   # rack cavity
          box_c(None, (-TABX[0] + CL + HX + 1, 5.0, 3.4), ((TABX[0] - CL + (-HX - 1)) / 2, 0, Z_LEAD)))   # lead slot
    Z_LIGHT1 = Z_CAV0 - 3.0
    d.cut(h, *[box_c(None, (2 * (HX - WALL), HY - WALL - (hy + CL + 2.5), Z_LIGHT1 - COVER_T + 1),
                     (0, s * (hy + CL + 2.5 + HY - WALL) / 2, (COVER_T - 1 + Z_LIGHT1) / 2)) for s in (1, -1)],
          box_c(None, (HX - WALL - (TABX[1] + CL + 2.5), 2 * (hy + CL + 2.5) + 0.2, Z_LIGHT1 - COVER_T + 1),
                ((TABX[1] + CL + 2.5 + HX - WALL) / 2, 0, (COVER_T - 1 + Z_LIGHT1) / 2)))              # lightening
    boss_h = INSERTS["M3"][1] + 3.0
    d.fuse(h, *[d.cylinder(None, 4.5, boss_h, (sx * MOUNT, sy * MOUNT, COVER_T)) for sx in (1, -1) for sy in (1, -1)],
           *[box_c(None, (2.0, WALL + 2.0, boss_h), (sx * (MOUNT + 2.0), sy * (HY - WALL / 2 - 1.0), COVER_T + boss_h / 2))
             for sx in (1, -1) for sy in (1, -1)])                                                    # ribs to the wall
    d.cut(h, *[d.cylinder(None, INSERTS["M3"][0] / 2, INSERTS["M3"][1] + 0.5, (sx * MOUNT, sy * MOUNT, COVER_T - 0.5))
               for sx in (1, -1) for sy in (1, -1)],
          *[d.cylinder(None, tap_drill_d("M3") / 2, INSERTS["M3"][1] + 2.0, (sx * MOUNT, sy * MOUNT, COVER_T))
            for sx in (1, -1) for sy in (1, -1)],
          *[d.cylinder(None, tap_drill_d("M3") / 2, 7.5, (sx * DECK_SX, sy * DECK_SY, Z_CAV1 - 7.0))
            for sx in (1, -1) for sy in (1, -1)])                                                     # deck screw pilots
    d.edge_break(h, 0.8, keep=lambda e: abs(e["mid"][2] - COVER_T) < 0.05 or abs(e["mid"][2] - Z_CAV1) < 0.05)

    # ---- deck: the lid over the racks, two T-slots out through the ends, the pinion's window, 4 x M3 -------------
    dk = d.rounded_rect("deck", "2 * HX", "2 * HY", 4.0, "DECK_T", z0="Z_CAV1")
    d.fillet(dk, d.edge_points(dk, lambda e: abs(e["mid"][2] - Z_TOP) < 0.05), 1.0)
    x0 = X_STEM - STEM_L / 2 - D["GAP_MAX"] / 4 - CL
    d.cut(dk, *[box_c(None, (HX + 1 - x0, STEM_W + 2 * CL, DECK_T + 2),
                      (s * (x0 + HX + 1) / 2, s * (Y_STEM0 + Y_STEM1) / 2, Z_CAV1 + DECK_T / 2)) for s in (1, -1)],
          d.cylinder(None, M * (Z_P + 2) / 2 + 0.3, DECK_T + 2, (0, 0, Z_CAV1 - 1)),
          *[d.cylinder(None, clearance_hole_d("M3") / 2, DECK_T + 2, (sx * DECK_SX, sy * DECK_SY, Z_CAV1 - 1))
            for sx in (1, -1) for sy in (1, -1)],
          *[d.cylinder(None, 3.0, 3.0, (sx * DECK_SX, sy * DECK_SY, Z_CAV1 + DECK_T - 2.0)) for sx in (1, -1) for sy in (1, -1)])
    d.edge_break(dk, 0.8, keep=lambda e: abs(e["mid"][1]) < Y_CAV + 0.1 and e["mid"][2] > Z_CAV1 + 0.1)

    # ---- cover ---------------------------------------------------------------------------------------------------
    cv = d.rounded_rect("cover", "2 * HX", "2 * HY", 4.0, "COVER_T", z0=0.0)
    d.cut(cv, *[d.cylinder(None, clearance_hole_d("M3") / 2, COVER_T + 2, (sx * MOUNT, sy * MOUNT, -1.0))
                for sx in (1, -1) for sy in (1, -1)],
          *[d.cylinder(None, 3.0, 3.1, (sx * MOUNT, sy * MOUNT, -0.1)) for sx in (1, -1) for sy in (1, -1)])
    d.edge_break(cv, 0.8, keep=lambda e: abs(e["mid"][2] - COVER_T) < 0.05)

    # ---- pinion on the SG90 spline (pcad draws the teeth), posed by SERVO_DEG ------------------------------------
    pin = spur_gear(M, Z_P, PIN_T, backlash=BACKLASH, tip_clearance=0.35)
    pin -= Pos(0, 0, -0.1) * spline_cut(SG90["shaft_d"] + 0.1, 21, Z_SHAFT1 - Z_G + 0.1)
    pin -= Cylinder(clearance_hole_d("M2") / 2, PIN_T * 3, align=C_CEN)
    pin -= Pos(0, 0, PIN_T - 2.0) * Cylinder(2.0, 3.0, align=C_MIN)
    d.shape("pinion", Pos(0, 0, Z_G) * pin)
    d.edge_break("pinion", 0.3, keep=lambda e: not (Z_G + 0.1 < e["mid"][2] < Z_G + PIN_T - 0.1))

    # ---- a jaw at the mid pose (the +y rack), copied and turned a half turn for the other, each slid by SHIFT ----
    rk = rack(M, RK_L, RK_W, RK_H, backlash=BACKLASH)
    j = lib("jaw_right", Pos(-RK_L / 2, Y_RK_OUT, Z_G + RK_W / 2) * Rot(90, 0, 0) * rk)     # teeth toward the pinion
    stem = box_c(None, (STEM_L, STEM_W, Z_F0 - Z_G - RK_W + 0.5), (X_STEM, (Y_STEM0 + Y_STEM1) / 2, (Z_G + RK_W - 0.5 + Z_F0) / 2))
    sled = box_c(None, (XF + FT - (X_STEM - STEM_L / 2), STEM_W, SLED_T),
                 ((X_STEM - STEM_L / 2 + XF + FT) / 2, (Y_STEM0 + Y_STEM1) / 2, Z_F0 + SLED_T / 2))
    y_lo, y_hi = -FW / 2 + 1.0, Y_RK_OUT
    yz = {"origin": [XF, 0.0, Z_F0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}              # normal +x
    fin = d.profile(None, [(y_lo, 0.0), (y_hi, 0.0), (y_hi, SLED_T), (FW / 2, SLED_T + 7.0), (FW / 2, "FH"),
                           (-FW / 2, "FH"), (-FW / 2, SLED_T + 7.0)], [0, 0, 0, 2.0, 3.0, 3.0, 2.0], FT + ROOT_X, plane=yz)
    xz = {"origin": [0.0, y_hi + 1.0, Z_F0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}       # normal -y
    taper = d.profile(None, [(XF, 0.0), (XF + FT + ROOT_X, 0.0), (XF + FT + ROOT_X, SLED_T + 4.0), (XF + FT, SLED_T + 16.0),
                             (XF + FT, "FH"), (XF, "FH")], [0, 0, 2.0, 4.0, 0, 0], y_hi - y_lo + 2.0, plane=xz)
    d.intersect(fin, taper)
    xz2 = {"origin": [0.0, Y_STEM1, Z_F0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    gusset = d.profile(None, [(XF - 2.5, SLED_T), (XF + 0.2, SLED_T), (XF + 0.2, SLED_T + 2.7)], 0, STEM_W, plane=xz2)
    d.fuse(j, stem, sled, fin, gusset)
    d.cut(j, box_c(None, (1.1, PAD_W, PAD_H), (XF - 0.1 + 0.55, 0, Z_PAD0 + PAD_H / 2)))                 # pad pocket
    d.edge_break(j, 0.6, keep=lambda e: e["mid"][2] < Z_F0 - 0.1 and
                 (e["mid"][2] > Z_G + RK_W - 0.1 or e["mid"][1] < Y_RK_IN + 2.25 * M + 0.3))   # the stem and teeth stay crisp
    pd = box_c("pad_right", (PAD_T, PAD_W, PAD_H), (D["GAP_MAX"] / 4 + PAD_T / 2, 0, Z_PAD0 + PAD_H / 2))
    d.edge_break(pd, 0.5, keep=lambda e: e["mid"][0] > D["GAP_MAX"] / 4 + 0.5)
    d.copy(j, "jaw_left")
    d.copy(pd, "pad_left")
    d.move(["jaw_left", "pad_left"], axis=(0, 0, 1), angle=180.0, origin=(0, 0, 0))

    # ---- bought parts --------------------------------------------------------------------------------------------
    d.shape("servo", Pos(0, 0, Z_S) * (sg90(horn=False) - Pos(0, 0, -3.0) * Cylinder(tap_drill_d("M2") / 2, 6.4, align=C_MIN)))
    d.shape("screw_pinion", Pos(0, 0, Z_G + PIN_T - 2.0) * socket_head_screw("M2", 6, thread="pilot"))
    for k, hx in enumerate(SG90["tab_holes_x"], 1):
        d.shape(f"screw_servo_{k}", Pos(hx, 0, Z_S + SG90["tab_z"][0]) * Rot(180, 0, 0) * socket_head_screw("M2", 8, thread="pilot"))
    k = 0
    for sx in (1, -1):
        for sy in (1, -1):
            k += 1
            d.shape(f"insert_{k}", Pos(sx * MOUNT, sy * MOUNT, COVER_T) * Rot(180, 0, 0) * heat_set_insert("M3"))
            d.shape(f"screw_mount_{k}", Pos(sx * MOUNT, sy * MOUNT, 3.0) * Rot(180, 0, 0) * socket_head_screw("M3", 8, thread="pilot"))
            d.shape(f"screw_deck_{k}", Pos(sx * DECK_SX, sy * DECK_SY, Z_CAV1 + DECK_T - 2.0) * socket_head_screw("M3", 8, thread="pilot"))
    d.shape("lead_servo", cable(LEAD, od=2.6))
    cube = d.box("cube", ("CUBE", "CUBE", "CUBE"), (0, 0, "Z_CUBE"))
    d.edge_break(cube, 1.5)

    # ---- the pose, last in the timeline: a GAP change recomputes these three moves and nothing before them -------
    d.move("pinion", axis=(0, 0, 1), angle="SERVO_DEG", origin=(0, 0, 0))
    d.move(["jaw_right", "pad_right"], translate=("SHIFT", 0, 0))
    d.move(["jaw_left", "pad_left"], translate=("-SHIFT", 0, 0))
    d.save(out_path)
    notes = list(d.notes)
    d.close()
    return notes


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out = args[0] if args else os.path.join(HERE, "gripper.sc")
    t = time.time()
    notes = build(out, connect="--connect" in sys.argv, log="-v" in sys.argv)
    print(f"wrote {out} in {time.time() - t:.1f} s")
    for n in notes:
        print("note:", {k: v for k, v in n.items() if k != "why"} if isinstance(n, dict) else n)
