"""Build the cycloidal actuator (``cad_bench/projects/cycloidal_actuator.py``) natively in SolidCraft:
``cycloidal_actuator.sc``.

Every machined part is SolidCraft features with history: the two housing halves, the bearing retainer and the output
flange are Revolve features of the program's own (r, z) profiles with their holes, bores, grooves and chamfer cut by
Combine; the eccentric input shaft is a Revolve with its two eccentric lobes joined, the D-flat and the magnet pocket
cut; the rotor; the two cycloid discs are the program's 840-point epitrochoid as a fully fixed sketch, extruded, with
their bearing seats, output-pin holes and lightening holes; the snap ring. The bought and electrical parts (crossed
roller bearing, stator and windings, rotor magnets, ball bearings, ring / output pins, dowels, screws, encoder board,
chip and connector) are the program's own shapes, inserted as bodies.

The mechanism is one SolidCraft parameter, INPUT_ANGLE (deg, the program's MOTION): the shaft, rotor and magnets turn
by it; each disc and its eccentric bearing orbit on the eccentric (ECC cos, ECC sin of it, the second disc opposite)
while turning OUT_A = -INPUT_ANGLE / 14; the output flange, its pins and the snap ring turn OUT_A. Turn it in the app
and the whole drive moves.

    python cad_bench/projects/solidcraft/cycloidal_actuator_build.py [OUT.sc] [-v]
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECTS = os.path.join(HERE, "..")
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "occ_services"))

from build123d import Pos, Rot                                         # noqa: E402
from pcad import tap_drill_d, clearance_hole_d, ball_bearing           # noqa: E402
from scdesign import Design                                            # noqa: E402


def program():
    """the program run once (kept while its file is unchanged): its numbers, profiles and the bought parts' shapes"""
    import scdesign
    return scdesign.program(os.path.join(PROJECTS, "cycloidal_actuator.py"))


def build(out_path, connect=False, log=False):
    g = program()
    d = Design(connect=connect, log=log, target=out_path)   # (its warm server and journal: a rebuild replays)
    d.allow_monolithic = "a gallery design from before Dec 9: not yet linked parts (scdesign.assembly)"
    d.param("INPUT_ANGLE", "0 deg", comment="motor / input shaft angle (the MOTION input)")
    d.param("LOBES", g.LOBES, unit="", comment="ring pins - 1: the reduction")
    d.param("ECC", g.ECC, comment="eccentricity")
    d.param("OUT_A", "-INPUT_ANGLE / LOBES", comment="discs' and output's turn")
    d.param("C1X", "ECC * cos(INPUT_ANGLE)", comment="disc 1 centre x")
    d.param("C1Y", "ECC * sin(INPUT_ANGLE)", comment="disc 1 centre y")

    def cuts(body, tools):
        d.cut(body, *tools)

    def cyl_min(r, h, x, y, z0):                    # Pos(x, y, z0) * Cylinder(r, h, align=C_MIN)
        return d.cylinder(None, r, h, (x, y, z0))

    def cyl_cen(r, h, x, y, zc):                    # Pos(x, y, zc) * Cylinder(r, h, align=C_CEN)
        return d.cylinder(None, r, h, (x, y, zc - h / 2))

    def cyl_max(r, h, x, y, z1):                    # align (CENTER, CENTER, MAX)
        return d.cylinder(None, r, h, (x, y, z1 - h))

    # ---- housing_rear ----------------------------------------------------------------------------------------------
    HR, Zs = g.HOUSING_R, g.Z_SPLIT
    hr = d.revolve("housing_rear", [(g.PCB_RECESS_R, 0), (HR - 1.0, 0), (HR, 1.0), (HR, Zs - 0.6), (HR - 0.6, Zs),
                                    (32.0, Zs), (32.0, g.Z_LIP0), (g.STATOR_OD / 2, g.Z_LIP0), (g.STATOR_OD / 2, g.Z_ST0),
                                    (31.0, g.Z_ST0), (31.0, g.BACK_WALL), (g.BOSS_R, g.BACK_WALL), (g.BOSS_R, g.Z_BOSS1),
                                    (g.sb_D / 2, g.Z_BOSS1), (g.sb_D / 2, g.Z_RB0), (9.0, g.Z_RB0), (9.0, g.PCB_RECESS_D),
                                    (g.PCB_RECESS_R, g.PCB_RECESS_D)])
    t = []
    for x, y in g.HS_PTS:
        t += [cyl_min(2.6, g.HS_HEAD_Z + 0.01, x, y, -0.01),
              cyl_min(clearance_hole_d(g.HOUSING_SCREW) / 2, Zs + 1, x, y, 0)]
    t += [cyl_min(g.DOWEL_D / 2, 4.01, x, y, Zs - 4.0) for x, y in g.DOWEL_PTS]
    t += [cyl_min(tap_drill_d("M3") / 2, 4.5, x, y, -0.01) for x, y in g.MOUNT_PTS]
    t += [cyl_min(2.5, g.BACK_WALL + 2, g.LEAD_PT[0], g.LEAD_PT[1], -1)]
    t += [cyl_min(tap_drill_d("M2") / 2, 3.5, x, y, g.PCB_RECESS_D - 0.01) for x, y in g.PCB_SCREW_PTS]
    t += [cyl_min(g.RR, Zs - g.PIN_Z0 + 0.01, *g.ring_pin_xy(k), g.PIN_Z0) for k in range(g.N_PINS)]
    t += [d.tube(None, 2 * HR + 2, 2 * (HR - 0.5), 1.0, (0, 0, zg), centered=True) for zg in (9.0, 13.0, 17.0, 21.0)]
    t += [d.box(None, (5.0, HR - g.PCB_RECESS_R + 2, 2.6), (0, -(g.PCB_RECESS_R + HR) / 2, -0.01 + 1.3))]
    cuts(hr, t)

    # ---- housing_front ---------------------------------------------------------------------------------------------
    hf = d.revolve("housing_front", [(g.CAV_R, Zs), (HR - 0.6, Zs), (HR, Zs + 0.6), (HR, g.Z_FRONT - 1.2),
                                     (HR - 1.2, g.Z_FRONT), (g.CRB[1] / 2, g.Z_FRONT), (g.CRB[1] / 2, g.Z_CRB0),
                                     (33.0, g.Z_CRB0), (33.0, g.Z_PINS1), (g.CAV_R, g.Z_PINS1)])
    t = [cyl_min(g.RR, g.PIN_Z1 - g.PIN_Z0, *g.ring_pin_xy(k), g.PIN_Z0) for k in range(g.N_PINS)]
    t += [cyl_min(tap_drill_d(g.HOUSING_SCREW) / 2, 7.0, x, y, Zs - 0.01) for x, y in g.HS_PTS]
    t += [cyl_min(g.DOWEL_D / 2, 4.01, x, y, Zs - 0.01) for x, y in g.DOWEL_PTS]
    t += [cyl_max(tap_drill_d(g.RET_SCREW) / 2, 7.0, x, y, g.Z_FRONT + 0.01) for x, y in g.RS_PTS]
    cuts(hf, t)

    # ---- bearing_retainer ------------------------------------------------------------------------------------------
    ret = d.tube("bearing_retainer", 2 * HR - 2.4, 70.0, g.Z_RET1 - g.Z_FRONT, (0, 0, g.Z_FRONT))
    d.chamfer(ret, [((2 * HR - 2.4) / 2, 0.0, g.Z_RET1)], 0.8)
    t = []
    for x, y in g.RS_PTS:
        t.append(cyl_cen(clearance_hole_d(g.RET_SCREW) / 2, 200, x, y, 0))
        c = d.revolve(None, [(0, 0), (g.CSK_DK / 2 + 0.1, 0), (1.35, -g.CSK_DEPTH - 0.1), (0, -g.CSK_DEPTH - 0.1)])
        d.move(c, translate=(x, y, g.Z_RET1 + 0.01))
        t.append(c)
    cuts(ret, t)

    # ---- input shaft (eccentric), rotor: built at INPUT_ANGLE 0, turned by it ---------------------------------------
    sh = d.revolve("input_shaft", [(0, g.Z_SHAFT0), (g.SHAFT_D / 2, g.Z_SHAFT0), (g.SHAFT_D / 2, g.Z_RB1), (7.5, g.Z_RB1),
                                   (7.5, g.Z_COLLAR1), (g.SHAFT_D / 2, g.Z_COLLAR1), (g.SHAFT_D / 2, g.Z_FB1),
                                   (0, g.Z_FB1)])
    d.fuse(sh, cyl_min(g.eb_d / 2, g.Z_LOBE_MID - g.Z_LOBE0, g.ECC, 0, g.Z_LOBE0))
    d.fuse(sh, cyl_min(g.eb_d / 2, g.Z_LOBE1 - g.Z_LOBE_MID, -g.ECC, 0, g.Z_LOBE_MID))
    d.cut(sh, d.box_corner(None, (10, 20, g.Z_ST1 - g.Z_ROT0), (g.SHAFT_D / 2 - g.FLAT, -10, g.Z_ROT0)))     # D-flat
    d.cut(sh, cyl_min(g.MAG_D / 2, g.MAG_T + 0.01, 0, 0, g.Z_SHAFT0 - 0.01))                              # magnet pocket
    ro = d.tube("rotor", 2 * (g.ROTOR_OR - 2.0), 36.0, g.L_ROT, (0, 0, g.Z_ROT0))
    d.fuse(ro, d.tube(None, 36.0, 17.0, 2.0, (0, 0, g.Z_ROT0)), cyl_min(9.0, g.L_ROT, 0, 0, g.Z_ROT0))
    dh = cyl_min(g.SHAFT_D / 2, g.L_ROT + 2, 0, 0, g.Z_ROT0 - 1)
    d.cut(dh, d.box_corner(None, (10, 20, g.L_ROT + 4), (g.SHAFT_D / 2 - g.FLAT, -10, g.Z_ROT0 - 2)))
    d.cut(ro, dh)

    # ---- cycloid discs (own frame: centre at the origin, z 0 .. DISC_T) ---------------------------------------------
    def disc(name, phase, lip_at_back):
        k = d.profile(name, g.PROFILE, 0.0, g.DISC_T)
        if phase:
            d.move(k, axis=(0, 0, 1), angle=phase, origin=(0, 0, 0))
        seat_z = g.DISC_T - g.eb_w if lip_at_back else 0.0
        t = [cyl_min(g.eb_D / 2, g.eb_w + 0.01, 0, 0, seat_z - (0.01 if not lip_at_back else 0)),
             cyl_cen(g.eb_D / 2 - 1.0, 3 * g.DISC_T, 0, 0, 0)]
        t += [cyl_cen(g.HOLE_D / 2, 3 * g.DISC_T, x, y, 0) for x, y in g.at_angles(g.N_OUT, g.OUT_R)]
        t += [cyl_cen(3.2, 3 * g.DISC_T, x * 1.05, y * 1.05, 0) for x, y in g.at_angles(g.N_OUT, g.OUT_R, 30)]
        cuts(k, t)
        return k
    disc("cyclo_disc_1", 0.0, True)
    disc("cyclo_disc_2", -g.HALF_LOBE, False)

    # ---- output flange, snap ring ------------------------------------------------------------------------------------
    fl = d.revolve("output_flange", [(g.sb_D / 2, g.Z_FL0), (g.CRB[0] / 2, g.Z_FL0), (g.CRB[0] / 2, g.Z_FRONT),
                                     (33.0, g.Z_FRONT), (33.0, g.Z_FL1 - 0.8), (32.2, g.Z_FL1), (9.0, g.Z_FL1),
                                     (9.0, g.Z_FB1), (g.sb_D / 2, g.Z_FB1)])
    t = [d.tube(None, 2 * (g.CRB[0] / 2 + 1), 2 * 28.8, 0.8, (0, 0, g.Z_FL0 + 0.2))]
    t += [cyl_min(g.OUT_PIN_D / 2, g.PIN_TOP - g.Z_FL0 + 0.01, x, y, g.Z_FL0 - 0.01) for x, y in g.at_angles(g.N_OUT, g.OUT_R)]
    t += [cyl_max(tap_drill_d(g.OUT_TAP) / 2, 5.0, x, y, g.Z_FL1 + 0.01)
          for x, y in g.at_angles(g.N_OUT_TAP, g.OUT_TAP_R, 22.5)]
    cuts(fl, t)
    sr = d.tube("snap_ring", 64.0, 2 * 28.8, 0.8, (0, 0, g.Z_FL0 + 0.2))
    d.cut(sr, d.box(None, (6, 3, 4), (31, 0, g.Z_FL0 + 0.2)))

    # ---- bought and electrical parts: the program's own shapes ------------------------------------------------------
    for nm in ("crossed_roller", "stator", "windings", "rotor_magnets", "encoder_magnet", "brg_rear", "brg_front",
               "encoder_pcb", "encoder_chip", "encoder_conn"):
        d.shape(nm, g.parts[nm])
    for nm in list(g.ring_pins) + list(g.dowels) + list(g.housing_screws) + list(g.retainer_screws) + \
            list(g.pcb_screws) + list(g.output_pins):
        d.shape(nm, g.parts[nm])
    d.shape("brg_ecc_1", Pos(0, 0, g.Z_D1 + g.DISC_T - g.eb_w) * ball_bearing(g.ECC_BRG))
    d.shape("brg_ecc_2", Pos(0, 0, g.Z_D2) * ball_bearing(g.ECC_BRG))

    # ---- the mechanism, posed by INPUT_ANGLE -------------------------------------------------------------------------
    G = lambda *names: [b for n in names for b in d.group(n)]
    d.move(G("input_shaft", "rotor", "rotor_magnets", "encoder_magnet"), axis=(0, 0, 1), angle="INPUT_ANGLE",
           origin=(0, 0, 0))
    d.move(["cyclo_disc_1"], axis=(0, 0, 1), angle="OUT_A", origin=(0, 0, 0), translate=("C1X", "C1Y", g.Z_D1))
    d.move(["cyclo_disc_2"], axis=(0, 0, 1), angle="OUT_A", origin=(0, 0, 0), translate=("-C1X", "-C1Y", g.Z_D2))
    d.move(G("brg_ecc_1"), axis=(0, 0, 1), angle="OUT_A", origin=(0, 0, 0), translate=("C1X", "C1Y", 0))
    d.move(G("brg_ecc_2"), axis=(0, 0, 1), angle="OUT_A", origin=(0, 0, 0), translate=("-C1X", "-C1Y", 0))
    d.move(G("output_flange", "snap_ring", *g.output_pins), axis=(0, 0, 1), angle="OUT_A", origin=(0, 0, 0))
    d.save(out_path)
    notes = list(d.notes)
    d.close()
    return notes


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out = args[0] if args else os.path.join(HERE, "cycloidal_actuator.sc")
    import time
    t = time.time()
    notes = build(out, log="-v" in sys.argv)
    print(f"wrote {out} in {time.time() - t:.1f} s")
    for n in notes:
        print("note:", {k: v for k, v in n.items() if k != "why"})
