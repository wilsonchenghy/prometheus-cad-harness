"""Build the phone stand (``cad_bench/projects/phone_stand.py``) natively in SolidCraft: ``phone_stand.sc``.

Every part is a SolidCraft body made by timeline features (sketches, extrudes, primitives, combines, fillets, moves)
and every dimension that matters is a SolidCraft parameter, so the design opens in SolidCraft with its history and
an edit there flows through the whole stand: make the base thicker (BASE_T) and the hinge axis rises with it (HZ =
BASE_Z1 + 6 mm), the knuckles, bores and cradle follow, the kickstand's pivot, angle and foot follow, and the four
notches are cut again where the kickstand's foot now lands. The harness program (``phone_stand_sc.py``) reads the
same values back (``scraft.values``), so its OUTPUTS follow too.

The pose is two parameters, as the program's MOTION is:
  NOTCH  (0..3, unitless): TILT = TILT0 + NOTCH x TILT_STEP (the program's ANGLES list 55, 63, 71, 79 deg);
  ORIENT (deg, 0 = portrait, 90 = landscape).
The kickstand's pivot, foot and turn are the program's ``pivot()`` / ``foot_x()`` written as SolidCraft expressions
(PX, PZ, FX, KPHI; and PX0..3 ... for the four notch cuts). Bought parts (bolts, nuts, ballast screws) are pcad's own
shapes, inserted as bodies and placed by expression.

    python cad_bench/projects/solidcraft/phone_stand_build.py [OUT.sc] [-v]      (~20 s)

Checked against the build123d program part by part, at every pose and with design parameters changed:
``python -m cad_bench.sc_compare cad_bench/projects/phone_stand.py cad_bench/projects/solidcraft/phone_stand.sc ...``
(see docs/handoff/solidcraft.md).
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "occ_services"))

from build123d import Pos, Rot                                         # noqa: E402
from pcad import socket_head_screw, hex_nut, tap_drill_d, clearance_hole_d   # noqa: E402
import scdesign                                                        # noqa: E402
from scdesign import Design                                            # noqa: E402

# the program's numbers (phone_stand.py): each becomes a SolidCraft parameter of the same name
DIMS = [
    ("FOOT_H", 3.0, "silicone pad height: the base sits on them"),
    ("BASE_T", 12.0, "base thickness"),
    ("BASE_X0", -142.0, "base back edge"), ("BASE_X1", 14.0, "base front edge"), ("BASE_W", 96.0, "base width"),
    ("BASE_R", 12.0, "base corner radius"),
    ("PIN_D", 4.0, "hinge bolt shank (M4): the bores"),
    ("CR_W", 84.0, "cradle plate width"), ("CR_L", 150.0, "cradle plate length up the slope"),
    ("CR_T", 5.0, "cradle plate thickness"), ("CR_R_TOP", 8.0, "cradle top corner radius"),
    ("CR_R_LOW", 6.0, "cradle corner radius at the hinge end"),
    ("LX", 36.0, "ledge top up the plate (room for the plug)"), ("LEDGE_D", 15.0, "ledge depth"),
    ("LIP", 8.0, "ledge lip height"),
    ("PL", 166.0, "largest phone in a case: length"), ("PW", 80.0, "width"), ("PT", 12.0, "thickness"),
    ("KICK_A", 70.0, "kickstand pivot up the cradle plate"), ("KICK_Z", -11.0, "kickstand pivot behind the plate"),
    ("KICK_L", 90.0, "kickstand length, pivot to foot"), ("KICK_W", 47.0, "kickstand width"),
    ("FOOT_R", 3.0, "kickstand foot radius = notch radius"),
    ("FEET_XF", -2.0, "front feet x"), ("FEET_XR", -132.0, "rear feet x"), ("FEET_Y", 38.0, "feet |y|"),
    ("FEET_D", 12.0, "feet diameter"),
    ("BAL_X0", -70.0, "ballast pockets x from"), ("BAL_X1", -8.0, "to"), ("BAL_YI", 7.0, "|y| from"),
    ("BAL_YO", 43.0, "to"), ("PLATE_R", 3.0, "ballast plate corner radius (laser-cut)"),
    ("PLATE_FIT", 0.25, "ballast pocket clearance a side (the plate drops in)"),
]


GROUPS = ["base", "ballast", "feet", "cradle", "kickstand", "hinge"]   # each a linked part file (scdesign.assembly)
INPUTS = {n: (f"{v!r} mm" if isinstance(v, float) else v) for n, v, _ in DIMS}
INPUTS.update({"NOTCH": (0, ""), "ORIENT": "0 deg", "TILT0": "55 deg", "TILT_STEP": "8 deg",
               # (the derived values the program reads back, as expressions on the assembly too)
               "BASE_Z0": "FOOT_H", "BASE_Z1": "FOOT_H + BASE_T", "HZ": "BASE_Z1 + 6 mm",
               "TILT": "TILT0 + NOTCH * TILT_STEP"})


def build(out_path, connect=False, log=False):
    """the stand as linked parts, built in parallel; the assembly's parameters (INPUTS) are pushed into every part
    that declares them, so an edit still flows through the whole stand"""
    return scdesign.assembly(out_path, build_part, GROUPS, INPUTS, connect=connect, log=log)


def build_part(job):
    group, out_path, log = job
    d = Design(log=log, target=out_path)   # (its warm server and journal: a rebuild replays)
    for name, v, why in DIMS:
        d.param(name, v, comment=why)
    d.param("BASE_Z0", "FOOT_H", comment="bottom of the base")
    d.param("BASE_Z1", "FOOT_H + BASE_T", comment="top of the base")
    d.param("HZ", "BASE_Z1 + 6 mm", comment="hinge axis height (the knuckles, R6, sit on the base)")
    d.param("NOTCH", 0, unit="", comment="kickstand notch 0..3 (the MOTION input)")
    d.param("ORIENT", "0 deg", comment="0 = portrait, 90 deg = landscape")
    d.param("TILT0", "55 deg", comment="cradle angle at notch 0")
    d.param("TILT_STEP", "8 deg", comment="cradle angle per notch")
    d.param("TILT", "TILT0 + NOTCH * TILT_STEP", comment="cradle angle from the desk")

    def pose(sfx, tilt):                                   # pivot() and foot_x() as expressions
        d.param("PX" + sfx, f"-cos({tilt}) * KICK_A + sin({tilt}) * KICK_Z", comment="kickstand pivot x")
        d.param("PZ" + sfx, f"HZ + sin({tilt}) * KICK_A + cos({tilt}) * KICK_Z", comment="kickstand pivot z")
        d.param("FX" + sfx, f"PX{sfx} - sqrt(KICK_L^2 - (PZ{sfx} - BASE_Z1)^2)", comment="kickstand foot x")
        d.param("KPHI" + sfx, f"atan2(PZ{sfx} - BASE_Z1, FX{sfx} - PX{sfx})", comment="kickstand turn about Y")
    pose("", "TILT")
    for i in range(4):
        pose(str(i), f"(TILT0 + {i} * TILT_STEP)")
    d.param("TALL", "PL + (PW - PL) * ORIENT / 90 deg", comment="the phone's height up the plate")

    def kick_local(name):
        """The kickstand in its own frame (pivot at the origin, X toward the foot): the program's ``ks``."""
        k = d.box(name, ("KICK_L", "KICK_W", "2 * FOOT_R"), ("KICK_L / 2", 0, 0))
        d.fuse(k, d.cylinder(None, 6.0, "KICK_W", (0, "-KICK_W / 2", 0), "Y"),
               d.cylinder(None, "FOOT_R", "KICK_W", ("KICK_L", "-KICK_W / 2", 0), "Y"))
        d.cut(k, d.cylinder(None, "PIN_D / 2", 60.0, (0, -30.0, 0), "Y"))
        return k

    def kick_pose(body, sfx):
        d.move(body, axis=(0, 1, 0), angle="KPHI" + sfx, origin=(0, 0, 0), translate=("PX" + sfx, 0, "PZ" + sfx))

    def ballast_holes():                                   # the ballast screws' centres (base taps, plate clearances)
        for k, s in enumerate((1, -1)):
            for j, dx in enumerate((-18, 18)):
                yield k, j, f"(BAL_X0 + BAL_X1) / 2 + {dx} mm", f"{s} * (BAL_YI + BAL_YO) / 2", "BASE_Z0 + 3.2 mm"

    def cradle_pose(bodies):
        """cradle_at: Plane(origin=(0, 0, HZ), x_dir=U, z_dir=N), U = (-cos t, 0, sin t), N = (sin t, 0, cos t):
        a half turn about X, then a turn of 180 deg + TILT about Y, then up to the hinge axis."""
        d.move(bodies, axis=(1, 0, 0), angle=180.0, origin=(0, 0, 0))
        d.move(bodies, axis=(0, 1, 0), angle="180 deg + TILT", origin=(0, 0, 0), translate=(0, 0, "HZ"))

    if group == "base":
        base = d.profile("base", [("BASE_X0", "-BASE_W / 2"), ("BASE_X1", "-BASE_W / 2"), ("BASE_X1", "BASE_W / 2"),
                                  ("BASE_X0", "BASE_W / 2")], "BASE_R", "BASE_T", z0="FOOT_H")
        tools = []
        for s in (1, -1):                                   # hinge knuckles |y| 22..34 on a web down to the base
            tools += [d.cylinder(None, 6.0, 12.0, (0, 22.0 if s > 0 else -34.0, "HZ"), "Y"),
                      d.box(None, (12.0, 12.0, "HZ - BASE_Z1 + 2 mm"), (0, s * 28.0, "(BASE_Z1 - 2 mm + HZ) / 2"))]
        d.fuse(base, *tools)
        d.cut(base, d.cylinder(None, "PIN_D / 2", 80.0, (0, -40.0, "HZ"), "Y"))
        for i in range(4):                                  # the notch the foot drops into, relieved where the bar
            d.cut(base, d.cylinder(None, "FOOT_R", 52.0, (f"FX{i}", -26.0, "BASE_Z1"), "Y"))   # comes in at its angle
            k = kick_local(d.tmp("kick"))
            kick_pose(k, str(i))
            d.cut(base, k)
        d.cut(base, d.box(None, (8.0, 9.0, "BASE_T + 2 mm"), (5.0, 0, "BASE_Z0 + BASE_T / 2")),     # cable slot,
              d.box(None, ("9 mm - BASE_X0 + 2 mm", 9.0, 4.01), ("(BASE_X0 + 9 mm) / 2", 0, "BASE_Z0 + 2 mm")))  # channel
        d.cut(base, *[d.rounded_rect(None, "BAL_X1 - BAL_X0 + 2 * PLATE_FIT", "BAL_YO - BAL_YI + 2 * PLATE_FIT",
                                     "PLATE_R + PLATE_FIT", 8.01, ("(BAL_X0 + BAL_X1) / 2", f"{s} * (BAL_YI + BAL_YO) / 2"),
                                     z0="BASE_Z0 - 0.01 mm")
                      for s in (1, -1)])
        d.edge_break(base, 2.0, keep=lambda e: e["mid"][2] < 3.0 + 0.05)   # the bed face's border stays sharp
        for k, j, cx, cy, z in ballast_holes():
            d.cut(base, d.cylinder(None, tap_drill_d("M3") / 2, 8.0, (cx, cy, z)))

    if group == "ballast":                                  # steel plates in the base's pockets, screwed up into it
        for k, s in enumerate((1, -1)):
            pl = d.rounded_rect(f"ballast_{k}", "BAL_X1 - BAL_X0", "BAL_YO - BAL_YI", "PLATE_R", 8.0,
                                ("(BAL_X0 + BAL_X1) / 2", f"{s} * (BAL_YI + BAL_YO) / 2"), z0="BASE_Z0")
            d.edge_break(pl, 0.5, chamfer=True)              # a cut steel plate: deburred, 0.5 x 45 all round
            d.cut(pl, *[d.cylinder(None, 3.2, 3.21, (f"(BAL_X0 + BAL_X1) / 2 + {dx} mm", f"{s} * (BAL_YI + BAL_YO) / 2",
                                                     "BASE_Z0 - 0.01 mm")) for dx in (-18, 18)])
        for k, j, cx, cy, z in ballast_holes():
            d.cut(f"ballast_{k}", d.cylinder(None, clearance_hole_d("M3") / 2, 8.0, (cx, cy, z)))
            nm = f"screw_ballast_{k}{j}"
            d.shape(nm, Rot(180, 0, 0) * socket_head_screw("M3", 8, thread="pilot"))
            d.move(nm, translate=(cx, cy, z))

    if group == "feet":
        for k, (x, y) in enumerate((("FEET_XF", "FEET_Y"), ("FEET_XF", "-FEET_Y"), ("FEET_XR", "FEET_Y"),
                                    ("FEET_XR", "-FEET_Y"))):
            d.cylinder(f"foot_{k}", "FEET_D / 2", "FOOT_H", (x, y, 0))

    if group == "cradle":                                   # in its own frame (X' up the plate, Z' out of the front
        cr = d.profile("cradle", [(6.0, "-CR_W / 2"), ("CR_L", "-CR_W / 2"), ("CR_L", "CR_W / 2"),   # face, origin
                                  (6.0, "CR_W / 2")],                                               # on the hinge)
                       ["CR_R_LOW", "CR_R_TOP", "CR_R_TOP", "CR_R_LOW"], "CR_T", z0="-CR_T")
        d.fuse(cr, *[d.box(None, (6.0, 13.0, "CR_T"), (3.0, s * 14.5, "-CR_T / 2")) for s in (1, -1)],
               d.cylinder(None, 5.5, 13.0, (0, 8.0, 0), "Y"), d.cylinder(None, 5.5, 13.0, (0, -21.0, 0), "Y"))
        d.cut(cr, d.cylinder(None, 6.6, 13.2, (0, 21.4, 0), "Y"), d.cylinder(None, 6.6, 13.2, (0, -34.6, 0), "Y"))
        d.cut(cr, d.cylinder(None, "PIN_D / 2", 80.0, (0, -40.0, 0), "Y"))
        d.fuse(cr, d.box(None, (4.0, "CR_W", "LEDGE_D"), ("LX - 2 mm", 0, "LEDGE_D / 2")),                    # ledge
               d.box(None, ("LIP + 4 mm", "CR_W", 3.0), ("LX + (LIP - 4 mm) / 2", 0, "LEDGE_D - 1.5 mm")))    # lip
        d.cut(cr, d.box(None, (4.2, 14.0, "LEDGE_D - 3 mm + 2 mm"), ("LX - 2 mm", 0, "(LEDGE_D - 5 mm) / 2")))  # USB-C
        d.cut(cr, d.box(None, ("LX - 10 mm", 14.0, 2.01), ("(10 mm + LX) / 2", 0, -1.0)))       # recess: the plug's room
        lugs = []
        for s in (1, -1):                                   # kickstand lugs |y| 24..32
            lugs += [d.cylinder(None, 6.0, 8.0, ("KICK_A", 24.0 if s > 0 else -32.0, "KICK_Z"), "Y"),
                     d.box(None, (12.0, 8.0, "-KICK_Z - CR_T + 1 mm"), ("KICK_A", s * 28.0, "(KICK_Z - CR_T) / 2 + 0.5 mm"))]
        d.fuse(cr, *lugs)
        d.cut(cr, d.cylinder(None, "PIN_D / 2", 80.0, ("KICK_A", -40.0, "KICK_Z"), "Y"))
        d.edge_break(cr, 1.0, keep=lambda e: e["mid"][0] < 7.0)    # the hinge knuckles stay crisp
        ph = d.rounded_rect("phone", "PL", "PW", 9.0, "PT")   # (built flat at the origin, as the program's _phone)
        d.move(ph, axis=(0, 0, 1), angle="ORIENT", origin=(0, 0, 0), translate=("LX + TALL / 2", 0, 0))
        cradle_pose([cr, ph])

    if group == "kickstand":                                # pivot on the cradle, foot in the notch (follows NOTCH)
        ks = kick_local("kickstand")
        d.edge_break(ks, 1.0)
        kick_pose(ks, "")

    if group == "hinge":                                    # bought: hinge bolts (M4 x 70) and nyloc nuts
        d.shape("screw_hinge", Pos(0, -34.0, 0) * Rot(90, 0, 0) * socket_head_screw("M4", 70, thread="cosmetic"))
        d.shape("nut_hinge", Pos(0, 34.0, 0) * Rot(-90, 0, 0) * hex_nut("M4"))
        d.move(["screw_hinge", "nut_hinge"], translate=(0, 0, "HZ"))
        d.shape("screw_kick", Pos(0, -32.0, 0) * Rot(90, 0, 0) * socket_head_screw("M4", 70, thread="cosmetic"))
        d.shape("nut_kick", Pos(0, 32.0, 0) * Rot(-90, 0, 0) * hex_nut("M4"))
        d.move(["screw_kick", "nut_kick"], translate=("PX", 0, "PZ"))
    d.save(out_path)
    notes = list(d.notes)
    d.close()
    return notes


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out = args[0] if args else os.path.join(HERE, "phone_stand.sc")
    import time
    t = time.time()
    notes = build(out, log="-v" in sys.argv)
    print(f"wrote {out} in {time.time() - t:.1f} s")
    for n in notes:
        print("note:", {k: v for k, v in n.items() if k != "why"})
