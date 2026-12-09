"""Build the 12-DOF robot dog (``cad_bench/projects/quadruped_sts.py``) in SolidCraft: ``quadruped_sts.sc``.

What is SolidCraft features with history: the chassis (bay with its rounded corners and belly, end blocks, side
fairings, cable slots, board posts, grommet holes, driver access holes, strap slots, switch slot, lid pilots, joined
to the four abad holders), the lid (rounded plan, soft top edge, counterbored screw holes), each shoulder's saddle,
each thigh's web, the feet (a sphere with the blade's pocket), the battery strap, the switch slider and the main
board's outline. The program's own library pieces (STS3215 forks and holders, holder caps, the shank's tapered blade)
are inserted as bodies and joined where the program joins them; the bought parts (servos, battery, ESP32, the board's
chips and headers, XT30, switch, screws) are inserted with probes (exact, wherever they move).

The pose is the program's three MOTION parameters, ABAD, HIP and KNEE (deg), all four legs mirrored. Every leg is
built at 0 / 0 / 0 and posed by Move features applied child first, each about its joint's axis at the zero pose: the
knee (shank, foot) about the knee axis by e x KNEE, then the hip (thigh, knee servo and cap, and what the knee moved)
about the hip axis by e x HIP, then the abad (everything below the abad horn) about the abad axis by s x ABAD; the
program's frames() compose the same rotations. The bus cables are not here: they are routed from the pose in the
program (quadruped_sts_sc.py), as before.

    python cad_bench/projects/solidcraft/quadruped_sts_build.py [OUT.sc] [-v]
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECTS = os.path.join(HERE, "..")
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "occ_services"))

from build123d import Pos, Rot, Box, Axis                                    # noqa: E402
from pcad import STS3215, sts3215, socket_head_screw                        # noqa: E402
from scdesign import Design                                                 # noqa: E402


def program():
    """the program run once (kept while its file is unchanged): its numbers, profiles and the bought parts' shapes"""
    import scdesign
    return scdesign.program(os.path.join(PROJECTS, "quadruped_sts.py"))


def mid(e):
    p = e.position_at(0.5)
    return (p.X, p.Y, p.Z)


def build(out_path, connect=False, log=False):
    g = program()
    d = Design(connect=connect, log=log, target=out_path)   # (its warm server and journal: a rebuild replays)
    d.allow_monolithic = "a gallery design from before Dec 9: not yet linked parts (scdesign.assembly)"
    d.param("ABAD", "0 deg", comment="abad angle, all four legs (+ = foot outward)")
    d.param("HIP", f"{g.HIP} deg", comment="hip angle (+ = thigh down)")
    d.param("KNEE", f"{g.KNEE} deg", comment="knee angle (+ = folds back)")
    C = g.C
    LEGS = g.LEGS

    def lib(name, shape):                       # a library piece (pcad), to be joined into a designed part
        return d.shape(name or d.tmp("lib"), shape, probe=False)

    def box_c(size, at):                        # Pos(at) * Box(size, align=C): centred in x, y, bottom at z
        return d.box(None, size, (at[0], at[1], at[2] + size[2] / 2))

    # ---- chassis -------------------------------------------------------------------------------------------------
    holders = [lib(None, g.servo_ab_frame(s, e) * g.holder) for leg, (s, e) in LEGS.items()]
    ch = holders[0]
    d.rename(ch, "chassis")
    ch = "chassis"
    d.fuse(ch, *holders[1:])
    # the bay, rounded as the program rounds it (its edges picked on a build123d copy: the same ones)
    bay_b = Pos(0, 0, g.BELLY_Z) * Box(2 * g.BAY_X, 2 * g.BAY_Y, g.DECK_Z - g.BELLY_Z, align=C)
    bay_b -= Pos(0, 0, g.BELLY_Z + g.WALL) * Box(2 * g.BAY_X - 2 * g.WALL, 2 * g.BAY_Y - 2 * g.WALL, g.DECK_Z - g.BELLY_Z, align=C)
    vert = [mid(e) for e in bay_b.edges().filter_by(Axis.Z)]
    bay_r = bay_b.fillet(6.0, bay_b.edges().filter_by(Axis.Z))
    belly = [mid(e) for e in bay_r.edges().group_by(Axis.Z)[0]]
    bay = box_c((2 * g.BAY_X, 2 * g.BAY_Y, g.DECK_Z - g.BELLY_Z), (0, 0, g.BELLY_Z))
    d.cut(bay, box_c((2 * g.BAY_X - 2 * g.WALL, 2 * g.BAY_Y - 2 * g.WALL, g.DECK_Z - g.BELLY_Z), (0, 0, g.BELLY_Z + g.WALL)))
    d.fillet(bay, vert, 6.0)
    d.fillet(bay, belly, 4.0)
    ends = []
    HB = g.YA - 38.4
    for e in (1, -1):
        x0, x1 = g.BAY_X - 2.0, g.XA - 2.5
        ends.append(box_c((x1 - x0, 2 * HB + 0.5, g.DECK_Z - g.ZA + 15.6), (e * (x0 + x1) / 2, 0, g.ZA - 15.6)))
        ends.append(box_c((x1 - x0, 2 * (g.YA + 10.4), g.DECK_Z - g.ZA - 15.6 + 0.3), (e * (x0 + x1) / 2, 0, g.ZA + 15.6 - 0.3)))
    d.fuse(ch, bay, *ends)
    fair = []
    for e in (1, -1):
        for s in (1, -1):
            x0, x1 = g.BAY_X - 2.0, g.XA - 34.6 - 0.2
            fair.append(box_c((x1 - x0, 3.0, g.DECK_Z - g.ZA - 2.0), (e * (x0 + x1) / 2, s * (g.BAY_Y - 1.5), g.ZA + 2.0)))
    d.fuse(ch, *fair)
    d.cut(ch, *[box_c((10.0, 9.0, 21.0), (e * (g.BAY_X - 1.0), s * (g.YA - 14.1), g.ZA - 10.5))
                for e in (1, -1) for s in (1, -1)])                                      # bus plug slots (align=C)
    d.fuse(ch, *[d.cylinder(None, 3.0, g.PCB_Z - g.Z_FLOOR + 0.5, (x, y, g.Z_FLOOR - 0.5)) for x, y in g.POSTS])
    d.cut(ch, *[d.cylinder(None, 3.5, 8.0, (e * g.BAY_X - 4.0, s * g.WIN[1], g.WIN[2]), "X")
                for e in (1, -1) for s in (1, -1)])                                      # grommet holes
    acc = []
    for e in (1, -1):
        for s in (1, -1):
            for fx, fy in STS3215["horn_holes"]:
                acc.append(d.cylinder(None, 3.0, 10.0, (e * g.BAY_X - 5.0, s * g.YA + e * fy, g.ZA - fx), "X"))
    d.cut(ch, *acc)                                                                      # driver access
    d.cut(ch, *[box_c((22.0, 2.6, g.WALL + 2.0), (-45.0 + 53.0, y, g.BELLY_Z - 1.0)) for y in (g.BAT_Y - 18.2, g.BAT_Y + 18.2)])
    d.cut(ch, d.box(None, (7.5, g.WALL + 2.0, 2.8), (g.SW_X - 0.58, -g.BAY_Y + g.WALL / 2, g.PCB_TOP + 1.0)))
    d.cut(ch, *[d.cylinder(None, 1.25, 10.5, (x, y, g.DECK_Z - 10.0)) for x, y in g.LID_SCREWS])   # lid pilots

    # ---- lid --------------------------------------------------------------------------------------------------------
    lid_b = Pos(0, 0, g.DECK_Z) * g.rounded_profile([(-g.XA - 6, -g.BAY_Y - 4), (g.XA + 6, -g.BAY_Y - 4),
                                                     (g.XA + 6, g.BAY_Y + 4), (-g.XA - 6, g.BAY_Y + 4)], 18.0, g.DECK_T)
    top = [mid(e) for e in lid_b.edges().group_by(Axis.Z)[-1]]
    lid = d.profile("lid", [(-g.XA - 6, -g.BAY_Y - 4), (g.XA + 6, -g.BAY_Y - 4), (g.XA + 6, g.BAY_Y + 4),
                            (-g.XA - 6, g.BAY_Y + 4)], 18.0, g.DECK_T, z0=g.DECK_Z)
    d.fillet(lid, top, 4.5)
    d.cut(lid, *[d.cylinder(None, 1.7, g.DECK_T + 0.2, (x, y, g.DECK_Z - 0.1)) for x, y in g.LID_SCREWS],
          *[d.cylinder(None, 3.1, 3.1, (x, y, g.DECK_Z + g.DECK_T - 3.0)) for x, y in g.LID_SCREWS])
    for i, (x, y) in enumerate(g.LID_SCREWS):
        d.shape(f"screw_lid_{i + 1}", Pos(x, y, g.DECK_Z + g.DECK_T - 3.0) * socket_head_screw("M3", 10, thread="pilot"))

    # ---- legs at 0 / 0 / 0, then posed ---------------------------------------------------------------------------
    for leg, (s, e) in LEGS.items():
        A0, A, H0, H, K0, K = g.frames(s, e, 0.0, 0.0, 0.0)
        AS = g.servo_ab_frame(s, e)
        d.shape(f"servo_ab_{leg}", AS * sts3215(plug=True))
        d.shape(f"cap_ab_{leg}", AS * g.CAP)
        # shoulder: abad fork + saddle + hip holder
        x0, x1 = sorted((e * (g.XA - 42.6 + 1.0), e * (g.XA + 5.2 - 1.0)))
        hx0, hx1 = sorted((e * (g.XH - 38.4), e * (g.XH + 10.4)))
        lo, hi = max(x0, hx0), min(x1, hx1)
        z0, z1 = g.ZH + 15.6 - 0.5, g.ZA - g.RA - g.FORK_FACE + 0.5
        sh = lib(f"shoulder_{leg}", A0 * g.fork_ab)
        d.fuse(sh, box_c((hi - lo, 24.0, z1 - z0), ((lo + hi) / 2, s * g.YA, z0)), lib(None, H0 * g.holder))
        d.shape(f"servo_hip_{leg}", H0 * sts3215(plug=True))
        d.shape(f"cap_hip_{leg}", H0 * g.CAP)
        # thigh: hip fork + web + knee holder (built in the hip frame, as the program)
        th = lib(f"thigh_{leg}", H * g.fork_h)
        web_x0, web_x1 = g.RH + g.FORK_FACE - 0.5, g.L1 - 38.4 + 0.5
        web = lib(None, H * (Pos((web_x0 + web_x1) / 2, 0, -34.6) * Box(web_x1 - web_x0, 26.0, 32.1, align=C)))
        d.fuse(th, web, lib(None, H * Pos(g.L1, 0, 0) * g.holder))
        d.shape(f"servo_knee_{leg}", K0 * sts3215(plug=True))
        d.shape(f"cap_knee_{leg}", K0 * g.CAP)
        lib(f"shank_{leg}", K * g.SHANK)
        ft = d.sphere(f"foot_{leg}", g.FOOT_R, tuple((K * Pos(g.L2, 0, g.LEG_MID)).position))
        d.cut(ft, f"shank_{leg}", keep_tools=True)                       # the blade's pocket
        # pose: knee, then hip, then abad, each about its axis at the zero pose
        kp, hp, ap = (K0.position, H0.position, (e * g.XA, s * g.YA, g.ZA))
        d.move([f"shank_{leg}", f"foot_{leg}"], axis=(0, 1, 0), angle=f"{e} * KNEE", origin=tuple(kp))
        d.move([f"thigh_{leg}", f"servo_knee_{leg}", f"cap_knee_{leg}", f"shank_{leg}", f"foot_{leg}"],
               axis=(0, 1, 0), angle=f"{e} * HIP", origin=tuple(hp))
        d.move([f"shoulder_{leg}", f"servo_hip_{leg}", f"cap_hip_{leg}", f"thigh_{leg}", f"servo_knee_{leg}",
                f"cap_knee_{leg}", f"shank_{leg}", f"foot_{leg}"], axis=(1, 0, 0), angle=f"{s} * ABAD", origin=ap)

    # ---- electronics bay ---------------------------------------------------------------------------------------
    d.shape("battery", g.parts["battery"])
    st = box_c((20.0, 36.4 + 3.2, 24.0 + g.WALL + 1.6 + 1.6), (g.BAT_XC, g.BAT_Y, g.BELLY_Z - 1.6))
    d.rename(st, "strap_battery")
    d.cut("strap_battery", box_c((22.0, 36.4, 24.0 + g.WALL + 1.6 + 2.0), (g.BAT_XC, g.BAT_Y, g.BELLY_Z - 2.0)),
          box_c((22.0, 40.0, g.WALL), (g.BAT_XC, g.BAT_Y, g.BELLY_Z)))
    d.rounded_rect("main_pcb", 110.0, 66.0, 4.0, g.PCB_T, center=(0, g.PCB_Y), z0=g.PCB_Z)
    for n in ("pcb_chips", "hdr_bus", "power_switch"):
        d.shape(n, g.parts[n])
    for n in ("pcb_chips", "hdr_bus", "power_switch"):              # their pins and pegs go into the board
        d.cut("main_pcb", *[b for b in d.group(n) if not b.endswith("#probe")], keep_tools=True)
    for n in ("esp32", "xt30"):
        d.shape(n, g.parts[n])
    sl = d.box("switch_slider", (3.5, (g.SW_Y - 1.65) - (-g.BAY_Y - 0.6), 2.0),
               (g.SW_X - 0.58, (g.SW_Y - 1.65 + (-g.BAY_Y - 0.6)) / 2, g.PCB_TOP + 1.0))
    d.cut(sl, d.box(None, (1.3, 1.55, 0.8), (g.SW_X - 0.58, g.SW_Y - 2.37, g.PCB_TOP + 0.8)))
    d.save(out_path)
    notes = list(d.notes)
    d.close()
    return notes


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out = args[0] if args else os.path.join(HERE, "quadruped_sts.sc")
    import time
    t = time.time()
    notes = build(out, log="-v" in sys.argv)
    print(f"wrote {out} in {time.time() - t:.1f} s")
    for n in notes:
        print("note:", {k: v for k, v in n.items() if k != "why"})
