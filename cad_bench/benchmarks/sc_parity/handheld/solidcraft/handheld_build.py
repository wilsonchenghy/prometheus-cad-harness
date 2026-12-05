"""Build the handheld's SolidCraft design, ``handheld.sc``: the two printed shells as SolidCraft features with history
(the rounded plan extruded and filleted, hollowed, split at the parting plane, the lip, bosses, posts, ribs, the
display window, the vents, the switch and USB-C openings, the harness's edge break), every size that matters a
parameter, and every bought part (the Pi 5, the PiTFT, the cells and holders, the buck, the charger, the rocker,
screws and inserts) the harness's own model inserted as a body. ``handheld_sc.py`` is the harness program on it.

    python cad_bench/benchmarks/sc_parity/handheld/solidcraft/handheld_build.py [OUT.sc] [-v]
"""
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "..", "..", "occ_services"))

from build123d import Pos, Rot                                              # noqa: E402
from boards import board                                                    # noqa: E402
from pcad import socket_head_screw, heat_set_insert, clearance_hole_d, INSERTS   # noqa: E402
from scdesign import Design                                                 # noqa: E402

# the brief's numbers (handheld_sc.py's header says why each is what it is): each a SolidCraft parameter
DIMS = [
    ("HL", 86.0, "half length (x)"), ("HW", 56.0, "half width (y)"), ("H", 36.0, "thickness (z)"),
    ("RC", 22.0, "plan corner radius: the grips' ends"), ("RF", 11.0, "the round over both faces' edges"),
    ("WALL", 2.2, "printed wall"), ("ZS", 21.0, "the parting plane"),
    ("LIP_T", 1.2, "lip thickness"), ("LIP_H", 1.6, "lip height each side of the parting plane"), ("LIP_GAP", 0.25, "lip clearance"),
    ("PI_X", -39.6, "the Pi's frame origin x"), ("PI_Y", -31.3, "the Pi's frame origin y"), ("PI_STANDOFF", 6.0, "Pi PCB above the floor"),
    ("HDR_H", 16.5, "the tall 2x20 socket: PiTFT PCB underside above the Pi's PCB top"),
    ("HOLDER_X0", 55.0, "the holders' inner edge |x|"), ("PAD_H", 4.0, "holder end pads"),
    ("SCREW_SEAT", 6.5, "the M3 heads seat here"),
]
P = {n: v for n, v, _ in DIMS}
PI_Z = P["WALL"] + P["PI_STANDOFF"]
PI_TOP = PI_Z + 1.3
DISP_TOP = PI_TOP + P["HDR_H"] + 1.6
HOLDER_TOP = P["WALL"] + P["PAD_H"] + 16.2
BOSSES = [(-62.0, 48.0), (62.0, 48.0), (-62.0, -48.0), (62.0, -48.0), (0.0, 48.0), (0.0, -48.0)]
PI_HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]
PI_PIN_HOLE = 3
DISP_HOLES = [(3.5, 3.5), (3.5, 52.5), (81.4, 3.5), (81.4, 52.5)]
AA = ((10.8, 9.7), (68.4, 52.9))
BUCK_AT = (-25.5, 47.8, 4.2)
CHG_AT = (22.4, -52.6, 15.5)
CHG_USB = (CHG_AT[0] - 9.0, CHG_AT[2] + 1.2 + 1.65)
SW_AT = (-41.8, -9.5)
SW_C = (SW_AT[0] - 6.4, SW_AT[1] + 9.5)
SIDE_N, SIDE_TOP_X, SIDE_BOT_X = 6, 35.0, -27.0


def plan(d, name, inset, z0, h):
    """the rounded plan inset by ``inset`` (expressions), z0 .. z0 + h"""
    i = f"({inset})"
    return d.profile(name, [(f"-HL + {i}", f"-HW + {i}"), (f"HL - {i}", f"-HW + {i}"), (f"HL - {i}", f"HW - {i}"),
                            (f"-HL + {i}", f"HW - {i}")], f"RC - {i}", h, z0=z0)


def form(d, name, inset):
    """the skin inset by ``inset`` mm: the plan extruded, both faces' perimeter edges rounded R(RF - inset)"""
    b = plan(d, name, inset, inset, f"H - 2 * {inset} mm")
    hl, hw, rc, h = P["HL"] - inset, P["HW"] - inset, P["RC"] - inset, P["H"]
    c = rc * (1 - math.sqrt(0.5))
    picks = []
    for z in (inset, h - inset):
        picks += [(0.0, -hw, z), (0.0, hw, z), (-hl, 0.0, z), (hl, 0.0, z)]
        picks += [(sx * (hl - c), sy * (hw - c), z) for sx in (-1, 1) for sy in (-1, 1)]
    d.fillet(b, picks, f"RF - {inset} mm")
    return b


def build(out_path, connect=False, log=False):
    t0 = time.time()
    d = Design(connect=connect, log=log)
    for name, v, why in DIMS:
        d.param(name, v, comment=why)
    W, ZS, H, HL, HW = P["WALL"], P["ZS"], P["H"], P["HL"], P["HW"]

    # ---- the skin, hollowed, split ------------------------------------------------------------------------------
    shell = form(d, "shell_back", 0.0)
    d.cut(shell, form(d, None, W))
    d.copy(shell, "shell_front")
    d.intersect("shell_front", d.box(None, (400.0, 400.0, 100.0), (0.0, 0.0, "ZS + 50 mm")))
    d.intersect(shell, d.box(None, (400.0, 400.0, 100.0), (0.0, 0.0, "ZS - 50 mm")))

    # ---- what each shell gains: one body of every boss, post and rib, clipped 0.4 mm inside the skin --------------
    def clipped(name, tools):
        acc = tools[0]
        if len(tools) > 1:
            d.fuse(acc, *tools[1:])
        d.intersect(acc, form(d, None, 0.4))
        return acc

    f_add = []
    for (x, y) in BOSSES:
        f_add.append(d.cylinder(None, 3.5, H, (x, y, "ZS")))
    for (hx, hy) in DISP_HOLES:
        f_add.append(d.cylinder(None, 2.5, H, (f"PI_X + {hx} mm", f"PI_Y + {hy} mm", DISP_TOP)))
    for sx in (-1, 1):
        x0, x1 = sorted((sx * P["HOLDER_X0"], sx * (P["HOLDER_X0"] + 20.66)))
        for sy in (-1, 1):
            y0, y1 = sorted((sy * 43.2, sy * (43.2 - 10.5)))
            f_add.append(d.box_corner(None, (x1 - x0 - 2.0, 3.0, H - HOLDER_TOP), (x0 + 1.0, (y0 + y1) / 2 - 1.5, HOLDER_TOP)))
    d.fuse("shell_front", clipped(None, f_add))
    # the lip: a band of the front shell LIP_H down into the back shell's cavity, LIP_GAP off its wall
    lip_hi = plan(d, None, "WALL - 0.6 mm", "ZS", "LIP_H")
    d.cut(lip_hi, plan(d, None, "WALL + LIP_GAP + LIP_T", "ZS - 1 mm", "LIP_H + 2 mm"))
    lip_lo = plan(d, None, "WALL + LIP_GAP", "ZS - LIP_H", "LIP_H")
    d.cut(lip_lo, plan(d, None, "WALL + LIP_GAP + LIP_T", "ZS - LIP_H - 1 mm", "LIP_H + 2 mm"))
    d.fuse(lip_hi, lip_lo)
    d.cut(lip_hi, d.box_corner(None, (12.0, 8.0, P["LIP_H"] + 1.01), (CHG_USB[0] - 6.0, -HW, ZS - P["LIP_H"] - 1.0)))
    d.fuse("shell_front", lip_hi)

    b_add = []
    for (x, y) in BOSSES:
        b_add.append(d.cylinder(None, 4.5, ZS, (x, y, 0.0)))
    for k, (hx, hy) in enumerate(PI_HOLES):
        b_add.append(d.cylinder(None, 3.0, "PI_STANDOFF", (f"PI_X + {hx} mm", f"PI_Y + {hy} mm", W)))
        if k == PI_PIN_HOLE:
            b_add.append(d.cylinder(None, 1.2, 1.4, (f"PI_X + {hx} mm", f"PI_Y + {hy} mm", f"WALL + PI_STANDOFF - 0.1 mm")))
    for sx in (-1, 1):
        x0, x1 = sorted((sx * P["HOLDER_X0"], sx * (P["HOLDER_X0"] + 20.66)))
        for sy in (-1, 1):
            y0, y1 = sorted((sy * 43.2, sy * (43.2 - 10.5)))
            b_add.append(d.box_corner(None, (x1 - x0, y1 - y0, P["PAD_H"] + 0.1), (x0, y0, W - 0.1)))
        xi = sx * (P["HOLDER_X0"] - 1.0)
        for y0, y1 in ((-22.0, -12.0), (12.0, 22.0)):
            b_add.append(d.box_corner(None, (2.0, y1 - y0, P["PAD_H"] + 3.1), (min(xi, xi - sx * 2.0), y0, W - 0.1)))
    b_add.append(d.box_corner(None, (20.3, 17.8, BUCK_AT[2] - W + 0.1), (BUCK_AT[0], BUCK_AT[1] - 17.8, W - 0.1)))
    for xr in (CHG_AT[0] - 16.0, CHG_AT[0] - 2.0):
        b_add.append(d.box_corner(None, (2.4, 15.0, CHG_AT[2] - W + 0.1), (xr - 1.2, CHG_AT[1] + 2.0, W - 0.1)))
    d.fuse(shell, clipped(None, b_add))

    # ---- cuts --------------------------------------------------------------------------------------------------
    hd, dep, _ = INSERTS["M3"]
    hd25, dep25, _ = INSERTS["M2.5"]
    f_cut = [d.cylinder(None, hd / 2, dep + 1.0, (x, y, "ZS")) for (x, y) in BOSSES]
    (ax0, ay0), (ax1, ay1) = AA
    f_cut.append(d.profile(None, [(f"PI_X + {ax0 - 1} mm", f"PI_Y + {ay0 - 1} mm"), (f"PI_X + {ax1 + 1} mm", f"PI_Y + {ay0 - 1} mm"),
                                  (f"PI_X + {ax1 + 1} mm", f"PI_Y + {ay1 + 1} mm"), (f"PI_X + {ax0 - 1} mm", f"PI_Y + {ay1 + 1} mm")],
                           2.0, 20.0, z0=DISP_TOP + 2.0))
    for k in range(3):                                              # vents below the display
        yc = -41.0 + (k - 1) * 3.6
        f_cut.append(d.profile(None, [(-20.0, yc - 1.0), (20.0, yc - 1.0), (20.0, yc + 1.0), (-20.0, yc + 1.0)], 0.99, 8.0, z0=H - 7.0))
    d.cut("shell_front", *f_cut)

    b_cut = []
    for (x, y) in BOSSES:
        b_cut.append(d.cylinder(None, clearance_hole_d("M3") / 2, ZS + 2.0, (x, y, -1.0)))
        b_cut.append(d.cylinder(None, 3.0, "SCREW_SEAT + 1 mm", (x, y, -1.0)))
    for k, (hx, hy) in enumerate(PI_HOLES):
        if k != PI_PIN_HOLE:
            b_cut.append(d.cylinder(None, hd25 / 2, dep25 + 1.0, (f"PI_X + {hx} mm", f"PI_Y + {hy} mm",
                                                                 f"WALL + PI_STANDOFF - {dep25 + 0.5} mm")))
    b_cut.append(d.box_corner(None, (4.0, 19.8, 2.7), (BUCK_AT[0] - 1.0, BUCK_AT[1] - 18.8, BUCK_AT[2] - 1.7)))   # pin row
    b_cut.append(d.box_corner(None, (13.3, 19.5, W + 2.0), (SW_C[0] - 6.65, SW_C[1] - 9.75, -1.0)))              # rocker
    b_cut.append(d.box_corner(None, (17.0, 24.0, W), (SW_C[0] - 8.5, SW_C[1] - 12.0, 1.5)))
    xz = lambda y: {"origin": [0.0, float(y), 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}   # normal -y
    ux, uz = CHG_USB
    b_cut.append(d.profile(None, [(ux - 4.8, uz - 1.9), (ux + 4.8, uz - 1.9), (ux + 4.8, uz + 1.9), (ux - 4.8, uz + 1.9)], 1.5, 8.0,
                           plane=xz(-HW + 5.0)))
    for k in range(SIDE_N):                                         # side slots through the straight band of the wall
        for xc, y in ((SIDE_TOP_X, HW + 1.0), (SIDE_BOT_X, -HW + 5.0)):
            x = xc + (k - (SIDE_N - 1) / 2) * 4.0
            b_cut.append(d.profile(None, [(x - 1.0, 13.5), (x + 1.0, 13.5), (x + 1.0, 20.5), (x - 1.0, 20.5)], 0.99, 6.0, plane=xz(y)))
    for cx, cy, n, ln in ((P["PI_X"] + 33.1, P["PI_Y"] + 22.7, 5, 14.0), (P["PI_X"] + 58.5, P["PI_Y"] + 35.1, 4, 10.0)):
        for k in range(n):                                          # vents in the back, under the SoC and the RP1
            yc = cy + (k - (n - 1) / 2) * 3.6
            b_cut.append(d.profile(None, [(cx - ln / 2, yc - 1.0), (cx + ln / 2, yc - 1.0), (cx + ln / 2, yc + 1.0),
                                          (cx - ln / 2, yc + 1.0)], 0.99, W + 2.0, z0=-1.0))
    d.cut(shell, *b_cut)

    # ---- the harness's edge break: the outside edges, the parting faces left crisp ------------------------------
    d.edge_break("shell_front", 1.0, keep=lambda e: e["mid"][2] < ZS + 0.05)
    d.edge_break(shell, 1.0, keep=lambda e: e["mid"][2] > ZS - 0.05)
    t_shell = time.time() - t0

    # ---- bought parts: the harness's own models, placed --------------------------------------------------------
    PI = (P["PI_X"], P["PI_Y"], PI_Z)
    d.shape("pi", Pos(*PI) * board("rpi5", cooling="fan"))
    d.shape("display", Pos(PI[0], PI[1], PI_TOP + P["HDR_H"]) * board("pitft_plus_28_cap"))
    X0 = P["HOLDER_X0"]
    for s, loc in (("l", Pos(-X0, -43.2, W + P["PAD_H"]) * Rot(0, 0, 90)), ("r", Pos(X0, 43.2, W + P["PAD_H"]) * Rot(0, 0, -90))):
        d.shape(f"holder_{s}", loc * board("holder_18650_keystone1042"))
        d.shape(f"cell_{s}", loc * Pos(43.2 - 32.6, 10.33 - 9.2, 9.55 + 9.2) * Rot(0, 90, 0) * board("cell_18650"))
    d.shape("buck", Pos(*BUCK_AT) * Rot(0, 0, -90) * board("reg_pololu_d36v28f5"))
    d.shape("charger", Pos(*CHG_AT) * Rot(0, 0, 90) * board("charger_2s_typec"))
    d.shape("switch_power", Pos(SW_AT[0], SW_AT[1], 0.0) * Rot(0, 0, 90) * board("switch_kcd1_101"))
    for i, (x, y) in enumerate(BOSSES):
        d.shape(f"insert_{i + 1}", Pos(x, y, ZS) * Rot(180, 0, 0) * heat_set_insert("M3"))
        d.shape(f"screw_{i + 1}", Pos(x, y, P["SCREW_SEAT"]) * Rot(180, 0, 0) * socket_head_screw("M3", 20, thread="pilot"))
    for i, (hx, hy) in enumerate(PI_HOLES):
        if i == PI_PIN_HOLE:
            continue
        x, y = PI[0] + hx, PI[1] + hy
        d.shape(f"insert_pi_{i + 1}", Pos(x, y, PI_Z) * heat_set_insert("M2.5"))
        d.shape(f"screw_pi_{i + 1}", Pos(x, y, PI_TOP) * socket_head_screw("M2.5", 6, thread="pilot"))
    d.save(out_path)
    notes = list(d.notes)
    kms = d.kernel_ms
    d.close()
    return notes, t_shell, kms


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out = args[0] if args else os.path.join(HERE, "handheld.sc")
    t = time.time()
    notes, t_shell, kms = build(out, log="-v" in sys.argv)
    print(f"wrote {out} in {time.time() - t:.1f} s (shells {t_shell:.1f} s, SolidCraft's own compute {kms / 1000:.1f} s)")
    for n in notes:
        print("note:", n if not isinstance(n, dict) else {k: v for k, v in n.items() if k != "why"})
