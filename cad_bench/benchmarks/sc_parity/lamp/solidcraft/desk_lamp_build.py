"""Build the desk lamp (the same brief as ../prometheus/desk_lamp.py) natively in SolidCraft: ``desk_lamp.sc``.

Every designed part is a SolidCraft body made by timeline features (sketches, extrudes, primitives, combines, fillets,
moves) and every dimension that matters is a SolidCraft parameter, so the design opens in SolidCraft with its history:
move the shoulder (ZS), lengthen an arm (L1, L2), raise the crank pins (R_CRANK) or resize the base (BASE_R) and the
fittings, cheeks, bores and the pose follow. The bought parts (the COB, the USB-C receptacle, the encoder, screws,
bolts, nuts, washers, dowel pins) are pcad / catalogue shapes inserted as bodies with probes, so the harness places
the exact part. The springs, their cables and the LED wire are built per pose by the harness program
(``desk_lamp_sc.py``), which also holds every declaration and reads these values back (``scraft.values``).

The pose is three parameters, as the program's MOTION is: SHOULDER, ELBOW (each link's elevation from horizontal)
and HEAD (the head's tilt from plumb). Each link is built at the zero pose (horizontal, along +X from its joint)
and posed by Move features, child first: the head about the head pivot by HEAD - ELBOW, the upper link (with the
head) about the elbow by ELBOW - SHOULDER, the lower link (with all of it) about the shoulder by SHOULDER.

    python cad_bench/benchmarks/sc_parity/lamp/solidcraft/desk_lamp_build.py [OUT.sc] [-v]
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "..", "..", "occ_services"))

from build123d import Pos, Rot, Cylinder, Align, Location, Plane                       # noqa: E402
from pcad import socket_head_screw, hex_nut, tap_drill_d, clearance_hole_d, chamfer      # noqa: E402
from boards import board, info as binfo                                                 # noqa: E402
from build123d import Cylinder as _Cyl, RegularPolygon, extrude                         # noqa: E402


def friction_washer(od, id_=6.4, t=1.0):
    """a fibre friction washer (bought): the same shape as the build123d program's"""
    return _Cyl(od / 2, t, align=(Align.CENTER, Align.CENTER, Align.MIN)) - _Cyl(id_ / 2, t, align=(Align.CENTER, Align.CENTER, Align.MIN))


def panel_nut():
    """the encoder's M7 x 0.75 hex panel nut, 10 across flats x 2 (ASSUMED: the common EC11 nut)"""
    n = extrude(RegularPolygon(10.0 / math.sqrt(3), 6), 2.0)
    return n - _Cyl(3.5, 2.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
from scdesign import Design                                                              # noqa: E402

CC = (Align.CENTER, Align.CENTER, Align.CENTER)

# ---- the numbers (each a SolidCraft parameter of the same name) -----------------------------------------------------
DIMS = [
    ("BASE_R", 85.0, "base shell outer radius"), ("SHELL_T", 2.4, "shell wall"), ("Z_FOOT", 3.0, "foot ring height"),
    ("DISC_T", 8.0, "steel ballast disc thickness"), ("DISC_R", 81.0, "disc radius"),
    ("Z_TOP", 34.0, "shell top face"), ("TOP_R", 6.0, "shell top edge round"),
    ("XS", -45.0, "shoulder post axis x"), ("ZS", 92.0, "shoulder joint axis height"),
    ("R_CRANK", 34.0, "crank pin above each joint axis"),
    ("L1", 310.0, "lower arm: shoulder to elbow"), ("L2", 290.0, "upper arm: elbow to head pivot"),
    ("PCB_TOP", 25.1, "driver board top face"), ("PCB_L", 120.0, "driver board length"), ("PCB_W", 24.0, "driver board width"),
    ("HS_R", 33.0, "heatsink radius"), ("LUG_H", 40.0, "head pivot above the heatsink plate"),
    ("KNOB_D", 24.0, "knob diameter"), ("KNOB_H", 14.0, "knob height"),
]
SHOULDER_NOM = 55.0
# per link: tube, hub, lanes (the same as the build123d program's LOWER / UPPER)
LOWER = {"tube_od": 20.0, "tube_id": 18.0, "hub_r": 13.0, "hub_w": 24.0, "hub_l": 56.0, "bore_x0": 10.0, "tube_x0": 38.0,
         "slot": (6.0, 38.0, -2.5, 2.5), "saddle": (30.0, 9.0), "pin_x": 48.0, "pin_y": -3.5, "lane_y": 0.0, "wire": (-7.55, 0.0)}
UPPER = {"tube_od": 16.0, "tube_id": 14.0, "hub_r": 11.0, "hub_w": 20.0, "hub_l": 50.0, "bore_x0": 10.0, "tube_x0": 32.0,
         "slot": (6.0, 32.0, -0.5, 4.5), "saddle": (24.0, 7.0), "pin_x": 42.0, "pin_y": -1.0, "lane_y": 2.0, "wire": (-5.0, 0.0)}
SADDLE_D, PIN_D, WASHER_T, CRANK_D, ANCHOR_D = 2.0, 2.5, 1.0, 4.0, 3.0
FORK_SOCK_X0, FORK_SOCK_X1, ANCHOR_X = -50.0, -14.0, -42.0
FORK_SOCK_X1_TUBE = -32.0       # the tube's end inside a fitting's socket; the anchor pin retains it
YOKE_SOCK_X1 = -18.0            # the yoke's socket stops short of the lug's sweep
WIRE_HOLE_R = 2.8
POST_EXIT_Z = 60.0
CHEEK_GAP, CHEEK_T = LOWER["hub_w"] / 2 + WASHER_T, 5.0
FORK_Y_IN, FORK_T = UPPER["hub_w"] / 2 + WASHER_T, 5.0
YOKE_Y_IN, YOKE_T = 7.0, 4.0
POST_W = 2 * (CHEEK_GAP + CHEEK_T)
DISC_SCREWS = [(42.0, 42.0), (-42.0, 42.0), (-42.0, -42.0), (42.0, -42.0)]
HS_PLATE, FIN_H, FIN_T, FIN_PITCH = 4.0, 9.0, 2.0, 7.0
LUG_W, LUG_T = 16.0, 12.0
BEZEL_H, BEZEL_T, DIFF_T, BEZEL_SCREWS_R, CLAMP_SCREWS_X = 15.0, 2.4, 2.0, 25.5, 9.0
BEZEL_CB, LIGHT_R, EAR_R = 3.0, 18.0, 5.2
DIFF_R = BEZEL_SCREWS_R - EAR_R - 0.4
HS_WIRE = (-14.0, -10.5)
# plain numbers the sketches need (the same values as the parameters above: a parameter edit in the app that changes
# one of these also needs the matching number here; the parameters drive every position and length they can)
V = {k: v for k, v, _ in DIMS}
BASE_R, SHELL_T, Z_FOOT, DISC_T, DISC_R, Z_TOP, TOP_R = (V[k] for k in ("BASE_R", "SHELL_T", "Z_FOOT", "DISC_T", "DISC_R", "Z_TOP", "TOP_R"))
XS, ZS, R_CRANK, L1, L2, PCB_TOP, PCB_L, PCB_W, HS_R, LUG_H, KNOB_D, KNOB_H = (V[k] for k in ("XS", "ZS", "R_CRANK", "L1", "L2", "PCB_TOP", "PCB_L", "PCB_W", "HS_R", "LUG_H", "KNOB_D", "KNOB_H"))
Z_TI = Z_TOP - SHELL_T
Z_DISC0, Z_DISC1 = Z_FOOT, Z_FOOT + DISC_T
PCB_T = 1.6
PCB_X0 = -(BASE_R - SHELL_T - 0.6)
PCB_SCREWS = [(PCB_X0 + 14.0, 0.0), (PCB_X0 + PCB_L - 8.0, 0.0)]
ENC_X = PCB_X0 + PCB_L - 24.0
USB_ZC = PCB_TOP + (0.37 + 2.93) / 2
O1 = (XS, 0.0, ZS)
O2 = (XS + L1, 0.0, ZS)                           # zero pose: both links horizontal along +X
O3 = (XS + L1 + L2, 0.0, ZS)
_tn = math.radians(SHOULDER_NOM)
P2_LOCAL = (R_CRANK * math.sin(_tn), R_CRANK * math.cos(_tn))
Z1 = -LUG_H - HS_PLATE                            # heatsink underside, in the head's frame (pivot at the origin)


def xz_plane(y1):
    """a sketch plane for a plate in XZ whose extrude runs from y1 toward -Y (sketch x -> X, y -> Z)"""
    return {"origin": [0.0, float(y1), 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}


def build(out_path, connect=False, log=False):
    d = Design(connect=connect, log=log)
    if os.environ.get("PROFILE_RUN"):                 # PROFILE_RUN=1: seconds per SolidCraft command kind, printed
        import time as _t, collections as _c
        d._prof = _c.Counter(); d._profn = _c.Counter()
        _run0 = d.run

        def _run(command, **params):
            t0 = _t.perf_counter()
            try:
                return _run0(command, **params)
            finally:
                dt = _t.perf_counter() - t0
                d._prof[command] += dt; d._profn[command] += 1
                if dt > 2.0:
                    print(f"  slow {command} {params.get('body')} {len(params.get('edges') or [])} edges r={params.get('radius')} {dt:.1f} s", flush=True)
        d.run = _run
    for name, v, why in DIMS:
        d.param(name, v, comment=why)
    d.param("SHOULDER", f"{SHOULDER_NOM} deg", comment="lower arm elevation from horizontal (MOTION, 15..55)")
    d.param("ELBOW", "-15 deg", comment="upper arm elevation from horizontal (MOTION, -40..25)")
    d.param("HEAD", "0 deg", comment="head tilt from plumb, nose up positive (MOTION, -30..30)")
    d.param("Z_TI", "Z_TOP - SHELL_T", comment="shell top's underside")
    d.param("O2X", "XS + L1", comment="elbow axis x at the zero pose")
    d.param("O3X", "XS + L1 + L2", comment="head pivot x at the zero pose")
    d.param("P1Z", "ZS + R_CRANK", comment="shoulder crank pin height")

    def span(a, b):                                   # b - a, as a number or a SolidCraft expression
        if isinstance(a, (int, float)) and isinstance(b, (int, float)):
            return b - a
        return f"({b}) - ({a})"

    def cyl_x(r, x0, x1, y=0.0, z=0.0, name=None):
        return d.cylinder(name, r, span(x0, x1), (x0, y, z), "X")

    def cyl_y(r, y0, y1, x=0.0, z=0.0, name=None):
        return d.cylinder(name, r, span(y0, y1), (x, y0, z), "Y")

    def cyl_z(r, z0, z1, x=0.0, y=0.0, name=None):
        return d.cylinder(name, r, span(z0, z1), (x, y, z0), "Z")

    def plate_xz(name, pts, radii, y0, y1):
        return d.profile(name, pts, radii, y1 - y0, plane=xz_plane(y1))

    def box_c(name, size, center):
        return d.box(name, size, center)

    # ======================================== base: shell + post + cheeks (one print) ===================================
    sh = cyl_z(BASE_R, Z_FOOT, Z_TOP, name="base_shell")
    d.fillet(sh, [(BASE_R, 0.0, Z_TOP)], "TOP_R")
    d.cut(sh, cyl_z(BASE_R - SHELL_T, Z_FOOT - 0.1, Z_TI))
    d.fuse(sh, d.profile(None, [("XS - 24 mm", -POST_W / 2), ("XS + 24 mm", -POST_W / 2), ("XS + 24 mm", POST_W / 2),
                                ("XS - 24 mm", POST_W / 2)], 10.0, "73 mm - Z_TI", z0="Z_TI - 1 mm"))
    for s in (1, -1):                                                     # cheek plates round the shoulder joint
        y1 = POST_W / 2 if s > 0 else -CHEEK_GAP
        d.fuse(sh, plate_xz(None, [(XS - 22, 66.0), (XS + 22, 66.0), (XS + 22, ZS + 38.0), (XS - 22, ZS + 38.0)],
                            [0, 0, 22.0, 22.0], y1 - CHEEK_T, y1))
    d.cut(sh, cyl_y(3.2, -30, 30, "XS", "ZS"))                               # M6 shoulder bolt
    d.cut(sh, cyl_y(CRANK_D / 2, -30, 30, "XS", "P1Z"))                       # crank pin
    d.cut(sh, cyl_z(2.6, Z_TI - 1.0, POST_EXIT_Z + 2.6, "XS - 8 mm", -6.0))    # LED wire channel up the post
    d.cut(sh, cyl_x(2.2, "XS - 8 mm", "XS + 26 mm", -6.0, POST_EXIT_Z))         # ... and out the front
    for (x, y) in DISC_SCREWS:                                               # bosses down to the disc, M3 pilots
        d.fuse(sh, cyl_z(4.0, Z_DISC1, Z_TI + 0.5, x, y))
        d.cut(sh, cyl_z(tap_drill_d("M3") / 2, Z_DISC1 - 0.1, Z_DISC1 + 7.9, x, y))
    for (x, y) in PCB_SCREWS:                                                # bosses under the top for the board
        d.fuse(sh, cyl_z(3.0, "PCB_TOP", Z_TI + 0.5, x, y))
        d.cut(sh, cyl_z(tap_drill_d("M2.5") / 2, "PCB_TOP - 0.1 mm", "PCB_TOP + 4.9 mm", x, y))
    d.cut(sh, cyl_z(3.6, Z_TI - 0.5, Z_TOP + 0.5, ENC_X, 0.0))                 # encoder bushing (M7)
    d.cut(sh, box_c(None, (SHELL_T + 2.0, 10.0, 4.2), ("-BASE_R + SHELL_T / 2", 0.0, USB_ZC)))   # USB-C opening
    d.edge_break(sh, 1.2, keep=lambda e: e["mid"][2] < Z_FOOT + 0.05 or abs(abs(e["mid"][1]) - CHEEK_GAP) < 0.05)

    disc = cyl_z(DISC_R, Z_DISC0, Z_DISC1, name="base_disc")
    for (x, y) in DISC_SCREWS:                                               # counterbored from below
        d.cut(disc, cyl_z(clearance_hole_d("M3") / 2, Z_DISC0 - 0.1, Z_DISC1 + 0.1, x, y))
        d.cut(disc, cyl_z(3.0, Z_DISC0 - 0.1, Z_DISC0 + 3.2, x, y))
    d.cut(disc, cyl_z(20.0, Z_DISC0 - 0.1, Z_DISC1 + 0.1))                     # window under the board's pins
    d.edge_break(disc, 0.5)
    d.tube("foot_ring", 160.0, 136.0, Z_FOOT)
    for k, (x, y) in enumerate(DISC_SCREWS):
        d.shape(f"screw_disc_{k}", Pos(x, y, Z_DISC0 + 3.2) * Rot(180, 0, 0) * socket_head_screw("M3", 10, thread="pilot"))

    # ---- driver board, USB-C, encoder, knob --------------------------------------------------------------------------
    usb_c = Pos(PCB_X0, 0, PCB_TOP) * Rot(0, 0, -90) * Pos(-8.94 / 2, 0, 0) * board("usb_c_gct_usb4105")
    encoder = Pos(ENC_X - 6.0, -6.25, PCB_TOP) * board("encoder_alps_ec11e_sw")   # its axis at (6.0, 6.25)
    pcb = d.profile("driver_pcb", [(PCB_X0, -PCB_W / 2), (PCB_X0 + PCB_L, -PCB_W / 2), (PCB_X0 + PCB_L, PCB_W / 2), (PCB_X0, PCB_W / 2)],
                    2.0, PCB_T, z0=PCB_TOP - PCB_T)
    for (x, y) in PCB_SCREWS:
        d.cut(pcb, cyl_z(clearance_hole_d("M2.5") / 2, PCB_TOP - PCB_T - 0.1, PCB_TOP + 0.1, x, y))
    for part in (usb_c,):                                                    # the receptacle's pegs' plated slots
        for s_ in part.solids():
            bb = s_.bounding_box()
            if bb.min.Z < PCB_TOP - 0.05 and bb.max.Z > PCB_TOP - 0.01 and bb.size.X < 15 and bb.size.Y < 15:
                d.cut(pcb, box_c(None, (bb.size.X + 0.3, bb.size.Y + 0.3, PCB_T + 1.0), (bb.center().X, bb.center().Y, PCB_TOP - PCB_T / 2)))
    d.shape("usb_c", usb_c)
    d.shape("encoder", encoder)
    for k, (x, y) in enumerate(PCB_SCREWS):
        d.shape(f"screw_pcb_{k}", Pos(x, y, PCB_TOP - PCB_T) * Rot(180, 0, 0) * socket_head_screw("M2.5", 6, thread="pilot"))
    d.shape("nut_encoder", Pos(ENC_X, 0.0, Z_TOP) * panel_nut())
    knob = cyl_z(KNOB_D / 2, Z_TOP + 2.5, Z_TOP + 2.5 + KNOB_H, ENC_X, 0.0, name="knob")
    d.fillet(knob, [(ENC_X + KNOB_D / 2, 0.0, Z_TOP + 2.5 + KNOB_H)], 2.0)
    d.cut(knob, cyl_z(4.5, Z_TOP + 2.4, Z_TOP + 2.5 + 4.0, ENC_X, 0.0))       # clears the nut and bushing
    z_db0, z_db1 = Z_TOP + 2.5 + 3.8, PCB_TOP + binfo("encoder_alps_ec11e_sw")["shaft_top"] + 0.6                          # D-bore past the shaft's end
    dbore = cyl_z(3.05, z_db0, z_db1, ENC_X, 0.0)                                     # the bore with its flat at y = 1.5
    d.intersect(dbore, box_c(None, (8.0, 8.0, z_db1 - z_db0), (ENC_X, 1.5 - 4.0, (z_db0 + z_db1) / 2)))
    d.cut(knob, dbore)
    d.edge_break(knob, 0.4, keep=lambda e: e["mid"][2] > Z_TOP + 2.5 + KNOB_H - 3)

    # ======================================== the arm's printed fittings ==============================================
    def arm_hub(name, k, origin):
        """the hub at a link's joint end at the zero pose (the link along +X from origin)"""
        ox, oy, oz = origin
        R, L = k["hub_r"], k["hub_l"]
        h = cyl_x(R, 0, L, name=name)
        d.fuse(h, d.sphere(None, R))
        d.intersect(h, box_c(None, (300.0, k["hub_w"], 300.0), (0.0, 0.0, 0.0)))     # flat faces for the washers
        d.cut(h, cyl_y(3.2, -20, 20))                                                 # M6 bolt
        d.cut(h, cyl_x(k["tube_id"] / 2, k["bore_x0"], L + 1))                        # cavity
        d.cut(h, cyl_x(k["tube_od"] / 2 + 0.1, k["tube_x0"], L + 1))                  # tube socket
        x0, x1, y0, y1 = k["slot"]
        d.cut(h, box_c(None, (x1 - x0, y1 - y0, R + 2), ((x0 + x1) / 2, (y0 + y1) / 2, R / 2 + 1)))   # cable slot
        sx, sz = k["saddle"]
        d.cut(h, cyl_y(SADDLE_D / 2 + 0.05, -8, 8, sx, sz))                           # saddle pin
        d.cut(h, cyl_z(PIN_D / 2 + 0.05, -20, 20, k["pin_x"], k["pin_y"]))            # vertical dowel
        d.cut(h, cyl_z(WIRE_HOLE_R, -R - 5, 0.0, 18.0, k["wire"][0]))                 # LED wire in from below, into the cavity
        d.edge_break(h, 1.0, keep=lambda e: abs(abs(e["mid"][1]) - k["hub_w"] / 2) < 0.05)
        d.move(h, translate=origin)
        return h

    def fork_fitting(name, k, cheeks, cheek_y_in, cheek_t, wire_exit, origin, sock_x1=FORK_SOCK_X1):
        """a link's far-end fitting at the zero pose (origin on the next joint's axis, the tube from -X)"""
        R = k["hub_r"]
        f = cyl_x(R, FORK_SOCK_X0, sock_x1, name=name)
        yo = cheek_y_in + cheek_t
        d.fuse(f, box_c(None, (14.0, 2 * yo, 20.0), (sock_x1 - 9.0, 0.0, 0.0)))
        for s in (1, -1):
            y1 = yo if s > 0 else -cheek_y_in
            d.fuse(f, plate_xz(None, cheeks[0], cheeks[1], y1 - cheek_t, y1))
        d.cut(f, cyl_x(k["tube_id"] / 2, FORK_SOCK_X0 - 1, min(-18.0, sock_x1 - 4.0)))   # cavity
        d.cut(f, cyl_x(k["tube_od"] / 2 + 0.1, FORK_SOCK_X0 - 1, -32.0))              # tube socket
        d.cut(f, cyl_z(ANCHOR_D / 2 + 0.05, -20, 20, ANCHOR_X, k["lane_y"]))          # spring anchor pin
        zs = 1 if wire_exit == "top" else -1
        zc = zs * (R - 6)
        d.cut(f, cyl_z(WIRE_HOLE_R, zc - 7.0, zc + 7.0, -22.0, k["wire"][0]))         # LED wire out of the cavity
        return f

    hub_lower = arm_hub("hub_lower", LOWER, O1)
    hub_upper = arm_hub("hub_upper", UPPER, O2)
    ef = fork_fitting("elbow_fork", LOWER, ([(-30.0, -22.0), (36.0, -22.0), (36.0, 28.0), (-30.0, 28.0)], [12.0] * 4),
                      FORK_Y_IN, FORK_T, "bottom", O2)
    d.cut(ef, cyl_y(3.2, -20, 20))                                                    # M6 elbow bolt
    d.cut(ef, cyl_y(CRANK_D / 2 + 0.05, -20, 20, *P2_LOCAL))                          # crank pin for the upper spring
    d.edge_break(ef, 1.0, keep=lambda e: abs(abs(e["mid"][1]) - FORK_Y_IN) < 0.05)
    d.move(ef, translate=O2)
    yk = fork_fitting("head_yoke", UPPER, ([(-20.0, -14.0), (14.0, -14.0), (14.0, 12.0), (-20.0, 12.0)], [8.0] * 4),
                      YOKE_Y_IN, YOKE_T, "bottom", O3, sock_x1=YOKE_SOCK_X1)
    d.cut(yk, cyl_y(2.2, -20, 20))                                                    # M4 head bolt
    d.edge_break(yk, 1.0, keep=lambda e: abs(abs(e["mid"][1]) - YOKE_Y_IN) < 0.05)
    d.move(yk, translate=O3)

    def tube(name, k, length, origin):
        t = cyl_x(k["tube_od"] / 2, 0, length, name=name)
        d.cut(t, cyl_x(k["tube_id"] / 2, -1, length + 1))
        d.cut(t, cyl_z(PIN_D / 2 + 0.05, -15, 15, k["pin_x"] - k["tube_x0"], k["pin_y"]))        # hub dowel
        d.cut(t, cyl_z(ANCHOR_D / 2 + 0.05, -15, 15, length + ANCHOR_X - FORK_SOCK_X1_TUBE, k["lane_y"]))   # anchor pin
        d.edge_break(t, 0.3)
        d.move(t, translate=(origin[0] + k["tube_x0"], origin[1], origin[2]))
        return t

    TUBE1_L = (L1 + FORK_SOCK_X1_TUBE) - LOWER["tube_x0"]
    TUBE2_L = (L2 + FORK_SOCK_X1_TUBE) - UPPER["tube_x0"]
    tube("tube_lower", LOWER, TUBE1_L, O1)
    tube("tube_upper", UPPER, TUBE2_L, O2)

    # ======================================== the head (its frame: the pivot at the origin, hanging down) =============
    hs = cyl_z(HS_R, -LUG_H - HS_PLATE, -LUG_H + FIN_H, name="heatsink")
    n = int(HS_R * 2 // FIN_PITCH)
    for kk in range(-n // 2 - 1, n // 2 + 2):
        yc = kk * FIN_PITCH + FIN_PITCH / 2
        if abs(yc) < LUG_T / 2 + FIN_T / 2:
            continue
        d.cut(hs, box_c(None, (2 * HS_R + 2, FIN_PITCH - FIN_T, FIN_H + 2), (0.0, yc, -LUG_H + FIN_H / 2 + 1)))
    d.fuse(hs, plate_xz(None, [(-LUG_W / 2, -LUG_H - 1), (LUG_W / 2, -LUG_H - 1), (LUG_W / 2, 0.0), (-LUG_W / 2, 0.0)],
                        [0, 0, LUG_W / 2, LUG_W / 2], -LUG_T / 2, LUG_T / 2))
    d.cut(hs, cyl_y(2.2, -10, 10))                                                     # M4 pivot bolt
    d.cut(hs, cyl_z(2.0, Z1 - 1, Z1 + HS_PLATE + 1, *HS_WIRE))                          # LED wire down to the COB
    for s in (1, -1):
        d.cut(hs, cyl_z(tap_drill_d("M2") / 2, Z1 - 0.1, Z1 + 3.9, s * CLAMP_SCREWS_X, 0.0))
    for kk in range(3):
        a = math.radians(90 + 120 * kk)
        d.cut(hs, cyl_z(tap_drill_d("M3") / 2, Z1 - 0.1, Z1 + 4.4, BEZEL_SCREWS_R * math.cos(a), BEZEL_SCREWS_R * math.sin(a)))
    d.edge_break(hs, 0.5, chamfer=True, keep=lambda e: abs(abs(e["mid"][1]) - LUG_T / 2) < 0.05 and e["mid"][2] > -LUG_H)

    bz = cyl_z(HS_R, Z1 - BEZEL_H, Z1, name="bezel")
    d.fillet(bz, [(HS_R, 0.0, Z1 - BEZEL_H)], 3.0)
    d.cut(bz, cyl_z(HS_R - BEZEL_T, Z1 - BEZEL_H + 2.0, Z1 + 1.0))                     # open to the heatsink
    d.cut(bz, cyl_z(LIGHT_R, Z1 - BEZEL_H - 1, Z1 - BEZEL_H + 3.0))                       # the light's opening
    for kk in range(3):
        a = math.radians(90 + 120 * kk)
        x, y = BEZEL_SCREWS_R * math.cos(a), BEZEL_SCREWS_R * math.sin(a)
        d.fuse(bz, cyl_z(EAR_R, Z1 - BEZEL_H + 2.0, Z1, x, y))
        d.cut(bz, cyl_z(clearance_hole_d("M3") / 2, Z1 - BEZEL_H - 0.1, Z1 + 0.1, x, y))
        d.cut(bz, cyl_z(3.0, Z1 - BEZEL_H - 0.1, Z1 - BEZEL_H + BEZEL_CB, x, y))         # counterbore: driven from below
    d.edge_break(bz, 0.8, keep=lambda e: e["mid"][2] > Z1 - 0.05)

    cl = cyl_z(11.0, Z1 - 1.15 - 1.5, Z1 - 1.15, name="cob_clamp")
    for s in (1, -1):
        d.fuse(cl, cyl_z(3.2, Z1 - 1.15 - 1.5, Z1 - 1.15, s * CLAMP_SCREWS_X, 0.0))
        d.cut(cl, cyl_z(clearance_hole_d("M2") / 2, Z1 - 1.15 - 1.6, Z1 - 1.15 + 0.4, s * CLAMP_SCREWS_X, 0.0))
    d.cut(cl, cyl_z(4.2, Z1 - 1.15 - 1.6, Z1 - 1.15 + 0.4))                              # over the LES
    d.cut(cl, box_c(None, (13.35 + 0.4, 13.35 + 0.4, 1.2), (0.0, 0.0, Z1 - 1.15 - 0.6)))   # the COB's pocket
    notch = box_c(None, (12.0, 3.4, 1.7), (0.0, 0.0, Z1 - 1.15 - 0.75))                    # notch: the wire to the + pad
    d.move(notch, axis=(0, 0, 1), angle=45.0, origin=(0, 0, 0), translate=(-8.0, -8.0, 0.0))
    d.cut(cl, notch)
    d.edge_break(cl, 0.3)
    cyl_z(DIFF_R, Z1 - BEZEL_H + 2.0, Z1 - BEZEL_H + 2.0 + DIFF_T, name="diffuser")         # on the floor, inside the ears
    d.shape("cob", Pos(-13.35 / 2, 13.35 / 2, Z1) * Rot(180, 0, 0) * board("cxb1304", cooling="heatsink"))
    head_set = ["heatsink", "bezel", "diffuser", "cob", "cob_clamp"]
    for kk in range(3):
        a = math.radians(90 + 120 * kk)
        x, y = BEZEL_SCREWS_R * math.cos(a), BEZEL_SCREWS_R * math.sin(a)
        d.shape(f"screw_bezel_{kk}", Pos(x, y, Z1 - BEZEL_H + BEZEL_CB) * Rot(180, 0, 0) * socket_head_screw("M3", 16, thread="pilot"))
        head_set.append(f"screw_bezel_{kk}")
    for kk, s in enumerate((1, -1)):
        d.shape(f"screw_clamp_{kk}", Pos(s * CLAMP_SCREWS_X, 0, Z1 - 1.15 - 1.5) * Rot(180, 0, 0) * socket_head_screw("M2", 5, thread="pilot"))
        head_set.append(f"screw_clamp_{kk}")
    d.move(head_set, translate=O3)                                                      # the head hangs at the pivot

    # ---- the joints' bought parts (at the zero pose) -------------------------------------------------------------------
    def washer(name, origin, r_out, y_in, side):                                        # a bought fibre washer
        y0 = y_in if side > 0 else -y_in - WASHER_T
        d.shape(name, Pos(origin[0], origin[1] + y0, origin[2]) * Rot(-90, 0, 0) * friction_washer(2 * r_out))

    def bolt_nut(stem, origin, size, length, y_head):
        d.shape(f"bolt_{stem}", Pos(origin[0], origin[1] + y_head, origin[2]) * Rot(-90, 0, 0) * socket_head_screw(size, length, thread="cosmetic"))
        d.shape(f"nut_{stem}", Pos(origin[0], origin[1] - y_head, origin[2]) * Rot(90, 0, 0) * hex_nut(size))

    washer("washer_shoulder_l", O1, 8.0, LOWER["hub_w"] / 2, 1)
    washer("washer_shoulder_r", O1, 8.0, LOWER["hub_w"] / 2, -1)
    washer("washer_elbow_l", O2, 8.0, UPPER["hub_w"] / 2, 1)
    washer("washer_elbow_r", O2, 8.0, UPPER["hub_w"] / 2, -1)
    washer("washer_head_l", O3, 6.0, LUG_T / 2, 1)
    washer("washer_head_r", O3, 6.0, LUG_T / 2, -1)
    bolt_nut("shoulder", O1, "M6", 45, CHEEK_GAP + CHEEK_T)
    bolt_nut("elbow", O2, "M6", 40, FORK_Y_IN + FORK_T)
    bolt_nut("head", O3, "M4", 25, YOKE_Y_IN + YOKE_T)

    def dowel(name, dia, length, at, axis="Z"):
        p = chamfer(Cylinder(dia / 2, length, align=CC).edges(), 0.3)
        d.shape(name, Pos(*at) * (Rot(90, 0, 0) if axis == "Y" else Rot(0, 0, 0)) * p)

    dowel("pin_crank_shoulder", CRANK_D, 2 * (CHEEK_GAP + CHEEK_T), (XS, 0.0, ZS + R_CRANK), "Y")
    dowel("pin_crank_elbow", CRANK_D, 2 * (FORK_Y_IN + FORK_T), (O2[0] + P2_LOCAL[0], 0.0, O2[2] + P2_LOCAL[1]), "Y")
    dowel("pin_hub_lower", PIN_D, 2 * LOWER["hub_r"], (O1[0] + LOWER["pin_x"], LOWER["pin_y"], ZS))
    dowel("pin_hub_upper", PIN_D, 2 * UPPER["hub_r"], (O2[0] + UPPER["pin_x"], UPPER["pin_y"], ZS))
    dowel("pin_anchor_lower", ANCHOR_D, 2 * LOWER["hub_r"], (O2[0] + ANCHOR_X, LOWER["lane_y"], ZS))
    dowel("pin_anchor_upper", ANCHOR_D, 2 * UPPER["hub_r"], (O3[0] + ANCHOR_X, UPPER["lane_y"], ZS))
    dowel("pin_saddle_lower", SADDLE_D, 16.0, (O1[0] + LOWER["saddle"][0], 0.0, ZS + LOWER["saddle"][1]), "Y")
    dowel("pin_saddle_upper", SADDLE_D, 16.0, (O2[0] + UPPER["saddle"][0], 0.0, ZS + UPPER["saddle"][1]), "Y")

    # ======================================== the pose: child first ====================================================
    upper_set = ["hub_upper", "tube_upper", "head_yoke", "pin_hub_upper", "pin_anchor_upper",
                 "pin_saddle_upper", "washer_head_l", "washer_head_r", "bolt_head", "nut_head"] + head_set
    lower_set = ["hub_lower", "tube_lower", "elbow_fork", "pin_hub_lower", "pin_anchor_lower",
                 "pin_saddle_lower", "pin_crank_elbow", "washer_elbow_l", "washer_elbow_r", "bolt_elbow", "nut_elbow"] + upper_set
    d.move(head_set, axis=(0, 1, 0), angle="HEAD + ELBOW", origin=("O3X", 0.0, "ZS"))   # (HEAD: absolute, about +Y)
    d.move(upper_set, axis=(0, 1, 0), angle="-(ELBOW - SHOULDER)", origin=("O2X", 0.0, "ZS"))
    d.move(lower_set, axis=(0, 1, 0), angle="-SHOULDER", origin=("XS", 0.0, "ZS"))
    d.save(out_path)
    notes = list(d.notes)
    if os.environ.get("PROFILE_RUN"):
        import scdesign as _sd
        _sd.LAST_PROFILE = {k: (v, d._profn[k]) for k, v in d._prof.items()}
    d.close()
    return notes


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out = args[0] if args else os.path.join(HERE, "desk_lamp.sc")
    import time
    t = time.time()
    notes = build(out, log="-v" in sys.argv)
    print(f"wrote {out} in {time.time() - t:.1f} s")
    if os.environ.get("PROFILE_RUN"):
        import scdesign as _sd
        for k, v in sorted(_sd.LAST_PROFILE.items(), key=lambda kv: -kv[1][0])[:14]:
            print(f"  {k:28s} {v[0]:7.1f} s  {v[1]:5d} calls")
    for n in notes:
        print("note:", {k: v for k, v in n.items() if k != "why"} if isinstance(n, dict) else n)
