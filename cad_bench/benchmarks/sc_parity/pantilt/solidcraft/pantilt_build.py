"""Build the desk pan-tilt camera head natively in SolidCraft: ``pantilt.sc`` (the SolidCraft + Prometheus twin of
``../plain/pantilt.py``; the same brief, the same layout, the same bought parts).

What is SolidCraft features with history: the base (a revolved drum with its skirt and deck rounds, the bearing's
well, the servo pocket, the holder's pilots and the lead channel), the yoke (the plate on the horn, the spigot in the
bearing, the rear pillar with its ribbon window, the horn-screw holes) and the camera fork's plate and bosses on the
U bracket's bight. The harness's own library pieces (pcad's SG90 holder and U bracket) are inserted as bodies and
joined where the program joins them; every bought part (the two SG90s, their horns and tab screws, the 6808 bearing,
the pivot screw, the Camera Module 2 and its screws) is inserted with a probe, exact wherever it moves.

The pose is the program's two MOTION parameters, PAN and TILT (deg): the fork, camera and tilt horn are built at
zero pose and turned about the tilt axis by TILT; then everything the pan stage carries is turned about z by PAN.
The sizes that decide the layout are SolidCraft parameters (ZP, ZT, PLATE_R ...) so the person can edit them in the
app; the cables are not here: the harness program (``pantilt_sc.py``) routes them from the pose, as before.

    python cad_bench/benchmarks/sc_parity/pantilt/solidcraft/pantilt_build.py [OUT.sc] [-v]
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "..", "..", "occ_services"))

from build123d import Pos, Rot, Location, Plane, Box, Cylinder, Align   # noqa: E402
from pcad import (SG90, SG90_HOLDER_Z0, SG90_HORN_Z, SG90_MID_Z, SG90_ARM_T, SG90_IDLER_Z1, SG90_HOLDER_FACE,   # noqa: E402
                  SG90_HOLDER_WALL, BEARINGS, sg90, sg90_horn, sg90_holder, sg90_u_bracket, ball_bearing,
                  socket_head_screw, tap_drill_d)
from boards import board                                               # noqa: E402
from scdesign import Design                                            # noqa: E402

SV = SG90
C = (Align.CENTER, Align.CENTER, Align.MIN)
# the numbers that decide the layout (pantilt.py): each a SolidCraft parameter of the same name
DIMS = [
    ("BASE_R", 56.0, "the drum's foot radius"), ("BASE_SKIRT", 6.0, "height of its vertical skirt"),
    ("DECK_R", 40.0, "the deck ring around the bearing seat, wider than the yoke plate"),
    ("ZP", 38.0, "pan servo frame origin: its shaft top at ZP + 3.2 (the SG90 joint frame)"),
    ("PLATE_R", 36.0, "the yoke plate on the horn"), ("PLATE_T", 3.0, "its thickness"),
    ("SPIGOT_ID", 34.0, "room for the horn inside the spigot"),
    ("PILLAR_T", 6.0, "the rear pillar's thickness"), ("PILLAR_W", 32.2, "its width: the holder's end wall"),
    ("XT", 1.0, "tilt axis x"), ("YT", -13.4, "tilt servo frame origin y (its output axis along -y)"),
    ("ZT", 79.0, "tilt axis height"),
    ("REACH_T", 17.5, "the tilt U bracket's reach, beyond the holder's 15.2 mm swept radius"),
    ("W_T", 16.0, "the tilt U bracket's width"),
    ("CAM_PLATE_T", 3.0, "camera plate on the bight"), ("BOSS_H", 3.0, "bosses hold the PCB off it"),
    ("FEET_R", 50.0, "the feet's radius"), ("FOOT_D", 12.0, "silicone bumper diameter"), ("FOOT_H", 3.0, "its height"),
]
V = {k: v for k, v, _ in DIMS}
BRG = "6808"
BRG_ID, BRG_OD, BRG_W = BEARINGS[BRG][:3]
CAM_INFO = {"pcb": (25.0, 23.86, 1.0), "holes": [(2.0, 2.0), (23.0, 2.0), (2.0, 14.5), (23.0, 14.5)], "lens": (12.5, 14.4)}


def build(out_path, connect=False, log=False):
    d = Design(connect=connect, log=log)
    d.param("PAN", "0 deg", comment="pan angle, + turns left (toward +y): the MOTION input")
    d.param("TILT", "0 deg", comment="tilt angle, + looks up: the MOTION input")
    for name, v, why in DIMS:
        d.param(name, v, comment=why)
    d.param("DECK_Z1", "ZP + 2.7 mm", comment="deck top = the bearing's top face, 0.5 under the yoke plate")
    d.param("PLATE_Z0", "ZP + 3.2 mm", comment="the yoke plate sits on the horn, like a U bracket's horn arm")
    d.param("X_BIGHT1", "REACH_T + 2.5 mm", comment="the tilt U bracket's bight outer face, in the tilt frame")
    d.param("X_PCB", "X_BIGHT1 + CAM_PLATE_T + BOSS_H", comment="the camera PCB's back face, in the tilt frame")
    ZP, ZT, XT, YT = V["ZP"], V["ZT"], V["XT"], V["YT"]
    DECK_Z1 = ZP + 2.7
    DECK_Z0 = DECK_Z1 - BRG_W
    PLATE_Z0, PLATE_T = ZP + SG90_HORN_Z, V["PLATE_T"]
    PILLAR_X1 = XT + SG90_HOLDER_FACE + 0.5
    PILLAR_X0 = PILLAR_X1 - V["PILLAR_T"]
    X_BIGHT1 = V["REACH_T"] + SG90_ARM_T
    X_PCB = X_BIGHT1 + V["CAM_PLATE_T"] + V["BOSS_H"]
    L_PAN = Pos(0, 0, ZP)
    L_TILT = Location(Plane(origin=(XT, YT, ZT), x_dir=(1, 0, 0), z_dir=(0, -1, 0)))
    CAM_LOCAL = Location(Plane(origin=(X_PCB, CAM_INFO["lens"][1], SG90_MID_Z - CAM_INFO["lens"][0]), x_dir=(0, 0, 1), z_dir=(1, 0, 0)))

    def lib(name, shape):                       # a library piece (pcad), to be joined into a designed part
        return d.shape(name or d.tmp("lib"), shape, probe=False)

    def w(loc, x, y, z):                        # a point of a frame, in world
        p = (loc * Pos(x, y, z)).position
        return (p.X, p.Y, p.Z)

    def cam_boss(hx, hy):                       # the camera's hole (board x, y) in world, at zero pose
        return w(L_TILT, 0, CAM_INFO["lens"][1] - hy, SG90_MID_Z + hx - CAM_INFO["lens"][0])

    # ---- base: a solid drum, the pan holder inside, the bearing's well on top, the lead channel out of the back ------
    base = d.revolve("base", [(0.0, 0.0), (V["BASE_R"], 0.0), (V["BASE_R"], V["BASE_SKIRT"]),
                              (V["DECK_R"] + 5.0, DECK_Z1), (0.0, DECK_Z1)])
    d.fillet(base, [(V["DECK_R"] + 5.0, 0.0, DECK_Z1)], 5.0)                           # the deck's rim
    d.fillet(base, [(V["BASE_R"], 0.0, V["BASE_SKIRT"])], 4.0)                          # the skirt's shoulder
    d.fuse(base, lib(None, L_PAN * sg90_holder()))                                        # the pan servo's holder, moulded in
    d.cut(base, d.cylinder(None, BRG_OD / 2, 60.0, (0, 0, f"ZP + {SV['tab_z'][0]} mm")))   # the well: horn, boss, bearing seat
    d.cut(base, lib(None, L_PAN * sg90(clearance=0.3)))                                   # the servo's own pocket
    d.cut(base, *[d.cylinder(None, tap_drill_d("M2") / 2, 6.5, (hx, 0, f"ZP + {SV['tab_z'][0] - 6.0} mm"))
                  for hx in SV["tab_holes_x"]])                                           # the holder's M2 pilots
    ch_z = SV["body_z"][0] + 3.0
    d.cut(base, d.box(None, ("BASE_R + 3 mm - " + repr(SV["body_x"][0]) + " mm", 5.0, 5.0),
                      (f"({SV['body_x'][0]} mm - 1 mm - BASE_R - 2 mm) / 2", 0, f"ZP + {ch_z} mm")))   # lead channel
    d.edge_break(base, 1.2, keep=lambda e: e["mid"][2] > DECK_Z0 - 0.1 and math.hypot(e["mid"][0], e["mid"][1]) < BRG_OD / 2 + 0.6)

    # ---- yoke: plate on the horn, spigot in the bearing, rear pillar, the tilt servo's holder ----------------------
    yoke = d.cylinder("yoke", "PLATE_R", "PLATE_T", (0, 0, "PLATE_Z0"))
    d.fillet(yoke, [(V["PLATE_R"], 0.0, PLATE_Z0 + PLATE_T)], 1.4)                      # the plate's rim
    d.fuse(yoke, d.cylinder(None, BRG_ID / 2, PLATE_Z0 + 0.01 - (ZP - 3.5), (0, 0, "ZP - 3.5 mm")))       # spigot
    d.cut(yoke, d.cylinder(None, "SPIGOT_ID / 2", PLATE_Z0 - (ZP - 4.0), (0, 0, "ZP - 4 mm")))           # room for the horn
    pil_z0, pil_z1 = PLATE_Z0 + PLATE_T - 0.01, ZT + SV["body_half_y"] + 0.3 + SG90_HOLDER_WALL
    pillar = d.box(None, ("PILLAR_T", "PILLAR_W", pil_z1 - pil_z0), ((PILLAR_X0 + PILLAR_X1) / 2, 0, (pil_z0 + pil_z1) / 2))
    d.fillet(pillar, [(PILLAR_X0, s * V["PILLAR_W"] / 2, (pil_z0 + pil_z1) / 2) for s in (1, -1)], 2.5)   # back corners
    d.fuse(yoke, pillar, lib(None, L_TILT * sg90_holder(lead_side=-1)))                   # rear pillar, the holder
    d.cut(yoke, lib(None, L_TILT * Pos(SV["body_x"][0] - 0.3 - 2.3, -3.0, SV["body_z"][0] + 4.0) * Box(4.6, 12.0, 7.0)),   # the lead's slot
          d.box(None, (V["PILLAR_T"] + 2.0, 18.0, 6.0), ((PILLAR_X0 + PILLAR_X1) / 2, 0, PLATE_Z0 + PLATE_T + 4.5)),       # ribbon window
          d.cylinder(None, 2.6, PLATE_T + 2.0, (0, 0, PLATE_Z0 - 1.0)),                   # over the horn screw
          *[d.cylinder(None, 0.8, PLATE_T + 2.0, (0, -hr, PLATE_Z0 - 1.0)) for hr in (8.0, 12.0)])   # M2 self-tappers into the horn
    d.edge_break(yoke, 0.8, keep=lambda e: e["mid"][2] < PLATE_Z0 + 0.05)

    # ---- camera fork: the tilt U bracket with the camera plate and bosses on its bight (built at zero pose) -------
    fork = lib("camera_fork", L_TILT * sg90_u_bracket(V["REACH_T"], V["W_T"]))
    pl_y0, pl_y1 = CAM_INFO["lens"][1] - 17.0, CAM_INFO["lens"][1] + 1.0                # PCB top edge + 1 .. under the lower bosses
    d.fuse(fork, d.box(None, ("CAM_PLATE_T + 0.01 mm", 29.0, pl_y1 - pl_y0),
                       ("XT + X_BIGHT1 + CAM_PLATE_T / 2 - 0.005 mm", 0, ZT + (pl_y0 + pl_y1) / 2)),
           *[d.cylinder(None, 2.25, "BOSS_H + 0.01 mm", (f"XT + X_BIGHT1 + CAM_PLATE_T - 0.01 mm", cam_boss(hx, hy)[1], cam_boss(hx, hy)[2]), "X")
             for hx, hy in CAM_INFO["holes"]])
    d.edge_break(fork, 0.6, keep=lambda e: e["mid"][0] > XT + X_BIGHT1 + V["CAM_PLATE_T"] - 0.05)
    d.cut(fork, *[d.cylinder(None, tap_drill_d("M2") / 2, 5.5, ("XT + X_PCB + 0.01 mm", cam_boss(hx, hy)[1], cam_boss(hx, hy)[2]), [-1.0, 0.0, 0.0])
                  for hx, hy in CAM_INFO["holes"]])                                        # the screws' pilots

    # ---- feet: silicone bumpers under the base --------------------------------------------------------------------
    for k, a in enumerate((45, 135, 225, 315)):
        d.cylinder(f"foot_{k + 1}", "FOOT_D / 2", "FOOT_H", (f"FEET_R * cos({a} deg)", f"FEET_R * sin({a} deg)", "-FOOT_H"))

    # ---- bought parts (exact, with probes) ------------------------------------------------------------------------
    def tab_screws():
        s = None
        for hx in SV["tab_holes_x"]:
            sc = Pos(hx, 0, SV["tab_z"][1]) * socket_head_screw("M2", 5, thread="pilot")
            s = sc if s is None else s + sc
        return s
    TABS = tab_screws()
    PIVOT = Pos(0, 0, SG90_IDLER_Z1 - SG90_ARM_T) * Rot(180, 0, 0) * socket_head_screw("M3", 5, thread="pilot")
    d.shape("servo_pan", L_PAN * sg90(horn=False))
    d.shape("screws_servo_pan", L_PAN * TABS)
    d.shape("bearing_pan", Pos(0, 0, DECK_Z0) * ball_bearing(BRG))
    d.shape("horn_pan", L_PAN * sg90_horn(horn_angle=-90.0))                            # arm along -y: screws clear of the holder
    d.shape("servo_tilt", L_TILT * sg90(horn=False))
    d.shape("screws_servo_tilt", L_TILT * TABS)
    d.shape("pivot_tilt", L_TILT * PIVOT)
    d.shape("horn_tilt", L_TILT * sg90_horn())
    d.shape("camera", L_TILT * CAM_LOCAL * board("picam_v2"))
    for k, (hx, hy) in enumerate(CAM_INFO["holes"]):
        yy, zz = CAM_INFO["lens"][1] - hy, SG90_MID_Z + hx - CAM_INFO["lens"][0]
        d.shape(f"screw_camera_{k + 1}", L_TILT * Pos(X_PCB + CAM_INFO["pcb"][2], yy, zz) * Rot(0, 90, 0) * socket_head_screw("M2", 6, thread="pilot"))

    # ---- pose: the tilt stage about the tilt axis, then the pan stage about z ---------------------------------------
    tilt_group = ["horn_tilt", "camera_fork", "camera"] + [f"screw_camera_{k + 1}" for k in range(4)]
    d.move(tilt_group, axis=(0, -1, 0), angle="TILT", origin=("XT", "YT", "ZT"))
    d.move(["horn_pan", "yoke", "servo_tilt", "screws_servo_tilt", "pivot_tilt"] + tilt_group, axis=(0, 0, 1), angle="PAN", origin=(0, 0, 0))
    d.save(out_path)
    notes = list(d.notes)
    d.close()
    return notes


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out = args[0] if args else os.path.join(HERE, "pantilt.sc")
    import time
    t = time.time()
    notes = build(out, log="-v" in sys.argv)
    print(f"wrote {out} in {time.time() - t:.1f} s")
    for n in notes:
        print("note:", {k: v for k, v in n.items() if k != "why"} if isinstance(n, dict) else n)
