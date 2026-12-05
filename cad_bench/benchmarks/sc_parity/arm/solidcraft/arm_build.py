"""The 4-DOF desk arm (STS3215, 350 mm reach, 300 g payload, ESP32 base) built in SolidCraft: ``arm.sc``.

SolidCraft features with history: the base (its plan a sketch with the plan's sizes as parameters, the shell, the deck
bosses, the pedestal under servo 1, the ESP32 cradle rails, the USB window, the jack panel, the cable bridge, the
driver bores), the deck (the same plan, the turret opening, counterbored screw holes), the turret plate, the two box
beams (lofts with their bores and cable windows), the wrist's stem and tool flange (a loft, insert holes). The
harness's library pieces (the STS3215 forks that hold each servo on its horn and idler horn, the U-channel holders)
are inserted as bodies and joined into those parts; the bought parts (the four servos, the ESP32 DevKit, the buck,
the barrel jack, the deck screws) are inserted with probes, exact wherever they move.

The pose is the four MOTION parameters YAW, SHOULDER, ELBOW, WRIST (deg). Every link is built at the zero pose (the
arm straight up) and posed by Move features applied child first, each about its joint's axis: the wrist about the
wrist axis, then the forearm group about the elbow, the upper-arm group about the shoulder, then everything on the
turret about the yaw axis. The bus cables are routed from the pose in the harness program (arm_sc.py).

    python cad_bench/benchmarks/sc_parity/arm/solidcraft/arm_build.py [OUT.sc] [-v]
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "..", "..", "occ_services"))

from build123d import Pos, Rot, Location                                      # noqa: E402
from pcad import (STS3215, sts3215, sts3215_fork, sts3215_holder, joint_frame, socket_head_screw,  # noqa: E402
                  tap_drill_d, clearance_hole_d, INSERTS)
from boards import board                                                       # noqa: E402
from scdesign import Design                                                    # noqa: E402

# ---- the arm's numbers (each one also in arm_sc.py's reading of the design: scraft.values) --------------------------
L1, L2, L3 = 160.0, 140.0, 50.0        # shoulder -> elbow -> wrist -> tool face: 350 mm
REACH, FORK_T, BRIDGE_T = 30.0, 4.0, 6.0
WALL, FLOOR_T, DECK_T, PLATE_T = 3.0, 3.0, 3.0, 4.0
PLATE_R = 45.0
TOOL_R, TOOL_T, TOOL_CR = 20.0, 6.0, 14.0
FZ0, FZ1 = STS3215["fork_z"]
HB = -STS3215["holder_back_x"]
HOLD_Z0, HOLD_Z1 = STS3215["passive_face"] + 0.2, STS3215["holder_lip_top"]
HOLD_HALF = STS3215["holder_half_y"]
Y2 = -(FZ0 + FZ1) / 2                  # horn plane: every fork centred on the arm's plane y = 0
Z1 = 52.4                              # servo 1's horn face
Z2 = Z1 + FZ1 + PLATE_T + HB           # 100
Z3, Z4 = Z2 + L1, Z2 + L1 + L2
Z_TCP = Z4 + L3
DECK_Z1 = Z1 + FZ1 - 0.4
DECK_Z0 = DECK_Z1 - DECK_T
BEAM_W, BEAM_D0, BEAM_D1 = 2 * HOLD_HALF, FZ1 - FZ0, HOLD_Z1 - HOLD_Z0
BEAM_YC1 = Y2 + (HOLD_Z0 + HOLD_Z1) / 2
BEAM_Z0 = REACH - 4.0
PLUG_Y = Y2 - 45.0
GROMMET = (25.0 * math.cos(math.radians(-45)), 25.0 * math.sin(math.radians(-45)))
ESP_X0, ESP_Y0 = -46.2, -25.75
ESP_Z = FLOOR_T + 8.5 + 1.0
RAIL_W = 2.5
USB_X, USB_Z = ESP_X0 - 14.15, ESP_Z + 1.6 + 3.0
JACK_Y, JACK_Z = -32.0, 40.0
BRIDGE = (-4.0, -50.0)
BOSS_H = 14.0
BASE = [("BASE_X0", -78.0, "base back face x"), ("BASE_X1", 48.0, "base front face x"),
        ("BASE_Y", 56.0, "base half width"), ("BASE_R", 12.0, "base plan corner radius")]

F1 = joint_frame((0, 0, Z1), (0, 0, 1), (-1, 0, 0))          # servo 1: upright, body toward -X
F2 = joint_frame((0, Y2, Z2), (0, 1, 0), (0, 0, -1))         # shoulder, elbow, wrist servos: axis Y, body down
F3 = joint_frame((0, Y2, Z3), (0, 1, 0), (0, 0, -1))
F4 = joint_frame((0, Y2, Z4), (0, 1, 0), (0, 0, -1))


def build(out_path, connect=False, log=False):
    d = Design(connect=connect, log=log)
    for n, v, why in BASE:
        d.param(n, v, comment=why)
    d.param("H_WALL", float(DECK_Z0), comment="base wall height: the deck sits on it")
    for n, v, why in (("YAW", 0.0, "base turn, + = toward +Y"), ("SHOULDER", 35.0, "upper arm from vertical, + = forward"),
                      ("ELBOW", 55.0, "forearm from the upper arm's line, + = forward"),
                      ("WRIST", -30.0, "tool from the forearm's line")):
        d.param(n, f"{v} deg", comment=why)

    fork = sts3215_fork(reach=REACH, arm_t=FORK_T, bridge_t=BRIDGE_T)
    holder = sts3215_holder(screw_plate=True, horn_tab=True, edge_r=2.0)
    holder_up = sts3215_holder(screw_plate=True, lips=False, edge_r=2.0)   # servo 1 drops in from above

    def lib(shape, eb=1.0):                                  # a library piece, joined into a designed part: its own
        return d.shape(d.tmp("lib"), shape, probe=False, edge_break=eb)   # edges broken as it comes in

    def box(size, centre):
        return d.box(None, size, centre)

    def cyl(r, h, base, axis="Z"):
        return d.cylinder(None, r, h, base, axis)

    # ---- base ------------------------------------------------------------------------------------------------------
    plan = [("BASE_X0", "-BASE_Y"), ("BASE_X1", "-BASE_Y"), ("BASE_X1", "BASE_Y"), ("BASE_X0", "BASE_Y")]
    base = d.profile("base", plan, "BASE_R", "H_WALL")
    inner = [("BASE_X0 + 3 mm", "-BASE_Y + 3 mm"), ("BASE_X1 - 3 mm", "-BASE_Y + 3 mm"),
             ("BASE_X1 - 3 mm", "BASE_Y - 3 mm"), ("BASE_X0 + 3 mm", "BASE_Y - 3 mm")]
    d.cut(base, d.profile(None, inner, "BASE_R - 3 mm", "H_WALL", z0=FLOOR_T))
    boss_xy = [("BASE_X0 + 7 mm", "-BASE_Y + 7 mm"), ("BASE_X1 - 7 mm", "-BASE_Y + 7 mm"),
               ("BASE_X1 - 7 mm", "BASE_Y - 7 mm"), ("BASE_X0 + 7 mm", "BASE_Y - 7 mm")]
    d.fuse(base, *[cyl(4.5, BOSS_H, (x, y, f"H_WALL - {BOSS_H} mm")) for x, y in boss_xy])
    d.cut(base, *[cyl(tap_drill_d("M3") / 2, 10.6, (x, y, "H_WALL - 10.5 mm")) for x, y in boss_xy])
    ped_z1 = Z1 + HOLD_Z0                                    # the pedestal under servo 1's holder (its back half)
    ped = box((HB - 20.0, 2 * HOLD_HALF, ped_z1 - FLOOR_T + 0.02), (-(HB + 20.0) / 2, 0, (ped_z1 + FLOOR_T) / 2))
    d.cut(ped, box((30.0, 20.8, 3.1), (-30.1 + 15.0, 0, ped_z1 - 3.0 + 1.55)))
    for sy in (-16.5, 16.5):                                 # a cable corridor at |y| 13 .. 20 under the screw plate
        d.cut(ped, box((HB + 2.0, 7.0, ped_z1 - 3.0 - FLOOR_T + 1.0), (-HB / 2, sy, (ped_z1 - 3.0 + FLOOR_T - 1.0) / 2)))
    d.fuse(base, ped, lib(F1 * holder_up))
    d.cut(base, *[cyl(2.2, ped_z1 + 2.0, (x, y, -1.0)) for x, y in STS3215["cover_screws"] if x < -31])   # driver bores
    d.cut(base, *[cyl(3.0, FLOOR_T + 2.0, (x, y, -1.0)) for x, y in STS3215["horn_holes"]])        # idler screw access
    rail_t = ESP_Z - FLOOR_T
    xa, xb = ESP_X0 - 28.3 - 0.01, ESP_X0 + 0.01

    def rail(x0, x1, yc, lip):
        side = 1 if yc > 0 else -1
        r_ = [box((x1 - x0, RAIL_W, rail_t + 0.01), ((x0 + x1) / 2, yc, FLOOR_T - 0.01 + (rail_t + 0.01) / 2))]
        if lip:                                              # a lip over the PCB's edge
            r_ += [box((x1 - x0, RAIL_W, 2.81), ((x0 + x1) / 2, yc, ESP_Z - 0.01 + 1.405)),
                   box((x1 - x0, 1.02, 1.2), ((x0 + x1) / 2, yc - side * (RAIL_W / 2 + 0.5), ESP_Z + 1.6 + 0.6))]
        return r_
    y_ant, y_usb = ESP_Y0 + 51.5 + RAIL_W / 2 + 0.01, ESP_Y0 - RAIL_W / 2 - 0.01
    d.fuse(base, *rail(xa, xb, y_ant, False), *rail(xa, USB_X - 8.0, y_usb, True), *rail(USB_X + 8.0, xb, y_usb, True))
    d.cut(base, cyl(8.0, WALL + 2.0, (USB_X, "-BASE_Y - 1 mm", USB_Z), "Y"))                    # USB window
    d.cut(base, cyl(7.5, 2.0, ("BASE_X0 + 2 mm", JACK_Y, JACK_Z), "X"),                          # jack: a 2 mm panel
          cyl(4.0, WALL + 2.0, ("BASE_X0 - 1 mm", JACK_Y, JACK_Z), "X"))
    br = box((4.0, 10.0, 7.0), (BRIDGE[0], BRIDGE[1], FLOOR_T - 0.01 + 3.5))                    # cable tie bridge
    d.cut(br, box((6.0, 6.0, 5.0), (BRIDGE[0], BRIDGE[1], FLOOR_T - 0.02 + 2.5)))
    d.fuse(base, br)
    d.edge_break(base, 1.5, keep=lambda e: e["mid"][2] < 0.05 or e["mid"][2] > DECK_Z0 - 0.05)

    # ---- deck ------------------------------------------------------------------------------------------------------
    deck = d.profile("deck", plan, "BASE_R", DECK_T, z0=DECK_Z0)
    d.cut(deck, cyl(PLATE_R - 3.0, DECK_T + 2.0, (0, 0, DECK_Z0 - 1.0)),
          *[cyl(clearance_hole_d("M3") / 2, DECK_T + 2.0, (x, y, DECK_Z0 - 1.0)) for x, y in boss_xy],
          *[cyl(3.1, 2.0, (x, y, DECK_Z1 - 1.8)) for x, y in boss_xy])
    d.edge_break(deck, 1.5, keep=lambda e: abs(e["mid"][2] - DECK_Z0) < 0.05)
    for i, (x, y) in enumerate(boss_xy):
        nm = f"screw_deck_{i + 1}"
        d.shape(nm, Pos(0, 0, DECK_Z1 - 1.8) * socket_head_screw("M3", 10, thread="pilot"))
        d.move(nm, translate=(x, y, 0))

    # ---- turret ----------------------------------------------------------------------------------------------------
    tur = lib(F1 * fork)
    d.rename(tur, "turret")
    d.fuse("turret", cyl(PLATE_R, PLATE_T + 0.01, (0, 0, Z1 + FZ1 - 0.01)), lib(F2 * holder))
    d.cut("turret", *[cyl(3.0, PLATE_T + HB + 2.0, (x, y, Z1 + FZ1 - 0.5)) for x, y in STS3215["horn_holes"]],
          cyl(4.0, PLATE_T + 2.0, (GROMMET[0], GROMMET[1], Z1 + FZ1 - 1.0)))
    d.edge_break("turret", 1.0)

    # ---- links: fork + lofted box beam + the next holder -----------------------------------------------------------
    def rect(w, dep, cy=0.0):
        return [(-w / 2, cy - dep / 2), (w / 2, cy - dep / 2), (w / 2, cy + dep / 2), (-w / 2, cy + dep / 2)]

    def side(name, pts, w, radii=0.0):
        """a side-view outline (y, z) extruded w along X, centred on x = 0: flat faces, which SolidCraft rounds"""
        return d.profile(name, pts, radii, w, plane={"origin": [-w / 2, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0],
                                                    "y_dir": [0.0, 0.0, 1.0]})

    def window(target, zc, y_out):
        """a 14 x 7 cable window (rounded slot, long along X) through the -Y wall, from y_out - 1 for 15 mm inward"""
        h = WALL + 12.0
        d.cut(target, box((7.0, h, 7.0), (0, y_out - 1.0 + h / 2, zc)),
              cyl(3.5, h, (-3.5, y_out - 1.0, zc), "Y"), cyl(3.5, h, (3.5, y_out - 1.0, zc), "Y"))

    def link(name, z_axis, length, f_prox, f_dist):
        """fork + a closed box beam (the side view a trapezoid from the fork's 47.8 deep end to the holder's 36.9,
        31.2 wide, its four long edges R4, 3 mm walls) + the next holder"""
        z0, z1 = z_axis + BEAM_Z0, z_axis + length - HB
        part = lib(f_prox * fork)
        d.rename(part, name)
        y0a, y0b, y1a, y1b = -BEAM_D0 / 2, BEAM_D0 / 2, BEAM_YC1 - BEAM_D1 / 2, BEAM_YC1 + BEAM_D1 / 2
        beam = side(None, [(y0a, z0), (y0b, z0), (y1b, z1 + 0.5), (y1a, z1 + 0.5)], BEAM_W)
        mids = [(sx * BEAM_W / 2, (ya + yb) / 2, (z0 + z1 + 0.5) / 2) for sx in (-1, 1) for ya, yb in ((y0a, y1a), (y0b, y1b))]
        d.fillet(beam, mids, 4.0)
        zb0 = z0 + 14.0
        ya = lambda z: y0a + (y1a - y0a) * (z - z0) / (z1 + 0.5 - z0)
        yb = lambda z: y0b + (y1b - y0b) * (z - z0) / (z1 + 0.5 - z0)
        bore = side(None, [(ya(zb0) + WALL, zb0), (yb(zb0) - WALL, zb0), (yb(z1) - WALL, z1 + 0.01),
                           (ya(z1) + WALL, z1 + 0.01)], BEAM_W - 2 * WALL)
        d.cut(beam, bore)
        window(beam, zb0 + 7.0, ya(zb0 + 7.0))
        window(beam, z1 - 9.0, ya(z1 - 9.0))
        d.edge_break(beam, 1.0, keep=lambda e: abs(e["mid"][2] - (z1 + 0.5)) < 0.05)
        # (the beam on its own first: its top end is buried in the holder's back, the rest are flat-face edges
        #  SolidCraft rounds at once; the joined link's edge_break then has only the seams left)
        d.fuse(name, beam, lib(f_dist * holder))
        d.edge_break(name, 1.0)
    link("upper_arm", Z2, L1, F2, F3)
    link("forearm", Z3, L2, F3, F4)

    # ---- wrist: fork + a lofted stem to the tool flange (4 x M3 heat-set inserts) ----------------------------------
    w = lib(F4 * fork)
    d.rename(w, "wrist")
    zs = Z4 + BEAM_Z0
    stem = side(None, [(-BEAM_D0 / 2, zs), (BEAM_D0 / 2, zs), (TOOL_R - 4.0, Z_TCP - TOOL_T + 0.01),
                       (-TOOL_R + 4.0, Z_TCP - TOOL_T + 0.01)], BEAM_W)
    d.fillet(stem, [(sx * BEAM_W / 2, sy * (BEAM_D0 / 2 + TOOL_R - 4.0) / 2, (zs + Z_TCP - TOOL_T) / 2)
                    for sx in (-1, 1) for sy in (-1, 1)], 4.0)
    flange = d.profile(None, [(-TOOL_R, -TOOL_R), (TOOL_R, -TOOL_R), (TOOL_R, TOOL_R), (-TOOL_R, TOOL_R)], TOOL_CR,
                       TOOL_T, z0=Z_TCP - TOOL_T)
    d.edge_break(stem, 1.0, keep=lambda e: e["mid"][2] > Z_TCP - TOOL_T - 0.05)      # each piece on its own first
    d.edge_break(flange, 1.0, keep=lambda e: e["mid"][2] < Z_TCP - TOOL_T + 0.05)
    d.fuse("wrist", stem, flange)
    hole_d, depth, _ = INSERTS["M3"]
    d.cut("wrist", *[cyl(hole_d / 2, depth + 1.0, (12.0 * math.cos(math.radians(45 + 90 * i)),
                                                    12.0 * math.sin(math.radians(45 + 90 * i)), Z_TCP - depth - 1.0 + 0.01))
                     for i in range(4)])
    d.edge_break("wrist", 1.0)

    # ---- bought parts ----------------------------------------------------------------------------------------------
    servo = sts3215(plug=True)
    for i, F in enumerate((F1, F2, F3, F4), start=1):
        d.shape(f"servo_{i}", F * servo)
    d.shape("esp32", Pos(ESP_X0, ESP_Y0, ESP_Z) * Rot(0, 0, 90) * board("esp32_devkit"))
    d.shape("buck_5v", Pos(-38.0, -56.0 + WALL + 0.5, FLOOR_T + 2.5) * board("pololu_d24v10f5"))   # (out of sight of the USB window)
    d.shape("jack_12v", Pos(-78.0, JACK_Y - 5.15, JACK_Z - 5.15) * Rot(0, -90, 0) * board("dc_jack_022b"))

    # ---- pose: child first, each about its joint's axis at the zero pose -------------------------------------------
    wrist_set = ["wrist"]
    fore_set = ["forearm", "servo_4"] + wrist_set
    upper_set = ["upper_arm", "servo_3"] + fore_set
    turret_set = ["turret", "servo_2"] + upper_set
    d.move(wrist_set, axis=(0, 1, 0), angle="WRIST", origin=(0, 0, Z4))
    d.move(fore_set, axis=(0, 1, 0), angle="ELBOW", origin=(0, 0, Z3))
    d.move(upper_set, axis=(0, 1, 0), angle="SHOULDER", origin=(0, 0, Z2))
    d.move(turret_set, axis=(0, 0, 1), angle="YAW", origin=(0, 0, 0))
    d.save(out_path)
    notes = list(d.notes)
    d.close()
    return notes


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out = args[0] if args else os.path.join(HERE, "arm.sc")
    import time
    t = time.time()
    notes = build(out, log="-v" in sys.argv)
    print(f"wrote {out} in {time.time() - t:.1f} s")
    for n in notes:
        print("note:", {k: v for k, v in n.items() if k != "why"} if isinstance(n, dict) else n)
