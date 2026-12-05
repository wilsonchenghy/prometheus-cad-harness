"""Build the 5 inch FPV quad (the same brief as ``../plain/fpv_quad.py``) natively in SolidCraft: ``fpv_quad.sc``.

The frame's parts are SolidCraft bodies made by timeline features (sketches, extrudes, primitives, combines, fillets)
and every dimension that matters is a SolidCraft parameter, so the design opens in SolidCraft with its history and an
edit there flows through the frame: widen the motor spacing (R_MOTOR) and the arms, motor pads, motors, props and the
motor screws follow; raise the standoffs (H_SO) and the top plate, the side plates, the battery and its strap follow.
The bought parts (2207 motors, 5 x 3 props and their nuts, the ESC, FC and camera from the catalogue, the 4S pack,
the XT60 pair, every screw, spacer and standoff) are the harness's own models inserted as bodies with probes. The
leads and zip ties are routed in the harness program (``fpv_quad_sc.py``) from these values, as the gallery's dog
routes its bus cables.

    python cad_bench/benchmarks/sc_parity/drone/solidcraft/fpv_quad_build.py [OUT.sc] [-v]
"""

import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "..", "..", "occ_services"))

from build123d import Pos, Rot, Location, Plane, Vector, Axis, GeomType, Cylinder, Align   # noqa: E402
from pcad import (FPV_MOTORS, fpv_motor, propeller, hex_nut, socket_head_screw, button_head_screw, xt_pair,   # noqa: E402
                  clearance_hole_d, tap_drill_d)
from boards import board                                                     # noqa: E402
from scdesign import Design                                                  # noqa: E402

CM = (Align.CENTER, Align.CENTER, Align.MIN)

# the design's parameters: each a SolidCraft parameter of the same name (mm unless said)
DIMS = [
    ("T_BOT", 4.0, "bottom plate (unibody arms) thickness"), ("T_TOP", 2.0, "top plate thickness"),
    ("T_SIDE", 2.0, "camera side plate thickness"), ("H_SO", 30.0, "standoffs: bottom plate top to top plate underside"),
    ("R_MOTOR", 112.5, "motor centre radius (225 mm motor-to-motor diagonal)"),
    ("ROOT_AT", 30.0, "where an arm leaves the body"), ("ROOT_R", 11.0, "arm half width at the root"),
    ("NECK_IN", 30.0, "the arm's narrowest point, this far inboard of the motor"), ("NECK_R", 8.0, "arm half width at the neck"),
    ("PAD_R", 16.0, "motor pad radius (the 2207's 27 mm base)"),
    ("BODY_X0", -62.0, "body rear"), ("BODY_X1", 62.0, "body front"), ("BODY_Y", 26.0, "body half width"),
    ("BODY_CH", 12.0, "the front corners' chamfer"), ("R_OUT", 6.0, "outside corner radius"), ("R_IN", 1.5, "the router's inside corner radius"),
    ("SO_XF", 36.0, "front standoffs x"), ("SO_XR", -40.0, "rear standoffs x"), ("SO_Y", 22.0, "standoffs |y|"),
    ("SO_D", 5.0, "standoff diameter"),
    ("SX", -6.0, "stack centre x"), ("STACK", 30.5, "stack hole pattern"), ("Z_ESC_UP", 5.0, "ESC spacers"), ("Z_FC_UP", 8.0, "FC spacers over the ESC"),
    ("PCB_T", 1.6, "board thickness"),
    ("CAM_X", 52.0, "camera tilt axis x"), ("CAM_Z", 20.0, "camera tilt axis z"), ("CAM_TILT", "30 deg", "camera uptilt"),
    ("SIDE_X0", 42.0, "side plates from"), ("SIDE_X1", 62.0, "side plates to"), ("SIDE_Y", 9.5, "side plates' inner faces (the camera is 19 wide)"),
    ("TAB_W", 6.0, "keying tab width"), ("TAB_X1", 46.0, "bottom tab 1 x"), ("TAB_X2", 58.0, "bottom tab 2 x"), ("TAB_XT", 52.0, "top tab x"),
    ("BX", -10.0, "battery centre x"), ("BAT_L", 75.0, "pack length"), ("BAT_W", 35.0, "pack width"), ("BAT_H", 34.0, "pack height"),
    ("PAD_T", 2.0, "TPU anti-slip pad"), ("STRAP_W", 20.0, "strap width"), ("STRAP_T", 1.5, "strap thickness"),
    ("XT_X", -68.0, "XT60 pair centre x (lying on the bottom plate behind the ESC)"), ("TIE_X", -56.0, "the XT60 tie's slot pair x"),
]
MOTORS = {1: -135.0, 2: -45.0, 3: 135.0, 4: 45.0}      # Betaflight number -> arm angle
SPIN = {1: 1, 2: -1, 3: -1, 4: 1}
PROP_IN, PITCH_IN, HUB_D, HUB_H = 5.0, 3.0, 13.0, 7.0
XT_L, XT_W, XT_H = 40.0, 16.0, 8.0


def polar(r, a, x0=0.0, y0=0.0):
    return x0 + r * math.cos(math.radians(a)), y0 + r * math.sin(math.radians(a))


def build(out_path, connect=False, log=False):
    d = Design(connect=connect, log=log)
    for name, v, why in DIMS:
        d.param(name, v, comment=why)
    d.param("Z_TOP0", "T_BOT + H_SO", comment="top plate underside")
    d.param("Z_ESC", "T_BOT + Z_ESC_UP", comment="ESC underside")
    d.param("Z_FC", "Z_ESC + PCB_T + Z_FC_UP", comment="FC underside")
    d.param("Z_BAT0", "Z_TOP0 + T_TOP + PAD_T", comment="pack underside")
    d.param("STRAP_Y", "BAT_W / 2 + 0.25 mm", comment="the strap's inner face |y|")
    V = {n: v for n, v, _ in DIMS}                    # plain values for what SolidCraft resolves once (picks, bought parts)
    M = FPV_MOTORS["2207"]
    T_BOT, Z_TOP0 = V["T_BOT"], V["T_BOT"] + V["H_SO"]
    Z_ESC = T_BOT + V["Z_ESC_UP"]
    Z_FC = Z_ESC + V["PCB_T"] + V["Z_FC_UP"]
    HOLE3 = clearance_hole_d("M3") / 2

    def motor_xy(k):
        return polar(V["R_MOTOR"], MOTORS[k])

    def mx_expr(k):                                   # the motor centre as expressions of R_MOTOR
        a = MOTORS[k]
        return f"R_MOTOR * {math.cos(math.radians(a)):.12f}", f"R_MOTOR * {math.sin(math.radians(a)):.12f}"

    def tapered(p1, r1, p2, r2, h):
        """pcad's tapered_link: the hull of two circles, as two cylinders and the quadrilateral between the tangent
        points, fused into one tool body"""
        (x1, y1), (x2, y2) = p1, p2
        dx, dy = x2 - x1, y2 - y1
        L = math.hypot(dx, dy)
        ux, uy = dx / L, dy / L
        s = (r1 - r2) / L                            # sin of the tangent's tilt
        c = math.sqrt(max(0.0, 1 - s * s))
        pts = []
        for sg in (1, -1):
            nx, ny = sg * (-uy * c + ux * s), sg * (ux * c + uy * s)    # the tangent's normal, rotated by the taper
            pts.append((x1 + nx * r1, y1 + ny * r1))
            pts.append((x2 + nx * r2, y2 + ny * r2))
        quad = d.profile(None, [pts[0], pts[1], pts[3], pts[2]], 0.0, h)
        d.fuse(quad, d.cylinder(None, r1, h, (x1, y1, 0)), d.cylinder(None, r2, h, (x2, y2, 0)))
        return quad

    # ---- bottom plate: body and four tapered arms in one 4 mm carbon plate -----------------------------------------
    bot = d.profile("bottom_plate", [("BODY_X0", "-BODY_Y"), ("BODY_X1 - BODY_CH", "-BODY_Y"), ("BODY_X1", "-BODY_Y + BODY_CH"),
                                     ("BODY_X1", "BODY_Y - BODY_CH"), ("BODY_X1 - BODY_CH", "BODY_Y"), ("BODY_X0", "BODY_Y")],
                    "R_OUT", "T_BOT")
    arms = []
    for k, a in MOTORS.items():
        neck = polar(V["R_MOTOR"] - V["NECK_IN"], a)
        arms.append(tapered(polar(V["ROOT_AT"], a), V["ROOT_R"], neck, V["NECK_R"], T_BOT))
        arms.append(tapered(neck, V["NECK_R"], motor_xy(k), V["PAD_R"], T_BOT))
    d.fuse(bot, *arms)
    shp = d.body_shape(bot)                           # the arm / body junctions rounded R6, as pcad's safe_fillet
    mids = [tuple(e.position_at(0.5)) for e in shp.edges().filter_by(Axis.Z) if e.geom_type != GeomType.CIRCLE]
    d.safe_fillet(bot, mids, V["R_OUT"])              # (the radius the faces allow, as pcad's safe_fillet)
    cuts = []
    for k in MOTORS:
        ex, ey = mx_expr(k)
        cuts.append(d.cylinder(None, 3.0, "T_BOT + 0.2 mm", (ex, ey, -0.1)))             # the shaft's C-clip
        for j in range(4):
            a = MOTORS[k] + 45.0 + 90.0 * j
            cuts.append(d.cylinder(None, HOLE3, "T_BOT + 0.2 mm",
                                   (f"{ex} + {8.0 * math.sqrt(2) * math.cos(math.radians(a)):.6f} mm",
                                    f"{ey} + {8.0 * math.sqrt(2) * math.sin(math.radians(a)):.6f} mm", -0.1)))
    for x, y in (("SO_XF", "SO_Y"), ("SO_XF", "-SO_Y"), ("SO_XR", "SO_Y"), ("SO_XR", "-SO_Y")):
        cuts.append(d.cylinder(None, HOLE3, "T_BOT + 0.2 mm", (x, y, -0.1)))
    for sx in ("+", "-"):
        for sy in ("+", "-"):
            cuts.append(d.cylinder(None, HOLE3, "T_BOT + 0.2 mm", (f"SX {sx} STACK / 2", f"{sy}STACK / 2", -0.1)))
    for s in ("", "-"):
        for tx in ("TAB_X1", "TAB_X2"):
            cuts.append(d.rounded_rect(None, "TAB_W + 0.4 mm", "T_SIDE + 0.4 mm", 1.19, "T_BOT + 0.2 mm",
                                       center=(tx, f"{s}(SIDE_Y + T_SIDE / 2)"), z0=-0.1))
        cuts.append(d.rounded_rect(None, 3.2, 1.6, 0.79, "T_BOT + 0.2 mm", center=("TIE_X", f"{s}9.6 mm"), z0=-0.1))
    d.cut(bot, *cuts)

    # ---- top plate: the battery deck ---------------------------------------------------------------------------------
    top = d.profile("top_plate", [("BODY_X0 + 12 mm", "-BODY_Y"), ("BODY_X1 - 18 mm", "-BODY_Y"), ("BODY_X1 - 6 mm", "-BODY_Y + BODY_CH"),
                                  ("BODY_X1 - 6 mm", "BODY_Y - BODY_CH"), ("BODY_X1 - 18 mm", "BODY_Y"), ("BODY_X0 + 12 mm", "BODY_Y")],
                    "R_OUT", "T_TOP", z0="Z_TOP0")
    cuts = [d.cylinder(None, HOLE3, "T_TOP + 0.2 mm", (x, y, "Z_TOP0 - 0.1 mm"))
            for x, y in (("SO_XF", "SO_Y"), ("SO_XF", "-SO_Y"), ("SO_XR", "SO_Y"), ("SO_XR", "-SO_Y"))]
    for s in ("", "-"):
        cuts.append(d.rounded_rect(None, "STRAP_W + 2 mm", "STRAP_T + 2 mm", "R_IN", "T_TOP + 0.2 mm",
                                   center=("BX", f"{s}(STRAP_Y + STRAP_T / 2)"), z0="Z_TOP0 - 0.1 mm"))
        cuts.append(d.rounded_rect(None, "TAB_W + 0.4 mm", "T_SIDE + 0.4 mm", 1.19, "T_TOP + 0.2 mm",
                                   center=("TAB_XT", f"{s}(SIDE_Y + T_SIDE / 2)"), z0="Z_TOP0 - 0.1 mm"))
    d.cut(top, *cuts)

    # ---- camera side plates: keyed into both plates, the camera on an M2 screw each side ------------------------------
    for name, y0, sgn in (("camera_plate_left", "SIDE_Y + T_SIDE", 1), ("camera_plate_right", "-SIDE_Y", -1)):
        pl = {"origin": [0.0, V["SIDE_Y"] + V["T_SIDE"] if sgn > 0 else -V["SIDE_Y"], 0.0],
              "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}          # (sketch y = world z; extrudes toward -Y)
        body = d.profile(name, [("SIDE_X0", "T_BOT"), ("SIDE_X1", "T_BOT"), ("SIDE_X1", "Z_TOP0 - 8 mm"),
                                ("BODY_X1 - 6 mm", "Z_TOP0"), ("SIDE_X0", "Z_TOP0")], 0.0, "T_SIDE", plane=pl)
        tabs = [d.box(None, ("TAB_W", "T_SIDE", "T_BOT + 0.02 mm"), (tx, f"{y0} - T_SIDE / 2", "T_BOT / 2"))
                for tx in ("TAB_X1", "TAB_X2")]
        tabs.append(d.box(None, ("TAB_W", "T_SIDE", "T_TOP + 0.02 mm"), ("TAB_XT", f"{y0} - T_SIDE / 2", "Z_TOP0 + T_TOP / 2")))
        d.fuse(body, *tabs)
        d.cut(body, d.cylinder(None, clearance_hole_d("M2") / 2, "T_SIDE + 2 mm", ("CAM_X", f"{y0} + 1 mm", "CAM_Z"), [0, -1, 0]))

    # ---- the battery's pad and strap ---------------------------------------------------------------------------------
    d.rounded_rect("battery_pad", "BAT_L - 15 mm", "BAT_W", 4.0, "PAD_T", center=("BX", 0.0), z0="Z_TOP0 + T_TOP")
    spl = {"origin": [V["BX"] - V["STRAP_W"] / 2, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}  # extrudes +X
    strap = d.profile("strap", [("-(STRAP_Y + STRAP_T)", "Z_TOP0 - STRAP_T"), ("STRAP_Y + STRAP_T", "Z_TOP0 - STRAP_T"),
                                ("STRAP_Y + STRAP_T", "Z_BAT0 + BAT_H + STRAP_T"), ("-(STRAP_Y + STRAP_T)", "Z_BAT0 + BAT_H + STRAP_T")],
                      3.0, "STRAP_W", plane=spl)
    d.cut(strap, d.box(None, ("STRAP_W + 2 mm", "2 * STRAP_Y", "Z_BAT0 + BAT_H - Z_TOP0"),
                       ("BX", 0.0, "(Z_TOP0 + Z_BAT0 + BAT_H) / 2")))

    # ---- bought parts: the harness's own models, placed by expressions where a parameter moves them ------------------
    motor = fpv_motor("2207")
    for k, a in MOTORS.items():
        mx, my = motor_xy(k)
        ex, ey = mx_expr(k)
        d.shape(f"motor_{k}", Rot(0, 0, a) * motor)
        d.move(f"motor_{k}", translate=(ex, ey, "T_BOT"))
        d.shape(f"prop_{k}", Rot(0, 0, 30.0 * k) * propeller(PROP_IN, PITCH_IN, 3, SPIN[k], hub_d=HUB_D, hub_h=HUB_H, bore=M["shaft_d"]))
        d.move(f"prop_{k}", translate=(ex, ey, f"T_BOT + {M['h']} mm"))
        d.shape(f"nut_prop_{k}", hex_nut("M5"))
        d.move(f"nut_prop_{k}", translate=(ex, ey, f"T_BOT + {M['h'] + HUB_H} mm"))
        for j in range(4):
            aa = MOTORS[k] + 45.0 + 90.0 * j
            d.shape(f"screw_motor_{k}_{j + 1}", Rot(180, 0, 0) * button_head_screw("M3", 6, thread="pilot"))
            d.move(f"screw_motor_{k}_{j + 1}", translate=(f"{ex} + {8.0 * math.sqrt(2) * math.cos(math.radians(aa)):.6f} mm",
                                                           f"{ey} + {8.0 * math.sqrt(2) * math.sin(math.radians(aa)):.6f} mm", 0.0))
    so = Cylinder(V["SO_D"] / 2, V["H_SO"], align=CM)
    so -= Cylinder(tap_drill_d("M3") / 2, 7.1, align=CM).moved(Location((0, 0, -0.1))) + \
        Pos(0, 0, V["H_SO"] - 7.0) * Cylinder(tap_drill_d("M3") / 2, 7.1, align=CM)
    for k, (x, y) in enumerate((("SO_XF", "SO_Y"), ("SO_XF", "-SO_Y"), ("SO_XR", "SO_Y"), ("SO_XR", "-SO_Y")), 1):
        d.shape(f"standoff_{k}", so)
        d.move(f"standoff_{k}", translate=(x, y, "T_BOT"))
        d.shape(f"screw_standoff_bottom_{k}", Rot(180, 0, 0) * button_head_screw("M3", 10, thread="pilot"))
        d.move(f"screw_standoff_bottom_{k}", translate=(x, y, 0.0))
        d.shape(f"screw_standoff_top_{k}", button_head_screw("M3", 8, thread="pilot"))
        d.move(f"screw_standoff_top_{k}", translate=(x, y, "Z_TOP0 + T_TOP"))
    # the stack
    d.shape("esc", Pos(-20.0, -20.0, 0) * board("esc_4in1_30x30"))
    d.move("esc", translate=("SX", 0.0, "Z_ESC"))
    d.shape("fc", Rot(0, 0, -90) * Pos(-18.0, -18.0, 0) * board("fc_f405_30x30"))
    d.move("fc", translate=("SX", 0.0, "Z_FC"))
    sp_esc = Cylinder(3.0, V["Z_ESC_UP"], align=CM) - Cylinder(1.6, V["Z_ESC_UP"] + 0.2, align=CM).moved(Location((0, 0, -0.1)))
    sp_fc = Cylinder(3.0, V["Z_FC_UP"], align=CM) - Cylinder(1.6, V["Z_FC_UP"] + 0.2, align=CM).moved(Location((0, 0, -0.1)))
    for k, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1)), 1):
        x, y = f"SX {'+' if sx > 0 else '-'} STACK / 2", f"{'' if sy > 0 else '-'}STACK / 2"
        d.shape(f"screw_stack_{k}", Rot(180, 0, 0) * socket_head_screw("M3", 25, thread="cosmetic"))
        d.move(f"screw_stack_{k}", translate=(x, y, 0.0))
        d.shape(f"spacer_esc_{k}", sp_esc)
        d.move(f"spacer_esc_{k}", translate=(x, y, "T_BOT"))
        d.shape(f"spacer_fc_{k}", sp_fc)
        d.move(f"spacer_fc_{k}", translate=(x, y, "Z_ESC + PCB_T"))
        d.shape(f"nut_stack_{k}", hex_nut("M3"))
        d.move(f"nut_stack_{k}", translate=(x, y, "Z_FC + PCB_T"))
    # the camera on its tilt axis (the tilt is a parameter: the body is inserted level and turned by CAM_TILT)
    cam0 = Location(Plane(origin=(0, 0, 0), x_dir=(0, 0, 1), z_dir=(1, 0, 0))) * Pos(-9.5, -9.5, -7.5) * board("fpv_cam_19")
    d.shape("camera", cam0)                            # axis along +X, the tilt axis through the origin
    d.move("camera", axis=(0, -1, 0), angle="CAM_TILT", origin=(0, 0, 0), translate=("CAM_X", 0.0, "CAM_Z"))
    d.shape("screw_camera_left", Rot(-90, 0, 0) * socket_head_screw("M2", 5, thread="pilot"))
    d.move("screw_camera_left", translate=("CAM_X", "SIDE_Y + T_SIDE", "CAM_Z"))
    d.shape("screw_camera_right", Rot(90, 0, 0) * socket_head_screw("M2", 5, thread="pilot"))
    d.move("screw_camera_right", translate=("CAM_X", "-SIDE_Y - T_SIDE", "CAM_Z"))
    # the pack and the XT60 pair
    d.shape("battery", Pos(-V["BAT_L"] / 2, -V["BAT_W"] / 2, 0) * board("lipo_4s_1500"))
    d.move("battery", translate=("BX", 0.0, "Z_BAT0"))
    d.shape("xt60", xt_pair(XT_L, XT_W, XT_H, wires=3.3))
    d.move("xt60", translate=("XT_X", 0.0, f"T_BOT + {XT_H / 2} mm"))     # lying on the bottom plate
    d.save(out_path)
    notes = list(d.notes)
    d.close()
    return notes


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out = args[0] if args else os.path.join(HERE, "fpv_quad.sc")
    t = time.time()
    notes = build(out, log="-v" in sys.argv)
    print(f"wrote {out} in {time.time() - t:.1f} s")
    for n in notes:
        print("note:", n if isinstance(n, str) else {k: v for k, v in n.items() if k != "why"})
