"""Build the QDD quadruped as a SolidCraft design: ``quadruped_qdd.sc`` (headless).

Designed parts are SolidCraft features (profiles, cylinders, booleans, edge breaks); bought parts (CubeMars AK60-6
actuators, HTD5M pulleys and belt, bearings, screws, the Raspberry Pi 5, the 4S LiPo, the BEC) are the harness's own
models inserted as bodies. The pose is three SolidCraft parameters shared by the four legs: ABAD, HIP, KNEE (deg);
RATIO is the knee belt reduction (the knee motor turns RATIO x the knee).

World: x forward, y left, z up, origin at the body centre on the abad axes' height. Leg-local coordinates are the
front-left leg's; the others are its mirror images (x -> sx * x, y -> sy * y). Zero pose: every leg hangs straight
down; the program poses it (standing: HIP 52, KNEE -104).

    .venv/bin/python quadruped_build.py [OUT.sc]
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "occ_services"))

from build123d import Pos, Rot, Location, Plane, Cylinder, Box, Compound, Axis   # noqa: E402
from pcad import (ak60_6, ak60_holes, AK60_6, timing_pulley, ball_bearing, socket_head_screw, hex_nut,  # noqa: E402
                  tapered_link, BELTS, safe_fillet)
from boards import board                                                     # noqa: E402
from pathlib import Path                                                     # noqa: E402
import scraft                                                                # noqa: E402
import scdesign                                                              # noqa: E402
from scdesign import Design                                                  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))

# ---- the numbers (leg-local, front-left leg; mm) ------------------------------------------------------------------
YA = 50.0          # abad axis |y| (axis along x at z = 0)
XA = 118.0         # abad motor output boss face |x|
XH = 170.0         # hip / knee-motor axis |x| (axis along y at z = 0)
Y_HIP = 64.5       # hip motor boss face |y| (its rear can face bolts to the bracket at Y_HIP - 27.5)
T_PLATE = 3.0      # thigh side plates, 6061
Y_IN0, Y_IN1 = Y_HIP, Y_HIP + T_PLATE                    # inner plate 64.5..67.5
Y_TAB0, Y_TAB1 = 68.5, 74.5                              # shank (6 mm 6061) at the knee, in the cavity
Y_K = 96.5         # knee motor boss face |y| (its output faces -y, into the thigh)
Y_OUT0, Y_OUT1 = Y_K - 1.5, Y_K + 1.5                    # outer plate 95..98, on the knee motor's front face
THIGH = 160.0      # hip axis to knee axis
SHANK = 160.0      # knee axis to foot centre
FOOT_R = 13.0
R_HIP_PLATE, R_KNEE_PLATE = 42.0, 34.0                   # thigh plate outline: hull of these circles
BULK0, BULK1 = 116.5, 121.5                              # body bulkhead (abad motor front face on its inside)
BODY_W, BODY_R, BODY_Z0, BODY_Z1, WALL = 188.0, 10.0, -44.0, 40.0, 3.0
LID_T = 3.0
# electronics in the body (floor top at z = -41)
PI_X0, PI_Y0, PI_Z = -3.0, -28.0, -33.0                  # Raspberry Pi 5: PCB corner, PCB bottom 8 mm over the floor
PI_HOLES = [(PI_X0 + x, PI_Y0 + y) for x, y in [(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)]]
PI_SCREWS = PI_HOLES[:3]                                 # (the fourth sits under the Active Cooler's lead: boss only)
BAT = (75.0, 35.0, 34.0)                                 # 4S 1500 mAh pack
BAT_X0 = -79.0                                           # clear of the rear motors: lifts straight out
STRAP_X, STRAP_W = -70.0, 20.0
BEC_X0, BEC_Y0 = -55.0, -86.0                            # 5 V 5 A BEC, taped to the floor by the side wall
VENT_L, VENT_W, VENT_P, VENT_N, VENT_X, VENT_Y0 = 52.0, 3.5, 5.5, 6, 33.0, -10.0   # lid grille over the Pi's fan

# belt: HTD 5M, 15 mm; 20 T on the knee motor, 32 T on the knee: RATIO 1.6
P5 = BELTS["HTD5M"]
Z_DRIVE, Z_KNEE, BELT_W = 20, 32, 15.0
RATIO = Z_KNEE / Z_DRIVE
OD_DRIVE = Z_DRIVE * 5.0 / math.pi - 2 * P5[3]
OD_KNEE = Z_KNEE * 5.0 / math.pi - 2 * P5[3]
HIP0, KNEE0 = -48.0, 96.0                                # the rest pose: a Go1-like crouch, feet under the hips
BELT_T = 2.0                                             # belt backing outside the tooth tips


def abad_frame(sx, sy):
    """the abad AK60's joint frame: output +-x through the bulkhead; turned 30 deg about its axis so no output screw
    sits on the hip bracket's inner plate side (their counterbores clear the plate: 3-axis machinable)"""
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    return frame((sx * XA, sy * YA, 0), (sx, 0, 0), (0, -sy * c, s))


def hip_frame(sx, sy):
    return frame((sx * XH, sy * Y_HIP, 0), (0, sy, 0), (0, 0, 1))           # output outward, gland up


def knee_frame(sx, sy):
    return frame((sx * XH, sy * Y_K, 0), (0, -sy, 0), (0, 0, 1))            # output into the thigh, gland up


def frame(o, z, x):
    return Location(Plane(origin=tuple(float(c) for c in o), x_dir=tuple(float(c) for c in x),
                          z_dir=tuple(float(c) for c in z)))


def wp(L, p):
    v = (L * Pos(*p)).position
    return (v.X, v.Y, v.Z)


def wd(L, d):
    a, b = wp(L, (0, 0, 0)), wp(L, d)
    return tuple(b[i] - a[i] for i in range(3))


def screws(size, length, placements):
    """a group of identical socket head screws as one part: placements = [(head bearing face point, head direction)]"""
    sh = socket_head_screw(size, length, thread="pilot")
    return Compound(children=[frame(p, n, _perp(n)) * sh for p, n in placements])


def nuts(size, placements):
    nt = hex_nut(size)
    return Compound(children=[frame(p, n, _perp(n)) * nt for p, n in placements])


def _perp(n):
    return (1, 0, 0) if abs(n[0]) < 0.9 else (0, 0, 1)


# The robot is an assembly of linked part files (out_path's sidecar, linked/): the body (with each leg's fixed abad
# housing) and, per leg, its abad, thigh, shank and drive-pulley groups, posed by joints that follow ABAD / HIP /
# KNEE. leg() and body() draw into a Router that sends each body's commands to its group's design, and the pose moves
# at the end of leg() become the joints. An edit re-runs only the designs it touches; each leg builds in its own
# process (all the cores).
GROUPS = {
    "knee": ["shank", "shin", "foot", "pulley_knee", "bearing_knee_shank", "bearing_knee_pulley", "screw_pulley_knee"],
    "drive": ["pulley_drive", "screw_pulley_drive", "motor_knee_output"],
    "thigh": ["thigh_link", "thigh_cover", "cap_knee", "knee_pin", "screw_knee_pin", "screw_rail", "nut_rail",
              "belt_knee", "motor_knee", "screw_knee_mount", "screw_hip_hub", "motor_hip_output"],
    "abad": ["motor_hip", "cap_hip", "screw_hip_mount", "hip_bracket", "screw_abad_hub", "motor_abad_output"],
}
TAGS = ((1, 1, "front_left"), (1, -1, "front_right"), (-1, 1, "rear_left"), (-1, -1, "rear_right"))
POSE = ("ABAD", "HIP", "KNEE")


class Router:
    """one Design's interface over several: each call goes to the design of the body it names (first argument), a
    call naming no body (a cutting tool) to the design last used"""
    def __init__(self, designs: dict, where):
        self.designs, self.where, self.cur = designs, where, None

    def _pick(self, a, k):
        x = a[0] if a else k.get("name")
        if isinstance(x, (list, tuple)) and x:
            x = x[0]
        if isinstance(x, str):
            g = self.where(x.split("#")[0])
            if g is not None:
                self.cur = g
        return self.designs[self.cur]

    def move(self, *a, **k):
        if k.get("axis") is not None and any(p in str(k.get("angle", "")) for p in POSE):
            return None                                 # (the pose: the assembly's joints)
        return self._pick(a, k).move(*a, **k)

    def __getattr__(self, attr):
        def call(*a, **k):
            return getattr(self._pick(a, k), attr)(*a, **k)
        return call


def _names(tag=None):
    if tag is None:
        return ["body"] + [n for *_, t in TAGS for n in _names(t)]
    return [f"{g}_{tag}" for g in ("base",) + tuple(GROUPS)]


def _actuators():
    ak = ak60_6()
    boss = Pos(0, 0, -3.0) * Cylinder(AK60_6["boss_r"], 6.0)          # the output boss, z -6..0
    ak_out = boss
    for hx, hy in ak60_holes("output"):
        ak_out = ak_out - Pos(hx, hy, -AK60_6["out_depth"] / 2) * Cylinder(1.25, AK60_6["out_depth"] + 0.02)
    ak = ak - boss
    for hx, hy in ak60_holes("housing"):                             # the rear-face M3 holes (the drawn model has
        ak = ak - Pos(hx, hy, AK60_6["can_rear"]) * Cylinder(1.25, 6.0)   # only the front ones)
    return ak, ak_out


def build_group(job):
    """one leg's five designs (or the body's) built and saved (the assembly adopts what they saved)"""
    t, side, log = job
    subs = {nm: Design(target=Path(side) / f"{nm}.sc", log=log) for nm in (["body"] if t is None else _names(t[2]))}
    if t is None:
        r = Router(subs, lambda body: None if body.startswith("_") else "body")
        r.cur = "body"
        body(r)
    else:
        sx, sy, tag = t
        owner = {f"{base}_{tag}": f"{g}_{tag}" for g, bases in GROUPS.items() for base in bases}
        r = Router(subs, lambda body: None if body.startswith("_") else owner.get(body, f"base_{tag}"))
        r.cur = f"base_{tag}"
        leg(r, sx, sy, tag, *_actuators())
    for nm, sub in subs.items():
        sub.save(Path(side) / f"{nm}.sc")
        sub.close()


def build(out_path, connect=False, log=False):
    out_path = Path(out_path).resolve()
    side = scraft.sidecar(out_path) / "linked"
    side.mkdir(parents=True, exist_ok=True)
    scdesign.in_processes(build_group, [(t, str(side), log) for t in TAGS] + [(None, str(side), log)])
    d = Design(target=out_path, connect=connect, log=log)
    d.param("ABAD", "0 deg", comment="hip ab/ad, + = foot outward (every leg)")
    d.param("HIP", "0 deg", comment="hip pitch, + = knee back (front legs), mirrored on the rear legs")
    d.param("KNEE", "0 deg", comment="knee, relative to the thigh; standing -104 deg")
    d.param("RATIO", f"{RATIO}", unit="", comment="knee belt reduction: HTD5M 32 T / 20 T")
    for nm, v, why in (("THIGH", THIGH, "hip axis to knee axis (informational: the parts are drawn to it)"),
                       ("SHANK", SHANK, "knee axis to foot centre (informational)")):
        d.param(nm, v, comment=why)
    for nm in _names():
        d.adopt(side / f"{nm}.sc")
        d.place(side / f"{nm}.sc", nm, keep_names=True)
    for g in ["body"] + [f"base_{t}" for *_, t in TAGS]:
        d.run("occurrence.ground", occurrence=f"{g}:1", grounded=True)

    def joint(a, b, pt, axis, xdir, value, name):
        o = {"point": [float(c) for c in pt], "z": [float(c) for c in axis], "x": [float(c) for c in xdir]}
        d.run("joint.create", type="revolute", a=dict(o, occurrence=f"{a}:1"), b=dict(o, occurrence=f"{b}:1"),
              values=[value], flip=True, angle=0, name=name)   # (angle 0: no half turn; the parts as drawn at 0)
    for sx, sy, t in TAGS:
        S = lambda x, y, z: (sx * x, sy * y, z)
        neg = "" if sx > 0 else "-1 * "
        joint(f"base_{t}", f"abad_{t}", (0, sy * YA, 0), (1, 0, 0), (0, 1, 0), "ABAD" if sy > 0 else "-1 * ABAD", f"abad_{t}")
        joint(f"abad_{t}", f"thigh_{t}", S(XH, 0, 0), (0, 1, 0), (1, 0, 0), f"{neg}HIP", f"hip_{t}")
        joint(f"thigh_{t}", f"knee_{t}", S(XH, 0, -THIGH), (0, 1, 0), (1, 0, 0), f"{neg}KNEE", f"knee_{t}")
        joint(f"thigh_{t}", f"drive_{t}", S(XH, 0, 0), (0, 1, 0), (1, 0, 0), f"{neg}KNEE * RATIO", f"drive_{t}")
    for nm, v in (("HIP", HIP0), ("KNEE", KNEE0)):     # (the joints were made at zero, the parts as drawn: a joint
        d.run("parameters.change", name=nm, expression=f"{v} deg")   # snaps its part to the pose at once)
    d.save(out_path)
    notes = list(d.notes)
    d.close()
    return notes


def leg(d, sx, sy, tag, ak, ak_out):
    S = lambda x, y, z: (sx * x, sy * y, z)                          # leg-local -> world
    n = lambda base: f"{base}_{tag}"
    b = -sx * sy

    def xz(name, pts, radii, y0, y1):
        """a profile in the leg's XZ plane (leg-local x, z), extruded along leg-local +y from y0 to y1"""
        pl = {"origin": [0.0, sy * y0, 0.0], "x_dir": [float(sx), 0.0, 0.0], "y_dir": [0.0, 0.0, float(b)]}
        return d.profile(name, [(x, z * b) for x, z in pts], radii, y1 - y0, plane=pl)

    def yz(name, pts, radii, x0, x1):
        c = sx * sy
        pl = {"origin": [sx * x0, 0.0, 0.0], "x_dir": [0.0, float(sy), 0.0], "y_dir": [0.0, 0.0, float(c)]}
        return d.profile(name, [(y, z * c) for y, z in pts], radii, x1 - x0, plane=pl)

    def cy(r, y0, y1, x, z, name=None):                            # cylinder along leg-local y
        return d.cylinder(name, r, y1 - y0, (sx * x, sy * y0 if sy > 0 else sy * y1, z), "Y")

    def cx(r, x0, x1, y, z, name=None):
        return d.cylinder(name, r, x1 - x0, (sx * x0 if sx > 0 else sx * x1, sy * y, z), "X")

    def hole(p, direction, r, h):                                  # a cutting cylinder from world p along direction
        return d.cylinder(None, r, h, p, list(direction))

    def hull_xz(name, c1, r1, c2, r2, y0, y1):
        (x1, z1), (x2, z2) = c1, c2
        L = math.hypot(x2 - x1, z2 - z1)
        a = math.acos((r1 - r2) / L)
        base = math.atan2(z2 - z1, x2 - x1)
        pts = []
        for s in (1, -1):
            t = base + s * a
            pts.append((x1 + r1 * math.cos(t), z1 + r1 * math.sin(t)))
            pts.append((x2 + r2 * math.cos(t), z2 + r2 * math.sin(t)))
        body = xz(name, [pts[0], pts[1], pts[3], pts[2]], 0.0, y0, y1)
        d.fuse(body, cy(r1, y0, y1, x1, z1), cy(r2, y0, y1, x2, z2))
        return body

    # ---- frames of the bought parts (zero pose) --------------------------------------------------------------------
    F_abad, F_hip, F_knee = abad_frame(sx, sy), hip_frame(sx, sy), knee_frame(sx, sy)
    F_pd = frame(S(XH, Y_K, 0), (0, -sy, 0), (0, 0, 1))             # drive pulley: hub on the knee boss
    F_pk = frame(S(XH, Y_TAB1, -THIGH), (0, sy, 0), (0, 0, 1))      # knee pulley: face on the shank
    HOUSE3 = [i for i, (x, y) in enumerate(ak60_holes("housing"))
              if round(math.degrees(math.atan2(y, x))) % 360 in (90, 210, 330)]
    house = [ak60_holes("housing")[i] for i in HOUSE3]
    outp = ak60_holes("output")
    ff, cr = AK60_6["front_face"], AK60_6["can_rear"]

    # ---- actuators ---------------------------------------------------------------------------------------------------
    # each AK60-6 as its housing and its turning output boss (the boss turns with the joint, the housing does not)
    for j, F in (("abad", F_abad), ("hip", F_hip), ("knee", F_knee)):
        d.shape(n(f"motor_{j}"), F * ak)
        d.shape(n(f"motor_{j}_output"), F * ak_out)

    # ---- hip bracket (6061, CNC): hub on the abad output, a YZ plate, an XZ plate carrying the hip motor ---------------
    br = n("hip_bracket")
    yp0, yp1 = Y_HIP + cr - 6.0, Y_HIP + cr                         # 31..37: the hip motor's rear can face on it
    xz(br, [(XA + 5.0, -26.0), (XA + 11.0, -26.0), (XH, -R_HIP_PLATE), (XH, R_HIP_PLATE), (XA + 11.0, 26.0),
            (XA + 5.0, 26.0)], 0.0, yp0, yp1)                         # flush with the hub plate's top and bottom
    d.fuse(br, cy(R_HIP_PLATE, yp0, yp1, XH, 0.0))
    yt = Y_HIP - 0.5                    # the plate's top 1 mm past the hub's rim (a round ending on the rim took
    #                                     SolidCraft 6 s on every rebuild, and left its edges sharp), 0.5 mm off the thigh
    d.fuse(br, yz(None, [(yp0, -26.0), (yt, -26.0), (yt, 26.0), (yp0, 26.0)], [0, 10, 10, 0],
                  XA + 5.0, XA + 11.0),
           cx(13.0, XA, XA + 5.0 + 0.5, YA, 0.0))
    d.cut(br, cy(AK60_6["driver_r"] + 1.0, yp0 - 1, yp1 + 1, XH, 0.0),          # the driver section passes through
          d.box(None, (9.0, 9.0, 22.0), (sx * XH, sy * (yp0 + yp1) / 2, 35.0)))   # the gland's slot, open at the top
    for hx, hy in house:                                             # 3 x M3 into the can's rear face, counterbored
        p = wp(F_hip, (hx, hy, cr))
        dn = wd(F_hip, (0, 0, -1))
        d.cut(br, hole(p, dn, 1.7, 7.0))
        d.cut(br, hole(wp(F_hip, (hx, hy, cr - 3.0)), dn, 3.1, 4.0))
    for hx, hy in outp:                                              # 6 x M3 into the abad output boss, counterbored
        d.cut(br, hole(wp(F_abad, (hx, hy, 0.0)), (sx, 0, 0), 1.7, 12.0))
        d.cut(br, hole(wp(F_abad, (hx, hy, 11.0 - 3.2)), (sx, 0, 0), 3.1, 4.0))
    # the plate's face on the abad motor (5 mm off it, hidden) keeps its edges: a round there runs 1 mm from where the
    # hub meets that face, and SolidCraft took 6-17 s to compute it on every rebuild
    d.edge_break(br, 1.0, keep=lambda e: abs(abs(e["mid"][0]) - (XA + 5.0)) < 0.05)
    d.shape(n("screw_abad_hub"), screws("M3", 12, [(wp(F_abad, (hx, hy, 11.0 - 3.2)), (sx, 0, 0)) for hx, hy in outp]))
    d.shape(n("screw_abad_mount"), screws("M3", 5, [(wp(F_abad, (hx, hy, ff + 2.0)), (sx, 0, 0)) for hx, hy in house]))
    d.shape(n("screw_hip_mount"), screws("M3", 6, [(wp(F_hip, (hx, hy, cr - 3.0)), wd(F_hip, (0, 0, -1)))
                                                   for hx, hy in house]))

    # ---- thigh: one CNC 6061 tray (inner wall + perimeter walls, the belt inside) closed by a 3 mm cover -------------
    rail_bolts = [(-31.0, -62.0), (-31.0, -88.0), (31.0, -64.0), (31.0, -118.0)]
    boss_r = [6.0, 5.5, 6.0, 5.0]                                    # each merges into its wall, clear of the belt
    WALL_T = 2.0
    tl = n("thigh_link")
    hull_xz(tl, (XH, 0.0), R_HIP_PLATE, (XH, -THIGH), R_KNEE_PLATE, Y_IN0, Y_OUT0)
    cav = hull_xz(None, (XH, 0.0), R_HIP_PLATE - WALL_T, (XH, -THIGH), R_KNEE_PLATE - WALL_T, Y_IN1, Y_OUT0 + 1.0)
    d.cut(tl, cav)
    d.fuse(tl, *[cy(r, Y_IN1 - 0.5, Y_OUT0, XH + bx, bz) for (bx, bz), r in zip(rail_bolts, boss_r)])     # bolt bosses on the walls
    # the shank's plane is open where the knee folds (back wall stops at -100, front at -130, as the shank sweeps)
    d.cut(tl, xz(None, [(XH - 50.0, -100.0), (XH - 20.0, -100.0), (XH + 20.0, -130.0), (XH + 50.0, -130.0),
                        (XH + 50.0, -215.0), (XH - 50.0, -215.0)], 0.0, Y_IN1, Y_OUT0 + 1.0))
    d.safe_fillet(tl, [S(XH - 36.0, Y_IN1, -100.0), S(XH + 34.5, Y_IN1, -130.0)], 1.0)   # the walls' ends: a cutter radius
    d.cut(tl, xz(None, [(XH - 14.0, -52.0), (XH + 14.0, -52.0), (XH + 12.5, -88.0), (XH - 12.5, -88.0)], 5.0,
                 Y_IN0 - 1, Y_IN1 + 0.5),                            # lightening windows in the inner wall
          xz(None, [(XH - 12.0, -96.0), (XH + 12.0, -96.0), (XH + 10.0, -128.0), (XH - 10.0, -128.0)], 5.0,
             Y_IN0 - 1, Y_IN1 + 0.5))
    d.cut(tl, *[cy(1.7, Y_IN0 - 1, Y_OUT0 + 1, XH + bx, bz) for bx, bz in rail_bolts])
    d.cut(tl, cy(1.7, Y_IN0 - 1, Y_IN1 + 1, XH, -THIGH))              # knee pin screw
    for hx, hy in outp:                                              # 6 x M3 into the hip motor's output boss
        d.cut(tl, hole(wp(F_hip, (hx, hy, -1.0)), wd(F_hip, (0, 0, 1)), 1.7, 5.0))
    d.edge_break(tl, 1.0)
    pin = tl
    pout = n("thigh_cover")                                          # the belt cover: solid, the knee motor on it
    hull_xz(pout, (XH, 0.0), R_HIP_PLATE, (XH, -THIGH), R_KNEE_PLATE, Y_OUT0, Y_OUT1)
    d.cut(pout, *[cy(1.7, Y_OUT0 - 1, Y_OUT1 + 1, XH + bx, bz) for bx, bz in rail_bolts])
    d.cut(pout, cy(1.7, Y_OUT0 - 1, Y_OUT1 + 1, XH, -THIGH))
    d.cut(pout, cy(AK60_6["rotor_ring_r"] + 1.5, Y_OUT0 - 1, Y_OUT1 + 1, XH, 0.0))
    for hx, hy in house:                                             # 3 x M3 into the knee motor's front face
        d.cut(pout, hole(wp(F_knee, (hx, hy, 2.0)), wd(F_knee, (0, 0, -1)), 1.7, 6.0))
    d.edge_break(pout, 1.0)
    d.shape(n("screw_hip_hub"), screws("M3", 7, [(wp(F_hip, (hx, hy, T_PLATE)), wd(F_hip, (0, 0, 1)))
                                                 for hx, hy in outp]))
    d.shape(n("screw_knee_mount"), screws("M3", 6, [(wp(F_knee, (hx, hy, ff + T_PLATE)), wd(F_knee, (0, 0, 1)))
                                                    for hx, hy in house]))
    rails = []
    d.shape(n("screw_rail"), screws("M3", 40, [(S(XH + bx, Y_OUT1, bz), (0, sy, 0)) for bx, bz in rail_bolts]))
    d.shape(n("nut_rail"), nuts("M3", [(S(XH + bx, Y_IN0, bz), (0, -sy, 0)) for bx, bz in rail_bolts]))

    # ---- actuator end caps: printed ASA dishes, bonded on the driver's rear face (hip: inboard, knee: outboard) -----
    for j, (o, zd) in (("hip", (S(XH, Y_HIP, 0), (0, sy, 0))), ("knee", (S(XH, Y_K, 0), (0, -sy, 0)))):
        c = d.revolve(n(f"cap_{j}"), [(0.0, -40.0), (28.0, -40.0), (29.5, -38.8), (29.5, -37.0), (28.5, -37.0),
                                       (28.5, -38.0), (0.0, -38.0)])
        d.edge_break(c, 0.6)
        d.locate(c, o, (0, 0, 1), zd)

    # ---- knee: steel pin clamped between the plates, the shank and the knee pulley turning on it ---------------------
    kp = frame(S(XH, Y_IN1, -THIGH), (0, sy, 0), (0, 0, 1))
    L_pin = Y_OUT0 - Y_IN1
    pin_shape = Pos(0, 0, L_pin / 2) * Cylinder(4.0, L_pin) - Pos(0, 0, 3.0 - 0.01) * Cylinder(1.25, 6.0) - \
        Pos(0, 0, L_pin - 3.0 + 0.01) * Cylinder(1.25, 6.0)
    d.shape(n("knee_pin"), kp * pin_shape)
    d.shape(n("screw_knee_pin"), screws("M3", 8, [(S(XH, Y_IN0, -THIGH), (0, -sy, 0)),
                                                  (S(XH, Y_OUT1, -THIGH), (0, sy, 0))]))
    d.shape(n("bearing_knee_shank"), frame(S(XH, Y_TAB0 + 1.0, -THIGH), (0, sy, 0), (0, 0, 1)) * ball_bearing("688"))
    d.shape(n("bearing_knee_pulley"), F_pk * Pos(0, 0, 19.0 - 5.0) * ball_bearing("688"))

    # drive pulley on the knee motor's boss: HTD5M 20 T, 15 mm, a 3 mm hub on the boss
    pd = timing_pulley(Z_DRIVE, "HTD5M", BELT_W, bore=0, flange_d=36.0, flange_t=1.5, hub_d=30.0, hub_l=3.0)
    for hx, hy in outp:
        pd = pd - Pos(hx, hy, 11.0) * Cylinder(1.7, 30) - Pos(hx, hy, 22.0 - 3.2 + 2.0) * Cylinder(3.1, 4.0)
    d.shape(n("pulley_drive"), F_pd * pd)
    d.shape(n("screw_pulley_drive"), screws("M3", 22, [(wp(F_pd, (hx, hy, 22.0 - 3.2)), wd(F_pd, (0, 0, 1)))
                                                       for hx, hy in outp]))
    # knee pulley: HTD5M 30 T on a 688 bearing, screwed to the shank
    pk_holes = [(15.0 * math.cos(math.radians(a)), 15.0 * math.sin(math.radians(a))) for a in (0, 120, 240)]
    pk = timing_pulley(Z_KNEE, "HTD5M", BELT_W, bore=9.0, flange_d=56.0, flange_t=1.5)
    pk = pk - Pos(0, 0, 17.0) * Cylinder(8.0, 6.0)
    for hx, hy in pk_holes:
        pk = pk - Pos(hx, hy, 9.0) * Cylinder(1.7, 30) - Pos(hx, hy, 19.0 - 3.5 + 2.0) * Cylinder(3.1, 4.0)
    d.shape(n("pulley_knee"), F_pk * pk)
    d.shape(n("screw_pulley_knee"), screws("M3", 20, [(wp(F_pk, (hx, hy, 19.0 - 3.5)), wd(F_pk, (0, 0, 1)))
                                                      for hx, hy in pk_holes]))
    # the belt: a band round both pulleys' tooth tips (teeth not drawn)
    rd, rk = OD_DRIVE / 2, OD_KNEE / 2
    band = tapered_link((0, 0), rd + BELT_T, (0, -THIGH), rk + BELT_T, BELT_W) - \
        Pos(0, 0, -1) * tapered_link((0, 0), rd, (0, -THIGH), rk, BELT_W + 2)
    yb1 = Y_TAB1 + 1.5 + 0.5 + BELT_W                               # the belt sits on the teeth, 0.5 in from the flange
    d.shape(n("belt_knee"), Pos(sx * XH, sy * yb1 if sy > 0 else sy * (yb1 - BELT_W), 0) * Rot(90, 0, 0) *
            (Pos(0, 0, 0) * band))

    # shank: a 6 mm 6061 knee web (between the thigh walls, on a 688) running into a tapered 6061 tube (the shin)
    sh = n("shank")
    YS = (Y_TAB0 + Y_TAB1) / 2
    hull_xz(sh, (XH, -THIGH), 19.0, (XH, -246.0), 8.5, Y_TAB0, Y_TAB1)
    d.cut(sh, cy(5.0, Y_TAB0 - 1, Y_TAB1 + 1, XH, -THIGH), cy(8.0, Y_TAB0 + 1.0, Y_TAB1 + 1, XH, -THIGH))
    d.cut(sh, *[hole(wp(F_pk, (hx, hy, 0.5)), wd(F_pk, (0, 0, -1)), 1.25, 8.0) for hx, hy in pk_holes])
    d.cut(sh, xz(None, [(XH - 4.5, -197.0), (XH + 4.5, -197.0), (XH + 3.5, -228.0), (XH - 3.5, -228.0)], 2.5,
                 Y_TAB0 - 1, Y_TAB1 + 1))                            # lightening slot
    d.edge_break(sh, 0.8, keep=lambda e: abs(e["mid"][2] + THIGH) < 9.0)
    shin = d.revolve(n("shin"), [(6.5, -238.0), (10.0, -238.0), (7.0, -300.0), (4.0, -300.0)])  # turned 6061 tube
    d.edge_break(shin, 0.8)
    d.move(shin, translate=(sx * XH, sy * YS, 0.0))
    d.cut(shin, d.box(None, (30.0, Y_TAB1 - Y_TAB0, 19.0), (sx * XH, sy * YS, -246.5)))   # the web's slot: bonded
    # foot: a moulded rubber boot over the shin's end, ribbed round its side, a domed sole
    ft = n("foot")
    d.revolve(ft, [(7.9, -282.0), (11.0, -281.0), (13.5, -287.0), (12.6, -290.0), (14.6, -293.0), (13.7, -296.0),
                   (15.7, -299.0), (14.8, -302.0), (16.0, -306.0), (16.0, -318.0), (13.0, -327.5), (7.0, -332.3),
                   (0.0, -333.0), (0.0, -300.0), (7.0, -300.0)])
    d.edge_break(ft, 0.6)
    d.move(ft, translate=(sx * XH, sy * YS, 0.0))

    # ---- pose: knee (child) first, then the knee motor's pulley, the thigh, the whole leg ----------------------------
    neg = "" if sx > 0 else "-1 * "
    knee_set = [sh, n("shin"), ft, n("pulley_knee"), n("bearing_knee_shank"), n("bearing_knee_pulley"), n("screw_pulley_knee")]
    d.move(knee_set, axis=(0, 1, 0), angle=f"{neg}KNEE", origin=S(XH, 0, -THIGH))
    drive_set = [n("pulley_drive"), n("screw_pulley_drive"), n("motor_knee_output")]
    d.move(drive_set, axis=(0, 1, 0), angle=f"{neg}KNEE * RATIO", origin=S(XH, 0, 0))
    thigh_set = knee_set + drive_set + [pin, pout, n("cap_knee")] + [n("knee_pin"), n("screw_knee_pin"), n("screw_rail"),
                                                              n("nut_rail"), n("belt_knee"), n("motor_knee"),
                                                              n("screw_knee_mount"), n("screw_hip_hub"),
                                                              n("motor_hip_output")]
    d.move(thigh_set, axis=(0, 1, 0), angle=f"{neg}HIP", origin=S(XH, 0, 0))
    leg_set = thigh_set + [n("motor_hip"), n("cap_hip"), n("screw_hip_mount"), br, n("screw_abad_hub"), n("motor_abad_output")]
    d.move(leg_set, axis=(1, 0, 0), angle=("ABAD" if sy > 0 else "-1 * ABAD"), origin=S(0, YA, 0))


# ---- body: lower shell (tub + actuator pods), upper shell (deck with a recessed hatch), lid, handle -------------------
TOP, ZI = 52.0, 47.5                                     # upper shell: deck top, deck underside
POD_R, POD_X0 = 47.0, 80.5                               # abad actuator pods (axis = the abad axis), from |x| = POD_X0
UP_BOSSES = [(65.0, 52.0), (-65.0, 52.0), (65.0, -52.0), (-65.0, -52.0)]    # upper shell -> tub, M3 x 16
HATCH_C, HATCH, POCKET = (-10.0, 0.0), (144.0, 80.0), (156.0, 92.0)         # hatch opening / recess in the deck
LID_SCREWS = [(-85.0, 0.0), (65.0, 0.0), (-10.0, 43.0), (-10.0, -43.0)]   # (clear of the rear pods)
GROMMETS = [(100.0, -4.5), (-100.0, 4.5)]                # cable trunks out of the deck
LENS = (88.0, 18.0)                                      # status light: lens in the deck, NeoPixel Jewel under it
HANDLE_X0, HANDLE_X1 = -114.0, -92.0
HANDLE_SCREWS = [(x, y) for x in (-108.5, -97.5) for y in (33.5, -33.5)]
PAN_SCREWS = [(70.0, 40.0), (70.0, -40.0), (-70.0, 40.0), (-70.0, -40.0)]   # belly pan, M3 x 8 into floor bosses
PAN_T = 2.0
VENTS_X = [8.0 + 7.0 * k for k in range(8)]              # side vent slots over the Pi / BEC bay


def body(d):
    """PETG lower shell (tub, bulkheads, the four abad pods), PETG upper shell with a recessed hatch lid, a carry
    handle, TPU grommets, the status light, the electronics"""
    L = 2 * BULK1
    t = d.rounded_rect("body_frame", L, BODY_W, BODY_R, BODY_Z1 - BODY_Z0, z0=BODY_Z0)
    # pods round the abad actuators, grown out of the tub's corners (below and beside it), cut flat at the rim with
    # the tub; the tub is hollowed as one: outer form minus inner form (walls WALL, the pods' bores POD_R - WALL)
    pods = [((sx * POD_X0 if sx > 0 else -BULK1), sy) for sx in (1, -1) for sy in (1, -1)]
    d.fuse(t, *[d.cylinder(None, POD_R, BULK1 - POD_X0, (x0, sy * YA, 0), "X") for x0, sy in pods])
    d.cut(t, d.box(None, (L + 20.0, BODY_W + 20.0, 30.0), (0.0, 0.0, BODY_Z1 + 15.0)))
    inner_t = d.rounded_rect(None, L - 2 * WALL, BODY_W - 2 * WALL, BODY_R - WALL, BODY_Z1 - BODY_Z0, z0=BODY_Z0 + WALL)
    d.fuse(inner_t, *[d.cylinder(None, POD_R - WALL, BULK1 - POD_X0 - WALL + 0.5,
                                 ((POD_X0 - 0.5) if x0 > 0 else -BULK1 + WALL, sy * YA, 0), "X") for x0, sy in pods])
    d.cut(t, inner_t)
    for sx in (1, -1):
        d.fuse(t, d.box(None, (BULK1 - WALL - BULK0 + 0.5, 160.0, BODY_Z1 - BODY_Z0 - WALL),
                        (sx * (BULK0 + (BULK1 - WALL - BULK0 + 0.5) / 2), 0, (BODY_Z0 + WALL + BODY_Z1) / 2)))
        for sy in (1, -1):
            F_abad = abad_frame(sx, sy)
            d.cut(t, d.cylinder(None, 22.0, 8.0, (sx * (BULK0 - 1.0) if sx > 0 else sx * (BULK1 + 1.0), sy * YA, 0),
                                "X"))
            for hx, hy in [ak60_holes("housing")[i] for i, (x, y) in enumerate(ak60_holes("housing"))
                           if round(math.degrees(math.atan2(y, x))) % 360 in (90, 210, 330)]:
                p = wp(F_abad, (hx, hy, AK60_6["front_face"]))
                d.cut(t, d.cylinder(None, 1.7, 8.0, p, [sx, 0, 0]))
                p2 = wp(F_abad, (hx, hy, AK60_6["front_face"] + 2.0))
                d.cut(t, d.cylinder(None, 3.1, 6.0, p2, [sx, 0, 0]))
    for x, y in UP_BOSSES:                                           # bosses for the upper shell's screws
        d.fuse(t, d.cylinder(None, 4.5, BODY_Z1 - BODY_Z0 - WALL - 0.01, (x, y, BODY_Z0 + WALL), "Z"))
        d.cut(t, d.cylinder(None, 1.25, 12.0, (x, y, BODY_Z1 - 12.0), "Z"))
    floor = BODY_Z0 + WALL
    for x, y in PI_HOLES:                                            # Pi 5 bosses, M2.5 self-tapping
        d.fuse(t, d.cylinder(None, 3.0, PI_Z - floor + 0.01, (x, y, floor - 0.01), "Z"))
        if (x, y) in PI_SCREWS:
            d.cut(t, d.cylinder(None, 1.05, 7.0, (x, y, PI_Z - 6.0), "Z"))
    for x, y in PAN_SCREWS:                                          # belly pan bosses on the floor
        d.fuse(t, d.cylinder(None, 3.5, 4.0, (x, y, floor - 0.01), "Z"))
        d.cut(t, d.cylinder(None, 1.25, 8.0, (x, y, BODY_Z0 - 0.5), "Z"))
    for sy in (1, -1):                                               # battery strap slots through the floor
        d.cut(t, d.box(None, (STRAP_W + 1.0, 2.0, WALL + 2), (STRAP_X, sy * (BAT[1] / 2 + 1.0), BODY_Z0 + WALL / 2)))
        d.cut(t, *[d.box(None, (3.0, 8.0, 36.0), (x, sy * (BODY_W / 2 - 0.5), 0.0)) for x in VENTS_X])   # vents
    d.edge_break(t, 2.0)

    # belly pan: a 2 mm graphite skid plate under the floor, between the pods (the strap passes over it)
    pan = d.rounded_rect("belly_pan", 2 * (POD_X0 - 3.0), BODY_W - 20.0, 12.0, PAN_T, z0=BODY_Z0 - PAN_T)
    d.cut(pan, *[d.cylinder(None, 1.7, PAN_T + 2, (x, y, BODY_Z0 - PAN_T - 1), "Z") for x, y in PAN_SCREWS],
          *[d.cylinder(None, 3.1, 1.6, (x, y, BODY_Z0 - PAN_T - 0.6), "Z") for x, y in PAN_SCREWS])
    d.cut(pan, *[d.box(None, (STRAP_W + 3.0, BAT[1] + 10.0, PAN_T + 2), (STRAP_X, 0.0, BODY_Z0 - PAN_T / 2))])
    d.edge_break(pan, 0.8, keep=lambda e: abs(e["mid"][2] - BODY_Z0) < 0.05)
    d.shape("screw_pan", screws("M3", 8, [((x, y, BODY_Z0 - 1.0), (0, 0, -1)) for x, y in PAN_SCREWS]))

    # upper shell: chamfered shoulders, a 4.5 mm deck, saddles over the pods (0.5 mm reveal), the hatch recess
    pl = {"origin": [-L / 2, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    W2 = BODY_W / 2
    up = d.profile("body_upper", [(-W2, BODY_Z1), (W2, BODY_Z1), (W2, 45.0), (W2 - 10.0, TOP), (-W2 + 10.0, TOP),
                                  (-W2, 45.0)], [0, 0, 4, 8, 8, 4], L, plane=pl)
    d.intersect(up, d.rounded_rect(None, L, BODY_W, BODY_R, TOP - BODY_Z1 + 2, z0=BODY_Z1 - 1))
    pli = {"origin": [-L / 2 + WALL, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    inner = d.profile(None, [(-W2 + WALL, BODY_Z1 - 1), (W2 - WALL, BODY_Z1 - 1), (W2 - WALL, 43.0), (W2 - 13.0, ZI),
                             (-W2 + 13.0, ZI), (-W2 + WALL, 43.0)], [0, 0, 3, 5, 5, 3], L - 2 * WALL, plane=pli)
    d.intersect(inner, d.rounded_rect(None, L - 2 * WALL, BODY_W - 2 * WALL, BODY_R - WALL, 12.0, z0=BODY_Z1 - 2))
    d.cut(up, inner)
    d.fuse(up, *[d.cylinder(None, 4.5, ZI - BODY_Z1 + 0.5, (x, y, BODY_Z1), "Z") for x, y in UP_BOSSES],
           *[d.cylinder(None, 3.5, ZI - BODY_Z1 - 0.5, (x, y, BODY_Z1 + 1.0), "Z") for x, y in LID_SCREWS],
           *[d.cylinder(None, 4.0, ZI - BODY_Z1 - 0.5, (x, y, BODY_Z1 + 1.0), "Z") for x, y in HANDLE_SCREWS])
    # (the pods stop at the tub's rim: the upper shell covers them)
    d.cut(up, d.rounded_rect(None, POCKET[0], POCKET[1], 9.0, 10.0, center=HATCH_C, z0=TOP - 3.0),
          d.rounded_rect(None, HATCH[0], HATCH[1], 6.0, 20.0, center=HATCH_C, z0=BODY_Z1 - 5.0))
    d.cut(up, *[d.cylinder(None, 6.5, 10.0, (x, y, ZI - 2.0), "Z") for x, y in GROMMETS],
          d.cylinder(None, 6.0, 10.0, (LENS[0], LENS[1], ZI - 2.0), "Z"),
          *[d.cylinder(None, 1.7, 16.0, (x, y, BODY_Z1 - 1.0), "Z") for x, y in UP_BOSSES],
          *[d.cylinder(None, 3.1, 5.0, (x, y, TOP - 3.0), "Z") for x, y in UP_BOSSES],
          *[d.cylinder(None, 1.25, 9.0, (x, y, BODY_Z1 + 0.5), "Z") for x, y in LID_SCREWS],
          *[d.cylinder(None, 1.25, 12.0, (x, y, BODY_Z1 + 0.5), "Z") for x, y in HANDLE_SCREWS])
    d.edge_break(up, 1.0)
    d.shape("screw_upper", screws("M3", 16, [((x, y, TOP - 3.0), (0, 0, 1)) for x, y in UP_BOSSES]))

    lid = d.rounded_rect("body_lid", POCKET[0] - 1.0, POCKET[1] - 1.0, 8.5, 3.0, center=HATCH_C, z0=TOP - 3.0)
    d.cut(lid, *[d.cylinder(None, 1.7, 5.0, (x, y, TOP - 4.0), "Z") for x, y in LID_SCREWS],
          *[d.cylinder(None, 3.1, 3.0, (x, y, TOP - 2.0), "Z") for x, y in LID_SCREWS])
    d.cut(lid, *[d.box(None, (VENT_L, VENT_W, 5.0), (VENT_X, VENT_Y0 + k * VENT_P, TOP - 1.5))
                 for k in range(VENT_N)])                            # grille over the Pi's fan
    d.edge_break(lid, 1.0, keep=lambda e: abs(e["mid"][2] - (TOP - 3.0)) < 0.05)
    d.shape("screw_lid", screws("M3", 8, [((x, y, TOP - 2.0), (0, 0, 1)) for x, y in LID_SCREWS]))

    # carry handle (PETG, ribless arch), over the rear grommet: the leads leave under its bar
    plh = {"origin": [HANDLE_X0, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    hd = d.profile("carry_handle", [(-40.0, TOP), (40.0, TOP), (40.0, 60.0), (28.0, 84.0), (-28.0, 84.0),
                                    (-40.0, 60.0)], [0, 0, 6, 12, 12, 6], HANDLE_X1 - HANDLE_X0, plane=plh)
    plh2 = dict(plh, origin=[HANDLE_X0 - 1.0, 0.0, 0.0])
    d.cut(hd, d.profile(None, [(-27.0, TOP - 1.0), (27.0, TOP - 1.0), (27.0, 62.0), (19.0, 74.0), (-19.0, 74.0),
                               (-27.0, 62.0)], [0, 0, 4, 8, 8, 4], HANDLE_X1 - HANDLE_X0 + 2.0, plane=plh2))
    d.cut(hd, *[d.cylinder(None, 1.7, 10.0, (x, y, TOP - 1.0), "Z") for x, y in HANDLE_SCREWS],
          *[d.cylinder(None, 3.1, 40.0, (x, y, 58.0), "Z") for x, y in HANDLE_SCREWS])
    d.edge_break(hd, 1.0, keep=lambda e: abs(e["mid"][2] - TOP) < 0.05)
    d.shape("screw_handle", screws("M3", 12, [((x, y, 58.0), (0, 0, 1)) for x, y in HANDLE_SCREWS]))

    for k, (x, y) in enumerate(GROMMETS):                            # TPU snap-in grommets round the trunks
        g = d.revolve(f"grommet_{'front' if x > 0 else 'rear'}",
                      [(4.25, ZI - 1.5), (8.5, ZI - 1.5), (8.5, ZI), (6.5, ZI), (6.5, TOP), (9.0, TOP), (9.0, TOP + 1.5),
                       (4.25, TOP + 1.5)])
        d.edge_break(g, 0.5)
        d.move(g, translate=(x, y, 0.0))
    ln = d.cylinder("lens_status", 6.0, TOP + 1.0 - ZI, (LENS[0], LENS[1], ZI), "Z")      # clear PC light pipe
    d.edge_break(ln, 0.8, keep=lambda e: abs(e["mid"][2] - ZI) < 0.05)
    d.shape("status_led", Pos(LENS[0] - 11.5, LENS[1] - 11.5, ZI - 3.2) * board("neopixel_jewel_7"))

    # ---- electronics ----------------------------------------------------------------------------------------------------
    d.shape("raspberry_pi", Pos(PI_X0, PI_Y0, PI_Z) * board("rpi5", cooling="fan"))
    d.shape("screw_pi", Compound(children=[Pos(x, y, PI_Z + 1.3) * socket_head_screw("M2.5", 6, thread="pilot")
                                           for x, y in PI_SCREWS]))
    d.shape("battery", Pos(BAT_X0, -BAT[1] / 2, floor) * board("lipo_4s_1500"))
    d.shape("bec_5v", Pos(BEC_X0, BEC_Y0, floor) * board("ubec_5v5a"))
    # hook-and-loop strap: over the pack, down its sides, through the floor slots, under the floor
    st = 1.5
    top = floor + BAT[2]
    zc, hi = (BODY_Z0 + top) / 2, top - BODY_Z0                     # the loop round the pack and the floor
    outer = Pos(STRAP_X, 0, zc) * Box(STRAP_W, BAT[1] + 2 * st, hi + 2 * st)
    outer = safe_fillet(outer, outer.edges().filter_by(Axis.X), 2.5)
    inner = Pos(STRAP_X, 0, zc) * Box(STRAP_W + 2, BAT[1], hi)
    inner = safe_fillet(inner, [e for e in inner.edges().filter_by(Axis.X) if e.center().Z > zc], 1.0)   # (square
    #   below: the floor fills the loop's lower corners)
    strap = outer - inner
    strap = safe_fillet(strap, [e for e in strap.edges() if abs(abs(e.center().X - STRAP_X) - STRAP_W / 2) < 0.01], 0.6)
    d.shape("strap_battery", strap)


if __name__ == "__main__":
    import time
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    out = args[0] if args else os.path.join(HERE, "quadruped_qdd.sc")
    t0 = time.time()
    notes = build(out, log="-v" in sys.argv)
    print(f"wrote {out} in {time.time() - t0:.1f} s")
    for nt in notes:
        print("note:", nt if isinstance(nt, str) else {k: v for k, v in nt.items() if k != "why"})
