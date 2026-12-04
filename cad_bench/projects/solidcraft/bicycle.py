# DESIGN SPEC: BICYCLE - a road bicycle, built natively in SolidCraft (freeform: the frame's tubes swept between its
# joints (pipe3d), the fork's blades curved forward, drop bars swept along a 3D curve, the saddle lofted; spoked wheels
# on their axles, a crankset; the wheels spin, the cranks turn, the bars, fork and front wheel steer; the inline design
# below is built once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - 700c wheels (680 mm over the tyres) on a 990 mm wheelbase, the bottom bracket 270 mm up, 170 mm cranks;
#   - everything turns clear: the wheels, the cranks (the chainring past the chainstay), steering +-10 deg (further, the
#     fixed frame lifts the front tyre off the ground: a real one drops its head - wheel flop - which this does not model);
#   - stands on its two tyres and its kickstand, leaning 3 deg onto it (upright, the centre of mass sat on the tyres'
#     line and tipped as the bars turned), stable.
# Build: the frame tubes pipe3d between the joints, the head tube and bottom bracket shell cylinders, axles through
#   the dropouts; each wheel a rim (a tube), a hub on the axle, 16 spokes, the tyre a tube with its edges broken; the
#   crank a spindle in the shell, two arms, pedals and a chainring; the fork a steerer in the head tube, a crown, two
#   curved blades to the front axle, the stem and drop bars; the seat post and a lofted saddle; a kickstand.
# World: X forward, Z up from the ground, Y to the left; the rear axle at x = 0.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

R_WHEEL, R_RIM = 340.0, 318.0
REAR, FRONT = (0.0, R_WHEEL), (990.0, R_WHEEL)
BB = (410.0, 270.0)
SEAT = (257.0, 788.0)                          # the seat cluster (the seat tube's top)
HEAD_ANG = math.radians(72.0)
H_BOT = (860.0, 720.0)                         # (above the tyre: the steering axis meets the ground 6 mm behind the axle)
H_TOP = (H_BOT[0] - 150.0 * math.cos(HEAD_ANG), H_BOT[1] + 150.0 * math.sin(HEAD_ANG))
HEAD_AX = (-math.cos(HEAD_ANG), 0.0, math.sin(HEAD_ANG))   # up the head tube
CRANK_L = 170.0
SPIN = 0.0                                     # deg (MOTION)
CRANK = 0.0                                    # deg (MOTION)
STEER = 0.0                                    # deg (MOTION)
LEAN = 3.0                                     # deg the bike leans onto its kickstand (toward -Y)
LEAN_Y = -4.0                                  # the lean's axis: the tyres' flat's edge on the ground (about the
#   centre line, that edge dropped 0.2 mm below it and lifted the stand off)
KICK_Z = (150.0 + LEAN_Y) * math.tan(math.radians(3.0)) + 1.97   # the stand's foot on the ground once leaned
#   (+1.97: its end disc is tilted, its lowest edge 2 mm under its centre)


def lean(p, point=True):
    """a point (or a direction) in the leaned bike"""
    c, s_ = math.cos(math.radians(LEAN)), math.sin(math.radians(LEAN))
    y = p[1] - (LEAN_Y if point else 0.0)
    return [p[0], y * c - p[2] * s_ + (LEAN_Y if point else 0.0), y * s_ + p[2] * c]


def p3(xz, y=0.0):
    return (xz[0], y, xz[1])


def ytube(d, name, R, r, w, x, y0, z):
    """a tube along Y: outer R, inner r, from y0 for w"""
    name = d.cylinder(name, R, w, (x, y0, z), axis="Y")
    d.cut(name, d.cylinder(None, r, w + 2.0, (x, y0 - 1.0, z), axis="Y"))
    return name


def wheel(d, n, c):
    """a rim, a hub on the axle (its bore), 16 spokes; the tyre separately"""
    ytube(d, n, R_RIM, R_RIM - 16.0, 20.0, c[0], -10.0, c[1])
    d.fuse(n, d.cylinder(None, 18.0, 80.0, (c[0], -40.0, c[1]), axis="Y"))     # the hub (clear of the fork's ends)
    for k in range(16):
        a = 2 * math.pi * k / 16
        y = 34.0 if k % 2 else -34.0
        hub = (c[0] + 14.0 * math.cos(a), y, c[1] + 14.0 * math.sin(a))
        rim = (c[0] + (R_RIM - 12.0) * math.cos(a + 0.25), 0.0, c[1] + (R_RIM - 12.0) * math.sin(a + 0.25))
        mid = tuple((hub[i] + rim[i]) / 2 for i in range(3))
        d.fuse(n, d.pipe3d(None, [hub, mid, rim], 2.2))
    d.cut(n, d.cylinder(None, 5.0, 120.0, (c[0], -60.0, c[1]), axis="Y"))     # the axle's bore
    t = f"tyre_{n[-1]}"
    ytube(d, t, R_WHEEL, R_RIM, 24.0, c[0], -12.0, c[1])
    d.edge_break(t, 8.0)
    for k in range(40):                                                         # the tread
        a = 2 * math.pi * k / 40
        g = d.box(None, (5.0, 30.0, 4.0), (c[0] + R_WHEEL * math.cos(a), 0.0, c[1] + R_WHEEL * math.sin(a)))
        d.move([g], axis=(0, 1, 0), origin=(c[0] + R_WHEEL * math.cos(a), 0.0, c[1] + R_WHEEL * math.sin(a)),
               angle=-math.degrees(a))
        d.cut(t, g)
    for sy, s_ in ((1, "l"), (-1, "r")):                                         # the bearings, each side of the hub
        b = f"bearing_{n[-1]}{s_}"
        ytube(d, b, 9.0, 5.0, 10.0, c[0], 40.0 if sy > 0 else -50.0, c[1])


def design(d):
    for p, v in (("SPIN", "0 deg"), ("CRANK", "0 deg"), ("STEER", "0 deg")):
        d.param(p, v, comment=f"{p.lower()} (MOTION)")
    # the frame
    d.cylinder("frame", 20.0, 70.0, (BB[0], -35.0, BB[1]), axis="Y")                       # the bottom bracket shell
    d.fuse("frame", d.cylinder(None, 17.0, 150.0, p3(H_BOT), axis=list(HEAD_AX)))           # the head tube
    tube = lambda a, b, dia, y=0.0, bend=(0.0, 0.0): d.pipe3d(None, [p3(a, y), p3(((a[0] + b[0]) / 2 + bend[0],
                                                                                     (a[1] + b[1]) / 2 + bend[1]), y),
                                                                    p3(b, y)], dia)
    d.fuse("frame", tube(SEAT, (H_TOP[0] + 3.0, H_TOP[1] - 22.0), 28.0))                     # top tube
    d.fuse("frame", tube(BB, (H_BOT[0] + 4.0, H_BOT[1] + 22.0), 34.0))                       # down tube
    d.fuse("frame", tube(BB, (SEAT[0], SEAT[1] + 10.0), 30.0))                               # seat tube
    for sy in (-1, 1):
        d.fuse("frame", d.pipe3d(None, [p3(BB, sy * 22.0), p3((205.0, 290.0), sy * 46.0), p3(REAR, sy * 60.0)], 18.0))
        d.fuse("frame", d.pipe3d(None, [p3((SEAT[0] + 4.0, SEAT[1] - 30.0), sy * 12.0), p3((130.0, 560.0), sy * 40.0),
                                        p3(REAR, sy * 60.0)], 14.0))
        d.fuse("frame", d.box(None, (20.0, 12.0, 30.0), (REAR[0], sy * 56.0, REAR[1])))          # dropouts (outboard of the bearings)
    d.fuse("frame", d.cylinder(None, 5.0, 128.0, (REAR[0], -64.0, REAR[1]), axis="Y"))          # the rear axle
    d.cut("frame", d.cylinder(None, 8.0, 80.0, (BB[0], -40.0, BB[1]), axis="Y"))               # the spindle's bore
    d.cut("frame", d.cylinder(None, 11.0, 200.0, tuple(p3(H_BOT)[i] - 20.0 * HEAD_AX[i] for i in range(3)),
                              axis=list(HEAD_AX)))                                              # the steerer's bore
    # the wheels
    wheel(d, "wheel_r", REAR)
    wheel(d, "wheel_f", FRONT)
    # the fork, stem and bars (one steering part): the steerer up the head tube, the crown, the blades, the axle
    st0 = tuple(p3(H_BOT)[i] - 30.0 * HEAD_AX[i] for i in range(3))   # (the crown 30 mm below: clear of the down tube)
    d.cylinder("steering", 11.0, 150.0 + 30.0 + 40.0, st0, axis=list(HEAD_AX))
    d.fuse("steering", d.box(None, (34.0, 120.0, 18.0), (st0[0], 0.0, st0[2] - 2.0)))         # the crown
    for sy in (-1, 1):
        d.fuse("steering", d.pipe3d(None, [(st0[0], sy * 50.0, st0[2]), (FRONT[0] - 8.0, sy * 56.0, 480.0),
                                           (FRONT[0], sy * 60.0, FRONT[1])], 18.0))
        d.fuse("steering", d.box(None, (20.0, 12.0, 30.0), (FRONT[0], sy * 56.0, FRONT[1])))   # the fork's tips
    d.fuse("steering", d.cylinder(None, 5.0, 128.0, (FRONT[0], -64.0, FRONT[1]), axis="Y"))     # the front axle
    top = tuple(p3(H_TOP)[i] + 40.0 * HEAD_AX[i] for i in range(3))
    stem_end = (top[0] + 100.0, 0.0, top[2] + 10.0)
    d.fuse("steering", d.pipe3d(None, [top, tuple((top[i] + stem_end[i]) / 2 for i in range(3)), stem_end], 28.0))
    x0, z0 = stem_end[0], stem_end[2]
    half = [(x0 - 35.0, 205.0, z0 - 135.0), (x0 + 45.0, 205.0, z0 - 85.0), (x0 + 35.0, 200.0, z0 - 15.0),
            (x0, 150.0, z0), (x0, 70.0, z0)]                    # (the drop's hook opened: tighter, the pipe failed)
    bar = half + [(x0, 0.0, z0)] + [(x, -y, z) for x, y, z in reversed(half)]
    d.fuse("steering", d.pipe3d(None, bar, 22.0))
    # the crank: the spindle, two arms (opposite), pedals, the chainring
    d.cylinder("crank", 8.0, 160.0, (BB[0], -80.0, BB[1]), axis="Y")
    for sy, a in ((1, 0.0), (-1, math.pi)):
        e = (BB[0] + CRANK_L * math.cos(a), sy * 80.0, BB[1] + CRANK_L * math.sin(a))
        d.fuse("crank", d.pipe3d(None, [(BB[0], sy * 76.0, BB[1]), ((BB[0] + e[0]) / 2, sy * 80.0, (BB[1] + e[2]) / 2), e], 20.0))
        d.fuse("crank", d.box(None, (90.0, 20.0, 12.0), (e[0], sy * 100.0, e[2])))
        d.fuse("crank", d.cylinder(None, 6.0, 12.0, (e[0], sy * 80.0, e[2]), axis=[0.0, float(sy), 0.0]))
    d.fuse("crank", ytube(d, None, 105.0, 86.0, 4.0, BB[0], 58.0, BB[1]))
    for k in range(5):
        a = 2 * math.pi * k / 5
        d.fuse("crank", d.pipe3d(None, [(BB[0] + 7.0 * math.cos(a), 62.0, BB[1] + 7.0 * math.sin(a)),
                               (BB[0] + 47.0 * math.cos(a), 60.0, BB[1] + 47.0 * math.sin(a)),
                               (BB[0] + 90.0 * math.cos(a), 60.0, BB[1] + 90.0 * math.sin(a))], 6.0))
    # the seat post and saddle
    sp_ax = ((SEAT[0] - BB[0]), 0.0, (SEAT[1] - BB[1]))
    m = math.sqrt(sum(c * c for c in sp_ax))
    sp_ax = tuple(c / m for c in sp_ax)
    d.fuse("frame", d.cylinder(None, 13.5, 160.0, tuple(p3(SEAT)[i] - 40.0 * sp_ax[i] for i in range(3)), axis=list(sp_ax)))
    sp_top = tuple(p3(SEAT)[i] + 120.0 * sp_ax[i] for i in range(3))
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    plan = [(sp_top[0] - 110.0, 0.0), (sp_top[0] - 95.0, -70.0), (sp_top[0] - 30.0, -60.0), (sp_top[0] + 60.0, -22.0),
            (sp_top[0] + 150.0, -12.0), (sp_top[0] + 168.0, 0.0), (sp_top[0] + 150.0, 12.0), (sp_top[0] + 60.0, 22.0),
            (sp_top[0] - 30.0, 60.0), (sp_top[0] - 95.0, 70.0)]
    d.loft("saddle", [(xy(sp_top[2] - 6.0), ("spline", scdesign.offset_outline(plan, 6.0))),
                      (xy(sp_top[2] + 14.0), ("spline", plan)), (xy(sp_top[2] + 30.0), ("spline", scdesign.offset_outline(plan, 10.0)))])
    d.cut("saddle", "frame", keep_tools=True)
    # the kickstand: from the left chainstay down to the ground, behind the pedal's circle
    d.fuse("frame", d.pipe3d(None, [(180.0, -42.0, 292.0), (180.0, -100.0, 150.0), (180.0, -150.0, KICK_Z)], 14.0))
    # the motion: the wheels spin, the crank turns, then steering (the front wheel with it)
    d.move(["wheel_r", "tyre_r"], axis=(0, 1, 0), origin=p3(REAR), angle="SPIN")
    d.move(["wheel_f", "tyre_f"], axis=(0, 1, 0), origin=p3(FRONT), angle="SPIN")
    d.move(["crank"], axis=(0, 1, 0), origin=p3(BB), angle="CRANK")
    d.move(["steering", "wheel_f", "tyre_f", "bearing_fl", "bearing_fr"], axis=list(HEAD_AX), origin=p3(H_BOT), angle="STEER")
    # leaning on the kickstand: everything turned LEAN about the tyres' line on the ground
    d.move(d.bodies(), axis=(1, 0, 0), origin=(0.0, LEAN_Y, 0.0), angle=LEAN)


SC = scdesign.build_once(design)
parts = scraft.parts(SC, SPIN=f"{float(SPIN)} deg", CRANK=f"{float(CRANK)} deg", STEER=f"{float(STEER)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"wheelbase_mm": FRONT[0] - REAR[0], "bb_height_mm": BB[1], "crank_mm": CRANK_L, "wheel_mm": 2 * R_WHEEL}
INTENT = "styled"
MOTION = [{"param": "SPIN", "range": [0.0, 45.0], "steps": 3, "unit": "deg"},
          {"param": "CRANK", "range": [0.0, 180.0], "steps": 4, "unit": "deg"}]
#   (STEER is a joint, swept for clearance, not a MOTION pose: turned, the fixed frame lifts the front tyre off the
#    ground - a real bike drops onto it - so the stance check at a steered pose would judge a bike that cannot exist)
JOINTS = [{"name": "rear", "part": "wheel_r", "axis": [lean(p3(REAR)), lean((0, 1, 0), False)], "range": [0, 360], "carry": ["tyre_r"]},
          {"name": "steer", "part": "steering", "axis": [lean(p3(H_BOT)), lean(HEAD_AX, False)], "range": [-10, 10],
           "carry": ["wheel_f", "tyre_f", "bearing_fl", "bearing_fr"]},
          {"name": "front", "part": "wheel_f", "axis": [lean(p3(FRONT)), lean((0, 1, 0), False)], "range": [0, 360], "carry": ["tyre_f"]},
          {"name": "crank", "part": "crank", "axis": [lean(p3(BB)), lean((0, 1, 0), False)], "range": [0, 360]}]
MATERIALS = {**{f"bearing_{w}{s}": "steel ball bearing" for w in "rf" for s in "lr"}, "frame": "steel, gloss paint", "steering": "steel, gloss paint", "wheel_r": "aluminium", "wheel_f": "aluminium",
             "tyre_r": "rubber", "tyre_f": "rubber", "crank": "aluminium", "saddle": "leather"}
JOINS = [*[[f"bearing_{w}{s}", "frame" if w == "r" else "steering", "pressed on the axle"] for w in "rf" for s in "lr"],
         *[[f"bearing_{w}{s}", f"wheel_{w}", "in the hub"] for w in "rf" for s in "lr"], ["wheel_r", "frame", "on the axle"], ["tyre_r", "wheel_r", "on the rim"], ["wheel_f", "steering", "on the axle"],
         ["tyre_f", "wheel_f", "on the rim"], ["steering", "frame", "headset bearings"], ["crank", "frame", "bottom bracket"],
         ["saddle", "frame", "clamped on the post"]]
SUPPORT = {"feet": ["tyre_r", "tyre_f", "frame"], "margin": 5}
COLORS = {**{f"bearing_{w}{s}": "#909090" for w in "rf" for s in "lr"}, "frame": "#1f5f8b", "steering": "#1f5f8b", "wheel_r": "#c8c8c8", "wheel_f": "#c8c8c8", "tyre_r": "#181818",
          "tyre_f": "#181818", "crank": "#b0b0b0", "saddle": "#2a2a2a"}
result = Compound(children=list(parts.values()))
