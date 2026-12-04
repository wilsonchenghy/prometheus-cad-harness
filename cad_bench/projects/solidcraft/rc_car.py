# DESIGN SPEC: RC_CAR - a 1:10 touring RC car (body shell, tray, four wheels, front steering), the body sculpted
# natively in SolidCraft (freeform: a shell lofted along X through spline sections - nose, bonnet, cabin bubble,
# rear deck, tail - hollow and open beneath; the inline design below is built once into a .sc a person opens and
# edits; the harness checks it like any program).
# Must do:
#   - a 1:10 touring body: ~420 mm long, ~190 mm wide, a 260 mm wheelbase, a 160 mm track;
#   - steer the front wheels +-25 deg about their kingpins without touching the body or the tray;
#   - the body a 1.5 mm PETG shell sitting on the tray's rim; the wheels 66 mm, tyre on a rim.
# Build: the body hollow_loft (axis X, closed) through 9 sections (a rounded box per station: width, floor, roof,
#   how square), then everything below the tray's top cut away (the body opens beneath); the tray the outer body's own
#   footprint 6 mm thick under it (the body's rim lands on it exactly); the arches cut as the swept envelope of each
#   front wheel steered every 5 deg (a fixed round arch would clip a steered tyre's corners) and a plain arch at the
#   back; each wheel a tyre and a rim on an axle stub, the front pair turned by STEER about their kingpins.
# World: X back (the nose at x = 0), Y to the right, Z up; the ground at z = 0.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

STEER = 0.0                                  # deg, the front wheels steered (MOTION)
# stations: x, half width, floor z, roof z, squareness (1: ellipse .. 2.5: boxy)
ST = [(-8.0, 16.0, 36.0, 48.0, 1.3), (0.0, 40.0, 30.0, 52.0, 1.6), (28.0, 78.0, 26.0, 66.0, 2.2), (80.0, 94.0, 24.0, 76.0, 2.6),
      (150.0, 95.0, 24.0, 82.0, 2.6), (190.0, 92.0, 24.0, 118.0, 2.2), (250.0, 88.0, 24.0, 126.0, 2.0),
      (310.0, 92.0, 24.0, 96.0, 2.4), (380.0, 94.0, 24.0, 88.0, 2.6), (420.0, 80.0, 28.0, 80.0, 2.2)]
WALL = 1.5
TRAY_Z, TRAY_T = 22.0, 6.0                   # the tray's slab (z, thickness): the body's form there becomes the
#   tray (from the form's floor at 24 to 28), the body cut away below 28 sits on it
WHEEL_R, WHEEL_W, RIM_R = 33.0, 26.0, 24.0
AXLES = (80.0, 340.0)                        # front, rear axle x
TRACK = 160.0
KINGPIN_IN = 25.0                            # the kingpin inboard of the wheel's centre plane
POST_R, EYE_R, UP_Z = 5.0, 8.0, 44.0          # kingpin post, the knuckle's eye round it, their top
TOP_T = TRAY_Z + TRAY_T                      # the tray's top (28): the body's rim, the posts' and uprights' foot
ARCH_GAP = 4.0


def section(hw, z0, z1, e, n=24):
    """a station's outline in its YZ plane (y, z): a superellipse box from the floor z0 to the roof z1"""
    zc, hh = (z0 + z1) / 2, (z1 - z0) / 2
    pts = []
    for k in range(n):
        t = 2 * math.pi * k / n
        c, s = math.cos(t), math.sin(t)
        pts.append((hw * math.copysign(abs(c) ** (2 / (2 * e)), c), zc + hh * math.copysign(abs(s) ** (2 / (2 * e)), s)))
    return pts


def wheel_pos(front, side):
    return (AXLES[0] if front else AXLES[1], side * TRACK / 2, WHEEL_R)


def design(d):
    d.param("STEER", "0 deg", comment="the front wheels steered (MOTION)")
    secs = [(x, section(hw, z0, z1, e)) for x, hw, z0, z1, e in ST]
    d.hollow_loft("body", secs, WALL, open_end=None, axis="x")
    yz = lambda x: {"origin": [x, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    outer = d.loft(None, [(yz(x), ("spline", pts)) for x, pts in secs])        # the outer form again, for the tray
    slab = d.box_corner(None, (500.0, 300.0, TRAY_T), (-40.0, -150.0, TRAY_Z))
    d.intersect(outer, slab)
    d.rename(outer, "tray")
    d.cut("body", d.box_corner(None, (500.0, 300.0, TOP_T + 1.0), (-40.0, -150.0, -1.0)))    # open beneath (its floor gone)
    # arches: a plain round arch over each rear wheel, a slot over each front one as long as the steered tyre
    # sweeps (a cut every 5 deg of the steered wheel left a sawtooth edge in the body's side; one round arch that
    # big notched the bonnet); the motion check proves they clear
    for side in (-1, 1):
        for front in (True, False):
            x, y, z = wheel_pos(front, side)
            r = WHEEL_R + ARCH_GAP
            y0, y1 = sorted((y - side * (WHEEL_W / 2 + 8.0), y + side * 60.0))
            g = d.cyl_y(None, r, y0, y1, x, z)
            if front:                                       # a slot: the steered tyre moves fore and aft (its centre
                sw = KINGPIN_IN * math.sin(math.radians(STEER_MAX)) + WHEEL_W / 2 * math.sin(math.radians(STEER_MAX))
                d.fuse(g, d.cyl_y(None, r, y0, y1, x - sw, z), d.cyl_y(None, r, y0, y1, x + sw, z),
                       d.box_corner(None, (2 * sw, y1 - y0, r), (x - sw, y0, z)))   #  by 10.6, its corners by 5.5 more)
            d.cut("body", g, keep_tools=not front)
            if not front:
                d.cut("tray", g)
                continue
            for a in range(-STEER_MAX, STEER_MAX + 1, 5):   # the tray (hidden under the body): the steered tyre's
                t = d.cyl_y(None, WHEEL_R + 2.0, y - (WHEEL_W / 2 + 2.0), y + WHEEL_W / 2 + 2.0, x, z)   # swept
                if a:                                        # envelope, so the kingpin posts keep their footing
                    d.move([t], axis=(0, 0, 1), origin=(x, y - side * KINGPIN_IN, 0.0), angle=float(a))
                d.cut("tray", t)
    # wheels: a tyre and a rim each, the front pair steered about their kingpins
    for side in (-1, 1):
        for front in (True, False):
            x, y, z = wheel_pos(front, side)
            tag = f"{'f' if front else 'r'}{'r' if side > 0 else 'l'}"
            tyre = d.cyl_y(f"tyre_{tag}", WHEEL_R, y - WHEEL_W / 2, y + WHEEL_W / 2, x, z)
            d.cut(tyre, d.cyl_y(None, RIM_R, y - WHEEL_W, y + WHEEL_W, x, z))
            rim = d.cyl_y(f"rim_{tag}", RIM_R, y - WHEEL_W / 2, y + WHEEL_W / 2, x, z)
            d.cut(rim, d.cyl_y(None, RIM_R - 3.0, y - WHEEL_W / 2 + 3.0, y + WHEEL_W, x, z) if side > 0 else
                  d.cyl_y(None, RIM_R - 3.0, y - WHEEL_W, y + WHEEL_W / 2 - 3.0, x, z))      # dished outboard
            yk = y - side * KINGPIN_IN                   # the kingpin (front) / upright (rear) line
            ye = yk + side * (POST_R + 0.2) if front else yk     # (front: it stops at the eye's bore, off the post)
            stub = d.cyl_y(None, 4.0, min(y - side * WHEEL_W / 2, ye), max(y - side * WHEEL_W / 2, ye), x, z)
            if front:                                    # a knuckle: the stub and an eye round the tray's post
                d.rename(stub, f"axle_{tag}")
                eye = d.cylinder(None, EYE_R, UP_Z - TOP_T, (x, yk, TOP_T))
                d.cut(eye, d.cylinder(None, POST_R + 0.15, UP_Z, (x, yk, TOP_T - 1.0)))
                d.fuse(f"axle_{tag}", eye)
                d.fuse("tray", d.cylinder(None, POST_R, UP_Z + 3.0 - TOP_T, (x, yk, TOP_T - 0.5)))     # the post
                d.move([f"tyre_{tag}", f"rim_{tag}", f"axle_{tag}"], axis=(0, 0, 1), origin=(x, yk, 0.0),
                       angle="STEER")
            else:                                        # rear: the stub fixed in an upright on the tray
                d.fuse("tray", d.box_corner(None, (16.0, 16.0, UP_Z - TOP_T + 0.5), (x - 8.0, yk - 8.0, TOP_T - 0.5)))
                d.fuse("tray", stub)


STEER_MAX = 25
SC = scdesign.build_once(design)
parts = scraft.parts(SC, STEER=f"{float(STEER)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"length_mm": ST[-1][0], "width_mm": 2 * max(hw for _, hw, *_ in ST), "wheelbase_mm": AXLES[1] - AXLES[0],
           "track_mm": TRACK, "steer_deg": STEER}
MOTION = [{"param": "STEER", "range": [-STEER_MAX, STEER_MAX], "steps": 4, "unit": "deg"}]
JOINTS = [{"name": f"steer_{s}", "part": f"tyre_f{s}", "axis": [[AXLES[0], sg * (TRACK / 2 - KINGPIN_IN), 0], [0, 0, 1]],
           "range": [-STEER_MAX, STEER_MAX], "carry": [f"rim_f{s}", f"axle_f{s}"]} for s, sg in (("r", 1), ("l", -1))]
INTENT = "styled"
WHEELS = [f"{p}_{a}{s}" for p in ("tyre", "rim") for a in "fr" for s in "lr"]
MATERIALS = {"body": "PETG", "tray": "PA12", **{f"tyre_{a}{s}": "TPU" for a in "fr" for s in "lr"},
             **{f"rim_{a}{s}": "PA12" for a in "fr" for s in "lr"}, **{f"axle_f{s}": "PA12" for s in "lr"}}
JOINS = [["body", "tray", "body clips"], *[[f"tyre_{a}{s}", f"rim_{a}{s}", "glued"] for a in "fr" for s in "lr"],
         *[[f"rim_f{s}", f"axle_f{s}", "hex hub, nut"] for s in "lr"], *[[f"rim_r{s}", "tray", "hex hub, nut"] for s in "lr"],
         *[[f"axle_f{s}", "tray", "pivot (kingpin)"] for s in "lr"]]
SUPPORT = {"feet": [f"tyre_{a}{s}" for a in "fr" for s in "lr"], "margin": 20}
COLORS = {"body": "#c8102e", "tray": "#2b2b2b", **{f"tyre_{a}{s}": "#1a1a1a" for a in "fr" for s in "lr"},
          **{f"rim_{a}{s}": "#c0c0c0" for a in "fr" for s in "lr"}, **{f"axle_f{s}": "#777777" for s in "lr"}}
result = Compound(children=list(parts.values()))
