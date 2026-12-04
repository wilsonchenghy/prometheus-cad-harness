# DESIGN SPEC: ROBOT_HEAD - a humanoid robot's head on a two-axis neck, sculpted natively in SolidCraft (freeform:
# the shell a hollow loft through head-shaped spline slices, a flush tinted visor cut from the shell's own surface,
# ear pods lofted onto its sides; the inline design below is built once into a .sc a person opens and edits; the
# harness checks it like any program).
# Must do:
#   - an adult-sized head (~250 x 210 x 225 mm), a 3 mm PA12 shell open at the neck;
#   - a stereo camera behind a flush visor band ~150 x 60 mm, held on a mast from the neck mount;
#   - look left / right (YAW +-60 deg) and up / down (PITCH -20 .. +25 deg) on a turntable and a pitch yoke without
#     the shell touching the neck, the yoke or the torso collar at any combination.
# Build: the shell hollow_loft (open at the bottom) through 9 slices; the visor the shell's wall inside a rounded slot
#   (lofted through the front), cut from the shell as its own part; the ear pods lofts of ellipses fused on and their
#   joins rounded; inside, a floor ring on a column down to the pitch hub, and a mast up to the camera. Below, the
#   torso collar (fixed), the yaw turntable with the yoke's cheeks, the pitch hub between them.
# World: Z up, the face toward +X; the pitch axis along Y through (0, 0, PITCH_Z), the yaw axis Z.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

YAW = 0.0                                    # deg (MOTION, and the design's parameters)
PITCH = 0.0
SL = [(0.0, 104.0, 86.0, 6.0), (30.0, 120.0, 100.0, 5.0), (90.0, 127.0, 106.0, 2.0), (150.0, 121.0, 103.0, -2.0),
      (190.0, 99.0, 87.0, -4.0), (212.0, 62.0, 55.0, -4.0), (220.0, 28.0, 25.0, -4.0), (223.5, 9.0, 8.0, -4.0)]
TOP = 225.0
WALL = 3.0
VISOR = (75.0, 30.0, 125.0)                  # half width (y), half height (z), centre z
PITCH_Z = -24.0                              # the pitch axis height (below the shell's rim)
COLLAR = (48.0, -110.0, -70.0)               # torso collar: radius, bottom, top
TT = (44.0, 6.0)                             # yaw turntable: radius, thickness (on the collar)
CHEEK = (10.0, 30.0, 6.0)                    # yoke cheeks: x half, z height, y thickness; at y = +-(HUB_L / 2 + 1)
HUB_R, HUB_L = 9.0, 50.0


def outline(a, b, xc, grow=0.0, n=24, e=2.1):
    pts = []
    for k in range(n):
        t = 2 * math.pi * k / n
        c, s = math.cos(t), math.sin(t)
        pts.append((xc + (a + grow) * math.copysign(abs(c) ** (2 / e), c), (b + grow) * math.copysign(abs(s) ** (2 / e), s)))
    return pts


def slot(w, h, n=20):
    """the visor band's outline in the YZ plane (y, z): a rounded slot"""
    return [(w * math.copysign(abs(math.cos(t)) ** 0.4, math.cos(t)),
             VISOR[2] + h * math.copysign(abs(math.sin(t)) ** 0.8, math.sin(t))) for t in [2 * math.pi * k / n for k in range(n)]]


def design(d):
    d.param("YAW", "0 deg", comment="the head turned left (+) / right (MOTION)")
    d.param("PITCH", "0 deg", comment="the head tipped up (+) / down (MOTION)")
    yz = lambda x: {"origin": [x, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    xz = lambda y: {"origin": [0.0, y, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.hollow_loft("shell", [(z, outline(a, b, xc)) for z, a, b, xc in SL], WALL, open_end="bottom")
    d.run("solid.dome", face=[SL[-1][3], 0.0, SL[-1][0]], height=TOP - SL[-1][0], body="shell")
    # ear pods: lofts of ellipses out of the sides, joined and rounded
    for s in (-1, 1):
        yb = 106.0 - 8.0
        pod = d.loft(None, [({"origin": [-6.0, s * yb, 110.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]},
                             ("ellipse", 34.0, 28.0)),
                            ({"origin": [-6.0, s * (yb + 16.0), 110.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]},
                             ("ellipse", 26.0, 21.0)),
                            ({"origin": [-6.0, s * (yb + 20.0), 110.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]},
                             ("ellipse", 18.0, 14.0))])
        d.fuse("shell", pod)
    # the visor: the shell's own wall inside a slot through the front, made its own part
    band = d.loft(None, [(yz(30.0), ("spline", slot(*VISOR[:2]))), (yz(200.0), ("spline", slot(*VISOR[:2])))])
    d.copy("shell", "visor")
    d.intersect("visor", band)
    band2 = d.loft(None, [(yz(30.0), ("spline", slot(*VISOR[:2]))), (yz(200.0), ("spline", slot(*VISOR[:2])))])
    d.cut("shell", band2)
    # inside: the neck mount - a floor ring in the shell's mouth, a column down to the pitch hub, a mast to the camera
    zf = 0.0                                           # the floor disc z 0 .. 4, against the shell's sides at its
    #   bottom slice (where the inner outline is exact: between slices the smooth loft bulges past a straight line)
    b_in = SL[0][2] + (SL[1][2] - SL[0][2]) * zf / SL[1][0] - WALL
    xc = SL[0][3] + (SL[1][3] - SL[0][3]) * zf / SL[1][0]
    mount = d.cylinder("neck_mount", b_in - 0.15, 4.0, (xc, 0.0, zf))
    d.fuse(mount, d.cylinder(None, 14.0, zf + 1.0 - PITCH_Z, (0.0, 0.0, PITCH_Z)))            # the column
    d.fuse(mount, d.cyl_y(None, HUB_R, -HUB_L / 2, HUB_L / 2, 0.0, PITCH_Z))                  # the pitch hub
    d.fuse(mount, d.box_corner(None, (12.0, 30.0, VISOR[2] - 14.0 - zf), (40.0, -15.0, zf + 3.0)))   # the mast
    d.box_corner("camera", (22.0, 90.0, 26.0), (52.0, -45.0, VISOR[2] - 13.0))                  # stereo camera bar
    # below: the torso collar, the yaw turntable and the yoke's cheeks
    d.cylinder("collar", COLLAR[0], COLLAR[2] - COLLAR[1], (0.0, 0.0, COLLAR[1]))
    tt = d.cylinder("turntable", TT[0], TT[1], (0.0, 0.0, COLLAR[2]))
    for s in (-1, 1):
        y0 = s * (HUB_L / 2 + 0.3) if s > 0 else -(HUB_L / 2 + 0.3) - CHEEK[2]
        d.fuse(tt, d.box_corner(None, (2 * CHEEK[0] + 8.0, CHEEK[2], PITCH_Z + HUB_R + 6.0 - COLLAR[2] - TT[1]),
                                (-CHEEK[0] - 4.0, y0, COLLAR[2] + TT[1] - 0.5)))
    head = ["shell", "visor", "neck_mount", "camera"]
    d.move(head, axis=(0, -1, 0), origin=(0.0, 0.0, PITCH_Z), angle="PITCH")
    d.move(head + ["turntable"], axis=(0, 0, 1), origin=(0.0, 0.0, 0.0), angle="YAW")


SC = scdesign.build_once(design)
parts = scraft.parts(SC, YAW=f"{float(YAW)} deg", PITCH=f"{float(PITCH)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"yaw_deg": YAW, "pitch_deg": PITCH, "visor_w_mm": 2 * VISOR[0], "visor_h_mm": 2 * VISOR[1]}
MOTION = [{"param": "YAW", "range": [-60.0, 60.0], "steps": 4, "unit": "deg"},
          {"param": "PITCH", "range": [-20.0, 25.0], "steps": 4, "unit": "deg"}]
JOINTS = [{"name": "yaw", "part": "turntable", "axis": [[0, 0, 0], [0, 0, 1]], "range": [-60, 60],
           "carry": ["shell", "visor", "neck_mount", "camera"]},
          {"name": "pitch", "part": "neck_mount", "axis": [[0, 0, PITCH_Z], [0, -1, 0]], "range": [-20, 25],
           "carry": ["shell", "visor", "camera"]}]
INTENT = "styled"
MATERIALS = {"shell": "PA12", "visor": "polycarbonate, smoked", "neck_mount": "PA12", "camera": "ABS",
             "collar": "aluminium", "turntable": "aluminium"}
JOINS = [["visor", "shell", "glued in its frame"], ["neck_mount", "shell", "screwed (4 x M3 into the floor ribs)"],
         ["camera", "neck_mount", "screwed to the mast"], ["neck_mount", "turntable", "pivot (pitch, the hub in the cheeks)"],
         ["turntable", "collar", "pivot (yaw bearing)"]]
COLORS = {"shell": "#d9d9d6", "visor": "#1d2026", "neck_mount": "#5a5f66", "camera": "#2b2b2b", "collar": "#3c4048",
          "turntable": "#7a7f88"}
result = Compound(children=list(parts.values()))
