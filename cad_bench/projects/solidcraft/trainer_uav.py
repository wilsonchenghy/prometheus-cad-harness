# DESIGN SPEC: TRAINER_UAV - a 1.2 m span fixed-wing trainer drone, sculpted natively in SolidCraft (freeform: a
# fuselage lofted through ellipse stations along four silhouette rails, a tapered, swept, dihedral wing and the tail
# surfaces lofted through NACA sections, a propeller lofted through twisted airfoil sections; the inline design below
# is built once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - a stable, docile trainer: wing aspect ratio >= 6, horizontal tail volume 0.35 .. 0.7, vertical 0.02 .. 0.05;
#   - a 10 x 4 inch-class tractor propeller (250 mm, 100 mm pitch) that clears the nose at every angle;
#   - the wing through a slot in the fuselage, the tail surfaces on its boom; printed / foam parts.
# Build: the fuselage lofted through 5 ellipse stations along top, bottom and side rails (the silhouettes), hollowed by
#   a cavity lofted through the stations a wall in; the wing one loft tip-root-tip through NACA 2412 sections; the
#   tailplane and fin through NACA 0010; the spinner a loft of circles; each blade a loft through 6 NACA 4412
#   sections, each turned to its radius's pitch angle, the second blade the first turned 180 deg; PROP turns them.
# World: X back (the nose at x = 0, flying toward -X), Y to the right wing, Z up.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

PROP = 0.0                                   # deg, the propeller's turn (MOTION)
ST = [(0.0, 22.0, 22.0, 0.0), (60.0, 40.0, 45.0, 5.0), (250.0, 55.0, 60.0, 8.0), (600.0, 40.0, 45.0, 10.0),
      (880.0, 8.0, 8.0, 20.0)]               # fuselage stations: x, half width, half height, centre z
WALL = 1.6
WING = {"code": "2412", "root": 220.0, "tip": 140.0, "x_le": 200.0, "sweep": 40.0, "span": 1200.0, "dihedral": 3.0,
        "z": 10.0}
HT = {"code": "0010", "root": 120.0, "tip": 85.0, "x_le": 740.0, "sweep": 25.0, "span": 380.0, "z": 18.0}
VT = {"code": "0010", "root": 140.0, "tip": 75.0, "x_le": 730.0, "sweep": 60.0, "height": 150.0}
PROP_R, PROP_X, PITCH = 125.0, -24.0, 100.0
SPIN_R = 21.0


def wing_sections():
    w = WING
    yt = w["span"] / 2
    zt = w["z"] + yt * math.tan(math.radians(w["dihedral"]))
    xz = lambda x, y, z: {"origin": [x, y, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    return [(xz(w["x_le"] + w["sweep"], -yt, zt), ("airfoil", w["code"], w["tip"])),
            (xz(w["x_le"], 0.0, w["z"]), ("airfoil", w["code"], w["root"])),
            (xz(w["x_le"] + w["sweep"], yt, zt), ("airfoil", w["code"], w["tip"]))]


def design(d):
    d.param("PROP", "0 deg", comment="the propeller's turn (MOTION)")
    yz = lambda x, z: {"origin": [x, 0.0, z], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    # fuselage: ellipse stations along the silhouette rails
    rails = [[(x, 0.0, z + b) for x, a, b, z in ST], [(x, 0.0, z - b) for x, a, b, z in ST],
             [(x, a, z) for x, a, b, z in ST], [(x, -a, z) for x, a, b, z in ST]]
    d.loft("fuselage", [(yz(x, z), ("ellipse", a, b)) for x, a, b, z in ST], rails=rails)
    inner = [(x, a - WALL, b - WALL, z) for x, a, b, z in ST[1:-1]]
    inner = [(ST[0][0] + WALL, ST[0][1] - WALL, ST[0][2] - WALL, ST[0][3])] + inner + \
            [(700.0, 0.8 * 28.6 - WALL, 0.8 * 31.8 - WALL, 13.0)]     # (inside the skin there: 28.6 x 31.8)
    irails = [[(x, 0.0, z + b) for x, a, b, z in inner], [(x, 0.0, z - b) for x, a, b, z in inner],
              [(x, a, z) for x, a, b, z in inner], [(x, -a, z) for x, a, b, z in inner]]
    #   (the cavity along rails too: lofted freely between the stations it bulged out through the railed skin)
    d.cut("fuselage", d.loft(None, [(yz(x, z), ("ellipse", a, b)) for x, a, b, z in inner], rails=irails))
    # wing (one piece through a slot) and the tail surfaces
    d.loft("wing", wing_sections())
    h = HT
    xz = lambda x, y, z: {"origin": [x, y, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.loft("tailplane", [(xz(h["x_le"] + h["sweep"], -h["span"] / 2, h["z"]), ("airfoil", h["code"], h["tip"])),
                         (xz(h["x_le"], 0.0, h["z"]), ("airfoil", h["code"], h["root"])),
                         (xz(h["x_le"] + h["sweep"], h["span"] / 2, h["z"]), ("airfoil", h["code"], h["tip"]))])
    v = VT
    xy = lambda x, z: {"origin": [x, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("fin", [(xy(v["x_le"], 15.0), ("airfoil", v["code"], v["root"])),
                   (xy(v["x_le"] + v["sweep"], 15.0 + v["height"]), ("airfoil", v["code"], v["tip"]))])
    d.cut("fin", "tailplane", keep_tools=True)                             # the fin notched over the tailplane
    d.cut("fuselage", "wing", "tailplane", "fin", keep_tools=True)         # their slots
    # spinner and propeller (turned by PROP about the X axis)
    d.loft("prop", [(yz(0.0, 0.0), ("ellipse", SPIN_R, SPIN_R)), (yz(-30.0, 0.0), ("ellipse", 15.0, 15.0)),
                    (yz(-46.0, 0.0), ("ellipse", 4.0, 4.0))])
    secs = []
    for r, c in ((14.0, 22.0), (35.0, 26.0), (60.0, 24.0), (85.0, 20.0), (108.0, 15.0), (PROP_R, 9.0)):
        b = math.atan2(PITCH, 2 * math.pi * r)                      # the pitch angle at this radius
        secs.append(({"origin": [PROP_X, 0.0, r], "x_dir": [math.sin(b), -math.cos(b), 0.0],
                      "y_dir": [math.cos(b), math.sin(b), 0.0]}, ("airfoil", "4412", c, 0.3)))
    blade = d.loft(None, secs)
    twin = d.copy(blade, d.tmp("blade"))
    d.move([twin], axis=(1, 0, 0), origin=(0, 0, 0), angle=180.0)
    d.fuse("prop", blade, twin)
    d.move(["prop"], axis=(1, 0, 0), origin=(0, 0, 0), angle="PROP")


SC = scdesign.build_once(design)
parts = scraft.parts(SC, PROP=f"{float(PROP)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
w, h, v = WING, HT, VT
S = (w["root"] + w["tip"]) / 2 * w["span"]                     # wing area, mm2
MAC = 2 / 3 * w["root"] * (1 + (t := w["tip"] / w["root"]) + t * t) / (1 + t)
AR = w["span"] ** 2 / S
S_H = (h["root"] + h["tip"]) / 2 * h["span"]
S_V = (v["root"] + v["tip"]) / 2 * v["height"]
X_W = w["x_le"] + w["sweep"] / 3 + 0.25 * MAC                    # the wing's quarter-MAC (roughly)
L_H = h["x_le"] + h["sweep"] / 3 + 0.25 * (h["root"] + h["tip"]) / 2 - X_W
L_V = v["x_le"] + v["sweep"] / 3 + 0.25 * (v["root"] + v["tip"]) / 2 - X_W
OUTPUTS = {"wing_area_dm2": round(S / 1e4, 2), "aspect_ratio": round(AR, 2), "tail_volume_h": round(S_H * L_H / (S * MAC), 3),
           "tail_volume_v": round(S_V * L_V / (S * w["span"]), 4), "prop_mm": 2 * PROP_R, "prop_deg": PROP}
REQUIRE = [{"output": "aspect_ratio", "min": 6.0, "why": "an efficient, docile wing"},
           {"output": "tail_volume_h", "min": 0.35, "max": 0.7, "why": "pitch-stable, not sluggish"},
           {"output": "tail_volume_v", "min": 0.02, "max": 0.05, "why": "yaw-stable"}]
MOTION = [{"param": "PROP", "range": [0.0, 180.0], "steps": 6, "unit": "deg"}]
JOINTS = [{"name": "prop", "part": "prop", "axis": [[0, 0, 0], [1, 0, 0]], "range": [0, 360]}]
INTENT = "styled"
MATERIALS = {"fuselage": "PETG", "wing": "EPO foam", "tailplane": "EPO foam", "fin": "EPO foam", "prop": "nylon"}
JOINS = [["wing", "fuselage", "slotted, banded"], ["tailplane", "fuselage", "slotted, glued"],
         ["fin", "fuselage", "slotted, glued"], ["prop", "fuselage", "on the motor shaft (spins)"]]
COLORS = {"fuselage": "#e8e8e8", "wing": "#f2a93b", "tailplane": "#f2a93b", "fin": "#f2a93b", "prop": "#222222"}
result = Compound(children=list(parts.values()))
