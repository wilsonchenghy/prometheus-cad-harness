# DESIGN SPEC: QUADCOPTER - a camera quadcopter, sculpted natively in SolidCraft (freeform: the body lofted along X
# through superellipse sections, four arms lofted out through ellipses on planes square to each arm to the motor pods,
# legs under the pods; props of two NACA blades each, twisted from root to tip, spinning in opposite pairs; a camera
# ball under the nose tilting on pins in a yoke; the inline design below is built once into a .sc a person opens and
# edits; the harness checks it like any program).
# Must do:
#   - a 300 mm (motor to motor, diagonal ~424 mm) frame, 5-inch-class 128 mm props;
#   - the props turn freely (clear of each other, the arms and the body), the camera tilts -20..60 deg;
#   - stand on its four legs, stable; the camera clear of the ground.
# Build: the body a loft of 5 superellipse sections; each arm a loft of 2 ellipses from inside the body to inside its
#   pod; the pods cylinders, the legs cylinders down to the ground; each prop a hub and two blades lofted through
#   NACA 4412 sections (twist 26 -> 11 deg), the second the first turned half round; the yoke a top plate and two
#   cheeks with a pin through the camera ball's bore, the lens on the ball.
# World: Z up from the ground, X forward (the camera's side), motors at +-45 / +-135 deg.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

ZB = 60.0                                      # the body's / arms' centre height
ARM_R = 150.0                                  # the motors' radius from the centre
POD = (14.0, ZB - 12.0, ZB + 10.0)             # motor pod: radius, bottom, top
HUB = (8.0, 12.0)                              # prop hub: radius, height
PROP_R = 64.0
CAM = (70.0, 28.0, 14.0)                       # camera ball: x, z, radius
PROP = 0.0                                     # deg (MOTION)
TILT = 0.0                                     # deg (MOTION)
MOTORS = [(ARM_R * math.cos(a), ARM_R * math.sin(a), sgn) for a, sgn in
          ((math.radians(45.0), 1), (math.radians(135.0), -1), (math.radians(225.0), 1), (math.radians(315.0), -1))]


def super_rect(a, b, n=16, p=3.0):
    out = []
    for k in range(n):
        t = 2 * math.pi * k / n
        c, s = math.cos(t), math.sin(t)
        out.append((a * math.copysign(abs(c) ** (2 / p), c), b * math.copysign(abs(s) ** (2 / p), s)))
    return out


def design(d):
    d.param("PROP", "0 deg", comment="the props' turn (MOTION)")
    d.param("TILT", "0 deg", comment="the camera's tilt, down positive (MOTION)")
    yz = lambda x, z: {"origin": [x, 0.0, z], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    d.loft("frame", [(yz(x, ZB + dz), ("spline", super_rect(a, b))) for x, a, b, dz in
                     ((-85.0, 16.0, 10.0, 2.0), (-45.0, 28.0, 16.0, 1.0), (15.0, 30.0, 17.0, 0.0), (65.0, 22.0, 13.0, -1.0),
                      (95.0, 10.0, 7.0, -2.0))])
    for mx, my, _ in MOTORS:
        u = (mx / ARM_R, my / ARM_R)
        pl = lambda r: {"origin": [r * u[0], r * u[1], ZB], "x_dir": [-u[1], u[0], 0.0], "y_dir": [0.0, 0.0, 1.0]}
        d.fuse("frame", d.loft(None, [(pl(15.0), ("ellipse", 13.0, 8.0)), (pl(ARM_R - 4.0), ("ellipse", 8.0, 6.0))]))
        d.fuse("frame", d.cylinder(None, POD[0], POD[2] - POD[1], (mx, my, POD[1])))
        d.fuse("frame", d.cylinder(None, 3.5, POD[1] + 1.0, (mx, my, 0.0)))                  # the leg
    # the props: a hub on each pod, two twisted NACA blades
    for k, (mx, my, sgn) in enumerate(MOTORS):
        n = f"prop_{k + 1}"
        zc = POD[2] + HUB[1] / 2
        d.cylinder(n, HUB[0], HUB[1], (mx, my, POD[2]))
        secs = []
        for r, chord, beta in ((6.0, 18.0, 26.0), (20.0, 22.0, 22.0), (40.0, 18.0, 16.0), (PROP_R, 9.0, 11.0)):
            b = math.radians(beta) * sgn
            secs.append(({"origin": [mx + r, my, zc], "x_dir": [0.0, math.cos(b), math.sin(b)],
                          "y_dir": [0.0, -math.sin(b), math.cos(b)]}, ("airfoil", "4412", chord, 0.35)))
        blade = d.loft(None, secs)
        other = d.copy(blade, d.tmp("blade"))
        d.move([other], axis=(0, 0, 1), origin=(mx, my, 0.0), angle=180.0)
        d.fuse(n, blade, other)
        d.move([n], axis=(0, 0, 1), origin=(mx, my, 0.0), angle="PROP" if sgn > 0 else "-PROP")
    # the camera: a yoke under the nose (fused to the frame), the ball on a pin through its bore, the lens on it
    x, z, r = CAM
    d.fuse("frame", d.box_corner(None, (16.0, 38.0, 6.0), (x - 8.0, -19.0, z + 17.0)))       # the top plate
    for sy in (-1, 1):
        d.fuse("frame", d.box_corner(None, (12.0, 3.0, 31.0), (x - 6.0, 15.0 if sy > 0 else -18.0, z - 13.0)))
    d.fuse("frame", d.cylinder(None, 3.0, 36.0, (x, -18.0, z), axis="Y"))                    # the pin
    d.sphere("camera", r, (x, 0.0, z))
    d.fuse("camera", d.cylinder(None, 6.5, 8.0, (x + r - 2.0, 0.0, z), axis="X"))             # the lens
    d.cut("camera", d.cylinder(None, 3.0, 36.0, (x, -18.0, z), axis="Y"))                    # the pin's bore
    d.move(["camera"], axis=(0, 1, 0), origin=(x, 0.0, z), angle="TILT")


SC = scdesign.build_once(design)
parts = scraft.parts(SC, PROP=f"{float(PROP)} deg", TILT=f"{float(TILT)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"diagonal_mm": round(2 * ARM_R, 1), "prop_mm": 2 * PROP_R,
           "prop_gap_mm": round(2 * ARM_R * math.sin(math.radians(45.0)) - 2 * PROP_R, 1)}
REQUIRE = [{"output": "prop_gap_mm", "min": 20.0, "why": "neighbouring props clear of each other"}]
INTENT = "styled"
MOTION = [{"param": "PROP", "range": [0.0, 180.0], "steps": 4, "unit": "deg"},
          {"param": "TILT", "range": [-20.0, 60.0], "steps": 3, "unit": "deg"}]
JOINTS = [*[{"name": f"motor_{k + 1}", "part": f"prop_{k + 1}", "axis": [[mx, my, 0], [0, 0, sg]], "range": [0, 360]}
            for k, (mx, my, sg) in enumerate(MOTORS)],
          {"name": "tilt", "part": "camera", "axis": [[CAM[0], 0, CAM[1]], [0, 1, 0]], "range": [-20, 60]}]
MATERIALS = {"frame": "PA12-CF", **{f"prop_{k + 1}": "PC" for k in range(4)}, "camera": "ABS"}
JOINS = [*[[f"prop_{k + 1}", "frame", "on its motor"] for k in range(4)], ["camera", "frame", "on its gimbal pin"]]
SUPPORT = {"feet": ["frame"], "margin": 15}
COLORS = {"frame": "#2a2d31", **{f"prop_{k + 1}": ("#e05a2a" if k < 2 else "#e8e8e8") for k in range(4)},
          "camera": "#16181a"}
result = Compound(children=list(parts.values()))
