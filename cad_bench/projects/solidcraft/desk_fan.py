# DESIGN SPEC: DESK_FAN - an oscillating desk fan, sculpted natively in SolidCraft (freeform: a lofted base, the
# motor head lofted along its axis, three wide blades lofted through twisted NACA sections, a wire guard - a band and
# 24 wires curved over the blades front and back - on the head; the head tilts on pins in a yoke that oscillates on
# the pole; the inline design below is built once into a .sc a person opens and edits; the harness checks it like
# any program).
# Must do:
#   - a 240 mm rotor in a 264 mm guard, its axis ~340 mm up;
#   - the rotor spins, the head oscillates +-40 deg and tilts -20..25 deg, nothing touching;
#   - stand on its base at every pose.
# Build: the base a loft of 4 circles with the pole; the yoke a neck on the pole, a cross plate and two cheeks with
#   the tilt pin; the head a loft of 5 circles along X with the pin's bore; the rotor a hub and three blades lofted
#   through NACA 4406 sections (twist 32 -> 14 deg); the guard a band round the blades, a badge in front, 12 wires
#   from it to the band's front edge and 12 from the band's back edge into the head (cut to it); the pin at the head's
#   back, so the guard stays clear of the cheeks at every tilt.
# World: Z up, X the fan's axis (blowing toward +X), the pole on Z.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

POLE = (12.0, 24.0, 262.0)                    # radius, bottom, top
POLE_X = -70.0                                # the pole 70 mm behind the pin: tilted down, the guard's rim clears it
PIN_Z = 355.0                                 # the tilt pin's height (the head's axis)
PIN_X = -40.0                                 # the pin at the head's back: the guard stays clear of the cheeks
HEAD = [(-70.0, 18.0), (-50.0, 40.0), (0.0, 48.0), (30.0, 44.0), (40.0, 30.0)]   # x, radius
ROTOR_X, HUB_R = 50.0, 16.0
BLADE_R = 120.0
GUARD = (130.0, 22.0, 72.0)                   # band radius (inner), back x, front x
SPIN = 0.0                                    # deg (MOTION)
OSC = 0.0                                     # deg (MOTION)
TILT = 0.0                                    # deg (MOTION)


def design(d):
    for p in ("SPIN", "OSC", "TILT"):
        d.param(p, "0 deg", comment=f"{p.lower()} (MOTION)")
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    yz = lambda x: {"origin": [x, 0.0, PIN_Z], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    # the base and pole
    d.loft("base", [(xy(z), ("circle", POLE_X, 0.0, r)) for z, r in ((0.0, 90.0), (6.0, 92.0), (18.0, 80.0), (POLE[1], 50.0))])
    d.fuse("base", d.cylinder(None, POLE[0], POLE[2] - POLE[1] + 1.0, (POLE_X, 0.0, POLE[1] - 1.0)))
    # the yoke: the neck on the pole, a cross plate, two cheeks, the pin
    d.cylinder("yoke", POLE[0], 18.0, (POLE_X, 0.0, POLE[2]))
    d.fuse("yoke", d.box_corner(None, (PIN_X + 15.0 - (POLE_X - 15.0), 124.0, 10.0), (POLE_X - 15.0, -62.0, POLE[2] + 18.0)))
    for sy in (-1, 1):
        d.fuse("yoke", d.box_corner(None, (20.0, 6.0, PIN_Z + 12.0 - POLE[2] - 18.0), (PIN_X - 10.0, 52.0 if sy > 0 else -58.0,
                                                                                     POLE[2] + 18.0)))
    d.fuse("yoke", d.cylinder(None, 5.0, 116.0, (PIN_X, -58.0, PIN_Z), axis="Y"))
    # the head: lofted along X, the pin's bore through it
    d.loft("head", [(yz(x), r) for x, r in HEAD])
    d.cut("head", d.cylinder(None, 5.0, 116.0, (PIN_X, -58.0, PIN_Z), axis="Y"))
    # the rotor: a hub and three twisted blades
    d.cylinder("rotor", HUB_R, 20.0, (HEAD[-1][0], 0.0, PIN_Z), axis="X")
    for k in range(3):
        ph = 2 * math.pi * k / 3
        u = (0.0, math.cos(ph), math.sin(ph))
        v = (0.0, -math.sin(ph), math.cos(ph))
        secs = []
        for r, chord, beta in ((14.0, 30.0, 32.0), (60.0, 72.0, 24.0), (95.0, 70.0, 18.0), (BLADE_R, 40.0, 14.0)):
            b = math.radians(beta)
            ch = [math.cos(b) * v[i] + math.sin(b) * (1.0 if i == 0 else 0.0) for i in range(3)]
            th = [-math.sin(b) * v[i] + math.cos(b) * (1.0 if i == 0 else 0.0) for i in range(3)]
            secs.append(({"origin": [ROTOR_X, r * u[1], PIN_Z + r * u[2]], "x_dir": ch, "y_dir": th},
                         ("airfoil", "4406", chord, 0.4)))
        d.fuse("rotor", d.loft(None, secs))
    # the guard: a band, the badge, 12 wires over the front, 12 behind into the head
    R, xb, xf = GUARD
    d.cylinder("guard", R + 3.0, xf - xb, (xb, 0.0, PIN_Z), axis="X")
    d.cut("guard", d.cylinder(None, R, xf - xb + 2.0, (xb - 1.0, 0.0, PIN_Z), axis="X"))
    d.fuse("guard", d.cylinder(None, 22.0, 4.0, (xf + 6.0, 0.0, PIN_Z), axis="X"))
    for k in range(12):
        a = 2 * math.pi * (k + 0.5) / 12
        c, s = math.cos(a), math.sin(a)
        p = lambda x, r: (x, r * c, PIN_Z + r * s)
        d.fuse("guard", d.pipe3d(None, [p(xf + 8.0, 18.0), p(xf + 7.0, 70.0), p(xf + 3.0, 112.0), p(xf - 1.5, R + 1.5)], 3.0))
        d.fuse("guard", d.pipe3d(None, [p(xb + 1.5, R + 1.5), p(xb + 5.0, 95.0), p(xb + 8.0, 60.0), p(xb + 12.0, 36.0)], 3.0))
    d.cut("guard", "head", keep_tools=True)
    # the motion, innermost first: spin, tilt (head, rotor, guard about the pin), oscillate (with the yoke)
    d.move(["rotor"], axis=(1, 0, 0), origin=(0.0, 0.0, PIN_Z), angle="SPIN")
    head = ["head", "rotor", "guard"]
    d.move(head, axis=(0, -1, 0), origin=(PIN_X, 0.0, PIN_Z), angle="TILT")
    d.move(head + ["yoke"], axis=(0, 0, 1), origin=(POLE_X, 0.0, 0.0), angle="OSC")


SC = scdesign.build_once(design)
parts = scraft.parts(SC, SPIN=f"{float(SPIN)} deg", OSC=f"{float(OSC)} deg", TILT=f"{float(TILT)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"rotor_mm": 2 * BLADE_R, "guard_mm": 2 * (GUARD[0] + 3.0), "axis_height_mm": PIN_Z,
           "tip_clearance_mm": GUARD[0] - BLADE_R}
REQUIRE = [{"output": "tip_clearance_mm", "min": 5.0, "why": "the blade tips clear the band"}]
INTENT = "styled"
MOTION = [{"param": "SPIN", "range": [0.0, 120.0], "steps": 4, "unit": "deg"},
          {"param": "OSC", "range": [-40.0, 40.0], "steps": 3, "unit": "deg"},
          {"param": "TILT", "range": [-20.0, 25.0], "steps": 3, "unit": "deg"}]
JOINTS = [{"name": "osc", "part": "yoke", "axis": [[POLE_X, 0, 0], [0, 0, 1]], "range": [-40, 40], "carry": ["head", "rotor", "guard"]},
          {"name": "tilt", "part": "head", "axis": [[PIN_X, 0, PIN_Z], [0, -1, 0]], "range": [-20, 25], "carry": ["rotor", "guard"]},
          {"name": "spin", "part": "rotor", "axis": [[0, 0, PIN_Z], [1, 0, 0]], "range": [0, 360]}]
MATERIALS = {"base": "ABS, steel-weighted", "yoke": "ABS", "head": "ABS", "rotor": "PP", "guard": "steel wire, white powder coat"}
JOINS = [["yoke", "base", "on the pole, turning"], ["head", "yoke", "on its pin"], ["rotor", "head", "on the motor shaft"],
         ["guard", "head", "clipped on"]]
SUPPORT = {"feet": ["base"], "margin": 10}
MASSES = {"base": 2500.0}                     # g: the base weighted (a steel plate inside), the head over its front
COLORS = {"base": "#f0f0ec", "yoke": "#f0f0ec", "head": "#f0f0ec", "rotor": "#7fb3d5", "guard": "#e8e8e4"}
result = Compound(children=list(parts.values()))
