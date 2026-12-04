# DESIGN SPEC: TELESCOPE - a refractor on an alt-azimuth mount and tripod, built natively in SolidCraft (freeform: the
# tube a revolve - dew shield, objective cell, tube, focuser - with the diagonal and eyepiece; the fork mount turning
# in azimuth on the tripod head, the tube tilting in altitude between its arms on trunnions; the tripod's legs limbs
# splayed to the floor with a spreader; the inline design below is built once into a .sc a person opens and edits;
# the harness checks it like any program).
# Must do:
#   - an 80 mm refractor, 600 mm long, its altitude axis ~1.1 m up;
#   - the tube tilts 0..45 deg and the mount turns +-90 deg touching nothing (by 50 its underside meets the fork's base;
#     past 60 its back end reaches a leg); stable on three legs.
# Build: the tube a revolve of its profile laid along X, trunnion pins on its sides; the diagonal and eyepiece
#   cylinders at its back; the fork a base disc and two arms (boxes) with the trunnions' bores; the head a disc with
#   the azimuth bore; three leg limbs from the head to the floor, a spreader.
# World: Z up from the floor; the tube along X (the objective toward +X) at zero altitude.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

ALT_Z = 1100.0                                  # the altitude axis's height
TUBE = [(0.0, 0.0), (45.0, 0.0), (45.0, 140.0), (48.0, 145.0), (48.0, 165.0), (42.0, 170.0), (42.0, 560.0), (30.0, 570.0),
        (30.0, 600.0), (0.0, 600.0)]   # (r, along) from the objective's front back to the focuser
TUBE_X0 = 300.0                                 # the objective's front, ahead of the axis
FORK_HALF = 60.0                                # the arms' inner faces (|y|)
ALT = 0.0                                       # deg (MOTION)
AZ = 0.0                                        # deg (MOTION)


def design(d):
    d.param("ALT", "0 deg", comment="the tube's altitude (MOTION)")
    d.param("AZ", "0 deg", comment="the mount's azimuth (MOTION)")
    # the tube: revolved about Z then laid along -X from the objective (the objective forward at +X)
    d.revolve("tube", TUBE)
    d.locate(["tube"], (TUBE_X0, 0.0, ALT_Z), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0))
    for sy in (-1, 1):                          # the trunnions: from the tube's side out into the arms
        d.fuse("tube", d.cylinder(None, 8.0, FORK_HALF - 38.0 + 10.0, (0.0, 38.0 if sy > 0 else -(FORK_HALF + 10.0), ALT_Z),
                                  axis="Y"))   # (y 38 .. 70 each side)
    back = TUBE_X0 - TUBE[-1][1]
    d.fuse("tube", d.cylinder(None, 16.0, 40.0, (back + 20.0, 0.0, ALT_Z), axis="Z"))          # the diagonal
    d.fuse("tube", d.cylinder(None, 12.0, 45.0, (back + 20.0, 0.0, ALT_Z + 40.0), axis="Z"))   # the eyepiece
    # the fork: a base disc on the head, two arms with the trunnions' bores
    base_z = ALT_Z - 160.0
    d.cylinder("fork", 70.0, 14.0, (0.0, 0.0, base_z))
    for sy in (-1, 1):
        d.fuse("fork", d.box_corner(None, (50.0, 14.0, 176.0), (-25.0, FORK_HALF if sy > 0 else -FORK_HALF - 14.0, base_z)))
    d.cut("fork", d.cylinder(None, 8.0, 2 * FORK_HALF + 40.0, (0.0, -FORK_HALF - 20.0, ALT_Z), axis="Y"))
    d.fuse("fork", d.cylinder(None, 10.0, 30.0, (0.0, 0.0, base_z - 30.0)))                     # the azimuth spindle
    # the tripod head and legs
    head_z = base_z - 30.0
    d.cylinder("tripod", 60.0, 30.0, (0.0, 0.0, head_z - 30.0))
    d.cut("tripod", d.cylinder(None, 10.0, 40.0, (0.0, 0.0, head_z - 35.0)))
    for k in range(3):
        a = 2 * math.pi * k / 3 + math.pi / 6
        top = (45.0 * math.cos(a), 45.0 * math.sin(a), head_z - 15.0)
        foot = (480.0 * math.cos(a), 480.0 * math.sin(a), 12.0)
        mid = tuple((top[i] + foot[i]) / 2 for i in range(3))
        d.fuse("tripod", d.limb(None, [top, mid, foot], 16.0, 11.0, n=3))
        d.fuse("tripod", d.pipe3d(None, [(0.0, 0.0, mid[2] + 40.0), (mid[0] * 0.5, mid[1] * 0.5, mid[2] + 20.0), mid], 10.0))
        #   (the spreader's arm to this leg)
        d.fuse("tripod", d.sphere(None, 16.0, (foot[0], foot[1], 16.0)))
    d.cut("tripod", d.box_corner(None, (2000.0, 2000.0, 100.0), (-1000.0, -1000.0, -100.0)))   # (feet flat on the floor)
    # the motion: altitude about the trunnions, then azimuth about the spindle
    d.move(["tube"], axis=(0, -1, 0), origin=(0.0, 0.0, ALT_Z), angle="ALT")
    d.move(["tube", "fork"], axis=(0, 0, 1), origin=(0.0, 0.0, 0.0), angle="AZ")


SC = scdesign.build_once(design)
parts = scraft.parts(SC, ALT=f"{float(ALT)} deg", AZ=f"{float(AZ)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"aperture_mm": 80.0, "tube_mm": TUBE[-2][1], "alt_axis_mm": ALT_Z}
INTENT = "styled"
MOTION = [{"param": "ALT", "range": [0.0, 45.0], "steps": 3, "unit": "deg"},
          {"param": "AZ", "range": [-90.0, 90.0], "steps": 3, "unit": "deg"}]
JOINTS = [{"name": "az", "part": "fork", "axis": [[0, 0, 0], [0, 0, 1]], "range": [-90, 90], "carry": ["tube"]},
          {"name": "alt", "part": "tube", "axis": [[0, 0, ALT_Z], [0, -1, 0]], "range": [0, 45]}]
MATERIALS = {"tube": "aluminium, gloss white paint", "fork": "aluminium, black paint", "tripod": "aluminium, black paint"}
JOINS = [["tube", "fork", "on its trunnions"], ["fork", "tripod", "on the azimuth spindle"]]
SUPPORT = {"feet": ["tripod"], "margin": 20}
COLORS = {"tube": "#f2f2f0", "fork": "#1e1e1e", "tripod": "#2a2a2a"}
result = Compound(children=list(parts.values()))
