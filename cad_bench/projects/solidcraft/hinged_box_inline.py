# DESIGN SPEC: HINGED_BOX_INLINE - the smallest example of a harness program whose geometry is a SolidCraft design
# written inline (scdesign.build_once): a box and a lid that opens 0..100 deg about its back edge. The .sc is built
# once (cached by the design function and the values it reads), posed by its ANGLE parameter, and opens in SolidCraft
# (print(SC) for the path). A program the app generates for SolidCraft has this shape.
from build123d import *
from pcad import *
import scdesign, scraft

ANGLE = 0.0                 # the lid's opening angle (MOTION)
W, D, H, T = 80.0, 50.0, 30.0, 2.5


def design(d):
    d.param("ANGLE", "0 deg")
    d.param("W", W); d.param("D", D); d.param("H", H); d.param("T", T)
    box = d.rounded_rect("box", "W", "D", 6.0, "H")
    d.cut(box, d.rounded_rect(None, "W - 2 * T", "D - 2 * T", 3.5, "H", z0="T"))
    lid = d.rounded_rect("lid", "W", "D", 6.0, "T", z0="H + 0.5 mm")
    d.move(lid, axis=(1, 0, 0), angle="ANGLE", origin=(0, "-D / 2", "H + 0.5 mm"))   # opens about its back edge


SC = scdesign.build_once(design)
parts = scraft.parts(SC, ANGLE=f"{ANGLE} deg")
MOTION = {"param": "ANGLE", "range": [0, 100], "steps": 4}
JOINTS = [{"name": "hinge", "part": "lid", "axis": [[0, -D / 2, H + 0.5], [1, 0, 0]], "range": [0, 100]}]
COLORS = {"box": "#455a64", "lid": "#ff7043"}
result = Compound(children=list(parts.values()))
