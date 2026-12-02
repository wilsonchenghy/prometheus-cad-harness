
from build123d import *
from pcad import *
L, OD, PIN = 30, 8, 3
LIFT = 0
ka, kb, pin = hinge_knuckles(L, 3, OD, PIN, 0.4)
kb = along(tube(OD, PIN + 0.4, (L - 0.8) / 3), "+X", (-L / 2 + (L - 0.8) / 3 + 0.4, 0, 0))
base = ka + Pos(0, -OD / 2 - 20, -OD / 2) * Box(L, 40, 4, align=(Align.CENTER, Align.CENTER, Align.MIN))
lid = kb + Pos(0, OD / 2 + 20, -2 + LIFT) * Box(L, 40, 4)
parts = {"base": base, "lid": lid, "pin": pin}
result = Compound(children=list(parts.values()))
JOINTS = [{"part": "lid", "about": "pin", "range": [0, 90]}]
