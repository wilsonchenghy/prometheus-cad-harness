# DESIGN SPEC: CANTILEVER_CHAIR - a cantilever chair bent from one sheet of plywood, sculpted natively in SolidCraft
# (freeform: the sheet a surface through its side profile - a run along the floor, the front bend rising, the seat
# reaching back over the run, the back rising and leaning - thickened; the seat carried only by the front bend; the
# inline design below is built once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - a 440 mm seat, 460 mm wide, the back to ~830 mm;
#   - carry a 1000 N sitter on the seat without yielding the birch ply, sagging < 25 mm, the sheet held where it runs
#     on the floor;
#   - stand on its floor run, stable; one 18 mm sheet of moulded birch ply.
# Build: the profile a smooth curve in XZ through 10 points (every bend wider than the sheet is thick), copied across
#   Y; a surface lofted through the two copies, thickened 18 mm; rubber strips on the floor run.
# World: X forward (the seat's front toward +X), Z up from the floor, Y across.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

W, T = 460.0, 18.0                             # (15 mm: 27 MPa at the front bend, a 1.8 x margin, 35 mm sag)
PROFILE = [(-20.0, 860.0), (10.0, 650.0), (30.0, 470.0), (90.0, 425.0), (300.0, 430.0), (440.0, 440.0), (500.0, 400.0),
           (520.0, 250.0), (500.0, 90.0), (440.0, 18.0), (385.0, 1.5), (330.0, 0.0), (280.0, 0.0), (230.0, 0.0),
           (180.0, 0.0), (120.0, 0.0), (60.0, 0.0)]   # (the floor run's points close: its spline lies flat)   # (x, z) from the back's top down


def design(d):
    curves = [[(x, y, z) for x, z in PROFILE] for y in (-W / 2, W / 2)]
    d.surface_loft("_sheet", curves, closed=False)
    d.thicken("chair", "_sheet", T)
    d.remove("_sheet")
    for x0 in (70.0, 260.0):                    # rubber strips under the floor run's flat
        d.box_corner(f"strip_{int(x0)}", (30.0, W - 40.0, 3.0), (x0, -W / 2 + 20.0, -3.0))


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"seat_mm": 440.0, "width_mm": W, "sheet_mm": T}
INTENT = "styled"
MATERIALS = {"chair": "birch plywood, moulded, lacquered", "strip_70": "rubber", "strip_260": "rubber"}
PROCESS = {"chair": "moulded"}
JOINS = [["strip_70", "chair", "glued"], ["strip_260", "chair", "glued"]]
SUPPORT = {"feet": ["strip_70", "strip_260"], "margin": 20}
STRUCTURE = [{"part": "chair", "material": {"E": 9000, "yield": 50}, "safety": 2.0,
              "fixed": [{"box": [[40.0, -W / 2 - 1.0, -1.0], [440.0, W / 2 + 1.0, 2.0 * T]]}],
              "loads": [{"at": [250.0, 0.0, 440.0], "r": 130, "force": [0, 0, -1000]}],
              "max_deflection_mm": 25.0, "name": "a 1000 N sitter"}]
COLORS = {"chair": "#c89a64", "strip_70": "#222222", "strip_260": "#222222"}
result = Compound(children=list(parts.values()))
