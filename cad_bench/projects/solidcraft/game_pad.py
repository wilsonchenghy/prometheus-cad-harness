# DESIGN SPEC: GAME_PAD - a handheld game controller, its body sculpted natively in SolidCraft (freeform: a hollow
# loft through horizontal spline slices of a two-grip outline, the grips swelling low and the top rolling in; the
# inline design below is built once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - fit two hands: ~150 mm across, the grips reaching ~60 mm back, ~40 mm deep;
#   - four face buttons on the right, two thumbsticks that tilt +-18 deg without touching the body;
#   - a board inside on four standoffs, the buttons resting on its switches, the sticks pivoting on it;
#   - print the body in PETG, 2.2 mm walls.
# Build: the body `hollow_loft` (closed) through 6 slices of the outline (scaled per height); holes for the buttons
#   and sticks through the top; standoffs from the floor; the board a plate on them; the buttons cylinders through
#   their holes onto the board; each stick a stem and a cap, turned by STICK about its pivot on the board.
# World: Z up, the player's hands toward -Y (the grips), the face toward +Z.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

STICK = 0.0                                    # deg, both thumbsticks tilted forward (MOTION)
OUTLINE = [(0.0, 42.0), (34.0, 44.0), (60.0, 34.0), (74.0, 12.0), (76.0, -20.0), (68.0, -50.0), (54.0, -62.0),
           (40.0, -54.0), (28.0, -30.0), (0.0, -22.0)]          # the right half, front centre round to back centre
SLICES = [(0.0, 0.88, 0.86), (8.0, 0.98, 0.97), (18.0, 1.0, 1.0), (28.0, 0.97, 0.96), (35.0, 0.90, 0.86),
          (39.0, 0.78, 0.70)]                  # z, x scale, y scale: a narrower floor, full at mid, rolling in on top
TOP = SLICES[-1][0]
WALL = 2.2
BOARD_Z, BOARD_T = 16.0, 1.6
BUTTONS = [(40.0 + dx, 10.0 + dy) for dx, dy in ((8, 0), (-8, 0), (0, 8), (0, -8))]
BTN_R, BTN_GAP = 4.0, 0.4
STICKS = [(-38.0, 8.0), (18.0, -3.0)]        # (clear of where the top rolls in)
STEM_R, CAP_R, CAP_T, STICK_HOLE = 3.0, 10.0, 4.0, 11.0
BALL_R = 4.0                                   # the stick's pivot ball
STANDOFFS = [(-50.0, 18.0), (50.0, 18.0), (-36.0, -16.0), (36.0, -16.0)]


def outline(sx=1.0, sy=1.0):
    """the full outline (both halves), scaled"""
    right = [(x * sx, y * sy) for x, y in OUTLINE]
    left = [(-x, y) for x, y in reversed(right[1:-1])]
    return right + left


def top_z_at(x, y):
    """the body's top over (x, y): the highest slice whose outline holds the point (point in polygon)"""
    zt = 0.0
    for z, sx, sy in SLICES:
        pts = outline(sx, sy)
        inside = False
        for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
            if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
        if inside:
            zt = z
    return zt


def design(d):
    d.param("STICK", "0 deg", comment="the thumbsticks tilted (MOTION)")
    d.hollow_loft("body", [(z, outline(sx, sy)) for z, sx, sy in SLICES], WALL, open_end=None)
    for x, y in BUTTONS:
        d.cut("body", d.cylinder(None, BTN_R + BTN_GAP, 20.0, (x, y, TOP - 10.0)))
    for x, y in STICKS:
        d.cut("body", d.cylinder(None, STICK_HOLE, 20.0, (x, y, TOP - 10.0)))
    for x, y in STANDOFFS:                                          # from the floor up to the board
        d.fuse("body", d.cylinder(None, 3.0, BOARD_Z - WALL + 0.5, (x, y, WALL - 0.5)))
    board = d.box_corner("board", (108.0, 40.0, BOARD_T), (-54.0, -18.0, BOARD_Z))
    for x, y in STANDOFFS:
        d.cut(board, d.cylinder(None, 1.25, BOARD_T + 2, (x, y, BOARD_Z - 1.0)))   # M2.5 through
    for i, (x, y) in enumerate(BUTTONS):                            # each on its switch, through its hole
        d.cylinder(f"button_{i + 1}", BTN_R, TOP + 2.0 - (BOARD_Z + BOARD_T), (x, y, BOARD_Z + BOARD_T))
    for i, (x, y) in enumerate(STICKS):
        z0 = BOARD_Z + BOARD_T
        n = f"stick_{'l' if x < 0 else 'r'}"
        pv = z0 + BALL_R                                            # the pivot: a ball resting on the board, so
        stem = d.sphere(n, BALL_R, (x, y, pv))                      # turning about its centre it never dips in
        d.fuse(stem, d.cylinder(None, STEM_R, TOP + 5.0 - pv, (x, y, pv)))
        d.fuse(stem, d.cylinder(None, CAP_R, CAP_T, (x, y, TOP + 5.0)))
        d.move([n], axis=(1, 0, 0), origin=(x, y, pv), angle="STICK")


SC = scdesign.build_once(design)
parts = scraft.parts(SC, STICK=f"{float(STICK)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
_xs = [x for x, _ in outline()]
_ys = [y for _, y in outline()]
OUTPUTS = {"width_mm": round(max(_xs) - min(_xs), 1), "grip_reach_mm": round(-min(_ys), 1), "depth_mm": TOP,
           "stick_deg": STICK}
MOTION = [{"param": "STICK", "range": [-18.0, 18.0], "steps": 4, "unit": "deg"}]
JOINTS = [{"name": f"stick_{s}", "part": f"stick_{s}", "axis": [[x, y, BOARD_Z + BOARD_T + BALL_R], [1, 0, 0]], "range": [-18, 18]}
          for s, (x, y) in zip("lr", STICKS)]
INTENT = "styled"
MATERIALS = {"body": "PETG", "board": "FR4", **{f"button_{i + 1}": "ABS" for i in range(4)}, "stick_l": "ABS",
             "stick_r": "ABS"}
JOINS = [["board", "body", "screwed (M2.5 into the standoffs)"],
         *[[f"button_{i + 1}", "board", "rests on its tact switch"] for i in range(4)],
         ["stick_l", "board", "pivot (the stick module)"], ["stick_r", "board", "pivot (the stick module)"]]
COLORS = {"body": "#e8e6e1", "board": "#1f6f3f", **{f"button_{i + 1}": c for i, c in
                                                     enumerate(("#d23c3c", "#3c6fd2", "#e3b23c", "#3cae6a"))},
          "stick_l": "#2b2b2b", "stick_r": "#2b2b2b"}
result = Compound(children=list(parts.values()))
