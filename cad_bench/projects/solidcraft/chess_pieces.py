# DESIGN SPEC: CHESS_PIECES - the six chess pieces on a board, sculpted natively in SolidCraft (freeform: the king,
# queen, bishop, rook and pawn revolved from their turned profiles - the crown, the mitre's cut, the rook's
# battlements cut in; the knight a horse's head lofted through ellipses square to a curved neck, the muzzle, ears
# and mane as limbs, eyes set in, on a turned base; the board grooved into squares; the inline design below is built
# once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - tournament-like sizes: the king 95 mm, its base 38 mm across, on 50 mm squares;
#   - each piece standing on its square, stable;
#   - boxwood and ebonised pieces, a walnut board.
# Build: each turned piece a revolve of its (r, z) profile (the king's cross two boxes, the bishop's mitre cut by a
#   slot, the rook's top cut into four merlons); the knight a turned base and a head: a loft of 7 ellipses up and
#   forward along its spine, ears and the mane limbs, eyes cut; the board a slab with grooves between its squares.
# World: Z up from the board's top, X along the row of pieces.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

SQ = 50.0
BOARD_T = 14.0
PROFILES = {
    "king": [(19.0, 0.0), (19.0, 5.0), (15.0, 9.0), (14.0, 12.0), (9.0, 22.0), (7.0, 50.0), (12.0, 56.0), (8.5, 60.0),
             (11.0, 70.0), (12.0, 76.0), (6.0, 80.0)],
    "queen": [(18.0, 0.0), (18.0, 5.0), (14.5, 9.0), (13.0, 12.0), (8.5, 22.0), (6.5, 46.0), (11.5, 52.0), (8.0, 56.0),
              (11.5, 68.0), (12.5, 72.0), (5.0, 78.0)],
    "bishop": [(16.5, 0.0), (16.5, 4.5), (13.0, 8.0), (11.5, 11.0), (7.0, 20.0), (5.5, 38.0), (10.0, 43.0), (6.0, 46.0),
               (9.0, 52.0), (9.5, 58.0), (7.0, 64.0), (3.0, 68.0)],
    "rook": [(17.0, 0.0), (17.0, 5.0), (14.0, 9.0), (12.5, 12.0), (10.0, 24.0), (10.0, 36.0), (13.5, 40.0), (13.5, 52.0)],
    "pawn": [(15.0, 0.0), (15.0, 4.0), (12.0, 7.0), (10.5, 10.0), (6.0, 20.0), (5.0, 28.0), (9.0, 31.0), (5.5, 33.0)]}
ORDER = ["rook", "knight", "bishop", "queen", "king", "pawn"]
DARK = {"knight", "queen", "pawn"}


def pos(name):
    return ((ORDER.index(name) - 2.5) * SQ, SQ / 2)   # (each on a square's centre)


def knight_spine(t):
    """the knight head's spine: up out of the base, arching forward to the muzzle (t 0..1); x forward"""
    return (-4.0 + 22.0 * t ** 1.6, 0.0, 19.0 + 40.0 * math.sin(math.pi * 0.62 * t) + 6.0 * t)   # (from inside the base)


def design(d):
    for n in ORDER:
        x0, y0 = pos(n)
        if n == "knight":
            prof = [(16.5, 0.0), (16.5, 4.5), (13.0, 8.0), (11.5, 11.0), (10.0, 16.0), (12.5, 20.0), (11.0, 23.0)]
        else:
            prof = PROFILES[n]
        d.revolve(n, [(0.0, 0.0)] + prof + [(0.0, prof[-1][1])])
        if n == "king":                               # the cross
            d.fuse(n, d.box(None, (4.0, 4.0, 16.0), (0.0, 0.0, 86.0)))
            d.fuse(n, d.box(None, (12.0, 4.0, 4.0), (0.0, 0.0, 88.0)))
            d.fuse(n, d.sphere(None, 4.5, (0.0, 0.0, 80.0)))
        if n == "pawn":                               # the ball
            d.fuse(n, d.sphere(None, 8.5, (0.0, 0.0, 39.0)))
        if n == "queen":                              # the coronet's ball
            d.fuse(n, d.sphere(None, 4.0, (0.0, 0.0, 80.5)))
        if n == "bishop":                             # the mitre's slot; the finial
            d.cut(n, d.box(None, (2.0, 30.0, 12.0), (2.0, 0.0, 60.0)))
            d.fuse(n, d.sphere(None, 3.0, (0.0, 0.0, 70.0)))
        if n == "rook":                               # the battlements: four notches and a hollow top
            for k in range(4):
                a = math.pi / 4 + k * math.pi / 2
                d.cut(n, d.loft(None, [({"origin": [0.0, 0.0, 46.0], "x_dir": [math.cos(a), math.sin(a), 0.0],
                                      "y_dir": [-math.sin(a), math.cos(a), 0.0]}, [(0.0, -3.5), (20.0, -3.5), (20.0, 3.5), (0.0, 3.5)]),
                                     ({"origin": [0.0, 0.0, 53.0], "x_dir": [math.cos(a), math.sin(a), 0.0],
                                       "y_dir": [-math.sin(a), math.cos(a), 0.0]}, [(0.0, -3.5), (20.0, -3.5), (20.0, 3.5), (0.0, 3.5)])]))
            d.cut(n, d.cylinder(None, 9.0, 6.0, (0.0, 0.0, 47.0)))
        if n == "knight":                             # the head along its spine; ears, mane, eyes
            secs = []
            for t, a, b in ((0.0, 9.5, 12.5), (0.2, 8.5, 12.0), (0.4, 8.0, 11.5), (0.6, 7.5, 11.0), (0.75, 7.0, 10.0),
                            (0.9, 6.0, 8.0), (1.0, 5.0, 5.5)):
                p, q = knight_spine(max(0.0, t - 0.01)), knight_spine(min(1.0, t + 0.01))
                tg = [q[i] - p[i] for i in range(3)]
                m = math.sqrt(sum(c * c for c in tg))
                tg = [c / m for c in tg]
                up = [-tg[2], 0.0, tg[0]]            # in XZ, square to the spine (toward the back of the head / mane)
                secs.append(({"origin": list(knight_spine(t)), "x_dir": [0.0, 1.0, 0.0], "y_dir": up}, ("ellipse", a, b)))
            d.fuse(n, d.loft(None, secs))
            m0, m1 = knight_spine(0.7), knight_spine(1.0)    # the muzzle: forward and down from the brow
            d.fuse(n, d.limb(None, [m0, (m1[0] + 6.0, 0.0, m1[2] - 6.0), (m1[0] + 14.0, 0.0, m1[2] - 14.0)], 7.5, 5.0, n=4,
                             aspect=1.35))
            top = knight_spine(0.55)
            for sy in (-1, 1):
                d.fuse(n, d.limb(None, [(top[0] - 4.0, sy * 4.0, top[2] + 6.0), (top[0] - 6.0, sy * 5.0, top[2] + 13.0),
                                        (top[0] - 6.5, sy * 5.0, top[2] + 18.0)], 3.0, 0.8, n=3))
                d.cut(n, d.sphere(None, 1.6, (knight_spine(0.72)[0] - 2.0, sy * 6.5, knight_spine(0.72)[2] + 3.0)))
            d.fuse(n, d.limb(None, [(knight_spine(t)[0] - 9.0 - 3.0 * t, 0.0, knight_spine(t)[2] + 2.0 - 4.0 * t)
                                    for t in (0.05, 0.25, 0.45)], 3.0, 2.0, n=3))
        d.move([n], translate=(x0, y0, 0.0))
    # the board: a walnut slab grooved into 50 mm squares
    d.box_corner("board", (8 * SQ + 30.0, 2 * SQ + 30.0, BOARD_T), (-4 * SQ - 15.0, -SQ - 15.0, -BOARD_T))
    for k in range(9):
        d.cut("board", d.box(None, (1.2, 2 * SQ, 1.5), (-4 * SQ + k * SQ, 0.0, -0.5)))
    for k in range(3):
        d.cut("board", d.box(None, (8 * SQ, 1.2, 1.5), (0.0, -SQ + k * SQ, -0.5)))


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"king_mm": 95.0, "square_mm": SQ}
INTENT = "styled"
MATERIALS = {n: ("boxwood, ebonised gloss" if n in DARK else "boxwood, gloss") for n in ORDER} | {"board": "walnut"}
JOINS = [[n, "board", "stands on its square"] for n in ORDER]
SUPPORT = {"feet": ["board"], "margin": 10}
COLORS = {n: ("#1c1a18" if n in DARK else "#e8d6b0") for n in ORDER} | {"board": "#5a3a24"}
result = Compound(children=list(parts.values()))
