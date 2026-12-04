# DESIGN SPEC: MOUSE - a right-handed computer mouse shell, sculpted natively in SolidCraft (freeform: a loft through
# smooth spline slices and a domed crown, hollowed; the inline design below is built once into a .sc a person opens
# and edits; the harness checks it like any program).
# Must do:
#   - fill a palm: ~118 mm long, ~62 mm wide at the back, a hump ~38 mm high a little behind the middle;
#   - a thumb groove on the left side, a scroll wheel in a slot between the buttons, its top ~3 mm proud;
#   - print the shell in PLA with 2 mm walls; a base plate closes the bottom and carries the wheel's axle.
# Build: the shell lofted through 8 horizontal spline slices (the outline shrinking over the top as an ellipse) and
#   a Dome on the last, the thumb groove pressed into the slices on the left; hollowed by a cavity lofted the same way a wall in; the wheel slot cut
#   through the crown. The base plate: the bottom outline inset, 2.5 mm, with two posts holding the wheel's axle.
# World: Z up, the mouse's front toward +X, the thumb on -Y.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

L, WB, WF, H, XH = 118.0, 62.0, 54.0, 38.0, 48.0      # length, back / front width, height, hump x
WALL = 2.0
ZS = [0.0, 8.0, 16.0, 23.0, 29.0, 33.0, 35.6, 37.2, 37.9]   # the slices (the last, a few mm across, domed to H)
WHEEL_R, WHEEL_W, WHEEL_X = 9.0, 6.0, 90.0
HUB_R = 7.0                                            # the hub; the tyre from it to WHEEL_R
BUSH = (1.5, 2.5)                                      # the bushing sleeve: bore (the axle), outside
SLOT = (14.0, 24.0, 8.5)                               # slot: width (y), length (x), unused depth
BASE_T = 2.5
SPLIT_X = 70.0                                         # the buttons' back edge
GROOVE = (55.0, 24.0, 13.0, 6.0, 4.5)                  # thumb groove: x, x half-length, z, z half-height, depth


def planform(z, n=20):
    """the outline at height z: the base egg (back WB, front WF) shrunk toward the hump as an ellipse over the top
    (the front faster: it slopes down to the buttons' tips), with the thumb's groove pressed into the left side"""
    zr = max(0.0, (z - 8.0) / (H - 8.0))
    k = math.sqrt(max(0.0, 1 - zr ** 2.2))
    pts = []
    for i in range(n):
        t = 2 * math.pi * i / n
        u = (1 - math.cos(t)) / 2
        w = (WB * (1 - u) + WF * u) / 2 * (1 + 0.05 * math.sin(2 * t + 0.4))
        x = L * u
        kx = k if x < XH else k ** 1.6                       # the front recedes faster: a slope to the tips
        y = w * math.sin(t) * k
        if math.sin(t) < 0:                                   # the thumb side (-Y): a long shallow groove
            gx = math.exp(-((x - GROOVE[0]) / GROOVE[1]) ** 2)
            gz = math.exp(-((z - GROOVE[2]) / GROOVE[3]) ** 2)
            y += GROOVE[4] * gx * gz
        pts.append((XH + (x - XH) * kx * (1 - 0.02 * z / H), y))
    return pts


def inset(pts, d):
    """a closed outline moved inward by d along its normals (the points clockwise, as planform gives them)"""
    out = []
    n = len(pts)
    for i in range(n):
        (x0, y0), (x1, y1), (x2, y2) = pts[i - 1], pts[i], pts[(i + 1) % n]
        tx, ty = x2 - x0, y2 - y0
        m = math.hypot(tx, ty) or 1.0
        out.append((x1 + ty / m * d, y1 - tx / m * d))
    return out


def inner(z):
    """the cavity's outline at height z: the outer slice a wall higher up, a wall in"""
    return inset(planform(min(H, z * H / (H - WALL))), WALL)


def top_z(x, y=0.0):
    """the shell's outer height above (x, y), from the slices (the highest slice whose outline still holds it)"""
    from build123d import Polygon
    zt = 0.0
    for z in [i * 0.25 for i in range(int(H / 0.25) + 1)]:
        pts = planform(z, 60)
        inside = False
        for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
            if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
        if inside:
            zt = z
    return zt


Z_TOP = top_z(WHEEL_X)                                 # the crown over the wheel
WHEEL_Z = Z_TOP + 3.0 - WHEEL_R                        # its top 3 mm proud
INSET = WALL + 0.05                                    # the base plate against the walls (a snap fit)


def design(d):
    plane = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    d.loft("shell", [(plane(z), ("spline", planform(z))) for z in ZS])
    d.run("solid.dome", face=[XH, 0.0, ZS[-1]], height=H - ZS[-1], body="shell")
    # hollow: SolidCraft's Shell cannot offset this loft ("SMLib's result is not a closed solid"), so the cavity is
    # lofted too - the outer slices a wall in and a wall higher - and cut
    zi = [-1.0] + [z * (H - WALL) / H for z in ZS[1:-2]]          # (the top slices, a wall in, would fold over)
    d.loft("cavity", [(plane(z), ("spline", inner(max(z, 0.0)))) for z in zi])
    d.run("solid.dome", face=[XH, 0.0, zi[-1]], height=(H - WALL) - zi[-1], body="cavity")
    d.cut("shell", "cavity")
    d.cut("shell", d.box(None, (SLOT[1], SLOT[0], 20.0), (WHEEL_X, 0.0, Z_TOP)))     # the wheel's slot
    for ys in (-1, 1):                                # the buttons' split lines: from the tip back past the wheel
        d.cut("shell", d.box(None, (L - SPLIT_X + 2, 0.8, 30.0), ((SPLIT_X + L + 2) / 2, ys * SLOT[0] / 2, 30.0)))
    #   (no cut across: each button flexes as a cantilever from the shell behind it)
    # base plate: the bottom outline inset, with the axle posts
    foot = inset(planform(0.0), INSET)
    d.loft("base", [(plane(0.0), ("spline", foot)), (plane(BASE_T), ("spline", foot))])
    for ys in (-1, 1):
        y0 = ys * WHEEL_W / 2                              # (the posts are its thrust faces)
        d.fuse("base", d.box_corner(None, (8.0, 3.0, WHEEL_Z + 3.0 - BASE_T),
                                     (WHEEL_X - 4.0, y0 if ys > 0 else y0 - 3.0, BASE_T)))
    d.fuse("base", d.cyl_y(None, 1.5, -(WHEEL_W / 2 + 3.0), WHEEL_W / 2 + 3.0, WHEEL_X, WHEEL_Z))   # the axle
    w = d.cyl_y("scroll_hub", HUB_R, -WHEEL_W / 2, WHEEL_W / 2, WHEEL_X, WHEEL_Z)        # the hub
    d.cut(w, d.cyl_y(None, BUSH[1], -WHEEL_W, WHEEL_W, WHEEL_X, WHEEL_Z))
    b = d.cyl_y("scroll_bushing", BUSH[1], -WHEEL_W / 2, WHEEL_W / 2, WHEEL_X, WHEEL_Z)   # a POM sleeve on the axle
    d.cut(b, d.cyl_y(None, BUSH[0], -WHEEL_W, WHEEL_W, WHEEL_X, WHEEL_Z))
    t = d.cyl_y("scroll_grip", WHEEL_R, -WHEEL_W / 2, WHEEL_W / 2, WHEEL_X, WHEEL_Z)     # the rubber tyre
    d.cut(t, d.cyl_y(None, HUB_R, -WHEEL_W, WHEEL_W, WHEEL_X, WHEEL_Z))
    for k in range(24):                                                               # its tread: 24 grooves across
        a = 2 * math.pi * k / 24
        c = (WHEEL_X + WHEEL_R * math.cos(a), 0.0, WHEEL_Z + WHEEL_R * math.sin(a))
        g = d.box(None, (1.2, WHEEL_W + 2, 1.6), c)
        d.move([g], axis=(0, 1, 0), origin=c, angle=-math.degrees(a))
        d.cut(t, g)


SC = scdesign.build_once(design)
parts = scraft.parts(SC)

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"length_mm": L, "hump_mm": H, "wheel_proud_mm": round(WHEEL_Z + WHEEL_R - Z_TOP, 2)}
REQUIRE = [{"output": "wheel_proud_mm", "min": 2.0, "max": 5.0, "why": "the wheel stands proud enough to roll"}]
INTENT = "styled"
MATERIALS = {"shell": "PLA", "base": "PLA", "scroll_hub": "PLA", "scroll_grip": "TPU", "scroll_bushing": "POM"}
JOINS = [["shell", "base", "snap fit"], ["scroll_grip", "scroll_hub", "stretched on"], ["scroll_bushing", "scroll_hub", "press fit"],
         ["scroll_bushing", "base", "pivot (on the axle)"]]
COLORS = {"shell": "#30343c", "base": "#9aa0a8", "scroll_hub": "#d04a2a", "scroll_grip": "#202020", "scroll_bushing": "#e8e4d8"}
result = Compound(children=list(parts.values()))
