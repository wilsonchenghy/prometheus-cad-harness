# DESIGN SPEC: HELMET - a full-face motorcycle-style helmet (medium, 57-58 cm head), sculpted natively in SolidCraft
# (freeform: a shell lofted through head-shaped spline slices with a chin bar, an eye port cut through it, an EPS
# liner inside, a visor that is the shell's own surface offset out, pivoting on side pins; the inline design below
# is built once into a .sc a person opens and edits; the harness checks it like any program).
# Must do:
#   - a 4 mm polycarbonate shell over a 22 mm EPS liner, the neck opening at the bottom;
#   - an eye port ~200 mm wide, ~80 mm tall;
#   - a clear visor covering the port, pivoting up 0 .. 45 deg on two side pins clear of the shell;
#   - nothing hits anything at any visor angle.
# Build: the shell lofted through 8 spline slices (an egg in plan, its centre forward low for the chin bar) and a
#   Dome; hollowed by a cavity lofted a wall in (open at the bottom); the liner the cavity less a headform lofted a
#   liner in; the eye port a rounded loft cut through the front of both; the visor the shell's slices grown out 3 and
#   0.5 mm, the shell between cut to the visor's outline, pinned at the sides.
# World: Z up, the face toward +X; the visor's pivot axis along Y.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

VISOR = 0.0                                  # deg, the visor opened up (MOTION, and the design's parameter)
# slices: z, half length (x), half width (y), centre x
SL = [(0.0, 128.0, 100.0, 16.0), (30.0, 146.0, 116.0, 13.0), (80.0, 158.0, 126.0, 8.0), (140.0, 162.0, 130.0, 2.0),
      (195.0, 154.0, 126.0, -4.0), (240.0, 132.0, 110.0, -8.0), (270.0, 100.0, 84.0, -8.0), (288.0, 62.0, 52.0, -8.0),
      (296.0, 28.0, 24.0, -8.0), (299.0, 9.0, 7.5, -8.0), (299.8, 4.0, 3.4, -8.0)]   # (small last slices: the Dome only caps a dot)
TOP = 300.0
WALL, LINER = 4.0, 22.0
PORT = (100.0, 40.0, 155.0, 22.0)            # eye port: half width (y), half height (z), centre z, corner bulge
V_OUT, V_IN = 9.0, 3.5                       # the visor off the shell's surface: outside, inside; its inside then
#   cut by the shell's swept envelope (the shell grown CLEAR, turned to every angle it opens to): no fixed offset
#   clears a shell that is not round about the pivot; 5.5 mm so the envelope does not cut through where it is least
#   round (at 2.5 mm it did)
V_MARGIN = 14.0                              # the visor past the port all round
OPEN = 45.0                                  # deg the visor opens (past 45 SolidCraft 0.52 refuses the
#   envelope's cuts at every nudged angle: 50 and 55 deg, Nov 29)
CLEAR = 2.0                                  # the visor clear of the shell at every angle
def _pivot():
    """the pivot axis (along Y): the centre of the circle the shell's front and crown follow (least squares through
    its profile from the port's bottom over the top), so the visor swings round it close to the shell"""
    import numpy as np
    pts = [(xc + a, z) for z, a, b, xc in SL if z >= PORT[2] - PORT[1] - 20] + [(SL[-1][3], TOP)]
    P = np.asarray(pts, float)
    A = np.c_[2 * P[:, 0], 2 * P[:, 1], np.ones(len(P))]
    cx, cz, _ = np.linalg.lstsq(A, (P ** 2).sum(1), rcond=None)[0]
    return float(cx), float(cz)


PIVOT = _pivot()
PIN_R = 4.0


def slice_pts(a, b, xc, grow=0.0, n=24):
    """an ellipse-like outline (a little squarer than an ellipse), grown by ``grow`` all round"""
    pts = []
    for k in range(n):
        t = 2 * math.pi * k / n
        c, s = math.cos(t), math.sin(t)
        e = 2.15                                  # superellipse exponent: a little fuller than an ellipse
        x = (a + grow) * math.copysign(abs(c) ** (2 / e), c)
        y = (b + grow) * math.copysign(abs(s) ** (2 / e), s)
        pts.append((xc + x, y))
    return pts


def half_width(z):
    """the shell's outer half width at height z (linear between the slices)"""
    for (z0, _, b0, _), (z1, _, b1, _) in zip(SL, SL[1:]):
        if z0 <= z <= z1:
            return b0 + (b1 - b0) * (z - z0) / (z1 - z0)
    return SL[-1][2]


def port_pts(grow=0.0, n=20, w=None):
    """the eye port's outline in the YZ plane (y, z): a rounded slot (``w``: another half width)"""
    w0, h, zc, _ = PORT
    w = w0 if w is None else w
    pts = []
    for k in range(n):
        t = 2 * math.pi * k / n
        c, s = math.cos(t), math.sin(t)
        y = (w + grow) * math.copysign(abs(c) ** 0.45, c)
        z = zc + (h + grow) * math.copysign(abs(s) ** 0.7, s)
        pts.append((y, z))
    return pts


def design(d):
    d.param("VISOR", "0 deg", comment="the visor opened up (MOTION)")
    pz = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    px = lambda x: {"origin": [x, 0.0, 0.0], "x_dir": [0.0, 1.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}

    def body(name, grow, top, z_from=0.0):
        """the shell's slices grown by ``grow`` (negative: in), domed to ``top``"""
        k = top / TOP                                  # (heights scaled with the top: the crown followed, not
        secs = [(pz(z * k if z > 0 else z_from), ("spline", slice_pts(a, b, xc, grow))) for z, a, b, xc in SL
                if a + grow > (12 if grow < 0 else 0) and b + grow > (12 if grow < 0 else 0)]   #  domed through from
        #   a wide slice; an inside body drops the slices too small once shrunk - the outside keeps them all)
        name = d.loft(name, secs)
        zt = secs[-1][0]["origin"][2]
        if grow >= 0:                                  # (an inside body ends flat: its Dome, rising square from a
            d.run("solid.dome", face=[SL[-1][3], 0.0, zt], height=top - zt, body=name)   # wide slice, broke through
        #   the crown and showed the liner as a disc)
        return name

    body("shell", 0.0, TOP)
    #   (the ring where the Dome caps the last slice cannot be rounded: SolidCraft's fillet fails at the corners
    #    where the loft's 12 seam edges meet it, "Corner Edge Computation Failure"; the last slice is made small)
    d.cut("shell", body(None, -WALL, TOP - WALL, z_from=-1.0))
    liner = body("liner", -WALL - 0.2, TOP - WALL - 0.2, z_from=0.0)       # 0.2 mm inside the shell (glued)
    d.cut(liner, body(None, -WALL - LINER, TOP - WALL - LINER, z_from=-1.0))
    port = d.loft(None, [(px(20.0), ("spline", port_pts())), (px(220.0), ("spline", port_pts()))])
    d.cut("shell", port, keep_tools=True)
    d.cut(liner, port)
    # the visor: the shell's surface grown out, cut to the port's outline grown by the margin
    vis = body("visor", V_OUT, TOP + V_OUT)
    d.cut(vis, body(None, V_IN, TOP + V_IN, z_from=-1.0))
    wide = half_width(PIVOT[1]) + V_OUT + 20.0              # back round the sides to the pivots
    reach = d.loft(None, [(px(PIVOT[0] - 14.0), ("spline", port_pts(V_MARGIN, w=wide))),
                          (px(240.0), ("spline", port_pts(V_MARGIN, w=wide)))])
    d.intersect(vis, reach)
    # clear of the shell at every angle it opens to: the shell, grown by the clearance, turned the other way about the
    # pivot (the shell as the visor sees it) at each step, cut out of the visor - its inside is the swept envelope
    ghost = body(None, CLEAR, TOP + CLEAR)
    d.cut(vis, ghost, keep_tools=True)
    for a in [k * 5.0 for k in range(1, int(OPEN / 5) + 1)]:   # (5 deg: a chord dips 0.2 mm, inside CLEAR)
        for nudge in (0.0, 0.7, -0.7, 1.4, -2.5, 2.5):               # (SolidCraft's boolean can fail where the copy's seam lands
            g = d.copy(ghost, d.tmp("g"))                 #  on an edge of the visor: a nudged angle cuts the same)
            d.move([g], axis=(0, 1, 0), origin=(PIVOT[0], 0.0, PIVOT[1]), angle=a + nudge)
            try:
                d.cut(vis, g)
                break
            except scraft.SolidCraftError as e:
                d.remove(g)
                d.notes.append(f"visor envelope at {a + nudge} deg: {str(e)[-100:]}")
    d.remove(ghost)
    # the pivots: a pin on each side through the visor's ends into the shell's wall
    yw = half_width(PIVOT[1])
    for s in (-1, 1):                                   # a pin each side: through the visor into the shell's wall
        y0, y1 = sorted((s * (yw - WALL + 1.5), s * (yw + V_OUT + 2.0)))   # (ends in the wall)
        d.cyl_y(f"pin_{'l' if s > 0 else 'r'}", PIN_R, y0, y1, PIVOT[0], PIVOT[1])
        y0, y1 = sorted((s * (yw - WALL + 1.5), s * (yw + 1.0)))
        d.cut("shell", d.cyl_y(None, PIN_R, y0, y1, PIVOT[0], PIVOT[1]))               # its bore in the shell
    for gap in (0.15, 0.2, 0.25, 0.3):                  # the visor turns on them (SolidCraft 0.52's boolean refuses
        bore = d.cyl_y(None, PIN_R + gap, -(yw + 20), yw + 20, PIVOT[0], PIVOT[1])   # some radii here: "two proto
        try:                                                                          #  edges overlap", Nov 29)
            d.cut(vis, bore)
            break
        except scraft.SolidCraftError as e:
            d.remove(bore)
            d.notes.append(f"visor bore at +{gap} mm: {str(e)[-100:]}")
    d.move(["visor"], axis=(0, 1, 0), origin=(PIVOT[0], 0.0, PIVOT[1]), angle="-1 * VISOR")


SC = scdesign.build_once(design)
parts = scraft.parts(SC, VISOR=f"{float(VISOR)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"port_w_mm": 2 * PORT[0], "port_h_mm": 2 * PORT[1], "shell_mm": WALL, "liner_mm": LINER, "visor_deg": VISOR}
REQUIRE = [{"output": "port_w_mm", "min": 190.0, "why": "a wide field of view"}]
MOTION = [{"param": "VISOR", "range": [0.0, OPEN], "steps": 4, "unit": "deg"}]
JOINTS = [{"name": "visor", "part": "visor", "axis": [[PIVOT[0], 0.0, PIVOT[1]], [0, -1, 0]], "range": [0, OPEN]}]
INTENT = "styled"
MATERIALS = {"shell": "polycarbonate", "liner": "EPS foam", "visor": "polycarbonate, clear", "pin_l": "stainless steel",
             "pin_r": "stainless steel"}
PROCESS = {"shell": "injection moulded", "liner": "moulded foam", "visor": "injection moulded"}
JOINS = [["liner", "shell", "glued in"], ["pin_l", "shell", "screwed in"], ["pin_r", "shell", "screwed in"],
         ["visor", "pin_l", "pivot"], ["visor", "pin_r", "pivot"]]
PURCHASED = ["pin_l", "pin_r"]
COLORS = {"shell": "#3a3d42", "liner": "#d8d8d0", "visor": "#2a3440", "pin_l": "#b0b0b0", "pin_r": "#b0b0b0"}
result = Compound(children=list(parts.values()))
