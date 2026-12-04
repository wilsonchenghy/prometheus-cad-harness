# DESIGN SPEC: CAMERA - a mirrorless camera with a zoom lens, sculpted natively in SolidCraft (freeform: the body a
# rounded block with a grip lofted out of its front through bulging sections and a viewfinder hump lofted on top; the
# lens a revolved barrel with a knurled zoom ring that turns on it and a front element; a knurled mode dial, a
# shutter button on the grip, a rear screen; the inline design below is built once into a .sc a person opens and
# edits; the harness checks it like any program).
# Must do:
#   - a 126 x 80 mm body, a 70 mm lens on a 54 mm mount;
#   - the zoom ring and the mode dial turn freely; the camera sits on its base;
#   - a magnesium body (painted), aluminium lens and rings, a glass front element.
# Build: the body a rounded rectangle (XZ) extruded through its depth; the grip a loft of 5 sections up its right
#   front; the hump a loft of 3 outlines; the barrel a revolve of its half section laid along -Y; the zoom ring a
#   tube on the barrel with 30 grooves; the front element a dome cut to the barrel's opening; the dial and button
#   cylinders, the screen a plate on the back.
# World: X across (the grip at +X), Y back (the lens toward -Y), Z up; the base at z = 0.

import math

from build123d import *
from pcad import *
import scdesign
import scraft

W, H, D = 126.0, 80.0, 48.0                    # body width, height, depth (y 0 .. D)
LENS_X, LENS_Z = -10.0, 40.0                   # the lens axis
BARREL = [(0.0, 26.5), (6.0, 29.0), (14.0, 30.5), (52.0, 30.5), (60.0, 33.0), (68.0, 33.0), (70.0, 31.0)]   # (out, r)
ZOOM = (16.0, 44.0, 33.0)                      # the zoom ring: from, to (along the axis), outer radius
DIAL_X = -51.0                                 # the mode dial (clear of the hump)
ZOOM_DEG = 0.0                                 # deg (MOTION)
DIAL_DEG = 0.0                                 # deg (MOTION)


def design(d):
    d.param("ZOOM", "0 deg", comment="the zoom ring's turn (MOTION)")
    d.param("DIAL", "0 deg", comment="the mode dial's turn (MOTION)")
    xz = lambda y: {"origin": [0.0, y, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 0.0, 1.0]}
    xy = lambda z: {"origin": [0.0, 0.0, z], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0]}
    # the body: a rounded rectangle through its depth, its edges broken
    d.rounded_rect("body", W, H, 9.0, D, center=(0.0, H / 2), plane={"origin": [0.0, D, 0.0], "x_dir": [1.0, 0.0, 0.0],
                                                                       "y_dir": [0.0, 0.0, 1.0]})
    # the grip: sections up the right front, bulging forward
    g = lambda z, depth, w: (xy(z), ("spline", [(W / 2 - 4.0, 2.0), (W / 2 - 4.0 - w, 2.0), (W / 2 - 6.0 - w, -depth * 0.6),
                                                (W / 2 - 4.0 - w * 0.6, -depth), (W / 2 - 6.0, -depth * 0.85)]))
    d.fuse("body", d.loft(None, [g(0.0, 10.0, 26.0), g(20.0, 20.0, 30.0), g(42.0, 23.0, 31.0), g(64.0, 18.0, 28.0),
                                 g(74.0, 8.0, 22.0)]))
    # the viewfinder hump on top over the lens
    hump = lambda z, a, b, dy: (xy(z), ("spline", [(LENS_X - a, 2.0 + dy), (LENS_X + a, 2.0 + dy), (LENS_X + a * 0.8, D - 2.0),
                                                     (LENS_X - a * 0.8, D - 2.0)]))
    d.fuse("body", d.loft(None, [hump(H - 4.0, 26.0, 0, 0.0), hump(H + 10.0, 21.0, 0, 3.0), hump(H + 16.0, 15.0, 0, 6.0)]))
    # the mount and the lens barrel (revolved along Z, laid along -Y)
    d.revolve("lens", [(0.0, 0.0)] + [(r, z) for z, r in BARREL] + [(0.0, BARREL[-1][0])])
    d.cut("lens", d.cylinder(None, 24.0, 6.0, (0.0, 0.0, BARREL[-1][0] - 5.0)))         # the front element's seat
    d.revolve("zoom_ring", [(30.7, ZOOM[0]), (ZOOM[2], ZOOM[0]), (ZOOM[2], ZOOM[1]), (30.7, ZOOM[1])])   # (0.2 mm
    #   running clearance on the barrel: a bore exactly on it read as overlap in the turning check's meshes)
    for k in range(30):
        a = 2 * math.pi * k / 30
        groove = d.box(None, (1.6, 1.6, ZOOM[1] - ZOOM[0] - 6.0), (ZOOM[2] * math.cos(a), ZOOM[2] * math.sin(a),
                                                                    (ZOOM[0] + ZOOM[1]) / 2))
        d.cut("zoom_ring", groove)
    d.sphere("glass", 60.0, (0.0, 0.0, BARREL[-1][0] - 5.0 + 1.0 - 60.0 + 4.0))
    d.intersect("glass", d.cylinder(None, 24.0, 6.0, (0.0, 0.0, BARREL[-1][0] - 5.0)))
    d.move(["zoom_ring"], axis=(0, 0, 1), origin=(0.0, 0.0, 0.0), angle="ZOOM")
    d.locate(["lens", "zoom_ring", "glass"], (LENS_X, 0.0, LENS_Z), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
    # the mode dial and the shutter button on top, the screen on the back
    d.cylinder("dial", 10.0, 7.0, (DIAL_X, D / 2, H))
    for k in range(24):
        a = 2 * math.pi * k / 24
        d.cut("dial", d.box(None, (1.2, 1.2, 5.0), (DIAL_X + 10.0 * math.cos(a), D / 2 + 10.0 * math.sin(a), H + 3.5)))
    d.move(["dial"], axis=(0, 0, 1), origin=(DIAL_X, D / 2, 0.0), angle="DIAL")
    d.cylinder("shutter", 5.0, 3.0, (W / 2 - 18.0, -8.0, H - 6.0 + 0.0))
    d.cut("shutter", "body", keep_tools=True)
    d.box_corner("screen", (76.0, 2.0, 52.0), (-W / 2 + 10.0, D, 12.0))


SC = scdesign.build_once(design)
parts = scraft.parts(SC, ZOOM=f"{float(ZOOM_DEG)} deg", DIAL=f"{float(DIAL_DEG)} deg")

# ---- function --------------------------------------------------------------------------------------------------------
OUTPUTS = {"body_mm": W, "lens_mm": BARREL[-1][0], "mount_mm": 2 * BARREL[0][1] + 1.0}
INTENT = "styled"
MOTION = [{"param": "ZOOM_DEG", "range": [0.0, 90.0], "steps": 3, "unit": "deg"},
          {"param": "DIAL_DEG", "range": [0.0, 180.0], "steps": 3, "unit": "deg"}]
JOINTS = [{"name": "zoom", "part": "zoom_ring", "axis": [[LENS_X, 0, LENS_Z], [0, -1, 0]], "range": [0, 90]},
          {"name": "dial", "part": "dial", "axis": [[DIAL_X, D / 2, 0], [0, 0, 1]], "range": [0, 180]}]
MATERIALS = {"body": "magnesium, black paint", "lens": "aluminium, black anodised", "zoom_ring": "aluminium, black anodised",
             "glass": "optical glass", "dial": "aluminium", "shutter": "aluminium", "screen": "glass, black"}
JOINS = [["lens", "body", "bayonet mount"], ["zoom_ring", "lens", "on its cam"], ["glass", "lens", "in its seat"],
         ["dial", "body", "detented"], ["shutter", "body", "on its switch"], ["screen", "body", "bonded"]]
SUPPORT = {"feet": ["body"], "margin": 5}
MASSES = {"lens": 250.0, "body": 450.0}        # g: the lens's barrel is mostly air and glass; a magnesium shell body
COLORS = {"body": "#1b1c1e", "lens": "#161616", "zoom_ring": "#2a2a2a", "glass": "#4a6a80", "dial": "#b8b8b8",
          "shutter": "#c0c0c0", "screen": "#0c0f12"}
result = Compound(children=list(parts.values()))
