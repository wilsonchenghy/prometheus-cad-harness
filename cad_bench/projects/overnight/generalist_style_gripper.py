# DESIGN SPEC: GENERALIST_STYLE_GRIPPER - a one-DoF two-finger cobot gripper modelled to LOOK like the standard hand
# Generalist AI shows on its robots: a LOOKALIKE from their photos (generalistai.com gallery and blogs, 2026; a Robot
# Report interview, Aug 2026), NOT their design. They publish no drawings or specs: every dimension below is ASSUMED,
# scaled from the photos against the arm's 63 mm tool plate.
# What the photos show (and this copies): a black collar ring on the tool flange and a compact rounded matte-black
# body tapering toward the fingers; a rounded black camera bar on top rising forward at ~50 deg over the pivots, held
# by a thin strut from a cap on the pivot ear (2 visible socket screws); the jaws swing on a linkage: black link
# plates with chamfered edges between two ears, exposed steel pins; each finger long, drooping ~10 deg away from the
# camera: a yellow printed claw on top (a wide root, a shaft, a flared knuckle with a round hole, a hooked tip) with rows of round pockets along its outline and black screw dots, a black
# block ("chin") hanging under its middle, the yellow tip wedge past it tapering to a chisel edge with a notched black
# tip cap (two dark tips). Their logo is not reproduced.
# Measured from side_hands.png (pixels, the 75 mm collar ring = 385 px, about 0.195 mm/px; the arm horizontal):
#   collar ring front -> ground pin 370 px = 0.96 D (72 mm; here 61 + the 14 mm collar); ground pin -> fingertip
#   685 px = 1.78 D (134 mm; here ~138); body height ~270-300 px = 0.70-0.78 D (53-58 mm; here 72: the STS3215's
#   38 mm along the pin axis sets it); chin depth under the beam ~205 px = 0.53 D (40 mm; here 35); the yellow tip
#   wedge 195 px long = 0.51 D (38 mm; here 44), ~150 px deep at its back; finger droop 15-20 deg; the top-face holes
#   ~25-30 px = 5-6 mm.
# What the sources say: "a one degree-of-freedom gripper", "simplicity and robustness", fingers swapped in about two
# minutes, on UR / Flexiv arms.
# Requirements first (REQUIRE): holds a 0.3 kg object with mu 0.5 and a safety of 2 at the servo's firmware torque
# limit (0.3 kg: the fingertips are 144 mm from the pivots); opens 2 - 110 mm (ASSUMED from the photos); the steel pinion and the cast link gears survive the servo's
# stall; ISO 9409-1-50-4-M6 mount (UR e-series / Flexiv); the wrist camera sees the fingertips; a yellow finger beam
# swaps with 3 screws.
# Frame: z = the approach axis (the arm's tool plate on z = 0, fingers toward +z), x = the jaws' travel, y up through
# the camera bar. GAP = the opening between the fingertip pads.
#   flange : an aluminium adapter disc (4 x M6 on PCD 50, a 31.5 mm spigot) bolted to the arm first; the body's back
#            collar slides over it and 4 x M3 go in from the sides.
#   drive  : one Feetech STS3250 bus servo (the STS3215's case, 4.9 N m) inside the body, its axis on y, a steel pinion (m 1.5, 14 teeth) on its
#            horn driving the right inner link's gear, which drives the left inner link's gear: the two counter-rotate.
#   linkage: per finger one geared link (28 mm) on a 4 mm steel pin pressed into two ears on the body's front; the
#            finger is pinned rigidly to it (2 pins): each finger swings about ONE pivot and opens in a V, as their
#            handheld data-collection gripper does (the owner's photo), so robot and demonstration fingers move alike.
#   fingers: a black printed block on the two link pins with the chin under the beam; the yellow TPU 95A beam + tip
#            screwed down onto it (3 x M3, black oxide: undo 3 to swap), a black TPU cap glued on its chisel.
#   camera : a 20 mm board camera (PLACEHOLDER) in a pocket under the upper end of the camera bar, looking down at
#            the fingertips; the bar's post screws to the body's roof from inside.
#   servo  : held between two stops under the roof and four rests on the bottom cover; it goes in from below.
#   not modelled: the bus / power lead to the arm's tool connector, the camera's USB lead.

import math
from build123d import *
from pcad import *

GAP = 2.0  # mm between the fingertip pads (MOTION input, 2 .. 110); at 10 the links
                                             # stand straight (the pinion's screws on the horn's holes)

# ---- independent parameters (all ASSUMED, from the photos) ----
M_G, Z_G, B_G = 1.5, 14, 13.0                # every gear: module, teeth, face width (13: the STS3250's stall)
R_G = M_G * Z_G / 2                          # 10.5 pitch radius
TOOTH = 360.0 / Z_G
ZP = 66.0                                    # pivot plane (the ears' pins)
XA1 = R_G                                    # the finger pivots (their gears mesh on x = 0)
L = 28.0                                     # link length, pivot to pivot
GAP0 = 10.0                                  # the opening with the links straight
D_PAD = XA1 - GAP0 / 2                       # the pad face, inboard of the inner finger pin
R_TIP = L + 116.0                            # pivot to the fingertip pad (Z_TIP below)
TH = math.degrees(math.asin((GAP / 2 - GAP0 / 2) / R_TIP))     # finger angle from +z toward the outside
ZS = ZP - 2 * R_G                            # 45: the servo's axis (its pinion meshes the right gear from behind)
YH = -5.6                                    # the servo's horn face
Y_G0 = YH + 1.2                              # -4.4: the gear slab's bottom (on the horn's mount plane)
Z0, Z1 = -9.0, 60.0                          # body back (the collar over the adapter) and front
W0, W1, Y_LO, Y_HI0, Y_HI1 = 72.0, 58.0, -47.2, 27.0, 24.5   # the roof falls toward the front (low, as the photos)
WALL = 3.0
Y_EAR = 18.5                                 # the ears' inner faces (the link plates run inside them)
PL_T, PL_W = 4.0, 9.0                        # link plates: thickness, width
Y_PL = 14.0                                  # link plates' inner faces
PIN_R = 2.0

parts = {}
C = (Align.CENTER, Align.CENTER, Align.MIN)


def along(shape, p, d):
    """a fastener (head on z = 0, shank down -z) at p, driven along direction d"""
    return Plane(origin=p, z_dir=tuple(-v for v in d)) * shape


def y_cyl(x, z, r, y0, y1):
    """a cylinder on the y axis through (x, z), from y0 to y1"""
    return Pos(x, y0, z) * Rot(X=-90) * Cylinder(r, y1 - y0, align=C)


def about_y(shape, x, z, deg):
    """turned about the y axis through (x, z), +deg toward +x from +z"""
    return Pos(x, 0, z) * Rot(Y=deg) * Pos(-x, 0, -z) * shape


def gear_y(x, z, phase):
    """a gear of the train, axis y, on the slab; a tooth at ``phase`` deg (from +x toward -z)"""
    return Plane(origin=(x, Y_G0, z), x_dir=(1, 0, 0), z_dir=(0, 1, 0)) * (Rot(Z=phase) * spur_gear(M_G, Z_G, B_G, backlash=0.1))


def w_at(z):
    return W0 + (W1 - W0) * (z - Z0) / (Z1 - Z0)


def y_hi(z):
    return Y_HI0 + (Y_HI1 - Y_HI0) * (z - Z0) / (Z1 - Z0)


# ---- the arm's flange (reference) and the adapter --------------------------------------------------------------
parts["robot_flange"] = Pos(0, 0, -20.0) * Cylinder(31.5, 12.0, align=C) - Pos(0, 0, -11.2) * Cylinder(15.85, 3.3, align=C)
adapter = Pos(0, 0, -8.0) * Cylinder(31.5, 8.0, align=C) + Pos(0, 0, -11.0) * Cylinder(15.75, 3.0, align=C)
M6_AT = [(25.0, 0.0), (0.0, 25.0), (-25.0, 0.0), (0.0, -25.0)]
SIDE_AT = [(sx, sy * 12.0) for sx in (-1, 1) for sy in (-1, 1)]      # the body's side screws: (side, y)
for x, y in M6_AT:                                            # counterbored for the M6 heads, flush on its face
    adapter -= Pos(x, y, -11.0) * Cylinder(3.3, 12.0, align=C)
    adapter -= Pos(x, y, -6.2) * Cylinder(5.5, 6.3, align=C)
X_RIM = math.sqrt(31.5 ** 2 - 12.0 ** 2)
for sx, y in SIDE_AT:                                         # M3 pilots into its rim, across x
    adapter -= Pos(sx * (X_RIM + 2.5), y, -4.5) * Rot(Y=-90 * sx) * Cylinder(1.3, 11.4, align=C)   # (from outside the round rim)
parts["flange_adapter"] = edge_break(adapter, 0.5, chamfer=True)
for i, (x, y) in enumerate(M6_AT):
    parts[f"flange_screw_{i + 1}"] = along(socket_head_screw("M6", 16, thread="pilot"), (x, y, -6.2), (0, 0, -1))
parts["robot_flange"] -= [Pos(x, y, -21.0) * Cylinder(2.5, 13.1, align=C) for x, y in M6_AT]

# ---- body: a tapered rounded shell, open at the front (the gears) and the bottom (the servo goes in) -------------
def section(z, inset, r):
    w, h = w_at(z) - 2 * inset, (y_hi(z) - Y_LO) - 2 * inset
    return Pos(0, (y_hi(z) + Y_LO) / 2, z) * RectangleRounded(w, h, r)


OUTER = safe_loft([section(Z0, 0, 17.0), section(Z1, 0, 13.0)])
R_COL = 37.5                                                  # the black collar ring on the flange (the photos)
RING = Pos(0, 0, Z0) * Cylinder(R_COL, 14.0, align=C)
body = OUTER + RING
body -= safe_loft([section(WALL, WALL, 14.0), section(Z1 - WALL, WALL, 10.0)])
body -= Pos(0, 0, Z0 - 0.1) * Cylinder(31.6, -Z0 + 0.1, align=C)               # the collar over the adapter
body -= Pos(0, 0, Z1 - WALL - 2.0) * Box(50.0, 2 * Y_EAR, WALL + 3.0, align=C)  # the front opening (gears, links)
body -= Pos(0, Y_LO - 0.1, 5.0) * Box(40.0, WALL + 0.2, 45.0, align=(Align.CENTER, Align.MIN, Align.MIN))   # bottom
for ye in (Y_EAR, -Y_EAR - 4.0):                              # the ears: the links' ground pivots
    ear = Pos(0, ye, Z1 - WALL) * Box(59.0, 4.0, ZP + 10.0 - Z1 + WALL, align=(Align.CENTER, Align.MIN, Align.MIN))
    body += fillet(ear.edges().filter_by(Axis.Y).group_by(Axis.Z)[-1], 8.0)
for x in (-XA1, XA1):                              # the pins' press holes
    body -= y_cyl(x, ZP, PIN_R, -Y_EAR - 4.1, Y_EAR + 4.1)
for x in (4.0, 17.0):                                         # the servo's stops, down to its case top
    body += Pos(x, -7.2, 20.0) * Rot(X=-90) * Cylinder(3.0, y_hi(20.0) - WALL + 0.5 + 7.2, align=C)
for sx in (-1, 1):                                            # the cover screws' bosses, on the floor
    for z in (6.0, 54.0):
        body += Pos(sx * 24.0, Y_LO + WALL, z) * Rot(X=-90) * Cylinder(4.0, 2.5, align=C)
        body -= Pos(sx * 24.0, Y_LO - 0.1, z) * Rot(X=-90) * Cylinder(1.25, WALL + 2.6, align=C)
for sx, y in SIDE_AT:                                         # the side screws, counterbored into the sides
    xs = w_at(-4.5) / 2
    body -= Pos(sx * (X_RIM - 0.1), y, -4.5) * Rot(Y=90 * sx) * Cylinder(1.7, xs - X_RIM + 1.0, align=C)
    body -= Pos(sx * (xs - 3.0), y, -4.5) * Rot(Y=90 * sx) * Cylinder(3.0, 4.0, align=C)
BAR_SCREWS = [(-6.0, 14.0), (6.0, 14.0)]
Y_SEAT = y_hi(BAR_SCREWS[0][1]) - WALL + 0.5                    # a flat seat for their heads under the sloping roof
for x, z in BAR_SCREWS:                                       # the camera bar's screws, up through the roof
    body -= Pos(x, Y_SEAT - 6.0, z) * Rot(X=-90) * Cylinder(3.2, 6.0, align=C)
    body -= Pos(x, Y_SEAT - 0.1, z) * Rot(X=-90) * Cylinder(1.7, WALL + 1.0, align=C)
parts["body"] = edge_break(body, 1.0)
for i, (sx, y) in enumerate(SIDE_AT):
    parts[f"body_screw_{i + 1}"] = along(socket_head_screw("M3", 10, thread="pilot"),
                                         (sx * (w_at(-4.5) / 2 - 3.0), y, -4.5), (-sx, 0, 0))

# ---- bottom cover (the servo's rests) ---------------------------------------------------------------------------
cover = edge_break(Pos(0, Y_LO, 30.0) * Rot(X=-90) * rounded_box(52.0, 52.0, 2.5, 6.0, align=(Align.CENTER, Align.CENTER, Align.MAX)), 0.8)
for x, z in ((4.0, 16.5), (15.5, 16.5), (4.0, 23.0), (15.5, 23.0)):     # (clear of the connector, z 27 - 35)
    cover += Pos(x, Y_LO, z) * Rot(X=-90) * Cylinder(4.0, -42.05 - Y_LO, align=C)
COVER_AT = [(sx * 24.0, z) for sx in (-1, 1) for z in (6.0, 54.0)]
for x, z in COVER_AT:
    cover -= Pos(x, Y_LO - 2.6, z) * Rot(X=-90) * Cylinder(1.7, 2.7, align=C)
parts["bottom_cover"] = edge_break(cover, 0.6)
for i, (x, z) in enumerate(COVER_AT):
    parts[f"cover_screw_{i + 1}"] = along(button_head_screw("M3", 8), (x, Y_LO - 2.5, z), (0, 1, 0))

# ---- servo and pinion -------------------------------------------------------------------------------------------
SERVO_AT = Plane(origin=(XA1, YH, ZS), x_dir=(0, 0, 1), z_dir=(0, 1, 0))
parts["servo"] = SERVO_AT * sts3215(horn=False)                        # the real case, the pinion on its spline
horn = Pos(0, 0, -STS3215["horn_t"]) * Cylinder(8.5, STS3215["horn_t"] + STS3215["mount_z"], align=C)   # (clear of the case-top strip)
horn += Cylinder(STS3215["hub_d"] / 2, STS3215["hub_h"], align=C)
horn -= [Pos(x, y, -3.0) * Cylinder(STS3215["horn_hole_d"] / 2, 5.0, align=C) for x, y in STS3215["horn_holes"]]
parts["servo_horn"] = about_y(SERVO_AT * horn, XA1, ZS, -TH)                # (turns with the pinion)
pin = gear_y(XA1, ZS, 0.0)
pin -= y_cyl(XA1, ZS, 2.7, Y_G0 - 0.1, Y_G0 + 1.7)                            # the horn's hub
HORN = [(XA1 + dx, ZS + dz) for dx, dz in ((4.95, 4.95), (-4.95, 4.95), (-4.95, -4.95), (4.95, -4.95))]
for x, z in HORN:
    pin -= y_cyl(x, z, 1.2, Y_G0 - 0.1, Y_G0 + B_G + 0.1)
    pin -= y_cyl(x, z, 2.0, Y_G0 + B_G - 2.0, Y_G0 + B_G + 0.1)               # counterbores for the M2 heads
parts["pinion"] = about_y(pin, XA1, ZS, -TH)
for i, (x, z) in enumerate(HORN):
    p = about_y(Pos(x, 0, z) * Box(0.1, 0.1, 0.1), XA1, ZS, -TH).center()
    parts[f"pinion_screw_{i + 1}"] = along(socket_head_screw("M2", 12, thread="pilot"), (p.X, Y_G0 + B_G - 2.0, p.Z), (0, -1, 0))

# ---- the four-bars ----------------------------------------------------------------------------------------------
FP2 = 9.0                                      # the finger's second pin, down the link


def plates(x):
    """a link's two plates along +z from (x, ZP), rounded ends, the pin holes cut later"""
    out = None
    for y0 in (Y_PL, -Y_PL - PL_T):
        p = Pos(x, y0, ZP) * Box(PL_W, PL_T, L, align=(Align.CENTER, Align.MIN, Align.MIN))
        p += y_cyl(x, ZP, PL_W / 2, y0, y0 + PL_T) + y_cyl(x, ZP + L, PL_W / 2, y0, y0 + PL_T)
        out = p if out is None else out + p
    return out


def inner_link(s):
    x = s * XA1
    k = plates(x) + y_cyl(x, ZP, 5.0, -Y_PL - PL_T, Y_PL + PL_T)                # the hub across, on the pin
    k += gear_y(x, ZP, TOOTH / 2 if s > 0 else 0.0)            # right: a gap toward -x and a tooth toward -z
    k -= y_cyl(x, ZP, PIN_R + 0.1, -30, 30)
    k -= y_cyl(x, ZP + L, PIN_R, -30, 30) + y_cyl(x, ZP + L - FP2, PIN_R, -30, 30)    # the finger's two pins (press fit)
    return about_y(edge_break(k, 0.5), x, ZP, s * TH)


# Each finger (photos): a long yellow printed claw on top, rows of round pockets on its top face, running from the
# pins to a chisel tip; a black block (the "chin") hanging under its middle; the yellow tip wedge past the chin.
# Frame: the right finger, its upper pin at the origin, the lower FP2 below, pins on y; +y up (the camera's side), +z out.
X_PAD = -D_PAD                                 # the gripping face (both parts flush on it)
XB1 = 13.0                                     # the beam's outer side
Y_B0, Y_B1 = 13.0, 25.0                        # the beam's underside (on the chin) and top: the beam runs along the
                                               # body's top line, on the camera's side (side_hands.png)
Z_B0, Z_FLAT, Z_CHIN, Z_TIP = 6.0, 72.0, 70.0, 116.0
Z_TAIL = -10.0                                 # the beam's tail end, back over the links
TIP_Y = (-1.0, 4.0)                            # the chisel edge, low on the wedge (the photos)
SCREW_TIP = [(2.0, 10.0), (8.0, 10.0), (5.0, 56.0)]          # (x, z): 2 by the pins, 1 along (undo 3 to swap)
TILT = Rot(X=10.0)                             # the finger droops 10 deg away from the camera's side (the photos), about
                                               # the inner pin; the block round the pins stays square to them


def yz_prism(pts, x0, x1):
    """a polygon in the (z, y) plane, extruded across x from x0 to x1"""
    return Plane(origin=(x0, 0, 0), x_dir=(0, 0, 1), z_dir=(-1, 0, 0)) * extrude(Polygon(*[(z, y) for z, y in pts], align=None), x1 - x0)


# The yellow part's planform seen from above (top_fingers_owner.png): a curvy claw: wide root on the two screws, a
# narrower shaft set back from the gripping face (the black chin shows along the inside), a flared knuckle with a
# round hole, a short hook turned in to the chisel tip, a notch behind it. (x, z) in the finger's frame, around once.
PLAN = [(-3.0, Z_TAIL), (12.0, Z_TAIL), (13.0, 5.0), (11.0, 20.0), (10.5, 40.0), (10.0, 58.0), (12.5, 66.0),
        (14.0, 78.0), (13.0, 95.0), (9.0, 108.0), (3.0, Z_TIP), (-5.5, Z_TIP), (-5.5, 108.0), (-4.5, 100.0),
        (-1.5, 92.0), (-3.0, 84.0), (-1.0, 76.0), (0.5, 66.0), (0.0, 40.0), (-0.5, 20.0), (-3.0, 5.0)]
KNUCKLE_HOLE = (6.0, 88.0)                     # the round hole in the knuckle (x, z), 4 mm, through


def smooth_loop(pts, n=6):
    """a closed Catmull-Rom curve through pts, as a dense polygon"""
    out = []
    for k in range(len(pts)):
        p0, p1, p2, p3 = (pts[(k + d) % len(pts)] for d in (-1, 0, 1, 2))
        for i in range(n):
            t = i / n
            out.append(tuple(0.5 * (2 * p1[c] + (-p0[c] + p2[c]) * t + (2 * p0[c] - 5 * p1[c] + 4 * p2[c] - p3[c]) * t * t
                                    + (-p0[c] + 3 * p1[c] - 3 * p2[c] + p3[c]) * t ** 3) for c in (0, 1)))
    return out


PLAN_LOOP = smooth_loop(PLAN)
CHIN_PLAN = [(-8.0, Z_TAIL)] + PLAN[1:11] + [(-8.0, Z_TIP)]
CHIN_LOOP = smooth_loop(CHIN_PLAN)   # the claw's outer edge, straight inside:
                                                                            # the chin's outer face flush with the yellow


def plan_prism(pts):
    """the planform as a prism through all y: one periodic spline through ``pts`` (one smooth side face, no facets)"""
    return Rot(X=90) * extrude(Face(Wire([Spline(*[(x, z, 0) for x, z in pts], periodic=True)])), 80.0, both=True)


def _inside(p, loop):
    x, z, c = p[0], p[1], False
    for (x1, z1), (x2, z2) in zip(loop, loop[1:] + loop[:1]):
        if (z1 > z) != (z2 > z) and x < x1 + (z - z1) * (x2 - x1) / (z2 - z1):
            c = not c
    return c


def _edge_dist(p, loop):
    best = 1e9
    for (x1, z1), (x2, z2) in zip(loop, loop[1:] + loop[:1]):
        dx, dz = x2 - x1, z2 - z1
        t = max(0.0, min(1.0, ((p[0] - x1) * dx + (p[1] - z1) * dz) / (dx * dx + dz * dz or 1.0)))
        best = min(best, math.hypot(p[0] - x1 - t * dx, p[1] - z1 - t * dz))
    return best


def hole_rows(loop, offsets=(2.2, 5.6, 9.0), step=3.8, r=1.0, keep=()):
    """round pockets in rows following the outline (the photos' "ribs"), each row ``step`` apart along it, rows at
    ``offsets`` in from the edge where the part is wide enough; clear of the ``keep`` points (x, z, radius)"""
    area = sum(x1 * z2 - x2 * z1 for (x1, z1), (x2, z2) in zip(loop, loop[1:] + loop[:1])) / 2
    sgn = 1.0 if area > 0 else -1.0                              # the inward normal's side
    pts = []
    for d in offsets:
        carry = 0.0
        for (x1, z1), (x2, z2) in zip(loop, loop[1:] + loop[:1]):
            seg = math.hypot(x2 - x1, z2 - z1)
            if seg < 1e-9:
                continue
            nx, nz = -sgn * (z2 - z1) / seg, sgn * (x2 - x1) / seg
            u = carry
            while u < seg:
                q = (x1 + (x2 - x1) * u / seg + nx * d, z1 + (z2 - z1) * u / seg + nz * d)
                if (_inside(q, loop) and _edge_dist(q, loop) >= r + 0.9 and Z_TAIL + 2 <= q[1] <= Z_TIP - 4
                        and all(math.hypot(q[0] - kx, q[1] - kz) >= kr + r + 0.8 for kx, kz, kr in keep)
                        and all(math.hypot(q[0] - a, q[1] - b) >= step * 0.8 for a, b in pts)):
                    pts.append(q)
                u += step
            carry = u - seg
    return pts


def top_y(z):
    """the beam's top surface at z (flat, then down the tip's slope)"""
    return Y_B1 if z <= Z_FLAT else Y_B1 - (z - Z_FLAT) * (Y_B1 - TIP_Y[1]) / (Z_TIP - Z_FLAT)


def finger_half():
    """the black part: the block round the two pins and the chin under the beam"""
    root = Pos(8.25, 0, -3.0) * Box(23.5, 2 * Y_PL - 1.0, 18.0)                 # between the link plates, z -12 .. 6:
    # down toward the ground pins (the side-on window closed); its inner corner stays >= 15 mm from the inner
    # ground pin over the whole swing (28 - |(-3.5, -12)|), clear of the gear's 11.6 mm tips
    chin = yz_prism([(2.0, Y_B0), (Z_CHIN, Y_B0), (Z_CHIN, -8.0), (63.0, -18.0), (46.0, -22.0), (20.0, -21.0),
                     (9.0, -5.0)], X_PAD, 11.0)                         # a long flat underside, sweeping up at the front                         # (its back clear of the lower link plates)
    try:
        chin = fillet(chin.edges().filter_by(Axis.X), 4.0)
    except Exception:
        pass
    for x, z in SCREW_TIP:                                       # pilots for the yellow beam's screws
        chin -= Pos(x, Y_B0 + 0.1, z) * Rot(X=90) * Cylinder(1.25, 9.0, align=C)
    f = root + TILT * (chin & plan_prism(CHIN_PLAN))
    for z in (0.0, -FP2):
        f -= y_cyl(0.0, z, PIN_R + 0.05, -20, 20)                # on the link's two pins (it turns with the link)
    return edge_break(unify(f), 1.0)


def tip_half():
    """the yellow part: the side profile (beam on top, the tip wedge past the chin) cut to the claw planform, rows of
    round pockets on top (the photos' "ribs": blind, 2 mm deep), the knuckle's round hole, 3 screws"""
    # one side profile; its tail runs back over the link plates to the pivot cap (the photos: yellow from the cap to
    # the tip), above the plates' 18 mm tops; at the widest swing it stays over the ears' and the cap's tops (z >= 79)
    t = yz_prism([(Z_TAIL, 19.5), (Z_TAIL, Y_B1), (Z_FLAT, Y_B1), (Z_TIP, TIP_Y[1]), (Z_TIP, TIP_Y[0]),
                  (Z_CHIN, -9.0), (Z_CHIN, Y_B0), (Z_B0, Y_B0), (Z_B0, 19.5)], -8.0, 18.0)
    pad_side = Pos(X_PAD, 0, 0) * Box(60.0, 400.0, 400.0, align=(Align.MIN, Align.CENTER, Align.CENTER))   # (the spline
    t = edge_break(unify(t & plan_prism(PLAN) & pad_side), 0.8)                                          #  stays off the pad plane)
    keep = [(x, z, 2.9) for x, z in SCREW_TIP] + [(*KNUCKLE_HOLE, 2.0)]
    for x, z in hole_rows(PLAN_LOOP, keep=keep):
        t -= Pos(x, top_y(z) - 2.0, z) * Rot(X=-90) * Cylinder(1.0, 3.5, align=C)
    t -= Pos(KNUCKLE_HOLE[0], -20.0, KNUCKLE_HOLE[1]) * Rot(X=-90) * Cylinder(2.0, 50.0, align=C)
    for x, z in SCREW_TIP:                                       # the screws, heads sunk 1 mm (black dots on yellow)
        t -= Pos(x, Y_B0 - 0.1, z) * Rot(X=-90) * Cylinder(1.7, Y_B1 - Y_B0 + 0.2, align=C)
        t -= Pos(x, Y_B1 - 3.0, z) * Rot(X=-90) * Cylinder(2.9, 3.1, align=C)
    return TILT * t


FINGER, TIP = finger_half(), tip_half()
PAD = Pos((X_PAD + 3.0) / 2, sum(TIP_Y) / 2, Z_TIP) * Box(3.0 - X_PAD, TIP_Y[1] - TIP_Y[0] + 1.0, 2.2,
                                                           align=(Align.CENTER, Align.CENTER, Align.MIN))
PAD -= Pos((X_PAD + 3.0) / 2, sum(TIP_Y) / 2, Z_TIP + 1.0) * Box(3.2 - X_PAD, 1.4, 1.4, align=(Align.CENTER, Align.CENTER, Align.MIN))
PAD = TILT * edge_break(PAD, 0.3)                                # a black cap on the chisel, notched: two dark tips


def place(s, shape):
    """a right-finger shape onto the side ``s`` (the left: mirrored across x, the beam stays on top)"""
    return about_y(Pos(s * XA1, 0, ZP + L) * (shape if s > 0 else mirror(shape, about=Plane.YZ)), s * XA1, ZP, s * TH)


for side, s in (("right", 1), ("left", -1)):
    parts[f"inner_link_{side}"] = inner_link(s)
    parts[f"proximal_{side}"] = place(s, FINGER)
    parts[f"fingertip_{side}"] = place(s, TIP)
    parts[f"tip_pad_{side}"] = place(s, PAD)
    for k, (x, z) in enumerate(SCREW_TIP):
        parts[f"tip_screw_{side}_{k + 1}"] = place(s, TILT * along(socket_head_screw("M3", 16, thread="pilot"), (x, Y_B1 - 3.0, z), (0, -1, 0)))
    parts[f"ground_pin_{side}"] = y_cyl(s * XA1, ZP, PIN_R, -Y_EAR - 4.0, Y_EAR + 4.0)
    for k, z in enumerate((0.0, -FP2)):
        parts[f"finger_pin_{side}_{k + 1}"] = place(s, y_cyl(0.0, z, PIN_R, -Y_PL - PL_T, Y_PL + PL_T))

# ---- camera bar on top, rising forward; a 20 mm board camera under its front end (PLACEHOLDER) -------------------
BAR_A = math.radians(38.0)                                    # the bar rises forward at ~38 deg, its top over the pivots
BAR_T = 18.0                                                  # its thickness (the photos' bar is slim)
Z_BAR = 20.0                                                  # its rear underside edge over the roof (the photos)
BAR = Plane(origin=(0, y_hi(Z_BAR) + 4.0 + BAR_T / 2 * math.cos(BAR_A), Z_BAR - BAR_T / 2 * math.sin(BAR_A)), x_dir=(1, 0, 0),
            z_dir=(0, math.sin(BAR_A), math.cos(BAR_A)))      # its rear underside edge 4 mm over the roof's back
ZC = 50.0                                                     # the camera's place along the bar
bar = rounded_box(26.0, BAR_T, 70.0, 6.0, vertical_only=False, align=C)
bar -= Pos(0, -8.8, ZC) * Box(21.0, 8.6, 21.0)                                 # the camera's pocket, open below
CAM_HOLES = [(sx * 7.5, ZC + sz * 7.5) for sx in (-1, 1) for sz in (-1, 1)]
for x, z in CAM_HOLES:
    bar -= Pos(x, -4.6, z) * Rot(X=-90) * Cylinder(0.8, 5.0, align=C)
bar = BAR * bar
post = Pos(0, y_hi(14.0) - 1.0, 14.0) * Box(22.0, 18.0, 14.0, align=(Align.CENTER, Align.MIN, Align.CENTER)) - OUTER - RING   # on the roof
bar += post
for x, z in BAR_SCREWS:                                       # (the pilots after the union: the bar's end is over them)
    bar -= Pos(x, Y_SEAT, z) * Rot(X=-90) * Cylinder(1.25, 10.0, align=C)
# the pivot cap on the upper ear (keeps the pins in) and its strut up to the bar, square to the bar's underside
YL = Vector(0, math.cos(BAR_A), -math.sin(BAR_A))             # the bar's local +y (its top's normal) in the world
ZL = Vector(0, math.sin(BAR_A), math.cos(BAR_A))
O_BAR = BAR.origin
FOOT = Vector(0, Y_EAR + 4.0 + 2.5, 72.0)
# FOOT + s * YL = O_BAR - 13 * YL + t * ZL  (in y, z): s + 13 = (O_BAR - FOOT) . YL, t = (FOOT - O_BAR) . ZL
S_STRUT = (O_BAR - FOOT).dot(YL) - BAR_T / 2
T_STRUT = (FOOT - O_BAR).dot(ZL)
STRUT = Plane(origin=FOOT + YL * 0.5, x_dir=(1, 0, 0), z_dir=YL) * Box(30.0, 3.0, S_STRUT - 0.5, align=C)   # a thin bracket plate
cap = Pos(0, Y_EAR + 4.0, 69.75) * Box(54.0, 2.5, 16.5, align=(Align.CENTER, Align.MIN, Align.CENTER))   # (in front of the roof)
cap = fillet(cap.edges().filter_by(Axis.Y), 6.0) + STRUT
CAP_AT = [(-18.0, 70.0), (18.0, 70.0)]
for x, z in CAP_AT:
    cap -= Pos(x, Y_EAR + 4.0 - 0.1, z) * Rot(X=-90) * Cylinder(1.7, 2.7, align=C)
    parts["body"] -= Pos(x, Y_EAR + 4.0 + 0.1, z) * Rot(X=90) * Cylinder(1.25, 3.8, align=C)
STRUT_SCREW = O_BAR + YL * (BAR_T / 2 - 3.0) + ZL * T_STRUT                 # its head in a counterbore in the bar's top
bar -= Plane(origin=STRUT_SCREW, x_dir=(1, 0, 0), z_dir=YL) * Cylinder(2.9, 3.2, align=C)
bar -= Plane(origin=STRUT_SCREW, x_dir=(1, 0, 0), z_dir=-YL) * Cylinder(1.7, BAR_T - 2.8, align=C)
cap -= Plane(origin=O_BAR - YL * (BAR_T / 2 - 0.1) + ZL * T_STRUT, x_dir=(1, 0, 0), z_dir=-YL) * Cylinder(1.3, 14.5, align=C)
parts["camera_bar"] = edge_break(bar, 1.0)
TAG_AT, TAG_S = (0.0, 75.6), 4.4                              # a square fiducial (AprilTag-style) for the camera, on the cap in front of the bracket (seen from above)
tag = Pos(TAG_AT[0], Y_EAR + 6.5, TAG_AT[1]) * Box(TAG_S, 0.6, TAG_S, align=(Align.CENTER, Align.MIN, Align.CENTER))
cells = [(1, 1), (2, 1), (4, 1), (1, 2), (3, 2), (4, 2), (2, 3), (3, 3), (1, 4), (3, 4), (4, 4)]   # a generic 4x4 code
c_s = TAG_S / 6.0
tag_ink = Compound([Pos(TAG_AT[0] + (i - 2.5) * c_s, Y_EAR + 7.1, TAG_AT[1] + (j - 2.5) * c_s) *
                    Box(c_s, 0.2, c_s, align=(Align.CENTER, Align.MIN, Align.CENTER)) for i, j in cells])
tag_ink += Pos(TAG_AT[0], Y_EAR + 7.1, TAG_AT[1]) * (Box(TAG_S, 0.2, TAG_S, align=(Align.CENTER, Align.MIN, Align.CENTER)) -
                                                     Box(TAG_S - 2 * c_s, 0.4, TAG_S - 2 * c_s))   # its black border
parts["fiducial_tag"] = tag
parts["fiducial_ink"] = tag_ink
parts["pivot_cap"] = edge_break(cap, 0.6)
for i, (x, z) in enumerate(CAP_AT):
    parts[f"cap_screw_{i + 1}"] = along(socket_head_screw("M3", 6, thread="pilot"), (x, Y_EAR + 6.5, z), (0, -1, 0))
L_STRUT_SCREW = max(n for n in (12, 16, 20, 25, 30, 35) if n <= BAR_T - 3.0 + min(12.0, S_STRUT - 1.0))   # into the bracket's pilot
parts["strut_screw"] = along(socket_head_screw("M3", L_STRUT_SCREW, thread="pilot"), tuple(STRUT_SCREW), tuple(-YL))
cam = Pos(0, -5.3, ZC) * Box(20.0, 1.6, 20.0)                                  # the board
cam += Pos(0, -7.6, ZC) * Box(9.0, 3.0, 9.0)                                   # lens holder
cam += Pos(0, -9.1, ZC) * Rot(X=90) * Cylinder(4.0, 2.2, align=C)            # lens
for x, z in CAM_HOLES:
    cam -= Pos(x, -5.3, z) * Box(2.2, 1.8, 2.2)
parts["wrist_camera"] = BAR * cam
for i, (x, z) in enumerate(CAM_HOLES):
    parts[f"camera_screw_{i + 1}"] = BAR * along(socket_head_screw("M2", 5, thread="pilot"), (x, -6.1, z), (0, 1, 0))
for i, (x, z) in enumerate(BAR_SCREWS):
    parts[f"bar_screw_{i + 1}"] = along(socket_head_screw("M3", 10, thread="pilot"), (x, Y_SEAT, z), (0, 1, 0))

# ---- declarations -----------------------------------------------------------------------------------------------
SIDES = ("right", "left")
SCREWS = [n for n in parts if "screw" in n or "_nut_" in n]
PINS = [n for n in parts if "_pin_" in n]
LINKS = [f"inner_link_{s}" for s in SIDES]
PRINTED = ["body", "bottom_cover", "camera_bar", "pivot_cap", "proximal_right", "proximal_left"]
PURCHASED = ["servo", "servo_horn", "pinion", "wrist_camera", "robot_flange", "fiducial_tag", "fiducial_ink", *SCREWS, *PINS]
PLACEHOLDER = {"robot_flange": "the arm's ISO 9409-1-50-4-M6 tool flange (UR e-series / Flexiv), for the screws",
               "wrist_camera": "a 20 mm board camera with a short M8 lens, drawn as board + holder + lens envelope"}
MATERIALS = {**{n: "PETG" for n in PRINTED}, **{n: "Zamak 3" for n in LINKS},
             "fingertip_right": "TPU 95A", "fingertip_left": "TPU 95A", "tip_pad_right": "TPU 85A",
             "tip_pad_left": "TPU 85A", "flange_adapter": "aluminium 6061", "pinion": "steel",
             **{n: "steel" for n in SCREWS + PINS}}
PROCESS = {"flange_adapter": "turned", **{n: "cast" for n in LINKS}}
COLORS = {**{n: "#18181a" for n in ("body", "bottom_cover", "camera_bar", "pivot_cap")},
          **{n: "#101012" for n in parts if n.startswith("tip_screw")},
          **{n: "#26262a" for n in LINKS}, "proximal_right": "#1e1e21", "proximal_left": "#1e1e21",
          "fingertip_right": "#f2b21b", "fingertip_left": "#f2b21b",
          "fiducial_tag": "#f4f4f2", "fiducial_ink": "#111111", "tip_pad_right": "#141414",
          "tip_pad_left": "#141414", "flange_adapter": "#b8bcc2", **{n: "#c9ccd1" for n in PINS}}
MASSES = {"robot_flange": 0.0, "wrist_camera": 5.0}

JOINS = [["flange_adapter", "robot_flange", "screwed (4 x M6, on its 31.5 mm spigot)"],
         ["body", "flange_adapter", "screwed (4 x M3 in from the sides, its collar over the adapter)"],
         ["servo", "body", "clamped between the two stops under the roof and the cover's four rests"],
         ["bottom_cover", "body", "screwed (4 x M3)"],
         ["servo_horn", "servo", "on its output spline (the servo's own screw)"],
         ["pinion", "servo_horn", "screwed (4 x M2 into the horn)"],
         ["camera_bar", "body", "screwed (2 x M3 up through the roof)"],
         ["wrist_camera", "camera_bar", "screwed (4 x M2 into its pocket)"],
         *[[f"ground_pin_{s}", "body", "press fit in both ears"] for s in SIDES],
         *[[f"inner_link_{s}", f"ground_pin_{s}", "turns on it (running fit, between the ears)"] for s in SIDES],
         *[[f"finger_pin_{s}_{k}", f"inner_link_{s}", "press fit"] for s in SIDES for k in (1, 2)],
         *[[f"proximal_{s}", f"finger_pin_{s}_{k}", "slip fit on both pins (fixed to the link: they swing as one)"] for s in SIDES for k in (1, 2)],
         *[[f"fingertip_{s}", f"proximal_{s}", "screwed (3 x M3 down through the beam into the chin: undo 3 to swap)"] for s in SIDES],
         ["pivot_cap", "body", "screwed (2 x M3 into the upper ear; it keeps the pins in)"],
         ["pivot_cap", "camera_bar", "screwed (1 x M3 down through the bar into its strut)"],
         *[[f"tip_pad_{s}", f"fingertip_{s}", "glued (cyanoacrylate)"] for s in SIDES],
         ["fiducial_tag", "pivot_cap", "glued (a printed vinyl sticker)"], ["fiducial_ink", "fiducial_tag", "glued (printed on it)"]]
FEATURE_PURPOSE = {**{f"fingertip_{sd}": [{"cuts": "all", "for": "rows of round pockets along the outline (grip texture, light, as the photos), the knuckle's hole and its 3 screws"},
                                          {"d": 2.0, "for": "the blind grip-texture pockets (2 mm deep) in rows along the claw's outline, as the photos"},
                                          {"d": 4.0, "for": "the knuckle's round through hole (a lanyard / light hole, as the photos)"}]
                      for sd in ("right", "left")},
                   "body": [{"at": [0.0, 0.0, Z1 - 1.5], "for": "the gears and the links pass out of the body"},
                            {"at": [0.0, Y_LO + 1.5, 30.0], "for": "the servo goes in from below; the cover's rests"},
                            {"at": [0.0, 0.0, -4.5], "for": "the collar over the flange adapter"}],
                   "camera_bar": [{"at": [round(v, 2) for v in BAR.from_local_coords((0, -10.0, ZC))], "for": "the camera's pocket"}]}

ASSEMBLY = ["robot_flange", "flange_adapter", *[f"flange_screw_{i}" for i in range(1, 5)], "body",
            *[f"body_screw_{i}" for i in range(1, 5)],
            [["camera_bar", "wrist_camera", *[f"camera_screw_{i}" for i in range(1, 5)]]], "bar_screw_1", "bar_screw_2",
            [["servo", "servo_horn", "pinion", *[f"pinion_screw_{i}" for i in range(1, 5)]]],
            "bottom_cover", *[f"cover_screw_{i}" for i in range(1, 5)],
            *LINKS, *[f"ground_pin_{s}" for s in SIDES],
            "pivot_cap", "cap_screw_1", "cap_screw_2", "strut_screw", "fiducial_tag", "fiducial_ink",
            *[n for s in SIDES for n in (f"proximal_{s}", f"finger_pin_{s}_1", f"finger_pin_{s}_2",
                                          f"fingertip_{s}", f"tip_screw_{s}_1", f"tip_screw_{s}_2",
                                          f"tip_screw_{s}_3", f"tip_pad_{s}")]]

MOTION = {"param": "GAP", "range": [2.0, 110.0], "steps": 5, "unit": "mm"}  # two geared fingers: MOTION, not JOINTS
GEAR_PAIRS = [("pinion", "inner_link_right"), ("inner_link_right", "inner_link_left")]

# ---- the grip, from the servo -----------------------------------------------------------------------------------
STALL = 4.9                                                   # Feetech STS3250 datasheet (50 kg cm), 12 V
GRIP_LIMIT_NM = 3.0                                           # ASSUMED firmware torque limit (about 60 % of stall)
PAYLOAD_KG, MU, SAFETY = 0.3, 0.5, 2.0
grip_n = GRIP_LIMIT_NM / 2 / (R_TIP / 1000.0)                 # per finger at the pads (the servo's torque split over two)
need_n = PAYLOAD_KG * 9.81 * SAFETY / (2 * MU)                # two pads, friction on both
stress_stall = gear_bending_stress(M_G, Z_G, B_G, STALL)
OUTPUTS = {"gap_mm": GAP, "servo_deg": -TH, "grip_N": round(grip_n, 1), "need_N": round(need_n, 1),
           "gear_stall_MPa": round(stress_stall, 1), "stroke_mm": 108.0}
REQUIRE = [{"output": "grip_N", "min": round(need_n, 1), "why": "holds 0.3 kg with mu 0.5 and a safety of 2 at the firmware limit"},
           {"output": "stroke_mm", "min": 100.0, "why": "opens 2 - 110 mm (the handheld one opens wide, the owner's photo)"},
           {"output": "gear_stall_MPa", "max": 90.0, "why": "the cast Zamak link gears survive the servo's full stall"}]
ACTUATORS = {"GAP": {"output": "servo_deg", "model": "STS3250", "stall_Nm": STALL, "speed_dps": 270.0,
                     "travel": [-50.0, 15.0], "rate_dps": 100.0,
                     "load_Nm": round(need_n * 180.0 / math.pi / 1000.0, 3),   # the grip on GAP (N, per mm-degree units)
                     "safety": 2.0}}

CHOICES = {"actuator": {"needs": "one DoF, ~2.1 N m on the gear train to grip 0.3 kg at 144 mm fingers, position and current read-back, one bus wire",
                        "pick": "Feetech STS3250 12 V bus servo (4.9 N m stall in the STS3215's case, 12-bit encoder, torque limit in firmware)",
                        "over": "the STS3215: 2.94 N m grips only 0.18 kg at these fingers; a GL30 gimbal BLDC: 0.28 N m needs a gearbox"},
           "jaw drive": {"needs": "fingers that move like their handheld gripper's (one pivot each, opening in a V), symmetric, wide open",
                         "pick": "one pivot per finger, the two finger gears meshed and driven by one pinion",
                         "over": "parallel four-bars: pads stay parallel but the robot's fingers would not match the demonstrations; a rail: a wide box"},
           "fingers": {"needs": "swap in two minutes, grip with mu ~0.5, survive crashes",
                       "pick": "TPU 95A printed fingertips on a tongue, 2 screws each, a softer tip pad",
                       "over": "rigid PETG tips: mu ~0.3 and crack on a crash"}}

BOM = {"servo": ("Feetech STS3250 12 V serial bus servo", "$32"), "servo_horn": ("comes with the servo (its aluminium horn)", "$0"), "robot_flange": ("the arm's own tool flange (not bought)", "$0"),
       "pinion": ("steel spur gear m1.5 14 T, 13 wide, bored to the horn", "$6"),
       "inner_link_*": ("cast Zamak 3 geared finger link (or printed PA12 for a prototype)", "$4 each"),
       "*_pin_*": ("4 mm steel dowel pins", "$0.3 each"), "wrist_camera": ("20 mm board camera, M8 lens (USB)", "$15"),
       "flange_adapter": ("6061 disc, turned (or buy an ISO 50 adapter)", "$15"),
       "fingertip_*": ("printed TPU 95A, yellow", "$1 each"), "tip_pad_*": ("printed TPU 85A, black", "$0.2 each"),
       "*screw*": ("M2 / M3 / M6 screws (black-oxide M3 on the fingertips)", "$4"),
       "pivot_cap": ("printed PETG, black", "$0.5"),
       "fiducial_*": ("an 8 mm AprilTag sticker (vinyl)", "$0.1")}
REFERENCES = {"body": {"like": "Generalist AI's standard two-finger gripper (photos only, no published specs)",
                       "url": "https://generalistai.com/blog/towards-machines-with-a-thousand-hands"},
              "fingertip_right": {"like": "their yellow printed fingertips; one-DoF, fingers swapped in about two minutes",
                                  "url": "https://www.therobotreport.com/how-generalist-uses-human-demonstration-data-robot-learning/"}}
IMPROVE = [{"what": "a lower body (about 55 mm): a flatter actuator along the pin axis (a pancake BLDC + a gear stage)",
             "why": "the STS3215's 38 mm along the pin axis keeps the body at 72 mm; theirs measures 53-58", "parts": ["body", "servo"]},
            {"what": "sculpt the chin's sides and the tip wedge's flanks (theirs are drafted, ours are straight extrusions)",
             "why": "side on they match; at three-quarter view ours read as slabs",
             "parts": ["body", "bottom_cover"]},
            {"what": "shroud the last of the link window (a black cosmetic plate on each link, or deeper ears)",
             "why": "the finger's root and the beam's tail now reach back to the pivot cap, but a 4-6 mm slot of links still shows side on",
             "parts": ["proximal_right", "inner_link_right", "body"]},
            {"what": "wire the servo bus and the camera to the arm's tool connector (an RS485-TTL adapter inside)",
             "why": "the leads are not modelled", "parts": ["body", "servo", "wrist_camera"]},
            {"what": "measure a real one (or their video frames) and correct the proportions",
             "why": "every dimension is scaled from a few photos", "parts": ["body", "camera_bar"]}]
