# DESIGN SPEC: GAME_CONTROLLER - a wireless (Bluetooth LE) game controller: a sculpted two-piece shell, two analog
# sticks, a D-pad, four face buttons, home / view / menu, two bumpers, two analog triggers with return springs and
# hall sensors, two rumble motors in the grips, a LiPo charged over USB-C, one main PCB of my own.
# World: x to the player's right, y forward (away from the player, toward the triggers), z up, mm. The shell's centre
# top is near z = 18; the main board lies at z 2.0 .. 3.6, clamped between the two shell halves' bosses.
#   form   : body + two grips, each one loft (shell_form.py), joined by a tangent blend (pcad.blend_join, freeblend):
#            one valid solid with no crease where the grips meet the body. Hollowed to a 2 mm wall by the same lofts
#            inset (the cavity), split at the board's underside into the top shell (face plate) and the bottom shell.
#   holding: 5 x M2 screws from below, through bottom-shell bosses and the board, into pilot holes in top-shell
#            bosses: the board is clamped between the bosses. A 1.2 mm lip on the bottom shell locates the top.
#   sticks : two ALPS RKJXV-style 2-axis stick modules (pots + push switch) soldered to the board, a moulded thumb cap
#            on each lever; +-25 deg tilt (MOTION), the cap clears the shell and the hole round the stem.
#   buttons: TE TL3342 SMD tact switches under every cap (A/B/X/Y, D-pad 4, home, view, menu); caps retained by a
#            flange under the face plate. D-pad: one cross cap rocking on a centre nub, a switch under each arm.
#   bumpers: a piece of the shell's own front shoulder on a pin at its inner end (axis z); a nub on its back presses
#            a Panasonic EVQ-PUJ side-push switch at the board's front edge after 0.5 mm.
#   triggers: a blade on a 2 mm steel pin (axis x) in two bottom-shell lugs, 22 deg of pull (MOTION), a torsion
#            spring returns it; a magnet in its arm swings toward a DRV5055 hall sensor on the board's underside.
#   power  : 1S LiPo pouch 703048 (1000 mAh, ASSUMED outline, no STEP), JST-PH lead to the board; MCP73831 charger
#            from USB-C (GCT USB4105), 3.3 V LDO, nRF52840 module (Raytac MDBT50Q) with its antenna at the front edge
#            under plastic only.
#   ASSUMED: the stick module's outline and pins (an ALPS RKJXV1224005-like part drawn from its datasheet outline
#            from memory, no STEP), the rumble motors (12 x 15.5 mm ERM, a generic part), the LiPo pouch outline,
#            the torsion spring's rate, the nRF pin assignment (to be checked against the module datasheet).
import hashlib
import math
import os
import sys

import numpy as np
import pcad
from build123d import *
from pcad import *

HERE = os.path.join(os.path.dirname(os.path.abspath(pcad.__file__)), "..", "cad_bench", "projects", "game_controller")
sys.path.insert(0, HERE)
import shell_form as SF  # noqa: E402

C = (Align.CENTER, Align.CENTER, Align.MIN)
WALL = 2.0
BLEND = float(os.environ.get("CTL_BLEND", 14.0))   # mm the blend runs along each skin from the grip-body seam
Z_SPLIT = 2.0                   # the shells part here: the board's underside
PCB_T = 1.6
PCB_Z = Z_SPLIT                 # board z 2.0 .. 3.6
PCB_TOP = PCB_Z + PCB_T


# ======================================== shell form (cached: the blend takes minutes) ================================
def cached(tag, fn, extra=""):
    src = open(os.path.join(HERE, "shell_form.py")).read()
    h = hashlib.sha1((tag + extra + src + repr((WALL, BLEND))).encode()).hexdigest()[:16]
    root = os.path.join(os.path.expanduser("~"), ".cache", "prometheus", "controller")
    os.makedirs(root, exist_ok=True)
    p = os.path.join(root, f"{tag}_{h}.brep")
    if os.path.exists(p):
        s = import_brep(p)
        return s.solids()[0] if len(s.solids()) == 1 else s
    s = fn()
    export_brep(s, p + f".{os.getpid()}.tmp")
    os.replace(p + f".{os.getpid()}.tmp", p)
    return s


OUTER = cached("outer", lambda: SF.outer(BLEND))
INNER = cached("inner", lambda: SF.inner(WALL))


def surf(x, y):
    return SF.top_z(OUTER, x, y)


def surf_in(x, y):
    return SF.top_z(INNER, x, y)


def floor_in(x, y):
    h = SF.hits(INNER, (x, y, 0.0), (0, 0, 1)) or SF.hits(OUTER, (x, y, 0.0), (0, 0, 1))
    return h[0][2] if h else 0.0


def floor_out(x, y):
    return SF.hits(OUTER, (x, y, 0.0), (0, 0, 1))[0][2]


def turn(p, d, deg):
    """a Location turning ``deg`` (right hand) about the line through p along the axis d ("x", "y" or "z")"""
    r = {"x": Rot(deg, 0, 0), "y": Rot(0, deg, 0), "z": Rot(0, 0, deg)}[d]
    return Pos(*p) * r * Pos(-p[0], -p[1], -p[2])


# ---- motion parameters ------------------------------------------------------------------------------------------------
STICK = 0.0                     # deg, both sticks tilted forward (+) / back (-)
STICK_X = 0.0                   # deg, both sticks tilted right (+) / left (-)
TRIG = 0.0                      # deg, both triggers pulled (0 .. TRIG_MAX)
BUMP = 0.0                      # deg, both bumpers pressed (0 .. BUMP_MAX)

# ---- control layout (x, y) on the face --------------------------------------------------------------------------------
LSTICK, RSTICK = (-38.0, 10.0), (19.5, -6.5)
DPAD = (-20.0, -8.0)
ABXY = (37.5, 10.0)
ABXY_PITCH = 8.4
ABXY_AT = {"y": (ABXY[0], ABXY[1] + ABXY_PITCH), "a": (ABXY[0], ABXY[1] - ABXY_PITCH),
           "x": (ABXY[0] - ABXY_PITCH, ABXY[1]), "b": (ABXY[0] + ABXY_PITCH, ABXY[1])}
HOME, VIEW, MENU = (0.0, 16.0), (-9.0, 4.0), (9.0, 4.0)
BOSSES = [(-35.0, -23.0), (35.0, -23.0), (0.0, -17.0), (-21.0, 26.0), (21.0, 26.0)]
USB_X = 0.0
MCU = (-12.7, 21.0)

STICK_HOLE_R = 9.6
CAP_R, CAP_HOLE_R = 4.8, 5.2                   # face buttons
SMALL_R, SMALL_HOLE_R = 3.1, 3.5               # view / menu (a 6.8 hole reads as an M6 clearance)
HOME_R, HOME_HOLE_R = 5.5, 5.9
DPAD_ARM, DPAD_W, DPAD_GAP = 11.5, 8.4, 0.35   # half length of the cross, arm width, clearance in the hole
SW_H = 1.54                                    # TL3342 height over the board (its plunger's top)

# triggers: pin axis along x at (TRIG_Y, TRIG_Z); blade x from TX0 to TX1 (right; the left mirrors)
TRIG_Y, TRIG_Z = 27.5, -2.0                    # (just behind the blade's top: a pull swings its face back, toward the palm)
TX0, TX1 = 33.0, 43.0                          # (the cavity is +-47.3 wide at the pin)
TRIG_MAX = 22.0
PIN_D = 2.0
# bumpers: a piece of the shell's front shoulder, x BX0..BX1, z BZ0..BZ1, y from BY0 on, on a pin (axis z)
BX0, BX1, BZ0, BZ1, BY0 = 23.0, 53.0, Z_SPLIT, 11.0, 16.0
BUMP_PIN = (BX0 + 3.0, 27.0)
BUMP_MAX = 1.7                                 # the nub meets the switch's plunger (0.5 mm at 16.5 mm)
BUMP_SW, BUMP_SW_Y = 42.0, 24.0               # the bumper switch (its plunger's face 2.75 ahead of it)


def _box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def side(shape, s):
    """the right-hand part (s = 1) or its mirror image across x = 0 (s = -1)"""
    return shape if s > 0 else mirror(shape, Plane.YZ)


# ======================================== triggers ====================================================================
# The finger blade is not a flat paddle: it is lofted through sections, each taken from the shell's own front-lower
# corner at its x (rays from a point inside the corner, out to the skin), lifted 1 mm off the skin (its inner face)
# and out by a thickness that is greatest where the finger pulls and fades toward the top (under the bumper), the
# tip (under the corner) and the two sides. So the trigger reads as a lip of the shoulder wrapping its corner.
BLADE_X0, BLADE_X1 = 29.0, 49.0                # the blade's span (the arm and hub stay within TX0..TX1, inside)
BLADE_ANG = (12.0, -78.0)                      # deg: the rays' range, from forward-up (its top) to down (its tip)
BLADE_GAP = 1.0                                # its inner face off the skin at rest
BLADE_T = [(12.0, 1.6), (0.0, 4.5), (-25.0, 7.0), (-50.0, 6.5), (-78.0, 3.4)]   # (deg, mm proud of the gap)


def _corner_centre(x):
    return (SF.hits(OUTER, (x, 0.0, -3.0), (0, 1, 0))[-1][1] - 10.0, -3.0)


def _blade_ring(x, k, grow=0.0, n=19):
    """the blade's outline at x as (y, z) points: its finger face from the top to the tip, then its inner face back"""
    cy, cz = _corner_centre(x)
    th = np.radians(np.linspace(BLADE_ANG[0] - 6.0 * (1 - k), BLADE_ANG[1] + 10.0 * (1 - k), n))
    skin = []
    for t in th:
        h = SF.hits(OUTER, (x, cy, cz), (0, math.cos(t), math.sin(t)))
        skin.append(h[-1][1:] if h else skin[-1])
    skin = np.array(skin)
    tang = np.gradient(skin, axis=0)
    nrm = np.stack([-tang[:, 1], tang[:, 0]], axis=1)          # rays turn clockwise (downward): outward is (-dz, dy)
    nrm /= np.linalg.norm(nrm, axis=1)[:, None]
    tt = np.interp(np.degrees(th)[::-1], [a for a, _ in BLADE_T][::-1], [d for _, d in BLADE_T][::-1])[::-1]
    inner = skin + nrm * (BLADE_GAP - grow)
    outer = skin + nrm * (BLADE_GAP + np.maximum(k * tt, 1.2) + grow)[:, None]     # (thinner and the outline's spline loops)
    return list(outer) + list(inner[::-1])


def _blade_section(x, k, grow=0.0):
    """the closed outline of the blade at x (k: 1 in the middle of its span, toward 0 at its sides)"""
    ring = _blade_ring(x, k, grow)
    return Wire([Spline(*[(x, float(p[0]), float(p[1])) for p in ring[:-1]], periodic=True)])


def _swept_section(x, k, grow, n=72):
    """the outline at x of everything the blade's section passes through over the whole pull: the union of its poses
    in the plane, resampled evenly from its front-top corner (a loft through these is the slot; fusing the posed solids
    instead dropped all but one of them)"""
    from shapely.geometry import Polygon as SPolygon
    from shapely.ops import unary_union
    from shapely import affinity
    w = _blade_section(x, k)                                       # the true outline (its spline swells past its points at the tip)
    ring = SPolygon([tuple(w.position_at(u))[1:] for u in np.linspace(0, 1, 240, endpoint=False)]).buffer(grow, 4)
    u = unary_union([affinity.rotate(ring, -TRIG_MAX * j / 8, origin=(TRIG_Y, TRIG_Z)) for j in range(9)])
    u = u.buffer(0.3).buffer(-0.3).simplify(0.02)                  # (round the notches between poses)
    e = np.array(u.exterior.coords)[:-1]
    if SPolygon(e).exterior.is_ccw is False:
        e = e[::-1]
    e = np.roll(e, -int(np.argmin(np.hypot(e[:, 0] - TRIG_Y - 30.0, e[:, 1] - TRIG_Z - 15.0))), axis=0)   # (the same corner each x)
    seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(np.vstack([e, e[:1]]), axis=0), axis=1))]
    t = np.linspace(0, seg[-1], n, endpoint=False)
    pts = np.c_[np.interp(t, seg, np.r_[e[:, 0], e[0, 0]]), np.interp(t, seg, np.r_[e[:, 1], e[0, 1]])]
    return Wire([Spline(*[(x, float(p[0]), float(p[1])) for p in pts], periodic=True)])


def trigger_profile(grow=0.0):
    """the trigger's arm in the y-z plane (right trigger), ``grow`` mm all round (for its slot)"""
    py, pz, g = TRIG_Y, TRIG_Z, grow
    # (its top stays under the blade's top edge: the arm never shows above the blade)
    return [(py - 2.5 - g, pz - 3.0 - g), (py + 8.5, pz - 3.2 - g), (py + 8.5, pz + 0.3 + g), (py - 2.5 - g, pz + 0.3 + g)]


def trigger_blade(grow=0.0, swept=False):
    """the finger blade (``swept``: the room it passes through over the whole pull, for its slot)"""
    us = np.sin(np.linspace(-math.pi / 2, math.pi / 2, 11))      # (closer at the sides, where the sections change fastest)
    secs = []
    for u in us:
        k = max((1 - abs(u) ** 4) ** 0.25, 0.35)
        x = (BLADE_X0 + BLADE_X1) / 2 + u * ((BLADE_X1 - BLADE_X0) / 2 + grow)
        secs.append(_swept_section(x, k, grow) if swept else _blade_section(x, k, grow))
    loft = Solid.make_loft(secs, ruled=swept)                    # (the swept room ruled: a smooth loft through it lost 14 %)
    return SF._round_ends(loft, 0.5) if grow == 0 else loft      # (the slot's grown copy: its ends need no rounding)


def trigger_body(grow=0.0):
    arm = trigger_profile(grow)
    w = TX1 - TX0 + 2 * grow
    pl = Plane(origin=(TX0 - grow, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    return extrude(pl * Polygon(*arm, align=None), w) + trigger_blade(grow)


MAGNET_AT = ((TX0 + TX1) / 2, TRIG_Y - 9.0, TRIG_Z - 3.0)       # a pull lifts it toward the hall sensor


def trigger():
    """the right trigger, at rest: blade + arm + hub on the pin, a magnet pocket behind the pin"""
    t = trigger_body()
    t += Pos(TX0 + 4.0, TRIG_Y, TRIG_Z) * Rot(0, 90, 0) * Cylinder(3.4, TX1 - TX0 - 4.0, align=C)
    t += _box(TX0 + 4.0, TX1, MAGNET_AT[1] - 2.2, TRIG_Y, MAGNET_AT[2] - 2.0, MAGNET_AT[2])           # magnet arm (clear of the floor)
    t -= Pos(0, TRIG_Y, TRIG_Z) * Rot(0, 90, 0) * Cylinder(PIN_D / 2 + 0.1, 200)                     # pin bore
    t -= Pos(*MAGNET_AT) * Pos(0, 0, -1.5) * Cylinder(2.0, 1.6, align=C)                               # magnet pocket
    return t


def trigger_slot():
    """what the bottom shell must not have where the trigger's arm passes through it, over the whole pull: the
    arm's poses (prisms: their union is sound) and the blade's swept room, cut one at a time"""
    g = 0.6
    arm = extrude(Plane(origin=(TX0 - g, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Polygon(*trigger_profile(g), align=None),
                  TX1 - TX0 + 2 * g)
    arms = None
    for k in range(5):
        a = turn((0, TRIG_Y, TRIG_Z), "x", -TRIG_MAX * k / 4) * arm
        arms = a if arms is None else arms + a
    return [arms, trigger_blade(g, swept=True)]


def trigger_lugs():
    """two lugs from the bottom shell's floor holding the pin either side of the trigger"""
    out = None
    for x0, x1 in ((TX0 - 6.2, TX0 - 4.0), (TX1 + 0.3, TX1 + 2.5)):
        zf = min(floor_in(x0, TRIG_Y - 3), floor_in(x1, TRIG_Y - 3), TRIG_Z - 6.0) - 1.0
        lug = _box(x0, x1, TRIG_Y - 3.2, TRIG_Y + 3.2, zf, TRIG_Z) + Pos((x0 + x1) / 2, TRIG_Y, TRIG_Z) * Rot(0, 90, 0) * Cylinder(3.2, x1 - x0)
        # clipped 0.6 into the wall, not to the outer skin: a lug sharing the skin's surface left the trigger slot's
        # cut a shell that would not mesh closed
        lug = (lug & cached("inner_thin", lambda: SF.inner(WALL - 0.6))) - Pos(0, TRIG_Y, TRIG_Z) * Rot(0, 90, 0) * Cylinder(PIN_D / 2 + 0.03, 400)   # (slip: the hub keeps it)
        out = lug if out is None else out + lug
    return out


def torsion_spring():
    """a torsion spring round the pin between the left lug and the trigger's hub: 0.5 wire, 4.6 mean, 4 turns; one
    leg on the shell's floor, the other under the trigger's arm"""
    coil = Pos(TX0 - 0.3, TRIG_Y, TRIG_Z) * Rot(0, -90, 0) * compression_spring(0.5, 4.6, 3.4, 4)
    leg1 = Pos(TX0 - 2.0, TRIG_Y - 2.3, TRIG_Z - 4.2) * Cylinder(0.25, 4.2, align=C)
    return coil + leg1


# ======================================== bumpers =====================================================================
def bumper_region(grow=0.0):
    """the piece of the shoulder that is the bumper: a box with its top corners rounded as seen from the front (r 4)
    and its inner back corner rounded in plan (r 6), so its parting line on the skin has no sharp corner"""
    r = _box(BX0 - grow, BX1 + grow, BY0 - (2.5 if grow else 0.0), 60.0, BZ0 - 5.0, BZ1 + grow)
    r = safe_fillet(r, [e for e in r.edges().filter_by(Axis.Y) if e.center().Z > BZ1 - 0.1], 4.0 + grow)
    r = safe_fillet(r, [e for e in r.edges().filter_by(Axis.Z) if e.center().Y < BY0 + 0.1 and e.center().X < BX0 + 0.1], 6.0 + grow)
    return r & _box(-100, 100, -100, 100, BZ0, 100)


def bumper():
    """the right bumper: the shell's own skin in the region, a hub on the pin, an arm to it and the switch nub"""
    b = (OUTER - INNER) & bumper_region()
    hub = Pos(*BUMP_PIN, PCB_TOP + 0.3) * Cylinder(3.0, BZ1 - PCB_TOP - 1.3, align=C)
    arm = _box(BUMP_PIN[0], BUMP_PIN[0] + 7.0, BUMP_PIN[1] - 1.0, BUMP_PIN[1] + 6.0, PCB_TOP + 0.3, PCB_TOP + 3.3)
    nub = _box(BUMP_SW - 2.0, BUMP_SW + 2.0, BUMP_SW_Y + 2.75 + 0.5, 33.0, PCB_TOP + 0.3, PCB_TOP + 2.0)  # 0.5 pre-travel
    b = b + ((hub + arm + nub) & INNER & bumper_region())             # (inside its pocket: the pocket's corners are rounded)
    b -= Pos(*BUMP_PIN, 0) * Cylinder(PIN_D / 2 + 0.1, 40.0, align=C)
    return b


# ======================================== sticks (ASSUMED outline of an ALPS RKJXV1224005-class module) ==============
SM_PIVOT = 6.0                  # tilt centre over the board
SM_LEVER_TOP = 17.5
SM_BALL = 2.2                   # the gimbal ball on the lever


def stick_module():
    """the module's frame, pots and switch body in its own frame (board top z = 0, lever axis at the origin)"""
    body = Box(13.0, 13.0, 7.2, align=C) + Pos(0, 0, 7.2) * Cylinder(5.6, 2.0, align=C)
    pot_x = Pos(8.1, 0, 0) * Box(3.2, 11.0, 7.8, align=C)
    pot_y = Pos(0, -8.1, 0) * Box(11.0, 3.2, 7.8, align=C)
    legs = [Pos(sx * 6.0, sy * 6.0, -1.6) * Box(1.0, 1.0, 2.0, align=C) for sx in (-1, 1) for sy in (-1, 1)]   # through the board
    body = body.fuse(pot_x, pot_y, *legs)
    body -= Pos(0, 0, SM_PIVOT) * Sphere(SM_BALL + 0.05)                   # the gimbal's seat
    return body - Pos(0, 0, SM_PIVOT) * Cone(2.0, 5.6, 9.2 - SM_PIVOT + 0.5, align=C)   # the opening the lever swings in


def stick_lever():
    """the lever: a shaft on the gimbal's ball, which turns in its seat about the tilt centre"""
    shaft = extrude(RectangleRounded(3.2, 3.2, 0.5), SM_LEVER_TOP - SM_PIVOT)      # keyed: the cap cannot turn on it
    return Pos(0, 0, SM_PIVOT) * (Sphere(SM_BALL) + shaft)


def stick_cap(x, y):
    """a moulded thumb cap in the module's frame: stem over the lever, a dished top with a grip ring"""
    top = max(v for v in (surf(px, py) for px, py in _rim(x, y, 12.0)) if v is not None) - PCB_TOP   # the face's
    # highest point under the cap's swing (the face rises toward the front: tilted forward, the cap met it)
    z_disc = top + 6.0                                     # the cap's underside: clears the face at 25 deg tilt
    stem = Pos(0, 0, 12.6) * Cylinder(4.2, z_disc - 12.6 + 1.0, align=C)
    disc = Pos(0, 0, z_disc) * Cylinder(9.5, 4.5, align=C)
    disc = safe_fillet(disc, disc.edges().group_by(Axis.Z)[-1], 1.6)
    disc = safe_fillet(disc, disc.edges().group_by(Axis.Z)[0], 1.0)
    cap = stem + disc
    cap -= Pos(0, 0, z_disc + 4.5 + 30.0 - 1.2) * Sphere(30.0)                             # the dish
    cap -= Pos(0, 0, 12.6 - 0.1) * extrude(RectangleRounded(3.2, 3.2, 0.5), SM_LEVER_TOP - 12.6 + 0.1)  # onto the lever
    ring = Pos(0, 0, z_disc + 2.6) * (Cylinder(9.7, 1.0, align=C) - Cylinder(8.3, 1.0, align=C))
    return cap + ring


def stick_parts(name, at):
    x, y = at
    base = Pos(x, y, PCB_TOP + 0.05)
    tilt = base * turn((0, 0, SM_PIVOT), "x", -STICK) * turn((0, 0, SM_PIVOT), "y", STICK_X)   # forward, right
    return {f"{name}_module": base * stick_module(), f"{name}_lever": tilt * stick_lever(),
            f"{name}_cap": tilt * stick_cap(x, y)}


# ======================================== buttons =====================================================================
def button_cap(x, y, r, hole_r, proud=2.2):
    """a round cap from the switch's plunger up through the face, proud by ``proud``, a flange under the face"""
    zt = surf(x, y) + proud
    zf = min(v for v in (surf_in(px, py) for px, py in _rim(x, y, hole_r + 0.8)) if v is not None) - 0.3    # flange top: under the face plate
    z0 = PCB_TOP + SW_H + 0.05                          # resting on the plunger
    cap = Pos(x, y, z0) * Cylinder(r, zt - z0, align=C)
    cap = safe_fillet(cap, cap.edges().group_by(Axis.Z)[-1], min(1.6, r * 0.35))
    flange = Pos(x, y, zf - 1.0) * Cylinder(hole_r + 0.8, 1.0, align=C)
    return cap + flange


DPAD_SW = [(DPAD[0] + dx, DPAD[1] + dy) for dx, dy in ((8.0, 0), (-8.0, 0), (0, 8.0), (0, -8.0))]


def dpad_cap():
    """one cross cap: the cross through the face, a cross-shaped flange under it (retains it), a leg on each switch
    and a nub in the middle it rocks on"""
    x, y = DPAD
    zt = surf(x, y) + 1.8
    a, w = DPAD_ARM, DPAD_W / 2

    def cross(a_, w_):
        return Polygon((-a_, -w_), (-w_, -w_), (-w_, -a_), (w_, -a_), (w_, -w_), (a_, -w_), (a_, w_), (w_, w_), (w_, a_),
                       (-w_, a_), (-w_, w_), (-a_, w_), align=None)
    fa, fw = a + 1.2, w + 1.2                                         # the flange: the cross grown 1.2 mm
    pts = [(x + sx * fa, y + sy * fw) for sx in (-1, 1) for sy in (-1, 1)] + \
          [(x + sx * fw, y + sy * fa) for sx in (-1, 1) for sy in (-1, 1)]
    zf = min(v for v in (surf_in(px, py) for px, py in pts) if v is not None) - 0.3
    top = Pos(x, y, zf - 1.0) * extrude(cross(a, w), zt - zf + 1.0)
    top = safe_fillet(top, top.edges().group_by(Axis.Z)[-1], 1.0)
    top -= Pos(x, y, zt + 40.0 - 0.6) * Sphere(40.0)                # a shallow dish across the cross
    plate = Pos(x, y, zf - 1.0) * extrude(cross(fa, fw), 1.0)
    legs = [Pos(px, py, PCB_TOP + SW_H + 0.05) * Cylinder(1.4, zf - 1.05 - PCB_TOP - SW_H, align=C) for px, py in DPAD_SW]
    nub = Pos(x, y, PCB_TOP + 0.2) * Cylinder(1.6, zf - 1.0 - PCB_TOP - 0.2, align=C)   # rocks on the board
    return top.fuse(plate, nub, *legs)


# ======================================== shells ======================================================================
# ======================================== rumble motors ===============================================================
def grip_frame(u):
    import numpy as np
    from scipy.interpolate import CubicSpline
    sp = CubicSpline([0, 1, 2, 3], np.array(SF.GRIP_SPINE), bc_type="natural")
    p, t = sp(u), sp(u, 1)
    return tuple(map(float, p)), tuple(map(float, t / np.linalg.norm(t)))


RUMBLE_U = 1.6
_rp, _rt = grip_frame(RUMBLE_U)
RUMBLE_FRAME = Plane(origin=_rp, z_dir=_rt, x_dir=(1, 0, 0))


def rumble_motor():
    """an ERM vibration motor (12 x 15.5 can, ASSUMED generic), its eccentric weight toward the grip's end"""
    can = Pos(0, 0, -7.75) * Cylinder(6.0, 15.5, align=C)
    shaft = Pos(0, 0, 7.75) * Cylinder(0.75, 2.0, align=C)
    weight = Pos(0, 0, 8.6) * (Cylinder(5.0, 3.5, align=C) & Pos(0, 2.5, 0) * Box(10.0, 5.0, 3.5, align=C))
    return RUMBLE_FRAME * (can + shaft + weight)


def rumble_cradle():
    """two saddles from the grip's floor hugging the can (open at the top: the can snaps in)"""
    out = None
    for zc in (-5.0, 4.0):
        ring = Pos(0, 0, zc) * (Cylinder(7.6, 2.4) - Cylinder(6.05, 2.4))
        ring -= Pos(0, 6.0, zc) * Box(9.0, 10.0, 3.0)
        foot = Pos(0, -16.2, zc) * Box(4.0, 18.0, 2.4)                    # down into the grip's wall
        piece = RUMBLE_FRAME * (ring + foot)
        out = piece if out is None else out + piece
    return out & OUTER


def _rim(x, y, r):
    return [(x, y)] + [(x + r * math.cos(a), y + r * math.sin(a)) for a in [k * math.pi / 4 for k in range(8)]]


def floor_end(x, y, r):
    """z where a boss of radius r rising from the floor starts: inside the wall all round its rim (above the outer
    skin, below the inner). Trimming a boss to the freeform skin instead left faces the mesher could not close"""
    return max(floor_out(px, py) for px, py in _rim(x, y, r)) + 0.3


def ceiling_end(x, y, r):
    """z where a boss hanging from the face plate ends: inside the wall all round its rim"""
    return min(surf(px, py) for px, py in _rim(x, y, r)) - 0.3


BAT = (48.0, 30.0, 7.0)                      # 703048 pouch
BAT_AT = (0.0, 2.0, -7.6)                    # centre x, y; bottom z
BAT_POSTS = [(sx * 18.0, 2.0 + sy * 10.0) for sx in (-1, 0, 1) for sy in (-1, 1)]


def screw_seat(x, y):
    """z of the M2 head's seat in a bottom boss"""
    return floor_out(x, y) + 3.0


# (solids_of and cut_each, the checked cut, are pcad's: they started here)
def U(a, *b):
    """a fused with b..., one solid when it is one"""
    return solids_of(a.fuse(*b).clean())


def D(a, *b):
    return solids_of(a.cut(*b))


def X(a, b):
    return solids_of(a.intersect(b))


def repaired(shape):
    """the kernel's shape fixer on a boolean result that fails its validity check; kept only if it then passes and
    still meshes closed"""
    if shape.is_valid:
        return shape
    from OCP.ShapeFix import ShapeFix_Shape
    from build123d.topology import Shape
    from kinematics import mesh_defect
    sf = ShapeFix_Shape(shape.wrapped)
    sf.SetPrecision(1e-4)
    sf.Perform()
    fixed = solids_of(Shape.cast(sf.Shape()))
    return fixed if fixed.is_valid and mesh_defect(fixed) is None else shape


def shells():
    hollow = D(OUTER, INNER)
    top = X(hollow, Pos(0, 0, Z_SPLIT) * Box(400, 400, 100, align=C))
    bot = X(hollow, Pos(0, 0, Z_SPLIT) * Box(400, 400, 100, align=(Align.CENTER, Align.CENTER, Align.MAX)))
    # the lip: a band 1.2 mm inside the top shell's wall above the split, carried down 1 mm into the bottom's wall
    in_lip = cached("inner_lip", lambda: SF.inner(WALL + 1.2))
    lip = U(X(INNER, Pos(0, 0, Z_SPLIT) * Box(400, 400, 1.4, align=C)),
            X(cached("inner_thin", lambda: SF.inner(WALL - 0.6)), Pos(0, 0, Z_SPLIT - 1.0) * Box(400, 400, 1.0, align=C)))
    lip = D(lip, in_lip)
    top_add, bot_add, top_cut, bot_cut = [], [lip], [], []
    for (x, y) in BOSSES:
        top_add.append(D(Pos(x, y, PCB_TOP) * Cylinder(2.7, ceiling_end(x, y, 2.7) - PCB_TOP, align=C),
                         Pos(x, y, PCB_TOP - 0.1) * Cylinder(0.8, 7.1, align=C)))                  # M2 pilot, 7 deep
        zb = floor_end(x, y, 2.9)
        bot_add.append(Pos(x, y, zb) * Cylinder(2.9, Z_SPLIT - zb, align=C))
        bot_cut.append(Pos(x, y, -60) * Cylinder(1.2, 70.0, align=C))                              # clearance
        bot_cut.append(Pos(x, y, -60) * Cylinder(2.15, 60.0 + screw_seat(x, y), align=C))          # counterbore
    px, py = BUMP_PIN
    boss = D(Pos(px, py, BZ1 + 0.4) * Cylinder(3.0, ceiling_end(px, py, 3.0) - BZ1 - 0.4, align=C),
             Pos(px, py, 0) * Cylinder(PIN_D / 2 + 0.03, 60.0, align=C))
    slot, lugs, cradle = trigger_slot(), trigger_lugs(), rumble_cradle()
    for (x, y) in BAT_POSTS:                                     # posts the battery rests on (foam tape on them)
        zb = floor_end(x, y, 1.6)
        bot_add.append(Pos(x, y, zb) * Cylinder(1.6, BAT_AT[2] - zb, align=C))
    for s in (1, -1):
        bot_add.append(side(cradle, s))                          # the rumble motor's saddles
        top_add.append(side(boss, s))                            # the boss each bumper's pin is pressed into
        bot_add.append(side(lugs, s))                            # the lugs holding each trigger's pin
        top_cut.append(side(bumper_region(grow=0.4), s))         # the bumper's pocket in the face plate
        bot_cut.append(side(bumper_region(grow=0.4), s))         # (and the lip behind it)
        bot_cut += [side(p, s) for p in slot]                    # the trigger's slot over its whole pull
    for (x, y) in (LSTICK, RSTICK):
        top_cut.append(Pos(x, y, 0) * Cylinder(STICK_HOLE_R, 60.0, align=C))
        if not (top & (Pos(x, y, PCB_TOP + 0.05) * stick_module())):
            continue                                              # the module clears the ceiling: no pocket
        top_cut.append(Pos(x, y, PCB_TOP) * (Box(13.8, 13.8, 7.6, align=C) + Pos(0, 0, 7.6) * Cylinder(6.0, 2.0, align=C)
                                             + Pos(8.1, 0, 0) * Box(3.8, 11.6, 8.2, align=C) + Pos(0, -8.1, 0) * Box(11.6, 3.8, 8.2, align=C)))
    for (x, y) in ABXY_AT.values():
        top_cut.append(Pos(x, y, 0) * Cylinder(CAP_HOLE_R, 60.0, align=C))
    for (x, y), r in ((VIEW, SMALL_HOLE_R), (MENU, SMALL_HOLE_R), (HOME, HOME_HOLE_R)):
        top_cut.append(Pos(x, y, 0) * Cylinder(r, 60.0, align=C))
    a, w = DPAD_ARM + DPAD_GAP, DPAD_W / 2 + DPAD_GAP
    cross = Polygon((-a, -w), (-w, -w), (-w, -a), (w, -a), (w, -w), (a, -w), (a, w), (w, w), (w, a), (-w, a), (-w, w), (-a, w), align=None)
    top_cut.append(Pos(*DPAD, 0) * extrude(cross, 60.0))
    # USB-C: an opening in the front wall at the receptacle's mouth
    top_cut.append(Pos(USB_X, 34.0, PCB_TOP + 1.6) * Rot(90, 0, 0) * extrude(RectangleRounded(9.6, 3.9, 1.6), 8.0, both=True))
    top = repaired(cut_each(U(top, *top_add), top_cut))
    bot = repaired(cut_each(U(bot, *bot_add), bot_cut))
    # the pilot holes again: a boss added after its hole was cut would fill it (cut last, so nothing does)
    return top, bot


def _shell_key():
    src = open(os.path.join(HERE, "controller.py")).read()
    src = src[:src.index("def _shell_key")]
    return "".join(l for l in src.splitlines(True) if not l.startswith(("STICK =", "TRIG =", "BUMP =")))


_SHELLS = {}


def _shells_once(i):
    if not _SHELLS:
        _SHELLS["t"], _SHELLS["b"] = shells()
    return _SHELLS["tb"[i]]


TOP = cached("top_shell", lambda: _shells_once(0), _shell_key())
BOT = cached("bottom_shell", lambda: _shells_once(1), _shell_key())

# ======================================== battery, rumble =============================================================
battery = Pos(BAT_AT[0], BAT_AT[1], BAT_AT[2]) * Box(*BAT, align=C)
battery = safe_fillet(battery, battery.edges().filter_by(Axis.Z), 1.5)


# ======================================== the main board (outline; its parts in controller_pcb.py) ===================
def board_outline():
    from shapely.geometry import box
    sec = SF.outline_at(INNER, PCB_TOP, inset=2.4)
    sec = sec.intersection(SF.outline_at(INNER, PCB_Z, inset=2.4)).intersection(box(-54, -26, 54, 40))
    return sec.simplify(0.05)


def _cached_outline():
    import pickle
    from shapely.geometry import Polygon as SPolygon
    key = open(os.path.join(HERE, "shell_form.py")).read() + repr((WALL, PCB_Z, PCB_T, "inset 2.4, y -26"))
    h = hashlib.sha1(key.encode()).hexdigest()[:16]
    f = os.path.join(os.path.expanduser("~"), ".cache", "prometheus", "controller", f"outline_{h}.pkl")
    if os.path.exists(f):
        return SPolygon(pickle.load(open(f, "rb")))
    poly = board_outline()
    pickle.dump(list(poly.exterior.coords), open(f, "wb"))
    return poly


PCB_POLY = _cached_outline()
import controller_pcb  # noqa: E402

HALL_AT = (MAGNET_AT[0], MAGNET_AT[1])
PCB_AT = {"tact": {**{f"BTN_{k.upper()}": v for k, v in ABXY_AT.items()},
                   **dict(zip(("DP_R", "DP_L", "DP_U", "DP_D"), DPAD_SW)),
                   "BTN_HOME": HOME, "BTN_VIEW": VIEW, "BTN_MENU": MENU},
          "side": {"BTN_RB": (BUMP_SW, BUMP_SW_Y), "BTN_LB": (-BUMP_SW, BUMP_SW_Y)},
          "sticks": {"L": LSTICK, "R": RSTICK},
          "mcu": MCU, "usb": (USB_X, 28.0), "power": (12.0, 17.5), "bat": (31.0, 0.5),
          "hall": {"RT": HALL_AT, "LT": (-HALL_AT[0], HALL_AT[1])},
          "rumble": {"RUM_R": (42.0, -9.0), "RUM_L": (-42.0, -9.0)}}
PCB_HOLES = [(x, y, 2.4, 3.2) for x, y in BOSSES] + [(sx * BUMP_PIN[0], BUMP_PIN[1], 7.2) for sx in (1, -1)]
ANT_KEEPOUT = [(MCU[0] - 5.5, MCU[1] + 4.0), (MCU[0] + 5.5, MCU[1] + 4.0), (MCU[0] + 5.5, 40.0), (MCU[0] - 5.5, 40.0)]
BOARD, PCB_PROBLEMS = controller_pcb.routed(list(PCB_POLY.exterior.coords)[:-1], PCB_AT, PCB_HOLES,
                                            [(ANT_KEEPOUT, "nRF52840 module antenna")])
PCBS = {"main": BOARD}
PCB_PARTS = BOARD.parts(PCB_Z)

# ======================================== assemble ====================================================================
parts = {"top_shell": TOP, "bottom_shell": BOT, **PCB_PARTS, "battery": battery}
for nm, at in (("lstick", LSTICK), ("rstick", RSTICK)):
    parts.update(stick_parts(nm, at))
for k, (x, y) in ABXY_AT.items():
    cap_ = button_cap(x, y, CAP_R, CAP_HOLE_R)
    zt_ = cap_.bounding_box().max.Z
    letter = Pos(x, y, zt_ - 0.5) * extrude(Text(k.upper(), 4.6, font="Arial", font_style=FontStyle.BOLD), 2.0)
    parts[f"btn_{k}"] = cap_ - letter                       # two-shot: the letter is the second shot, in white
    parts[f"btn_{k}_letter"] = cap_ & letter
parts["btn_view"] = button_cap(*VIEW, SMALL_R, SMALL_HOLE_R, proud=1.4)
parts["btn_menu"] = button_cap(*MENU, SMALL_R, SMALL_HOLE_R, proud=1.4)
parts["btn_home"] = button_cap(*HOME, HOME_R, HOME_HOLE_R, proud=1.2)
parts["dpad"] = dpad_cap()
TRIG_POSE = turn((0, TRIG_Y, TRIG_Z), "x", -TRIG)
BUMPER = cached("bumper", bumper, _shell_key())
TRIGGER = cached("trigger", trigger, _shell_key())
BUMP_POSE = turn((*BUMP_PIN, 0), "z", -BUMP)
for s, nm in ((1, "r"), (-1, "l")):
    parts[f"trigger_{nm}"] = side(TRIG_POSE * TRIGGER, s)
    parts[f"magnet_{nm}"] = side(TRIG_POSE * Pos(*MAGNET_AT) * Pos(0, 0, -1.5) * Cylinder(2.0, 1.5, align=C), s)
    parts[f"trigger_pin_{nm}"] = side(Pos(TX0 - 6.2, TRIG_Y, TRIG_Z) * Rot(0, 90, 0) *
                                      Cylinder(PIN_D / 2, TX1 + 2.5 - TX0 + 6.2, align=C), s)
    parts[f"trigger_spring_{nm}"] = side(torsion_spring(), s)
    parts[f"bumper_{nm}"] = side(BUMP_POSE * BUMPER, s)
    parts[f"bumper_pin_{nm}"] = side(Pos(*BUMP_PIN, PCB_TOP + 0.3) * Cylinder(PIN_D / 2, min(surf_in(*q) for q in _rim(*BUMP_PIN, 1.0)) - 0.3 - PCB_TOP - 0.3, align=C), s)
    parts[f"rumble_{nm}"] = side(rumble_motor(), s)

# ---- screws: M2 socket heads from below, through the bottom boss and the board into the top boss's pilot
for i, (x, y) in enumerate(BOSSES):
    seat = screw_seat(x, y)
    L = max(l_ for l_ in (6, 8, 10, 12, 14, 16, 20, 25) if l_ <= PCB_TOP + 6.5 - seat)
    parts[f"screw_{i + 1}"] = Pos(x, y, seat) * Rot(180, 0, 0) * socket_head_screw("M2", L, thread="pilot")

# ---- rumble leads: two 28 AWG cores out of each motor's back, up to a JST-SH plug under the board
SH_PLUG = 4.0                                   # the plug's length under its socket
RUMBLE_ROUTES = {}
for s, nm, key in ((1, "r", "RUM_R"), (-1, "l", "RUM_L")):
    jx, jy = PCB_AT["rumble"][key]
    a0 = RUMBLE_FRAME * Location((0, 2.5, -8.6))
    a1 = RUMBLE_FRAME * Location((0, 4.0, -11.0))
    pts = [tuple(a0.position), tuple(a1.position)]
    pts = [(s * abs(p_[0]), p_[1], p_[2]) for p_ in pts]
    route_ = pts + [(jx, jy - 3.0, PCB_Z - 4.32 - SH_PLUG - 2.0), (jx, jy, PCB_Z - 4.32 - SH_PLUG)]
    RUMBLE_ROUTES[nm] = route_
    parts[f"cable_rumble_{nm}"] = cable(route_, 1.4, bend_r=2.0)

# ======================================== function ====================================================================
SENSOR_Z = PCB_Z - 1.2                         # the DRV5055's face (SOT-23 under the board)


def magnet_gap():
    """mm from the magnet's top face to the hall sensor's face, in this pose"""
    top = TRIG_POSE * Pos(*MAGNET_AT)
    q = top.position
    return round(math.dist((q.X, q.Y, q.Z), (MAGNET_AT[0], MAGNET_AT[1], SENSOR_Z)), 2)


BAT_MAH = 1000.0
I_AVG = {"radio + MCU (BLE, 7.5 ms interval)": 0.008, "hall sensors (2 x DRV5055)": 0.012,
         "sticks (4 x 10 k pots)": 0.0013, "rumble (2 x 0.1 A, 10 % of the time)": 0.02}
RUNTIME_H = BAT_MAH * 1e-3 * 0.9 / sum(I_AVG.values())
OUTPUTS = {"runtime_h": round(RUNTIME_H, 1), "magnet_gap_mm": magnet_gap(), "trigger_deg": TRIG, "stick_deg": STICK, "stick_x_deg": STICK_X,
           "bumper_deg": BUMP, "mass_g": None}
OUTPUTS.pop("mass_g")
REQUIRE = [{"output": "runtime_h", "min": 20.0, "why": "a weekend of play per charge"},
           {"output": "magnet_gap_mm", "min": 0.3, "why": "the trigger's magnet never touches its sensor"},
           {"output": "magnet_gap_mm", "max": 2.5, "when": {"TRIG": TRIG_MAX},
            "why": "a full pull brings the magnet close: the hall signal spans its range"}]
MOTION = [{"param": "STICK", "range": [-25.0, 25.0], "steps": 3, "unit": "deg"},
          {"param": "STICK_X", "range": [-25.0, 25.0], "steps": 2, "unit": "deg"},
          {"param": "TRIG", "range": [0.0, TRIG_MAX], "steps": 3, "unit": "deg"},
          {"param": "BUMP", "range": [0.0, BUMP_MAX], "steps": 2, "unit": "deg"}]
FLEX = []
# the pivots (also what tells the screw-access check that these bores carry pins, not screws)
JOINTS = [{"part": "trigger_r", "axis": [[0.0, TRIG_Y, TRIG_Z], [1, 0, 0]], "range": [-TRIG_MAX, 0], "carry": ["magnet_r"]},
          {"part": "trigger_l", "axis": [[0.0, TRIG_Y, TRIG_Z], [1, 0, 0]], "range": [-TRIG_MAX, 0], "carry": ["magnet_l"]},
          {"part": "bumper_r", "axis": [[BUMP_PIN[0], BUMP_PIN[1], 0.0], [0, 0, 1]], "range": [-BUMP_MAX, 0]},
          {"part": "bumper_l", "axis": [[-BUMP_PIN[0], BUMP_PIN[1], 0.0], [0, 0, 1]], "range": [0, BUMP_MAX]}]
PCB_NAMES = list(PCB_PARTS)
JOINS = [["top_shell", "bottom_shell", "screwed (5 x M2 through the board) + locating lip"],
         ["battery", "bottom_shell", "glue (foam tape)"],
         *[[n, "main_pcb", "weld (soldered)"] for n in PCB_NAMES if n != "main_pcb"],
         *[[f"{k}_module", "main_pcb", "weld (soldered pins)"] for k in ("lstick", "rstick")],
         *[[f"{k}_lever", f"{k}_module", "pivot (the module's gimbal)"] for k in ("lstick", "rstick")],
         *[[f"{k}_cap", f"{k}_lever", "press fit (cap onto the lever)"] for k in ("lstick", "rstick")],
         *[[f"btn_{k}", "top_shell", "captured (flange under the face plate)"] for k in ("a", "b", "x", "y", "view", "menu", "home")],
         ["dpad", "top_shell", "captured (flange under the face plate)"],
         *[[f"btn_{k}_letter", f"btn_{k}", "weld (two-shot moulded)"] for k in "abxy"],
         *[[f"magnet_{s}", f"trigger_{s}", "glue (in its pocket)"] for s in "lr"],
         *[[f"trigger_spring_{s}", f"trigger_pin_{s}", "press fit (coil on the pin)"] for s in "lr"],
         *[[f"rumble_{s}", "bottom_shell", "snap-fit (cradle)"] for s in "lr"],
         *[[f"cable_rumble_{s}", f"rumble_{s}", "weld (soldered to the motor's tabs)"] for s in "lr"],
         *[[f"cable_rumble_{s}", "main_parts", "press fit (crimped JST-SH plug)"] for s in "lr"]]
ROOT = "bottom_shell"
ELECTRICAL = {
    "components": {
        "battery": {"kind": "battery", "part": "battery", "cells": 1, "chem": "lipo", "capacity_mAh": BAT_MAH,
                    "c_cont": 1.0, "c_burst": 2.0},
        "jst_bat": {"kind": "connector", "type": "JST-PH"},
        "ldo": {"kind": "regulator", "part": "main_pcb", "v_in": [2.5, 6.0], "v_out": 3.3, "max_A": 0.6, "eff": 0.8},
        "mcu": {"kind": "load", "part": "main_pcb", "v_in": [1.7, 3.6], "A": 0.015},
        "halls": {"kind": "load", "part": "main_pcb", "v_in": [3.0, 3.6], "A": 0.012},
        "rumble_l": {"kind": "motor", "part": "rumble_l", "v_in": [2.5, 4.3], "avg_A": 0.06, "max_A": 0.12, "actuator": True},
        "rumble_r": {"kind": "motor", "part": "rumble_r", "v_in": [2.5, 4.3], "avg_A": 0.06, "max_A": 0.12, "actuator": True},
        "usb_c": {"kind": "connector", "cont_A": 3.0, "burst_A": 5.0},
    },
    "wires": [{"from": "battery", "to": "jst_bat", "gauge": "26AWG", "length_mm": 30},
              {"from": "jst_bat", "to": "ldo", "kind": "trace", "gauge": "24AWG", "length_mm": 25},
              {"from": "ldo", "to": "mcu", "kind": "trace", "gauge": "28AWG", "length_mm": 40},
              {"from": "ldo", "to": "halls", "kind": "trace", "gauge": "28AWG", "length_mm": 60},
              *[{"from": "jst_bat", "to": f"rumble_{s}", "gauge": "28AWG", "length_mm": cable_length(RUMBLE_ROUTES[s], 10.0),
                 "route": RUMBLE_ROUTES[s], "cable": f"cable_rumble_{s}", "od_mm": 1.4} for s in "lr"],
              *[{"from": "mcu", "to": f"rumble_{s}", "kind": "signal"} for s in "lr"],
              {"from": "usb_c", "to": "battery", "kind": "charge", "A": 0.5, "gauge": "24AWG", "length_mm": 30}],
}
PURCHASED = [*PCB_NAMES, "battery", "lstick_module", "lstick_lever", "rstick_module", "rstick_lever",
             *[f"screw_{i + 1}" for i in range(len(BOSSES))], *[f"{k}_{s}" for k in ("trigger_pin", "bumper_pin", "trigger_spring",
                                                                                      "magnet", "rumble", "cable_rumble") for s in "lr"]]
PROCESS = {n: "molded" for n in parts if n not in PURCHASED}
MATERIALS = {"top_shell": "PC/ABS", "bottom_shell": "PC/ABS + TPE overmould (grips)", "dpad": "ABS", "battery": "LiPo pouch",
             **{f"btn_{k}": "PC (two-shot, letter in white)" for k in "abxy"}, "btn_view": "ABS", "btn_menu": "ABS", "btn_home": "PC",
             "lstick_cap": "TPE over PA", "rstick_cap": "TPE over PA", "trigger_l": "PC/ABS", "trigger_r": "PC/ABS",
             "bumper_l": "PC/ABS", "bumper_r": "PC/ABS", "trigger_pin_l": "steel", "trigger_pin_r": "steel",
             "bumper_pin_l": "steel", "bumper_pin_r": "steel", "magnet_l": "NdFeB N42", "magnet_r": "NdFeB N42"}
DENSITY = {"top_shell": 1.15, "bottom_shell": 1.15, "battery": 2.0, "main_pcb": 1.9, "main_parts": 3.0,
           "lstick_module": 3.5, "rstick_module": 3.5, "rumble_l": 4.5, "rumble_r": 4.5, "magnet_l": 7.5, "magnet_r": 7.5,
           **{f"screw_{i + 1}": 7.9 for i in range(len(BOSSES))}, "trigger_pin_l": 7.9, "trigger_pin_r": 7.9,
           "bumper_pin_l": 7.9, "bumper_pin_r": 7.9, "trigger_spring_l": 7.9, "trigger_spring_r": 7.9}
COLORS = {"top_shell": "#ecebe7", "bottom_shell": "#2b2d31", "battery": "#c9c9c9", "main_pcb": "#1d6b3a",
          "main_copper_top": "#2f8f52", "main_copper_bottom": "#2f8f52", "main_pads_top": "#d9b44a",
          "dpad": "#2b2d31", "btn_a": "#3fa34d", "btn_b": "#d23c3c", "btn_x": "#2f6fd6", "btn_y": "#e0b230",
          "btn_view": "#2b2d31", "btn_menu": "#2b2d31", "btn_home": "#f2f2f2",
          **{f"btn_{k}_letter": "#f4f4f2" for k in "abxy"},
          "lstick_cap": "#2b2d31", "rstick_cap": "#2b2d31", "trigger_l": "#2b2d31", "trigger_r": "#2b2d31",
          "bumper_l": "#2b2d31", "bumper_r": "#2b2d31", "lstick_module": "#9aa0a6", "rstick_module": "#9aa0a6",
          "lstick_lever": "#9aa0a6", "rstick_lever": "#9aa0a6", "rumble_l": "#b0b4b8", "rumble_r": "#b0b4b8",
          "cable_rumble_l": "#c62828", "cable_rumble_r": "#c62828", "magnet_l": "#8a8f96", "magnet_r": "#8a8f96"}
print("runtime h:", round(RUNTIME_H, 1), "| magnet gap mm:", magnet_gap(), "| board:", "; ".join(PCB_PROBLEMS) or "routed clean")
result = Compound(children=list(parts.values()))
