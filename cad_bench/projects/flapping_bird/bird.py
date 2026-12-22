# DESIGN SPEC: FLAPPING_BIRD - a hand-cranked desk automaton: turn the crank and a bird beats two-segment wings that
# fold on the upstroke and open on the downstroke, while its body bobs and its tail counter-moves.
# The owner's answers (Dec 22, "make that then" to these defaults): a 3D printer only; a hand crank, no motor; about
# 350 mm wingspan; under $40 of bought parts. For a desk, handled by adults.
# World: X forward (the bird's beak, and the crank's face), Y left, Z up, mm; the base's underside z = 0.
# ---- how it works (one input, no springs) ----
#   crank -> 36 t gear -> 24 t pinion on the left shaft (1.5 beats a turn) -> two equal 32 t gears that mesh with each
#   other, so the left and right shafts counter-rotate and the two sides are exact mirrors.
#   flap : a pin on each front gear pushes a rod up to the inner wing, 14 mm out from its shoulder.
#   bob  : a pin on each rear disc pushes a rod up to the bird's legs; the body slides on two steel rods.
#   fold : a lever on each shoulder pin is tied to the FIXED stand by a rod, so the body's own bob rocks it; a rod over
#          the inner wing makes a parallelogram, so the outer wing always stays parallel to that lever.
#          The bob runs about a quarter turn from the flap, so the wing folds going up and is flat going down.
#   tail : its horn is tied to the stand too: body up, tail down.
# Link lengths come from a least-squares fit of the wing angles over a full turn; every pose below is SOLVED from them.
import math
from build123d import *
from pcad import *

FLAP = 240.0                               # shaft angle, deg (the MOTION parameter); 240 = in the downstroke
INTENT = "mechanism"

# ---- parameters -------------------------------------------------------------------------------------------------------
M = 1.25                                   # gear module (coarse enough for a 0.4 mm nozzle)
Z_WING, Z_PIN, Z_CRK = 32, 24, 36
BL, TIPC = 0.15, 0.35                      # printed gears: backlash, tip clearance
GY = M * Z_WING / 2                        # the shafts' half spacing (20)
ZC = 50.0                                  # crank shaft height
C_CRK = M * (Z_PIN + Z_CRK) / 2            # 37.5
ZG = ZC + math.sqrt(C_CRK ** 2 - GY ** 2)  # wing shafts' height (81.7)
SY = 17.0                                  # shoulder axis, from the middle
L1, L2 = 68.0, 90.0                        # inner wing (shoulder to elbow), outer wing
R_IN, R_HORN, R_ARM = 14.0, 12.0, 10.0     # flap rod's lever on the inner wing; fold lever's horn and arm
R_FLAP, PH_FLAP, L_FLAP = 7.13, -64.07, 80.66    # flap pin: throw, phase against the bob pin; its rod
R_BOB = 4.19
LEG_Y, LEG_Z = 12.0, -22.0                 # where the bob rods take the legs, from the shoulder line
L_BOB = 56.3
TIE_Y, TIE_Z, L_TIE, HORN_OFF = 29.0, 106.0, 54.47, 19.14   # fold tie: anchor on the stand, length; horn's lead
TAIL_X, R_TAIL = -64.0, 12.0
TAIL_AX, TAIL_AZ = -20.0, 95.0             # tail tie's anchor on the stand
ROD_D, PIN_D, SH_D = 4.0, 3.0, 5.0         # guide rods, hinge pins, shafts (bought steel rod)
CX = 15.0                                  # the gearcase is x -15 .. 15
CRANK_R = 28.0
T_LINK, EYE = 3.0, 4.0                     # link thickness, eye radius
HOLE = 3.3                                 # M3 turning in a printed eye
PILOT = 2.5
KR = 3.5                                   # wing hinge knuckle radius (= the wing skin's underside: prints flat)
SK0, SK1 = -KR, -KR + 2.4                  # wing skin


# ---- kinematics (y-z plane, left side; the right side is its mirror) -----------------------------------------------------
def meet(p, r, q, s, side):
    """the point r from p and s from q (side picks one of the two)"""
    dx, dy = q[0] - p[0], q[1] - p[1]
    d = math.hypot(dx, dy)
    a = (r * r - s * s + d * d) / (2 * d)
    h = math.sqrt(r * r - a * a)
    return p[0] + (a * dx - side * h * dy) / d, p[1] + (a * dy + side * h * dx) / d


def ang(p, q):
    return math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))


def solve(flap):
    b, a = math.radians(flap), math.radians(flap + PH_FLAP)
    bob_pin = (GY + R_BOB * math.cos(b), ZG + R_BOB * math.sin(b))
    leg = (LEG_Y, bob_pin[1] + math.sqrt(L_BOB ** 2 - (bob_pin[0] - LEG_Y) ** 2))
    z = leg[1] - LEG_Z                                        # the shoulder line's height
    s = (SY, z)
    flap_pin = (GY + R_FLAP * math.cos(a), ZG + R_FLAP * math.sin(a))
    k = meet(s, R_IN, flap_pin, L_FLAP, 1)
    h = meet(s, R_HORN, (TIE_Y, TIE_Z), L_TIE, 1)
    th = meet((TAIL_X, z), R_TAIL, (TAIL_AX, TAIL_AZ), L_TAIL, -1)       # x-z plane
    return dict(z=z, inner=ang(s, k), outer=ang(s, h) - HORN_OFF, bob_pin=bob_pin, leg=leg, flap_pin=flap_pin,
                knee=k, horn=h, tail_pt=th, tail=(BETA0 - ang((TAIL_X, z), th) + 180) % 360 - 180)


Z_MEAN = 159.4                                                # the tail is level here: its horn square to its tie
_d = math.hypot(TAIL_X - TAIL_AX, Z_MEAN - TAIL_AZ)
L_TAIL = math.sqrt(_d ** 2 - R_TAIL ** 2)
BETA0 = ang((TAIL_X, Z_MEAN), meet((TAIL_X, Z_MEAN), R_TAIL, (TAIL_AX, TAIL_AZ), L_TAIL, -1))
S = solve(FLAP)
CYCLE = [solve(f) for f in range(0, 360, 5)]
BZ = S["z"]
CRANK = -FLAP * Z_PIN / Z_CRK                                 # the crank turns clockwise, seen from the front

# ---- small builders ------------------------------------------------------------------------------------------------------
YZ = Plane.YZ.location                                        # local x, y, z -> world Y, Z, X
UP = (Align.CENTER, Align.CENTER, Align.MIN)


def face_at(x, y=0.0, z=0.0):
    """a frame on the y-z plane at x: a part built on XY is drawn in Y-Z and grows forward"""
    return Pos(x, y, z) * YZ


def cylx(r, x0, x1, y=0.0, z=0.0):
    return face_at(x0, y, z) * Cylinder(r, x1 - x0, align=UP)


def boxx(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def link(length, w=2.4):
    """a rod with two round eyes, along local +X from the first pivot, z 0 .. T_LINK"""
    neck = 5.5                                                # the waist starts close to the eye: the elbow pin passes here
    body = Pos(length / 2, 0, T_LINK / 2) * Box(length, 2 * w, T_LINK)
    for x in (0, length):
        body += Pos(x, 0, 0) * Cylinder(EYE, T_LINK, align=UP)
    v = [e for e in body.edges().filter_by(Axis.Z) if 1.0 < e.center().X < neck or length - neck < e.center().X < length - 1.0]
    body = safe_fillet(body, v, 2.0)
    body -= Pos(0, 0, -1) * Cylinder(HOLE / 2, T_LINK + 2, align=UP)
    body -= Pos(length, 0, -1) * Cylinder(HOLE / 2, T_LINK + 2, align=UP)
    return edge_break(body, 0.5, chamfer=True)


def screw_fwd(L):
    """M3 button head whose shank points back (-X): head bearing face at local x = 0"""
    return along(button_head_screw("M3", L), "+X")


def screw_aft(L):
    return along(button_head_screw("M3", L), "-X")


def slot2(cx, cy, length, width, deg):
    """a feather: a round-ended blade from (cx, cy), `length` long, pointing deg from +x"""
    return Pos(cx, cy) * Rot(0, 0, deg) * Pos(length / 2, 0) * SlotOverall(length, width)


parts = {}
both = {}                                                     # left-side parts; the right ones are their mirrors

# ---- stand: base, gearcase -------------------------------------------------------------------------------------------------
BASE_X, BASE_L, BASE_W, BASE_T = 8.0, 112.0, 136.0, 10.0
CASE_SCREWS = [(sx * 8.0, sy * 23.0) for sx in (-1, 1) for sy in (-1, 1)]
FEET = [(BASE_X + sx * 40.0, sy * 52.0) for sx in (-1, 1) for sy in (-1, 1)]


# a brass-coloured arrow let into the base: the way the knob passes it (turned backward, the wings fold going DOWN)
# (counter-clockwise: a clockwise outline extrudes down, into the base)
ARROW = Polygon((-1.4, 17), (-1.4, -7), (-5.0, -7), (0, -17), (5.0, -7), (1.4, -7), (1.4, 17), align=None)


def make_base():
    b = Pos(BASE_X, 0, 0) * extrude(RectangleRounded(BASE_L, BASE_W, 34), BASE_T)
    b = fillet(b.edges().group_by(Axis.Z)[-1], 3.0)
    b = chamfer(b.edges().group_by(Axis.Z)[0], 0.6)
    for x, y in CASE_SCREWS:
        b -= Pos(x, y, -0.1) * Cylinder(1.7, BASE_T + 1, align=UP)
        b -= Pos(x, y, -0.1) * Cylinder(3.1, 3.6, align=UP)
    b -= Pos(50, 0, BASE_T - 0.8) * extrude(ARROW, 2)
    return b


def make_case():
    half = [(30, BASE_T), (30, BASE_T + 8), (15.5, 38), (15.5, 60), (34, 74), (34, 98)]
    pts = half + [(-y, z) for y, z in reversed(half)]
    rad = [0, 5, 14, 14, 8, 7]
    c = face_at(-CX) * rounded_profile(pts, rad + rad[::-1], 2 * CX)
    win = [(0, 34), (16.5, 18), (-16.5, 18)]                  # the arch between the legs
    c -= face_at(-CX - 1) * rounded_profile(win, [5, 3, 3], 2 * CX + 2)
    c = edge_break(c, 1.2, chamfer=True, keep=lambda e: e.center().Z < BASE_T + 0.1)
    for sy in (-1, 1):                                        # the fold ties' anchor lugs
        lug = face_at(-5.0) * rounded_profile([(sy * 24.5, 97.0), (sy * 33.5, 97.0), (sy * 33.5, TIE_Z + 4.5),
                                               (sy * 24.5, TIE_Z + 4.5)], [0, 0, 4.4, 4.4], 5.0)
        c += lug
        c -= cylx(PILOT / 2, -5.1, 0.1, sy * TIE_Y, TIE_Z)
    lug = Pos(0, 2.5, 0) * (Plane.XZ.location * rounded_profile(  # (local x, y -> world X, Z; grows to -Y)
        [(-CX + 0.5, 84.0), (-CX + 0.5, 97.0), (TAIL_AX, 99.5), (TAIL_AX - 4.5, 95.0), (TAIL_AX - 4.0, 91.0)],
        [0, 0, 3, 3, 3], 5.0))
    c += lug
    c -= Pos(TAIL_AX, 0, TAIL_AZ) * Rot(90, 0, 0) * Cylinder(PILOT / 2, 5.2)
    for y, z in ((-GY, ZG), (GY, ZG), (0, ZC)):
        c -= cylx(4.0, -CX - 1, CX + 1, y, z)
        c -= cylx(5.5, -CX - 1, -CX + 5, y, z) + cylx(5.5, CX - 5, CX + 1, y, z)
    for sx in (-1, 1):
        c -= Pos(sx * 10, 0, 80.0) * Cylinder(ROD_D / 2, 30, align=UP)
    for x, y in CASE_SCREWS:
        c -= Pos(x, y, BASE_T - 0.1) * Cylinder(PILOT / 2, 11.0, align=UP)
    return c


parts["base"] = make_base()
parts["gearcase"] = make_case()
parts["turn_arrow"] = Pos(50, 0, BASE_T - 0.8) * extrude(offset(ARROW, -0.1, kind=Kind.INTERSECTION), 1.3)
for i, (x, y) in enumerate(CASE_SCREWS):
    parts[f"screw_case_{i + 1}"] = Pos(x, y, 3.5) * Rot(180, 0, 0) * socket_head_screw("M3", 16, thread="pilot")
for i, (x, y) in enumerate(FEET):
    parts[f"rubber_foot_{i + 1}"] = Pos(x, y, -3) * fillet(Cylinder(6, 3, align=UP).edges().group_by(Axis.Z)[0], 1.0)
for n, sx in (("front", 1), ("rear", -1)):
    parts[f"guide_rod_{n}"] = Pos(sx * 10, 0, 80.0) * chamfer(Cylinder(ROD_D / 2, 86, align=UP).edges(), 0.4)
BRG = ball_bearing("685")
for n, y, z in (("left", GY, ZG), ("right", -GY, ZG), ("crank", 0, ZC)):
    parts[f"bearing_{n}_front"] = face_at(CX - 5, y, z) * BRG
    parts[f"bearing_{n}_rear"] = face_at(-CX, y, z) * BRG

# ---- gear train --------------------------------------------------------------------------------------------------------------
DEL = math.degrees(math.atan2(ZG - ZC, GY))                   # from the crank shaft toward the left shaft


def dbore(x0, x1):
    return face_at(x0) * d_bore_cut(SH_D, x1 - x0)


def spokes(r0, r1, n, w, x0, x1, phase=0.0):
    """the windows between n spokes of a wheel (cut them)"""
    ring = Circle(r1) - Circle(r0)
    for k in range(n):
        ring -= Rot(0, 0, phase + 360 / n * k) * Pos(r1 / 2, 0) * Rectangle(r1 + 2, w)
    ring = fillet(ring.vertices(), 1.0)
    return face_at(x0 - 1) * extrude(ring, x1 - x0 + 2)


def wheel(sgn):
    """a wing gear with its flap pin's boss, in its shaft's frame at FLAP = 0; sgn +1 left, -1 right"""
    g = face_at(21) * Rot(0, 0, 0 if sgn > 0 else 180 / Z_WING) * spur_gear(M, Z_WING, 5.0, tip_clearance=TIPC, backlash=BL)
    a = math.radians(PH_FLAP)
    py, pz = sgn * R_FLAP * math.cos(a), R_FLAP * math.sin(a)
    pa = math.degrees(math.atan2(pz, py))
    g -= spokes(12.2, 16.2, 6, 3.4, 21, 26, phase=pa)
    if sgn > 0:
        g += face_at(16) * Rot(0, 0, DEL + 180 + 180 / Z_PIN) * spur_gear(M, Z_PIN, 5.0, tip_clearance=TIPC, backlash=BL)
    else:
        g += cylx(8.0, 16, 21.0)
    g += cylx(3.7, CX, 16.0)
    g -= dbore(CX - 1, 27)
    g -= cylx(PILOT / 2, 17.5, 26.1, py, pz)
    return g


def rear_disc():
    d = tapered_link((0, 0), 8.0, (R_BOB, 0), 7.0, 4.8)
    d = edge_break(face_at(-21) * d, 0.6, chamfer=True)
    d += cylx(3.7, -16.2, -CX)
    d -= dbore(-22, -CX + 1)
    d -= cylx(PILOT / 2, -21.1, -15.9, R_BOB, 0)
    return d


def shaft(x0, x1, flats):
    s = cylx(SH_D / 2, x0, x1)
    for a, b in flats:
        s -= boxx(a, b, SH_D / 2 - 0.5, SH_D, -5, 5)
    return s


WING_SHAFT = shaft(-21, 26, [(-21, -CX), (CX, 26)])
L_AT, R_AT = Pos(0, GY, ZG), Pos(0, -GY, ZG)
parts["wing_gear_left"] = L_AT * Rot(FLAP, 0, 0) * wheel(1)
parts["wing_gear_right"] = R_AT * Rot(-FLAP, 0, 0) * wheel(-1)
parts["shaft_left"] = L_AT * Rot(FLAP, 0, 0) * WING_SHAFT
parts["shaft_right"] = R_AT * Rot(-FLAP, 0, 0) * WING_SHAFT
_disc = rear_disc()
parts["bob_crank_left"] = L_AT * Rot(FLAP, 0, 0) * _disc
# the right disc's pin points the other way (180 deg) in the shaft's frame, its D-flat stays
_disc_r = tapered_link((0, 0), 8.0, (-R_BOB, 0), 7.0, 4.8)
_disc_r = edge_break(face_at(-21) * _disc_r, 0.6, chamfer=True) + cylx(3.7, -16.2, -CX)
_disc_r = _disc_r - dbore(-22, -CX + 1) - cylx(PILOT / 2, -21.1, -15.9, -R_BOB, 0)
parts["bob_crank_right"] = R_AT * Rot(-FLAP, 0, 0) * _disc_r

# (4.5 thick: its teeth run behind the left wing gear's face, 0.5 mm clear of it)
cg = face_at(16) * Rot(0, 0, DEL) * spur_gear(M, Z_CRK, 4.5, tip_clearance=TIPC, backlash=BL)
cg -= spokes(8.5, 18.2, 5, 4.0, 16, 21)
cg += cylx(3.7, CX, 16) + cylx(6.0, 20.4, 27)
cg -= dbore(CX - 1, 28)
C_AT = Pos(0, 0, ZC) * Rot(CRANK, 0, 0)
parts["crank_gear"] = C_AT * cg
parts["crank_shaft"] = C_AT * shaft(-20, 38, [(-20, -CX), (CX, 38)])
col = edge_break(cylx(6.5, -20, -16.2), 0.6, chamfer=True) + cylx(3.7, -16.2, -CX)
parts["shaft_collar"] = C_AT * (col - dbore(-21, -CX + 1))
arm = tapered_link((0, 0), 7.5, (0, -CRANK_R), 5.5, 5.0)
arm = edge_break(face_at(33) * arm, 0.8, chamfer=True) + cylx(6.0, 27, 33.0)
arm -= dbore(26, 39)
arm -= cylx(PILOT / 2, 32.9, 38.1, 0, -CRANK_R)
arm -= Pos(30, 0, 0) * Rot(-90, 0, 0) * Cylinder(PILOT / 2, 10, align=UP)     # set screw onto the shaft's flat (+Y)
parts["crank_arm"] = C_AT * arm
parts["screw_crank_set"] = C_AT * Pos(30, SH_D / 2 - 0.5, 0) * Rot(-90, 0, 0) * Cylinder(PILOT / 2, 4, align=UP)
knob = revolve_profile([(1.7, 0), (4.5, 0), (6.6, 5), (7.0, 12), (6.0, 17.5), (4.6, 18.6), (3.2, 18.6), (3.2, 14.9), (1.7, 14.9)])
KNOB_AT = C_AT * face_at(38.3, 0, -CRANK_R)
parts["crank_knob"] = KNOB_AT * knob
parts["screw_knob"] = KNOB_AT * Pos(0, 0, 14.9) * socket_head_screw("M3", 20, thread="pilot")

# ---- body: one lofted hull, split on the shoulder line so every hinge pin is clamped between the halves -------------------------
HULL = [(-70, 7.6, 5.4, 0.3), (-58, 9.8, 7.6, 0.3), (-40, 15.0, 12.0, 0), (-20, 20.4, 16.2, 0), (0, 22.0, 17.6, 0),
        (20, 21.2, 17.2, 0.3), (36, 17.2, 15.4, 2.0), (50, 13.6, 13.4, 6.0), (62, 13.0, 12.8, 9.0), (72, 10.4, 10.4, 9.6),
        (79, 5.6, 5.8, 9.2)]                                   # x, half width, half height, centre z


def make_hull():
    h = safe_loft([face_at(x, 0, zc) * Ellipse(w, t) for x, w, t, zc in HULL])
    for sy in (-1, 1):                                        # legs: the bob rods' lugs
        leg = tapered_link((sy * LEG_Y, LEG_Z), 4.2, (sy * 9.5, -10.0), 6.5, 5.0)
        h += face_at(-21) * leg
    tools = []
    for sy in (-1, 1):
        y = sy * SY
        out = lambda x0, x1, u0, u1, z0, z1: boxx(x0, x1, *sorted((sy * u0, sy * u1)), z0, z1)
        for x0, x1 in ((7.5, 18.5), (-22.5, -11.5)):                    # wells for the wing's knuckles
            tools += [cylx(KR + 0.7, x0, x1, y, 0), out(x0, x1, SY, SY + 12, -7.5, 6.0)]
        tools += [cylx(KR + 0.7, -5.4, 0.4, y, 0), out(-5.4, 0.4, SY, SY + 12, -7.5, 14),       # and for the fold lever
                  out(-5.4, 0.4, SY - 6.2, SY + 12, 0, 22)]
        tools += [out(-10.8, 0.4, SY - 6.2, SY + 12, 3.8, 22)]          # the lever's arm and the fold rod's eye
        tools += [cylx(PIN_D / 2, -31, 31, y, 0), cylx(PILOT / 2, -21.1, -13, sy * LEG_Y, LEG_Z)]
    tools += [boxx(-80, -57.5, -4.3, 4.3, -20, 20),                     # tail fork
              Pos(TAIL_X, 0, 0) * Rot(90, 0, 0) * Cylinder(PIN_D / 2, 14)]
    tools += [Pos(0, 20, 0) * (Plane.XZ.location * profile_extrude(     # the fork's lower corner: the tail tie passes here
        [(-80, -2.0), (-67.0, -2.0), (-60.0, -9.0), (-60.0, -20), (-80, -20)], 40))]
    for sx in (-1, 1):
        tools += [Pos(sx * 10, 0, -30) * Cylinder(ROD_D / 2 + 0.15, 42.2, align=UP)]
    for x in BODY_SCREWS:
        tools += [Pos(x, 0, -30) * Cylinder(3.1, 30 - 6.0, align=UP), Pos(x, 0, -7) * Cylinder(PILOT / 2, 17.0, align=UP),
                  Pos(x, 0, -7) * Cylinder(1.7, 7.0, align=UP)]
    tools += [cylx(PILOT / 2 + 0.25, 72, 80, 0, 9.2)]                    # beak peg
    tools += [Pos(66.0, sy * 12.1, 12.5) * Sphere(2.0) for sy in (-1, 1)]
    h = cut_each(h, tools)
    lo = h & boxx(-90, 90, -40, 40, -60, 0)
    up = h & boxx(-90, 90, -40, 40, 0, 60)
    seam = lambda e: abs(e.bounding_box().min.Z) < 0.02 and abs(e.bounding_box().max.Z) < 0.02
    return edge_break(lo, 0.6, chamfer=True, keep=seam), edge_break(up, 0.6, chamfer=True, keep=seam)


BODY_SCREWS = (28.0, -41.0)
hull_lo, hull_up = make_hull()
BODY = Pos(0, 0, BZ)
parts["body_lower"], parts["body_upper"] = BODY * hull_lo, BODY * hull_up
for i, x in enumerate(BODY_SCREWS):
    parts[f"screw_body_{i + 1}"] = BODY * Pos(x, 0, -6.0) * Rot(180, 0, 0) * socket_head_screw("M3", 14, thread="pilot")
beak = safe_loft([face_at(79, 0, 9.2) * Ellipse(4.9, 5.0), face_at(86, 0, 8.6) * Ellipse(3.2, 3.4),
                  face_at(93, 0, 7.4) * Ellipse(1.8, 1.9), face_at(99, 0, 5.4) * Ellipse(0.6, 0.7)])
beak += cylx(PILOT / 2 + 0.25, 72.5, 79.5, 0, 9.2)
parts["beak"] = BODY * beak
for n, sy in (("left", 1), ("right", -1)):
    parts[f"eye_bead_{n}"] = BODY * Pos(66.0, sy * 12.1, 12.5) * Sphere(2.0)


# ---- wings (each in its hinge's frame: x forward, y outboard, z up; the skin's underside is flat: prints as is) ---------------
def knuckle(x0, x1, reach, side=1):
    """a hinge knuckle on the x axis and the tongue that ties it to the skin (side +1 outboard, -1 inboard)"""
    k = cylx(KR, x0, x1) + boxx(x0, x1, *sorted((0, side * reach)), SK0, SK1 + 1.0)
    return k


def skin(sk, t0=SK0, t1=SK1):
    return Pos(0, 0, t0) * extrude(sk, t1 - t0)


def make_inner():
    lead = make_face(Polyline((26, 7), (26, L1 - 4.5), (-16, L1 - 4.5), (-16, 7), (26, 7)))
    lead = fillet(lead.vertices().group_by(Axis.X)[-1], 3.0)
    sk, cov = lead, make_face(Polyline((23, 21), (23, L1 - 8), (-14, L1 - 8), (-14, 21), (23, 21)))
    n = 7
    for k in range(n):                                        # secondary feathers, and a row of coverts over them
        u = 7 + 4.4 + k * (L1 - 11.5 - 8.8) / (n - 1)
        sk += slot2(-8, u, 34 - 0.9 * abs(k - 1), 8.8, 180)
        if 21 < u < L1 - 9:
            cov += slot2(-6, u, 20, 7.6, 180)
    w = skin(sk) + skin(cov, SK1 - 0.1, SK1 + 0.8)
    for x0, x1 in ((8, 18), (-22, -12)):
        w += knuckle(x0, x1, 9.0)
    for x0, x1 in ((6, 16), (-24, -14)):
        w += Pos(0, L1, 0) * knuckle(x0, x1, 7.0, -1)
    w += cylx(EYE, 21, 26, R_IN, 0) + boxx(21, 26, R_IN - EYE, R_IN + EYE, SK0, 0)      # the flap rod's lug
    w -= boxx(-11.0, 6.2, 0, 20.0, -10, 10)                                             # the fold lever's window
    w -= cylx(PIN_D / 2 + 0.15, -40, 40) + cylx(PIN_D / 2 + 0.15, -40, 40, L1, 0)
    w -= cylx(PILOT / 2, 17, 26.1, R_IN, 0)
    return w


def make_outer():
    sk = make_face(Polyline((24, 4.5), (20, 34), (8, 60), (-6, 58), (-14, 4.5), (24, 4.5)))
    cov = make_face(Polyline((20, 9), (17, 32), (7, 52), (-8, 44), (-12, 9), (20, 9)))
    n = 9
    for k in range(n):                                        # primaries, fanned from straight back to the wing tip
        t = k / (n - 1)
        x, u = -6 + 16 * t, 9.0 + 26 * t
        a = 180 - 72 * t ** 0.85                               # 180 = straight back, 90 = outboard
        sk += slot2(x, u, 36 + 21 * t ** 1.3, 8.8 - 1.0 * t, a)
        cov += slot2(x, u, 20 + 14 * t, 7.4 - 1.0 * t, a)
    w = skin(sk) + skin(cov, SK1 - 0.1, SK1 + 0.8)
    for x0, x1 in ((16.4, 24), (-5, 0), (-32, -24.4)):
        w += knuckle(x0, x1, 7.0)
    horn = tapered_link((0, 0), KR, (0, R_ARM), EYE, 5.0)
    w += face_at(-5) * horn
    w -= cylx(PIN_D / 2, -31, 23)                                                       # the pin is pressed here
    w -= cylx(PILOT / 2, -5.1, 0.1, 0, R_ARM)
    return w


def make_lever():
    a = math.radians(HORN_OFF)
    h = (R_HORN * math.cos(a), R_HORN * math.sin(a))
    lv = tapered_link((0, 0), KR, h, EYE, 5.0) + tapered_link((0, 0), KR, (0, R_ARM), EYE, 5.0)
    lv += profile_extrude([(0, 0), h, (0, R_ARM)], 5.0)
    lv = edge_break(lv, 0.5, chamfer=True)
    lv -= Pos(0, 0, -1) * Cylinder(PIN_D / 2 + 0.15, 7, align=UP)
    lv -= Pos(*h, -1) * Cylinder(PILOT / 2, 7, align=UP)
    lv -= Pos(0, R_ARM, -1) * Cylinder(PILOT / 2, 7, align=UP)
    return face_at(-5) * lv


def pin(x0, x1):
    return chamfer(cylx(PIN_D / 2, x0, x1).edges(), 0.3)


SHO = Pos(0, SY, BZ)
ELB = SHO * Rot(S["inner"], 0, 0) * Pos(0, L1, 0)
OUT = SHO * Rot(S["inner"], 0, 0) * Pos(0, L1, 0) * Rot(S["outer"] - S["inner"], 0, 0)
both["inner_wing"] = SHO * Rot(S["inner"], 0, 0) * edge_break(make_inner(), 0.4, chamfer=True)
both["outer_wing"] = OUT * edge_break(make_outer(), 0.4, chamfer=True)
both["fold_lever"] = SHO * Rot(S["outer"], 0, 0) * make_lever()
both["shoulder_pin"] = SHO * pin(-31, 31)
both["elbow_pin"] = OUT * pin(-31, 23)


def rod(name, x, p, q, ahead, L=8):
    """a link in the plane x .. x + T_LINK from p to q (y, z), and its two screws from the side `ahead` (+1 front)"""
    length = math.hypot(q[0] - p[0], q[1] - p[1])
    lk = link(round(length, 3))
    both[name] = face_at(x, *p) * Rot(0, 0, ang(p, q)) * lk
    for tag, c in (("a", p), ("b", q)):
        sx = x + T_LINK + 0.1 if ahead > 0 else x - 0.1
        both[f"screw_{name}_{tag}"] = Pos(sx, *c) * (screw_fwd(L) if ahead > 0 else screw_aft(L))


def turn(o, r, deg):
    return o[0] + r * math.cos(math.radians(deg)), o[1] + r * math.sin(math.radians(deg))


sh = (SY, BZ)
el = turn(sh, L1, S["inner"])
rod("flap_rod", 26.3, S["flap_pin"], S["knee"], 1)
rod("bob_rod", -24.3, S["bob_pin"], S["leg"], -1)
rod("fold_tie", 0.3, (TIE_Y, TIE_Z), S["horn"], 1)
rod("fold_rod", -8.3, turn(sh, R_ARM, S["outer"] + 90), turn(el, R_ARM, S["outer"] + 90), -1)
for n, p in both.items():
    parts[f"{n}_left"] = p
    parts[f"{n}_right"] = mirror(p, about=Plane.XZ)


# ---- tail (own frame: the hinge along Y at the origin, the fan behind; its top face is flat: prints upside down) --------------------
def make_tail():
    t0, t1 = 1.6, 4.0
    sk = make_face(Polyline((-5, -4), (-5, 4), (-24, 9), (-24, -9), (-5, -4)))
    cov = make_face(Polyline((-9, -3.5), (-9, 3.5), (-26, 8), (-26, -8), (-9, -3.5)))
    for k in range(-3, 4):
        sk += slot2(-10, 0.9 * k, 50 + 1.6 * abs(k), 8.6, 180 - 9.5 * k)
        cov += slot2(-10, 0.9 * k, 26, 7.0, 180 - 9.5 * k)
    t = Pos(0, 0, t0) * extrude(sk, t1 - t0) + Pos(0, 0, t0 - 0.8) * extrude(cov, 0.9)
    barrel = Rot(90, 0, 0) * Cylinder(4.0, 8.0)
    t += barrel + boxx(-8, 0, -4, 4, 0, 4.0)
    b = math.radians(BETA0)
    hp = (R_TAIL * math.cos(b), R_TAIL * math.sin(b))
    t += Pos(0, 2.5, 0) * (Plane.XZ.location * tapered_link((0, 0), 4.0, hp, EYE, 5.0))
    t = edge_break(t, 0.4, chamfer=True)
    t -= Rot(90, 0, 0) * Cylinder(PIN_D / 2 + 0.15, 12)
    t -= Pos(hp[0], 0, hp[1]) * Rot(90, 0, 0) * Cylinder(PILOT / 2, 6)
    return t


parts["tail"] = Pos(TAIL_X, 0, BZ) * Rot(0, S["tail"], 0) * make_tail()
parts["tail_pin"] = Pos(TAIL_X, 0, BZ) * Rot(90, 0, 0) * chamfer(Cylinder(PIN_D / 2, 14).edges(), 0.3)
tp = S["tail_pt"]
parts["tail_tie"] = Pos(TAIL_AX, 2.8 + T_LINK, TAIL_AZ) * Plane.XZ.location * Rot(0, 0, ang((TAIL_AX, TAIL_AZ), tp)) * link(round(L_TAIL, 3))
for tag, (x, z) in (("a", (TAIL_AX, TAIL_AZ)), ("b", tp)):
    parts[f"screw_tail_tie_{tag}"] = Pos(x, 2.9 + T_LINK, z) * along(button_head_screw("M3", 8), "+Y")

# ---- numbers ---------------------------------------------------------------------------------------------------------------------------
inner = [c["inner"] for c in CYCLE]
fold = [c["inner"] - c["outer"] for c in CYCLE]
up = [i for i in range(72) if inner[(i + 1) % 72] > inner[i - 1]]
down = [i for i in range(72) if i not in up]
half_span = lambda c: (SY + L1 * math.cos(math.radians(c["inner"])) + L2 * math.cos(math.radians(c["outer"])))
OUTPUTS = {"crank_deg": CRANK, "inner_deg": S["inner"], "outer_deg": S["outer"], "tail_deg": S["tail"], "body_z": BZ,
           "mean_fold_up_deg": round(sum(fold[i] for i in up) / len(up), 1),
           "mean_fold_down_deg": round(sum(fold[i] for i in down) / len(down), 1),
           "max_fold_deg": round(max(fold), 1), "flap_travel_deg": round(max(inner) - min(inner), 1),
           "bob_mm": round(max(c["z"] for c in CYCLE) - min(c["z"] for c in CYCLE), 2),
           "tail_travel_deg": round(max(c["tail"] for c in CYCLE) - min(c["tail"] for c in CYCLE), 1),
           "wingspan_mm": round(2 * max(half_span(c) for c in CYCLE), 1),
           "knob_above_desk_mm": ZC - CRANK_R - 7.0 + 3.0}
REQUIRE = [{"output": "mean_fold_up_deg", "min": 25, "why": "the wing folds on the upstroke"},
           {"output": "mean_fold_down_deg", "max": 15, "why": "and is open on the downstroke"},
           {"output": "flap_travel_deg", "min": 40, "why": "a wing beat that reads across a room"},
           {"output": "bob_mm", "min": 6, "why": "the body visibly rises and falls"},
           {"output": "tail_travel_deg", "min": 20, "why": "the tail visibly answers the body"},
           {"output": "wingspan_mm", "min": 335, "max": 360, "why": "about 350 mm across, as agreed"},
           {"output": "knob_above_desk_mm", "min": 15, "why": "knuckles clear the desk at the bottom of the turn"}]

# ---- declarations ------------------------------------------------------------------------------------------------------------------------
MOTION = [{"param": "FLAP", "range": [0.0, 330.0], "steps": 12, "unit": "deg"}]
GEAR_PAIRS = [("wing_gear_left", "wing_gear_right"), ("crank_gear", "wing_gear_left")]
T_HAND = 0.10                                                 # N m at the crank: 3.6 N on the knob, a firm hand
DRIVE = [{"name": "crank to left shaft", "path": ["crank_arm", "crank_shaft", "crank_gear", "wing_gear_left", "shaft_left", "bob_crank_left"],
          "torque_Nm": T_HAND},
         {"name": "right shaft", "path": ["wing_gear_left", "wing_gear_right", "shaft_right", "bob_crank_right"], "torque_Nm": T_HAND / 1.5}]
SIDES = ("left", "right")
JOINS = [["turn_arrow", "base", "glued into its pocket"], ["crank_knob", "screw_knob", "turns on its screw"], ["screw_crank_set", "crank_shaft", "set screw on the flat"],
         ["crank_gear", "crank_shaft", "press fit on the D-flat"], ["shaft_collar", "crank_shaft", "press fit on the D-flat"],
         ["crank_arm", "crank_shaft", "D-bore and set screw"],
         ["beak", "body_upper", "glued peg"],
         *[[f"eye_bead_{s}", "body_upper", "glue"] for s in SIDES],
         *[[f"rubber_foot_{i}", "base", "self-adhesive"] for i in range(1, 5)],
         *[[f"guide_rod_{n}", "gearcase", "press fit"] for n in ("front", "rear")],
         *[[f"wing_gear_{s}", f"shaft_{s}", "press fit on the D-flat"] for s in SIDES],
         *[[f"bob_crank_{s}", f"shaft_{s}", "press fit on the D-flat"] for s in SIDES],
         *[[f"bearing_{n}_{e}", "gearcase", "press fit"] for n in ("left", "right", "crank") for e in ("front", "rear")],
         *[[f"shaft_{s}", f"bearing_{s}_{e}", "press fit"] for s in SIDES for e in ("front", "rear")],
         *[["crank_shaft", f"bearing_crank_{e}", "press fit"] for e in ("front", "rear")],
         *[[f"shoulder_pin_{s}", b, "clamped between the body halves"] for s in SIDES for b in ("body_lower", "body_upper")],
         *[[f"{w}_{s}", f"shoulder_pin_{s}", "turns on the pin"] for s in SIDES for w in ("inner_wing", "fold_lever")],
         *[[f"elbow_pin_{s}", f"outer_wing_{s}", "press fit"] for s in SIDES],
         *[[f"inner_wing_{s}", f"elbow_pin_{s}", "turns on the pin"] for s in SIDES],
         ["tail_pin", "body_lower", "clamped between the body halves"], ["tail_pin", "body_upper", "clamped between the body halves"],
         ["tail", "tail_pin", "turns on the pin"],
         *[[f"{r}_{s}", f"screw_{r}_{t}_{s}", "turns on the screw"] for r in ("flap_rod", "bob_rod", "fold_tie", "fold_rod") for s in SIDES for t in "ab"],
         *[["tail_tie", f"screw_tail_tie_{t}", "turns on the screw"] for t in "ab"]]
PURCHASED = [n for n in parts if n.startswith(("screw_", "bearing_", "shaft_left", "shaft_right", "crank_shaft", "guide_rod", "shoulder_pin",
                                                "elbow_pin", "tail_pin", "rubber_foot", "eye_bead"))]
STEEL = [n for n in PURCHASED if not n.startswith(("rubber", "eye"))]
# (the wings are handed: naming the right ones apart gives each hand its own file in the fab pack)
MATERIALS = {**{n: "PLA" for n in parts if n not in PURCHASED}, "inner_wing_right": "PLA (right hand)", "outer_wing_right": "PLA (right hand)", **{n: "steel" for n in STEEL},
             **{n: "rubber" for n in parts if n.startswith("rubber")}, **{n: "glass" for n in parts if n.startswith("eye")}}
DENSITY = {**{n: 7.85 for n in STEEL}, **{n: 1.1 for n in parts if n.startswith("rubber")}, **{n: 2.5 for n in parts if n.startswith("eye")}}
# the worst honest loads: a jammed crank (a firm hand, all of it into one side's rod), and a wing caught by a finger
F_ROD = round(T_HAND / 1.5 / (R_FLAP / 1000), 1)               # 9.4 N along a flap rod


def in_wing(x, u, w=0.0):
    """a point of the inner wing (x forward, u outboard, w up) in the world, and a direction the same way"""
    a = math.radians(S["inner"])
    return [x, round(SY + u * math.cos(a) - w * math.sin(a), 3), round(BZ + u * math.sin(a) + w * math.cos(a), 3)]


def wing_dir(f):
    a = math.radians(S["inner"])
    return [0.0, round(-f * math.sin(a), 3), round(f * math.cos(a), 3)]


_c = math.radians(CRANK)
KNOB_YZ = (CRANK_R * math.sin(_c), ZC - CRANK_R * math.cos(_c))
F_KNOB = 20.0                                                 # N: an impatient hand on a jammed crank
F_TIP = 3.0                                                   # N: a finger pressing the elbow
STRUCTURE = [{"part": "crank_arm", "material": "PLA", "build_dir": [1, 0, 0], "fixed": [{"at": [33.0, 0, ZC], "r": 4.5}],
              "loads": [{"at": [36.0, *KNOB_YZ], "r": 4.0, "force": [0, round(F_KNOB * math.cos(_c), 2), round(F_KNOB * math.sin(_c), 2)],
                         "moment": [0, round(-F_KNOB * 0.012 * math.sin(_c), 3), round(F_KNOB * 0.012 * math.cos(_c), 3)]}], "safety": 2, "max_deflection_mm": 1.5},
             {"part": "inner_wing_left", "material": "PLA", "build_dir": [0, *wing_dir(1.0)[1:]],
              "fixed": [{"at": in_wing(13, 0), "r": 5}, {"at": in_wing(-17, 0), "r": 5}, {"at": in_wing(23.5, R_IN), "r": 4}],
              "loads": [{"at": in_wing(11, L1), "r": 5, "force": wing_dir(-F_TIP / 2)}, {"at": in_wing(-19, L1), "r": 5, "force": wing_dir(-F_TIP / 2)}],
              "safety": 2, "max_deflection_mm": 3.0}]
SUPPORT = {"feet": [f"rubber_foot_{i}" for i in range(1, 5)], "margin": 25}
# FLAP is the left shaft's angle; the hand's 0.10 N m reaches it through the 1.5 step-up
ACTUATORS = {"FLAP": {"output": "crank_deg", "model": "a hand on the 28 mm crank", "stall_Nm": T_HAND / 1.5, "speed_dps": 1080,
                      "travel": [-100000, 100000], "rate_dps": 540, "safety": 1.0, "load_Nm": 0.02}}
CHOICES = {"drive": {"needs": "one input, 1-2 beats a turn, both sides exact mirrors, under 0.1 N m at the hand",
                     "pick": "hand crank, 36:24 step-up, then two equal gears that counter-rotate",
                     "over": "one crankshaft with both rods on it (fewer gears, but the pin's sideways travel makes the wings beat unevenly); "
                             "a gearmotor (needs power and makes noise)"},
           "wing fold": {"needs": "fold 40 deg or more on the upstroke, open on the downstroke",
                         "pick": "levers tied to the fixed stand, rocked by the body's own bob",
                         "over": "a tie rod from the body to the outer wing (one part fewer, but it folds the same way going up and going down)"},
           "bearings": {"needs": "three shafts that turn freely by hand for years", "pick": "685 ball bearings, 5 x 11 x 5",
                        "over": "bare printed bores: free, but they wear and squeak"}}
BOM = {"bearing_*": ("685-2RS ball bearing 5 x 11 x 5", "$1 each"), "shaft_*": ("5 mm steel rod, flats filed at the ends", "$2 a length"),
       "crank_shaft": ("5 mm steel rod, 58 mm, flats filed at the ends", "(same length)"),
       "guide_rod_*": ("4 mm polished steel rod, 86 mm", "$1 each"), "shoulder_pin_*": ("3 mm steel rod, 62 mm", "$0.50 each"),
       "elbow_pin_*": ("3 mm steel rod, 54 mm", "$0.50 each"), "tail_pin": ("3 mm steel rod, 14 mm", "$0.20"),
       "screw_*": ("M3 screws: 18 x M3x8 button head, 4 x M3x16, 2 x M3x14, 1 x M3x20 socket head, 1 x M3x4 grub", "$4 the lot"),
       "rubber_foot_*": ("12 mm self-adhesive rubber foot", "$0.25 each"), "eye_bead_*": ("4 mm black glass bead", "$0.10 each")}
REFERENCES = {"wing_gear_left": {"like": "counter-rotating twin-gear drives of rubber-powered model ornithopters"},
              "outer_wing_left": {"like": "Festo SmartBird: a two-part wing whose arm and hand sections move out of step"}}
IVORY, WALNUT, BRASS, DARK = "#efe9dc", "#5a3a26", "#c79a45", "#2c2a29"
COLORS = {"base": WALNUT, "turn_arrow": BRASS, "gearcase": WALNUT, "body_lower": IVORY, "body_upper": IVORY, "tail": IVORY, "beak": BRASS, "crank_knob": WALNUT,
          **{n: IVORY for n in parts if n.startswith(("inner_wing", "outer_wing"))},
          **{n: BRASS for n in parts if n.startswith(("wing_gear", "crank_gear", "crank_arm", "bob_crank", "shaft_collar", "flap_rod", "bob_rod",
                                                      "fold_", "tail_tie"))},
          **{n: DARK for n in parts if n.startswith(("eye", "rubber"))}, **{n: "#c9ccd0" for n in STEEL}}
ASSEMBLY = [["gearcase", *[f"bearing_{n}_{e}" for n in ("left", "right", "crank") for e in ("front", "rear")], "guide_rod_front", "guide_rod_rear"],
            ["base", *[f"rubber_foot_{i}" for i in range(1, 5)], "turn_arrow"], *[f"screw_case_{i}" for i in range(1, 5)],
            "tail_tie", "screw_tail_tie_a",
            ["shaft_right", "wing_gear_right"], "bob_crank_right", ["shaft_left", "wing_gear_left"], "bob_crank_left",
            ["crank_shaft", "crank_gear"], "shaft_collar",
            *[[f"inner_wing_{s}", f"outer_wing_{s}", f"elbow_pin_{s}", f"fold_lever_{s}", f"fold_rod_{s}", f"screw_fold_rod_a_{s}",
               f"screw_fold_rod_b_{s}", f"shoulder_pin_{s}"] for s in SIDES],
            "body_lower", ["tail", "tail_pin"], "body_upper", "screw_body_1", "screw_body_2", "beak", "eye_bead_left", "eye_bead_right",
            "screw_tail_tie_b", *[x for r in ("bob_rod", "fold_tie", "flap_rod") for s in SIDES for x in (f"{r}_{s}", f"screw_{r}_a_{s}", f"screw_{r}_b_{s}")],
            ["crank_arm", "crank_knob", "screw_knob"], "screw_crank_set"]
FEATURE_PURPOSE = {"gearcase": [{"at": [sx * CX, 0, 23.5], "for": "the arch between the stand's legs: its look, and 10 g less plastic"} for sx in (-1, 1)],
                   "wing_gear_left": [{"cuts": "all", "for": "spoke windows: lighter, and the look of a clock wheel"}],
                   "wing_gear_right": [{"cuts": "all", "for": "spoke windows"}], "crank_gear": [{"cuts": "all", "for": "spoke windows"}]}
IMPROVE = [{"what": "print one and turn it", "why": "friction in the printed eyes is estimated, never measured", "parts": ["crank_gear"]},
           {"what": "a clear guard over the gears", "why": "the meshes are open: fine for an adult's desk, not for small children",
            "parts": ["wing_gear_left", "wing_gear_right"]},
           {"what": "a one-way pawl on the crank", "why": "turned backward, the wings fold on the downstroke; only an arrow says so", "parts": ["crank_arm"]}]
MIRRORED = {"plane": "XZ", "parts": [f"{n}_right" for n in both]}
result = Compound(children=list(parts.values()))
