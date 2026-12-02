# DESIGN SPEC: RC_BASHER - a 1/10 2WD off-road basher for dirt, grass and kerbs, built at home for under $100 of bought
# parts with a 3D printer, a laser cutter and a desktop CNC (the owner's answers, Nov 20).
# Requirements first (REQUIRE below): >= 25 mm ground clearance, >= 15 mm bump and >= 8 mm droop at every wheel, >= 25
# deg steering lock, 8-15 m/s on a brushed 540 and 2S, springs that keep the wheels down at full droop and never go
# coil-bound, an off-road ride rate, no bump steer.
# World: x forward, y left, z up, ground z = 0; front axle x = +138, rear axle x = -128 (266 wheelbase).
#   chassis : one 4 mm POM (acetal) deck, laser cut: wide in the middle for the battery and electronics, narrow (+-44)
#             at both ends so the lower wishbones swing over its edge. No top deck: the deck carries everything and
#             the shock towers and arm mounts bolt to it (nothing needs a second plate).
#   corners : printed nylon double wishbones on 3 mm steel hinge pins, equal and parallel (60 mm, inner pivots y +-30,
#             outer y +-90): the upright translates without camber change. Front: a printed knuckle on two M3 ball
#             studs in ball cups moulded into the arm ends (the kingpin is the line through the balls). Rear: a printed
#             hub carrier on pins, the 5 mm stub axle on two 685 bearings.
#   shocks  : printed oil-filled shock bodies, 3 mm steel shafts, bought coil springs, mounted from a lug on each upper
#             arm to a printed tower ahead of the front axle / behind the rear one.
#   steering: a standard servo standing on the deck, its printed T horn drives the two knuckles through rod-end links
#             that run parallel to the wishbones and as long (60 mm): the steering does not change with the suspension.
#   drive   : 540 brushed can (27 T class, kv ASSUMED) -> 15 T steel pinion -> 40 T printed idler -> 68 T printed spur on
#             a steel spool (no differential) between two printed gear plates -> outdrive cups -> steel dogbones with
#             cross pins -> stub axles -> cross pin -> 12 mm hex hubs -> wheels.
#   wheels  : 96 x 36 mm, printed PETG rims with printed TPU tyres (deep tread for dirt); front on two 686 bearings.
#   power   : 2S 5000 mAh hardcase LiPo on the right of the deck under a strap, slides out sideways (-y); XT60 with each
#             wire soldered into its own cup; 60 A brushed ESC (its 6 V BEC feeds the receiver); 4-channel receiver.
#   not modelled: a body shell, the radio transmitter (bought, in the BOM), shock oil and seals.

import math
from build123d import *
from pcad import *
from boards import board, elec

STEER = 0.0                      # deg: the steering servo's output, the MOTION input; the knuckles follow the links
SUSP = 0.0                       # mm: wheel travel from ride height (+ = bump), all four corners
LOCK, BUMP, DROOP = 32.0, 18.0, 10.0

DECK_Z0, DECK_T = 30.0, 4.0
DECK_TOP = DECK_Z0 + DECK_T                       # 34
XF, XR = 138.0, -128.0
R_WHEEL, W_WHEEL = 48.0, 36.0
Y_IN, Y_OUT = 30.0, 90.0                          # wishbone pivots (inner on the deck mounts, outer on the upright)
Z_LI, Z_LO, Z_UI, Z_UO = 42.0, 37.0, 70.0, 65.0   # lower / upper pivots, inner / outer: parallel, sloping 5 mm down
ARM_L = math.hypot(Y_OUT - Y_IN, Z_LO - Z_LI)     # 60.2 along each arm (60 across, 5 down)
TH0 = math.atan2(Z_LO - Z_LI, Y_OUT - Y_IN)       # arm angle at ride height (-4.8 deg)
Y_WHEEL = 106.0                                   # wheel inner face
PIN_R = 1.5
_bsh = ball_stud_height()                         # 7.4
RE_Y0 = ARM_L - (ROD_END["body_d"] / 2 + ROD_END["shank_l"])   # the rod end's shank end, along the arm (48.75)
BALL_R = ROD_END["ball_d"] / 2


def arm_angle(susp):
    return math.asin(math.sin(TH0) + susp / ARM_L)


ALPHA = arm_angle(SUSP)
T_UP = lambda s: (0.0, s * ARM_L * (math.cos(ALPHA) - math.cos(TH0)), ARM_L * (math.sin(ALPHA) - math.sin(TH0)))


def along_x(r, x0, x1, y, z):
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(r, abs(x1 - x0))


def along_y(r, x, y0, y1, z):
    return Pos(x, (y0 + y1) / 2, z) * Rot(90, 0, 0) * Cylinder(r, abs(y1 - y0))


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0))


def outboard(s):
    """local Z (wheel / hub / bearing / nut axis) pointing outboard on side s"""
    return Rot(-90 * s, 0, 0)


def arm_loc(s, xc, z_in, alpha):
    """a wishbone's frame: origin on its inner pivot, local +y along the arm (outboard), local +z up, local x = s x"""
    u = Vector(0, s * math.cos(alpha), math.sin(alpha))
    return Location(Plane(origin=(xc, s * Y_IN, z_in), x_dir=(s, 0, 0), z_dir=Vector(1, 0, 0).cross(u) * s))


SIDES = ((1, "l"), (-1, "r"))
CORNERS = [(xc, d, s, t + a) for xc, d, a in ((XF, 1, "f"), (XR, -1, "r")) for s, t in SIDES]   # (x, outward, side, tag)

parts = {}

# ---- deck: laser-cut 4 mm POM ---------------------------------------------------------------------------------------
DECK_PTS = [(-165, -44), (-104, -44), (-98, -60), (106, -60), (112, -44), (180, -44),
            (180, 44), (112, 44), (106, 60), (-98, 60), (-104, 44), (-165, 44)]
deck = Pos(0, 0, DECK_Z0) * rounded_profile(DECK_PTS, 5.0, DECK_T)
deck -= Pos(XR, 5.5, DECK_Z0 - 1) * extrude(SlotCenterToCenter(46.0, 9.0), DECK_T + 2)      # the spur dips through
parts["deck"] = deck

# ---- wishbone mounts (printed, two per corner side) and the inner hinge pins -----------------------------------------
for xc, d, s, tg in CORNERS:
    for k, (x0, x1) in enumerate(((14.0, 20.0), (-20.0, -14.0))):
        parts[f"arm_mount_{tg}_{k}"] = box(xc + x0, xc + x1, s * 25, s * 35, DECK_TOP, Z_UI + 5) - \
            along_x(PIN_R, xc - 30, xc + 30, s * Y_IN, Z_LI) - along_x(PIN_R, xc - 30, xc + 30, s * Y_IN, Z_UI)
    parts[f"pin_lower_in_{tg}"] = along_x(PIN_R, xc - 21, xc + 21, s * Y_IN, Z_LI)
    parts[f"pin_upper_in_{tg}"] = along_x(PIN_R, xc - 21, xc + 21, s * Y_IN, Z_UI)

# ---- shock towers (printed): a plate ahead of the front axle / behind the rear one, a foot screwed to the deck -------
SHOCK_TOP = lambda xc, d, s: Vector(xc + d * 16.0, s * 48.0, 131.0)
for xc, d, a in ((XF, 1, "f"), (XR, -1, "r")):
    prof = [(-40, DECK_TOP), (40, DECK_TOP), (55, 118), (55, 138), (-55, 138), (-55, 118)]
    with BuildSketch(Plane.YZ) as sk:
        with BuildLine():
            Polyline(*prof, close=True)
        make_face()
    tw = Pos(xc + d * 27.5, 0, 0) * extrude(sk.sketch, 2.0, both=True)
    tw += box(xc + d * 20.0, xc + d * 32.0, -40, 40, DECK_TOP, DECK_TOP + 4.0)              # foot
    tw -= box(xc + d * 23.0, xc + d * 32.0, -36, 36, DECK_TOP + 4.0, 112.0)                 # window: the hinge pins go in through it
    for s, _ in SIDES:
        p = SHOCK_TOP(xc, d, s)
        tw += along_x(4.5, xc + d * 19.5, xc + d * 27.5, p.Y, p.Z)                          # boss for the shock eye
        tw -= along_x(tap_drill_d("M3") / 2, xc + d * 18.0, xc + d * 29.0, p.Y, p.Z)
    parts[f"shock_tower_{a}"] = tw

# ---- wishbones ------------------------------------------------------------------------------------------------------
def wishbone(upper, front, s, d):
    """in its own frame (inner pivot at the origin, along +y): hinge tube, plate, outer joint (front: a ball cup for
    the knuckle's stud; rear: a fork round the hub carrier's boss), upper arms carry the shock lug"""
    hw = 10.0 if upper else 18.0
    pts = [(-13.0, 0.0), (13.0, 0.0), (13.0, 6.0), (hw, 12.0), (hw, 48.0), (6.0, 53.0), (-6.0, 53.0), (-hw, 48.0),
           (-hw, 12.0), (-13.0, 6.0)]
    with BuildSketch() as sk:
        with BuildLine():
            Polyline(*pts, close=True)
        make_face()
    a = Pos(0, 0, -3.0) * extrude(sk.sketch, 6.0)
    a += along_x(4.0, -13.5, 13.5, 0, 0)
    if front:                                         # boss the rod end's shank seats on, screw pocket and hole
        a = a - box(-hw - 1, hw + 1, RE_Y0, 70, -5, 5)
        a += box(-5.0, 5.0, 38.0, RE_Y0, -4.25, 4.25)
        a -= box(-3.2, 3.2, 36.0, 41.0, -3.5, 3.5) + along_y(clearance_hole_d("M3") / 2, 0, 40.0, RE_Y0 + 1, 0)
        a -= box(-3.2, 3.2, 9.0, 37.0, -4.0, 4.0)        # the hex key's way in to the rod end's screw
    else:
        f0 = 4.5 if upper else 8.5
        for sx in (1, -1):
            a += Pos(sx * (f0 + hw) / 2, 54.0, 0) * Box(hw - f0, 12.0, 6.0) + along_x(4.0, sx * f0, sx * hw, ARM_L, 0)
        a -= along_x(PIN_R, -hw - 1, hw + 1, ARM_L, 0)
    a -= along_x(PIN_R, -14, 14, 0, 0)
    if not front and not upper:                       # the dogbone passes through the middle at full droop
        a -= box(-4.5, 4.5, -6.0, 16.0, -6.0, 6.0) + box(-6.5, 6.5, 38.0, 54.0, -6.0, 6.0)   # and the stub's cup
    if upper:                                         # shock lug (world x d * 0.5..4), the eye beside it
        lx0, lx1 = sorted((s * d * 0.5, s * d * 4.0))
        a += box(lx0, lx1, 36.0, 44.0, 3.0, 13.0)
        a -= along_x(tap_drill_d("M3") / 2, lx0 - 1, lx1 + 1, 40.0, 8.5)
    return a


_ARMS = {}
for xc, d, s, tg in CORNERS:
    for upper in (False, True):
        key = (upper, tg[1] == "f", s, d)
        if key not in _ARMS:
            _ARMS[key] = edge_break(wishbone(upper, tg[1] == "f", s, d), 0.8)
        nm = ("upper_arm_" if upper else "lower_arm_") + tg
        al = arm_loc(s, xc, Z_UI if upper else Z_LI, ALPHA)
        parts[nm] = al * _ARMS[key]
        if tg[1] == "f":                              # rod end on the knuckle's ball, screwed into the arm's boss
            j = "hi" if upper else "lo"
            parts[f"rod_end_{j}_{tg}"] = al * Location(Plane(origin=(0, ARM_L, 0), x_dir=(0, -1, 0),
                                                             z_dir=(0, 0, 1 if upper else -1))) * rod_end()
            parts[f"screw_rod_end_{j}_{tg}"] = al * Pos(0, 41.0, 0) * Rot(90, 0, 0) * socket_head_screw("M3", 12, thread="pilot")

# ---- front knuckles: steered about the line through the two ball studs, solved from the servo -----------------------
STEER_ARM = 40.0
HORN_A, HORN_Y = 40.0, 30.0                                     # horn balls: 40 behind the output, +-30 across
SPLINE = Vector(XF - STEER_ARM + HORN_A, 0, DECK_TOP + 41.74)   # servo output (its balls level with the knuckles')
Z_HB = SPLINE.Z - _bsh                                          # horn ball centres (studs hang under the horn)
Z_KB = Z_HB - (Z_LI - Z_LO)                                     # knuckle ball: the link slopes as the wishbones
ARM_TOP = Z_KB - _bsh


def horn_ball(s, phi):
    a = math.radians(phi)
    x, y = -HORN_A, s * HORN_Y
    return Vector(SPLINE.X + x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a), Z_HB)


def knuckle_ball(s, delta, susp):
    a, t = math.radians(delta), arm_angle(susp)
    ty, tz = s * ARM_L * (math.cos(t) - math.cos(TH0)), ARM_L * (math.sin(t) - math.sin(TH0))
    return Vector(XF - STEER_ARM * math.cos(a), s * Y_OUT + ty - STEER_ARM * math.sin(a), Z_KB + tz)


L_LINK = (knuckle_ball(1, 0, 0) - horn_ball(1, 0)).length


def solve_knuckle(s, phi, susp):
    h = horn_ball(s, phi)
    f = lambda dl: (knuckle_ball(s, dl, susp) - h).length - L_LINK
    est = phi * HORN_A / STEER_ARM                 # the branch the linkage is on: near the lever-ratio estimate
    grid = [est - 30 + 0.5 * i for i in range(121)]
    brk = [(a, b) for a, b in zip(grid, grid[1:]) if (f(a) > 0) != (f(b) > 0)]
    lo, hi = min(brk, key=lambda ab: abs(ab[0] - est))
    for _ in range(50):
        mid = (lo + hi) / 2
        if (f(lo) > 0) == (f(mid) > 0):
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


DELTA = {s: solve_knuckle(s, STEER, SUSP) for s, _ in SIDES}
STEER_DEG = (DELTA[1] + DELTA[-1]) / 2
BUMP_STEER = STEER_DEG - (solve_knuckle(1, STEER, 0) + solve_knuckle(-1, STEER, 0)) / 2

WHEEL_F = rc_wheel(od=2 * R_WHEEL, width=W_WHEEL, rim_d=72.0, drive="bearing", bearing="686", tread_n=18,
                   groove_w=4.0, groove_d=3.0)
WHEEL_R = rc_wheel(od=2 * R_WHEEL, width=W_WHEEL, rim_d=72.0, drive="hex", hex_af=12.0, axle_d=4.9,   # 5.1 bore: a slip fit
                   tread_n=18,
                   groove_w=4.0, groove_d=3.0)
B686, B685 = ball_bearing("686", detailed=False), ball_bearing("685", detailed=False)
K_BOT, K_TOP = Z_LO + _bsh, Z_UO - _bsh                         # knuckle body between the two stud flanges


def knuckle(s):
    k = Pos(XF, s * 90.0, K_BOT) * Cylinder(7.0, K_TOP - K_BOT, align=(Align.CENTER, Align.CENTER, Align.MIN))
    k += along_y(5.0, XF, s * 93.0, s * Y_WHEEL, R_WHEEL)                                     # collar to the wheel
    k += box(XF - STEER_ARM - 4.0, XF, s * 86.5, s * 93.5, ARM_TOP - 5.0, ARM_TOP)            # steering arm
    k -= along_y(3.0, XF, s * 92.5, s * 120.0, R_WHEEL)                                       # stub axle bore (past the studs)
    for z0, up in ((K_BOT, False), (K_TOP, True)):                                            # stud threads
        k -= Pos(XF, s * 90.0, z0) * Cylinder(tap_drill_d("M3") / 2, 4.2 * 2, )
    k -= Pos(XF - STEER_ARM, s * 90.0, ARM_TOP) * Cylinder(tap_drill_d("M3") / 2, 8.4)
    return k


for s, t in SIDES:
    tg = t + "f"
    up = Pos(*T_UP(s))
    kl = up * Pos(XF, s * Y_OUT, 0) * Rot(0, 0, DELTA[s]) * Pos(-XF, -s * Y_OUT, 0)
    parts[f"knuckle_{tg}"] = kl * edge_break(knuckle(s), 0.8)
    parts[f"ball_stud_lo_{tg}"] = kl * Pos(XF, s * Y_OUT, K_BOT) * Rot(180, 0, 0) * ball_stud()
    parts[f"ball_stud_hi_{tg}"] = kl * Pos(XF, s * Y_OUT, K_TOP) * ball_stud()
    parts[f"ball_stud_arm_{tg}"] = kl * Pos(XF - STEER_ARM, s * Y_OUT, ARM_TOP) * ball_stud()
    parts[f"stub_axle_{tg}"] = kl * along_y(3.0, XF, s * 93.0, s * 147.0, R_WHEEL)
    at = kl * Pos(XF, s * Y_WHEEL, R_WHEEL) * outboard(s)
    parts[f"wheel_{tg}"] = at * WHEEL_F["rim"]
    parts[f"tire_{tg}"] = at * WHEEL_F["tire"]
    parts[f"bearing_{tg}_in"] = at * B686
    parts[f"bearing_{tg}_out"] = at * Pos(0, 0, W_WHEEL - 5.0) * B686
    parts[f"nut_{tg}"] = at * Pos(0, 0, W_WHEEL) * hex_nut("M6")

# ---- steering servo (standard size, standing on the deck), its posts, the T horn and the links -----------------------
_servo_at = Location(Plane(origin=SPLINE, x_dir=(1, 0, 0), z_dir=(0, 0, 1)))
parts["steer_servo"] = _servo_at * std_servo(output_deg=STEER)
EAR_Z0 = SPLINE.Z + STD_SERVO["ear_z"][0]                       # ear underside
for k, (ex0, ex1) in enumerate(((STD_SERVO["ear_x"][0], STD_SERVO["body_x"][0]), (STD_SERVO["body_x"][1], STD_SERVO["ear_x"][1] - 1.3))):
    for j, (y0, y1) in enumerate(((2.5, 10.0), (-10.0, -2.5))):
        parts[f"servo_post_{k}{j}"] = box(SPLINE.X + ex0, SPLINE.X + ex1, y0, y1, DECK_TOP, EAR_Z0)
_hz = STD_SERVO["boss_z"][1]
horn = Pos(0, 0, _hz) * Cylinder(5.0, 2.0 - _hz, align=(Align.CENTER, Align.CENTER, Align.MIN))
horn -= Pos(0, 0, _hz) * Rot(0, 0, STEER) * spline_cut(STD_SERVO["spline_d"], STD_SERVO["spline_teeth"], -_hz)
_hf = Rot(0, 0, STEER)
horn += _hf * (box(-HORN_A, 0, -3, 3, 0, 2) + box(-HORN_A - 3, -HORN_A + 3, -HORN_Y - 3, HORN_Y + 3, 0, 2))
for sd in (1, -1):
    horn += _hf * Pos(-HORN_A, sd * HORN_Y, 0) * Cylinder(4.0, 4.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    horn -= _hf * Pos(-HORN_A, sd * HORN_Y, -0.1) * Cylinder(tap_drill_d("M3") / 2, 4.6, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts["servo_horn"] = _servo_at * horn
for s, t in SIDES:
    parts[f"ball_stud_horn_{t}"] = _servo_at * _hf * Pos(-HORN_A, s * HORN_Y, 0) * Rot(180, 0, 0) * ball_stud()
_RE, _A = rod_end(), rod_end_reach()


def _perp(v, ax):
    return (v - ax * ax.dot(v)).normalized()


for s, t in SIDES:
    p, q = horn_ball(s, STEER), knuckle_ball(s, DELTA[s], SUSP)
    x = (q - p).normalized()
    loc = Location(Plane(origin=p, x_dir=x, z_dir=_perp(Vector(0, 0, -1), x)))              # opening up: stud above
    parts[f"rod_end_{t}_in"] = loc * _RE
    parts[f"rod_end_{t}_out"] = Location(Plane(origin=q, x_dir=-x, z_dir=_perp(Vector(0, 0, 1), x))) * _RE
    parts[f"turnbuckle_{t}"] = loc * Pos(_A, 0, 0) * turnbuckle((q - p).length - 2 * _A)

# ---- rear: gear plates, spool, idler, motor -------------------------------------------------------------------------
MOD = 0.6
ZP, ZI, ZS = 15, 40, 68
MOTOR_C = Vector(-88.0, 0, 52.0)                                # 540 axis (along y), the can resting on the deck
SPOOL_C = Vector(XR, 0, R_WHEEL)
c1, c2 = MOD * (ZP + ZI) / 2, MOD * (ZI + ZS) / 2
_dx, _dz = MOTOR_C.X - SPOOL_C.X, MOTOR_C.Z - SPOOL_C.Z
_d = math.hypot(_dx, _dz)
_a = (c2 ** 2 - c1 ** 2 + _d ** 2) / (2 * _d)
_h = math.sqrt(c2 ** 2 - _a ** 2)
IDLER_C = Vector(SPOOL_C.X + _a * _dx / _d - _h * _dz / _d, 0, SPOOL_C.Z + _a * _dz / _d + _h * _dx / _d)
GY0, GW = 2.0, 5.0                                              # gears y 2..7
for k, (y0, y1) in enumerate(((11.0, 16.0), (-16.0, -11.0))):
    pl = box(XR - 14.0, -70.0, y0, y1, DECK_TOP, 74.0)
    pl -= along_y(6.5, SPOOL_C.X, y0 - 1, y1 + 1, SPOOL_C.Z)                                 # 686 seats
    pl -= along_y(PIN_R, IDLER_C.X, y0 - 1, y1 + 1, IDLER_C.Z)
    if k == 0:
        pl -= along_y(6.5, MOTOR_C.X, y0 - 1, y1 + 1, MOTOR_C.Z)                             # motor boss / shaft
    parts[f"gear_plate_{k}"] = pl
    parts[f"bearing_spool_{k}"] = along_y(6.5, SPOOL_C.X, y0, y1, SPOOL_C.Z) - along_y(3.0, SPOOL_C.X, y0 - 1, y1 + 1, SPOOL_C.Z)
spool = Pos(SPOOL_C.X, -24.0, SPOOL_C.Z) * Rot(-90, 0, 0) * d_shaft(6.0, 48.0, 0.5, 24 + GY0, 24 + GY0 + GW)
for s, _ in SIDES:
    spool += along_y(5.5, SPOOL_C.X, s * 17.0, s * 24.0, SPOOL_C.Z)                          # outdrive cups
    spool -= along_y(3.8, SPOOL_C.X, s * 18.0, s * 25.0, SPOOL_C.Z)
    spool -= box(SPOOL_C.X - 7, SPOOL_C.X + 7, s * 19.5, s * 21.5, SPOOL_C.Z - 1.0, SPOOL_C.Z + 1.0)   # pin slots
parts["spool"] = spool
_ang = lambda a_, b_: math.degrees(math.atan2(-(b_.Z - a_.Z), b_.X - a_.X))     # gear-local angle (local y = -z)
PSI_P = _ang(MOTOR_C, IDLER_C)                                                  # pinion: a tooth toward the idler
PSI_I = _ang(IDLER_C, MOTOR_C) + 180.0 / ZI                                     # idler: a gap toward the pinion
_f = ((_ang(IDLER_C, SPOOL_C) - PSI_I) / (360.0 / ZI)) % 1.0
PSI_S = _ang(SPOOL_C, IDLER_C) - (0.5 - _f) * 360.0 / ZS                         # spur: meshing gears count phase the other way
parts["spur"] = Pos(SPOOL_C.X, GY0, SPOOL_C.Z) * Rot(-90, 0, 0) * (Rot(0, 0, PSI_S) * spur_gear(MOD, ZS, GW, backlash=0.05) - d_bore_cut(6.0, GW))
parts["idler"] = Pos(IDLER_C.X, GY0, IDLER_C.Z) * Rot(-90, 0, 0) * Rot(0, 0, PSI_I) * spur_gear(MOD, ZI, GW, bore=2 * PIN_R, backlash=0.05)
parts["idler_pin"] = along_y(PIN_R, IDLER_C.X, -16.0, 16.0, IDLER_C.Z)
parts["pinion"] = Pos(MOTOR_C.X, GY0, MOTOR_C.Z) * Rot(-90, 0, 0) * (Rot(0, 0, PSI_P) * spur_gear(MOD, ZP, GW, backlash=0.05) - d_bore_cut(3.175, GW))
motor = along_y(18.0, MOTOR_C.X, 16.0, 66.0, MOTOR_C.Z)
motor += Pos(MOTOR_C.X, GY0, MOTOR_C.Z) * Rot(-90, 0, 0) * d_shaft(3.175, 16.0 - GY0)          # shaft, D-flat
for dz in (-12.5, 12.5):                                                                          # end tabs
    motor += box(MOTOR_C.X - 2, MOTOR_C.X + 2, 66.0, 70.0, MOTOR_C.Z + dz * 0.6 - 1, MOTOR_C.Z + dz * 0.6 + 1)
parts["motor"] = motor
GEAR_RATIO = ZS / ZP

# ---- rear corners: hub carrier on pins, stub axle on two 685s, dogbone from the spool -------------------------------
for s, t in SIDES:
    tg = t + "r"
    up = Pos(*T_UP(s))
    car = box(XR - 7, XR + 7, s * 86.0, s * 98.0, Z_LO, 58.0) + box(XR - 4, XR + 4, s * 86.0, s * 98.0, 58.0, Z_UO)
    car += along_x(4.0, XR - 8.0, XR + 8.0, s * Y_OUT, Z_LO) + along_x(4.0, XR - 4.0, XR + 4.0, s * Y_OUT, Z_UO)
    car -= along_x(PIN_R, XR - 20, XR + 20, s * Y_OUT, Z_LO) + along_x(PIN_R, XR - 20, XR + 20, s * Y_OUT, Z_UO)
    car -= along_y(5.5, XR, s * 85.0, s * 99.0, R_WHEEL)
    parts[f"hub_carrier_{tg}"] = up * edge_break(car, 0.6)
    parts[f"pin_lower_out_{tg}"] = up * along_x(PIN_R, XR - 18, XR + 18, s * Y_OUT, Z_LO)
    parts[f"pin_upper_out_{tg}"] = up * along_x(PIN_R, XR - 10, XR + 10, s * Y_OUT, Z_UO)
    parts[f"bearing_{tg}_in"] = up * Pos(XR, s * 86.0, R_WHEEL) * outboard(s) * B685
    parts[f"bearing_{tg}_out"] = up * Pos(XR, s * 93.0, R_WHEEL) * outboard(s) * B685
    st = along_y(2.5, XR, s * 75.0, s * 147.0, R_WHEEL) + along_y(5.5, XR, s * 75.0, s * 85.0, R_WHEEL) + \
        along_y(4.0, XR, s * 98.0, s * Y_WHEEL, R_WHEEL)                                      # cup, shaft, collar
    st -= along_y(3.8, XR, s * 74.0, s * 84.0, R_WHEEL)
    st -= box(XR - 7, XR + 7, s * 76.0, s * 83.0, R_WHEEL - 1.0, R_WHEEL + 1.0)               # plunge slot
    st -= along_x(1.0, XR - 4, XR + 4, s * (Y_WHEEL + 1.0), R_WHEEL)
    parts[f"stub_axle_{tg}"] = up * st
    at = up * Pos(XR, s * Y_WHEEL, R_WHEEL) * outboard(s)
    parts[f"hub_{tg}"] = at * hex_hub(12.0, 6.0, 5.0, 2.0)
    parts[f"axle_pin_{tg}"] = up * along_x(1.0, XR - 5.5, XR + 5.5, s * (Y_WHEEL + 1.0), R_WHEEL)
    parts[f"wheel_{tg}"] = at * WHEEL_R["rim"]
    parts[f"tire_{tg}"] = at * WHEEL_R["tire"]
    parts[f"nut_{tg}"] = at * Pos(0, 0, W_WHEEL) * hex_nut("M5")
    # dogbone: rigid, pinned at the spool (fixed point), its outer pin rides in the stub's slot (the plunge)
    p_in = Vector(XR, s * 20.5, R_WHEEL)
    D0, tz = 59.0, T_UP(s)[2]
    p_out = Vector(XR, s * (20.5 + math.sqrt(D0 ** 2 - tz ** 2)), R_WHEEL + tz)   # its pin on the stub's axis (the plunge)
    v = (p_out - p_in).normalized()
    dloc = Location(Plane(origin=p_in, x_dir=(1, 0, 0), z_dir=v))
    bone = Pos(0, 0, -2.0) * Cylinder(2.0, D0 + 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    bone -= Pos(0, 0, 0) * Rot(0, 90, 0) * Cylinder(1.0, 6) + Pos(0, 0, D0) * Rot(0, 90, 0) * Cylinder(1.0, 6)
    parts[f"dogbone_{tg}"] = dloc * bone
    parts[f"dogbone_pin_in_{tg}"] = dloc * Rot(0, 90, 0) * Cylinder(1.0, 10.0)
    parts[f"dogbone_pin_out_{tg}"] = dloc * Pos(0, 0, D0) * Rot(0, 90, 0) * Cylinder(1.0, 10.0)

# ---- shocks: from the upper arm's lug to the tower, solved per pose --------------------------------------------------
def shock_low(xc, d, s, alpha):
    return (arm_loc(s, xc, Z_UI, alpha) * Pos(s * d * 7.0, 40.0, 8.5)).position


def shock_len(xc, d, s, susp):
    return (SHOCK_TOP(xc, d, s) - shock_low(xc, d, s, arm_angle(susp))).length


D_MIN = min(shock_len(XF, 1, 1, -DROOP), shock_len(XF, 1, 1, BUMP))
D_MAX = max(shock_len(XF, 1, 1, -DROOP), shock_len(XF, 1, 1, BUMP))
D_RIDE = shock_len(XF, 1, 1, 0.0)
MR = (shock_len(XF, 1, 1, 1.0) - shock_len(XF, 1, 1, -1.0)) / 2.0 * -1      # shock travel per mm of wheel travel
LS = D_MIN - 12.0                                                            # shaft length past its eye
LB = D_MAX - D_MIN + 13.0                                                    # body length below the top eye
M_CAR, F_FRONT = 1.22, 0.475                                                 # kg, front share (the mass check: 1224 g, CG x -1.6)
RIDE_HZ_TARGET = 4.0
SPRING = {}
for a, share in (("f", F_FRONT), ("r", 1 - F_FRONT)):
    m_c = M_CAR * share / 2
    k = (2 * math.pi * RIDE_HZ_TARGET) ** 2 * m_c / MR ** 2 / 1000.0         # N/mm
    f_ride = m_c * 9.81 / MR
    SPRING[a] = {"k": round(k, 2), "wire": 1.0, "mean_d": 15.5, "turns": 7, "L0": (D_RIDE - 16.0) + f_ride / round(k, 2),
                 "m_c": m_c}
for xc, d, s, tg in CORNERS:
    p2, p1 = SHOCK_TOP(xc, d, s), shock_low(xc, d, s, ALPHA)
    ax = (p1 - p2).normalized()
    D = (p1 - p2).length
    sl = Location(Plane(origin=p2, x_dir=_perp(Vector(1, 0, 0), ax), z_dir=ax))
    body = Pos(0, 0, 3.5) * Cylinder(3.0, 3.5, align=(Align.CENTER, Align.CENTER, Align.MIN)) + Pos(0, 0, 6.5) * Cylinder(6.5, LB - 1.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    body += Pos(0, 0, 7.5) * Cylinder(9.5, 1.5, align=(Align.CENTER, Align.CENTER, Align.MIN))          # spring perch
    body -= Pos(0, 0, 7.0) * Cylinder(1.6, LB, align=(Align.CENTER, Align.CENTER, Align.MIN))
    body = sl * body + along_x(4.0, p2.X - 3.0, p2.X + 3.0, p2.Y, p2.Z)
    body -= along_x(clearance_hole_d("M3") / 2, p2.X - 4, p2.X + 4, p2.Y, p2.Z)
    parts[f"shock_body_{tg}"] = edge_break(body, 0.5)
    shaft = Pos(0, 0, D - 4.0 - LS) * Cylinder(1.5, LS, align=(Align.CENTER, Align.CENTER, Align.MIN))
    shaft += Pos(0, 0, D - 8.5) * Cylinder(9.5, 1.5, align=(Align.CENTER, Align.CENTER, Align.MIN))     # lower perch
    shaft += Pos(0, 0, D - 7.0) * Cylinder(2.5, 3.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    shaft = sl * shaft + along_x(4.0, p1.X - 3.0, p1.X + 3.0, p1.Y, p1.Z)
    shaft -= along_x(clearance_hole_d("M3") / 2, p1.X - 4, p1.X + 4, p1.Y, p1.Z)
    parts[f"shock_shaft_{tg}"] = shaft
    sp = SPRING[tg[1]]
    parts[f"shock_spring_{tg}"] = sl * Pos(0, 0, 9.0 + sp["wire"] / 2) * compression_spring(sp["wire"], sp["mean_d"], D - 17.5 - sp["wire"], sp["turns"])
TIP_MARGIN = min(D_MIN - 4.0 - LS - 7.0, (LB + 4.0 - 3.0) - (D_MAX - 4.0 - LS))   # shaft tip to bore floor / engagement

# ---- power and radio ------------------------------------------------------------------------------------------------
BAT_AT = Pos(-60.0, -58.0, DECK_TOP)
parts["battery"] = BAT_AT * board("lipo_2s_5000")
parts["battery_strap"] = box(0, 20, -59.5, -9.5, 59.0, 60.5) + box(0, 20, -59.5, -58.0, DECK_TOP, 60.5) + \
    box(0, 20, -11.0, -9.5, DECK_TOP, 60.5)
parts["esc"] = Pos(-10.0, 16.0, DECK_TOP) * board("esc_brushed_60a")
RX_AT = Pos(84.0, 12.0, DECK_TOP) * Rot(0, 0, 180)                       # header toward -x
parts["receiver"] = RX_AT * board("rx_2g4_4ch")
XT_C, XT_L = Vector(-30.0, -34.5, 63.0), 40.0                            # mated XT60 lying on the pack
parts["xt60"] = Pos(XT_C) * xt_pair(XT_L, 16.0, 8.0)
CUP_Z, CUP_IN = XT_C.Z - 0.35, 2.05
XB, XE = XT_C.X - XT_L / 2 + CUP_IN, XT_C.X + XT_L / 2 - CUP_IN           # wire ends in the battery / ESC side cups

# ---- bumper (printed TPU) on the deck nose ---------------------------------------------------------------------------
parts["bumper"] = box(170.0, 188.0, -40.0, 40.0, DECK_TOP, 50.0)

# ---- fasteners -------------------------------------------------------------------------------------------------------
UP, DOWN = Rot(180, 0, 0), Rot(0, 0, 0)


def fasten(name, at, orient, size, length, clear=(), tap=(), loc=None):
    l0 = Pos(*at) * orient
    s_ = l0 * socket_head_screw(size, length, thread="pilot")
    for c in clear:
        parts[c] = parts[c] - l0 * Pos(0, 0, -length) * Cylinder(clearance_hole_d(size) / 2, length, align=(Align.CENTER, Align.CENTER, Align.MIN))
    for t_ in tap:
        parts[t_] = parts[t_] - l0 * Pos(0, 0, -length) * Cylinder(tap_drill_d(size) / 2, length, align=(Align.CENTER, Align.CENTER, Align.MIN))
    parts[name] = s_


for xc, d, s, tg in CORNERS:
    for k, x0 in enumerate((17.0, -17.0)):
        fasten(f"screw_arm_mount_{tg}_{k}", (xc + x0, s * 30.0, DECK_Z0), UP, "M3", 10, ["deck"], [f"arm_mount_{tg}_{k}"])
for xc, d, a in ((XF, 1, "f"), (XR, -1, "r")):
    for k, y in enumerate((-30.0, 0.0, 30.0)):
        fasten(f"screw_tower_{a}_{k}", (xc + d * 29.0, y, DECK_Z0), UP, "M3", 8, ["deck"], [f"shock_tower_{a}"])
for k in range(2):
    for x in (XR - 8.0, -76.0):
        fasten(f"screw_plate_{k}_{int(abs(x))}", (x, (13.5 if k == 0 else -13.5), DECK_Z0), UP, "M3", 10, ["deck"], [f"gear_plate_{k}"])
for k, dz in enumerate((-12.5, 12.5)):                     # 540 face holes, 25 apart: screws from inside the plate
    fasten(f"screw_motor_{k}", (MOTOR_C.X, 11.0, MOTOR_C.Z + dz), Rot(90, 0, 0), "M3", 8, ["gear_plate_0"], ["motor"])
for k in range(2):
    for j in range(2):
        ex = SPLINE.X + (STD_SERVO["ear_holes_x"][k])
        ey = STD_SERVO["ear_holes_y"][1] if j == 0 else STD_SERVO["ear_holes_y"][0]
        fasten(f"screw_servo_post_{k}{j}", (ex, ey, DECK_Z0), UP, "M3", 10, ["deck"], [f"servo_post_{k}{j}"])
        fasten(f"screw_servo_{k}{j}", (ex, ey, SPLINE.Z + STD_SERVO["ear_z"][1]), DOWN, "M3", 8, [], [f"servo_post_{k}{j}"])
fasten("screw_horn", (SPLINE.X, 0, SPLINE.Z + 2.0), DOWN, "M3", 6, ["servo_horn"], ["steer_servo"])
for k, y in enumerate((-25.0, 25.0)):
    fasten(f"screw_bumper_{k}", (175.0, y, DECK_Z0), UP, "M3", 10, ["deck"], ["bumper"])
for xc, d, s, tg in CORNERS:                                # shock eyes: shoulder screws
    p2 = SHOCK_TOP(xc, d, s)
    fasten(f"screw_shock_top_{tg}", (p2.X - d * 3.0, p2.Y, p2.Z), Rot(0, -90 * d, 0), "M3", 10, [], [f"shock_tower_{xc > 0 and 'f' or 'r'}"])
    p1 = shock_low(xc, d, s, ALPHA)
    fasten(f"screw_shock_low_{tg}", (p1.X + d * 3.0, p1.Y, p1.Z), Rot(0, 90 * d, 0), "M3", 10, [], [])

# ---- wiring (every lead routed and modelled) -------------------------------------------------------------------------
BAT_LEAD = (BAT_AT * Pos(0.0, 23.5, 12.5)).position                # the pack's leads, out of its -x end
ESC_BAT = Vector(36.0, 34.0, 44.0)                        # ESC battery leads (+x end), motor leads (-x end)
ESC_MOT = Vector(-10.0, 34.0, 44.0)
RX_PIN = Vector(44.0, 1.0, 40.5)                          # receiver header (faces -x)
SERVO_LEAD = (_servo_at * Pos(STD_SERVO["body_x"][1] + 4.0, 0, STD_SERVO["body_z"][0] + 2.5)).position
tup = lambda v: (round(v.X, 3), round(v.Y, 3), round(v.Z, 3))
WIRE_ROUTES = {
    "cable_bat_xt60_pos": [tup(BAT_LEAD + Vector(0, 4, 0)), (-66.0, BAT_LEAD.Y + 4, BAT_LEAD.Z), (-66.0, XT_C.Y + 4, CUP_Z), (XB, XT_C.Y + 4, CUP_Z)],
    "cable_bat_xt60_neg": [tup(BAT_LEAD - Vector(0, 4, 0)), (-70.0, BAT_LEAD.Y - 4, BAT_LEAD.Z), (-70.0, XT_C.Y - 4, CUP_Z), (XB, XT_C.Y - 4, CUP_Z)],
    "cable_xt60_esc_pos": [(XE, XT_C.Y + 4, CUP_Z), (-6.0, XT_C.Y + 4, CUP_Z), (-6.0, XT_C.Y + 4, 72.0), (42.0, XT_C.Y + 4, 72.0),
                           (42.0, 38.0, 72.0), (42.0, 38.0, 44.0), (ESC_BAT.X, 38.0, 44.0)],
    "cable_xt60_esc_neg": [(XE, XT_C.Y - 4, CUP_Z), (-2.0, XT_C.Y - 4, CUP_Z), (-2.0, XT_C.Y - 4, 76.0), (46.0, XT_C.Y - 4, 76.0),
                           (46.0, 30.0, 76.0), (46.0, 30.0, 44.0), (ESC_BAT.X, 30.0, 44.0)],
    "cable_esc_motor": [tup(ESC_MOT), (-18.0, 34.0, 44.0), (-18.0, 34.0, 80.0), (-88.0, 34.0, 80.0), (-88.0, 74.0, 80.0),
                        (-88.0, 74.0, 62.0), (-88.0, 70.0, 62.0)],
    "cable_esc_rx": [(36.0, 20.0, 58.0), (41.0, 20.0, 58.0), (41.0, 4.0, 58.0), (41.0, 4.0, 40.5), (RX_PIN.X, 4.0, 40.5)],
    "cable_rx_servo": [tup(SERVO_LEAD), (156.5, 0.0, SERVO_LEAD.Z), (156.5, 14.0, SERVO_LEAD.Z), (37.0, 14.0, SERVO_LEAD.Z),
                       (37.0, -2.0, SERVO_LEAD.Z), (37.0, -2.0, 40.5), (RX_PIN.X, -2.0, 40.5)],
}
WIRE_OD = {**{n: 3.5 for n in WIRE_ROUTES if "xt60" in n}, "cable_esc_motor": 5.0, "cable_esc_rx": 2.0, "cable_rx_servo": 2.0}
for _n, _r in WIRE_ROUTES.items():
    parts[_n] = cable(_r, od=WIRE_OD[_n])
WIRE_COLORS = {n: ("#212121" if n.endswith("neg") else "#c62828") for n in WIRE_ROUTES if "xt60" in n}
WIRE_COLORS.update({"cable_esc_motor": "#37474f", "cable_esc_rx": "#6d4c41", "cable_rx_servo": "#6d4c41"})

# ---- finish ----------------------------------------------------------------------------------------------------------
for _n in ["deck"]:
    parts[_n] = edge_break(parts[_n], 0.5, chamfer=True)
for _n in [n for n in parts if n.startswith(("arm_mount", "shock_tower", "gear_plate", "servo_post"))] + ["bumper", "servo_horn"]:
    parts[_n] = edge_break(parts[_n], 0.8 if _n != "bumper" else 3.0)

# ---- declarations ----------------------------------------------------------------------------------------------------
JOINS = [["pinion", "motor", "D-flat and set screw"], ["spur", "spool", "D-flat and set screw"],
         ["idler", "idler_pin", "bearing (printed bushing on the pin)"]]
for xc, d, s, tg in CORNERS:
    JOINS += [[f"shock_shaft_{tg}", f"shock_body_{tg}", "sliding in the body's sealed bore"],
              [f"shock_spring_{tg}", f"shock_body_{tg}", "seated on the perch, preloaded"],
              [f"screw_shock_low_{tg}", f"upper_arm_{tg}", "screwed (shoulder screw into the lug)"]]
for s, t in SIDES:
    JOINS += [[f"rod_end_{t}_in", f"ball_stud_horn_{t}", "ball link"], [f"rod_end_{t}_out", f"ball_stud_arm_{t}f", "ball link"],
              [f"turnbuckle_{t}", f"rod_end_{t}_in", "screwed (threaded)"], [f"turnbuckle_{t}", f"rod_end_{t}_out", "screwed (threaded)"],
              [f"rod_end_lo_{t}f", f"ball_stud_lo_{t}f", "ball link"], [f"rod_end_hi_{t}f", f"ball_stud_hi_{t}f", "ball link"],
              [f"stub_axle_{t}f", f"knuckle_{t}f", "press fit"]]
    for a in "fr":
        JOINS += [[f"tire_{t}{a}", f"wheel_{t}{a}", "glue (tyre bonded to the rim)"]]
JOINS += [["cable_bat_xt60_pos", "battery", "weld (the pack's lead)"], ["cable_bat_xt60_neg", "battery", "weld (the pack's lead)"],
          ["cable_bat_xt60_pos", "xt60", "weld (soldered into its cup)"], ["cable_bat_xt60_neg", "xt60", "weld (soldered into its cup)"],
          ["cable_xt60_esc_pos", "xt60", "weld (soldered into its cup)"], ["cable_xt60_esc_neg", "xt60", "weld (soldered into its cup)"],
          ["cable_xt60_esc_pos", "esc", "weld (the ESC's lead)"], ["cable_xt60_esc_neg", "esc", "weld (the ESC's lead)"],
          ["cable_esc_motor", "esc", "weld (the ESC's motor leads)"], ["cable_esc_motor", "motor", "weld (soldered to the tabs)"],
          ["cable_esc_rx", "esc", "weld (the ESC's receiver lead)"], ["cable_esc_rx", "receiver", "press fit (3-pin plug, CH2)"],
          ["cable_rx_servo", "receiver", "press fit (3-pin plug, CH1)"], ["cable_rx_servo", "steer_servo", "weld (the servo's lead)"],
          ["esc", "deck", "glue (double-sided servo tape)"], ["receiver", "deck", "glue (double-sided servo tape)"]]
ROOT = "deck"
FLEX = [n for n in parts if n.startswith("shock_spring")]
_order = ["deck"] + [n for n in parts if n.startswith(("arm_mount", "shock_tower", "gear_plate", "bearing_spool", "servo_post"))] + \
    ["spool", "spur", "idler", "idler_pin", "motor", "pinion", "bumper", "steer_servo", "servo_horn"]
_bench = [["gear_plate_0", "motor", "screw_motor_0", "screw_motor_1", "pinion"]] + \
    [[f"knuckle_{t}f", f"ball_stud_lo_{t}f", f"ball_stud_hi_{t}f", f"ball_stud_arm_{t}f", f"stub_axle_{t}f"] for _, t in SIDES] + \
    [[f"shock_body_{tg}", f"shock_shaft_{tg}", f"shock_spring_{tg}"] for _, _, _, tg in CORNERS]       # built on the bench
_order = [n for n in _order if n not in ("gear_plate_0", "motor", "pinion")]
_done = set(_order) | {n for b in _bench for n in b}
ASSEMBLY = _order + _bench + [n for n in parts if n not in _done and not n.startswith("screw_")]
FEATURE_PURPOSE = {f"wheel_{t}{a}": [{"d": 12.4, "for": "the rim's spoke windows (weight, and the look of the wheel)"}]
                   for _, t in SIDES for a in "fr"}

STEEL = ("pin_", "idler_pin", "screw_", "stub_axle", "dogbone", "axle_pin", "nut_", "ball_stud", "turnbuckle", "shock_shaft")
MATERIALS = {**{n: "steel" for n in parts if n.startswith(STEEL)},
             **{n: "bearing steel" for n in parts if n.startswith("bearing")},
             **{n: "nylon PA12 (printed)" for n in parts if n.startswith(("lower_arm", "upper_arm", "knuckle", "hub_carrier"))},
             **{n: "PETG (printed)" for n in parts if n.startswith(("arm_mount", "shock_tower", "gear_plate", "servo_post", "wheel_", "shock_body"))},
             **{n: "TPU 85A (printed)" for n in parts if n.startswith("tire")},
             **{n: "spring steel" for n in parts if n.startswith("shock_spring")},
             **{n: "nylon (rod end)" for n in parts if n.startswith("rod_end")},
             **{n: "aluminium 7075" for n in parts if n.startswith("hub_") and not n.startswith("hub_carrier")},
             "deck": "POM (acetal)", "spur": "nylon PA12 (printed)", "idler": "nylon PA12 (printed)", "pinion": "steel",
             "spool": "steel", "motor": "steel", "servo_horn": "PETG (printed)", "bumper": "TPU 85A (printed)",
             "battery_strap": "nylon hook-and-loop"}
PROCESS = {"deck": "laser"}
PURCHASED = [n for n in parts if n.startswith(STEEL + ("bearing", "shock_spring", "rod_end", "cable"))] + \
    [n for n in parts if n.startswith("hub_") and not n.startswith("hub_carrier")] + \
    ["motor", "steer_servo", "pinion", "spool", "battery_strap", "xt60"]
MASSES = {"motor": 170, "steer_servo": 55}
COLORS = {**WIRE_COLORS, "deck": "#263238", "xt60": "#fbc02d", "motor": "#b0bec5", "spur": "#eeeeee", "idler": "#eeeeee",
          **{n: "#1f2124" for n in parts if n.startswith("tire")},
          **{n: "#e65100" for n in parts if n.startswith(("lower_arm", "upper_arm", "knuckle", "hub_carrier"))},
          **{n: "#455a64" for n in parts if n.startswith(("arm_mount", "shock_tower", "gear_plate", "servo_post"))},
          **{n: "#c62828" for n in parts if n.startswith("shock_body")},
          **{n: "#ffb300" for n in parts if n.startswith("shock_spring")},
          **{n: "#9e9e9e" for n in parts if n.startswith("wheel_")}, "bumper": "#212121"}
PASS_THROUGH = [["spur", "deck", "the spur dips through a slot in the deck (27 mm off the ground)"]]
BOARDS = {"battery": {"remove": [0, -1, 0], "retainers": ["battery_strap"], "allow": {"leads": ["cable_bat_xt60_neg"]}},
          "esc": {"allow": {"battery leads": ["cable_xt60_esc_neg"]}}}
MOTOR_KV, V_PACK, LOADED = 2300, 7.4, 0.75          # 540 brushed 27 T class: kv ASSUMED; 2S nominal; under load
ELECTRICAL = {
    "components": {
        "battery": elec("lipo_2s_5000", part="battery"),
        "xt60": {"kind": "connector", "type": "XT60", "part": "xt60"},
        "esc": elec("esc_brushed_60a", part="esc"),
        "esc_bec": {"kind": "regulator", "v_in": [5.5, 13.0], "v_out": 6.0, "max_A": 2.0, "eff": 0.8},   # inside the ESC
        "motor": {"kind": "motor", "part": "motor", "v_in": [5.5, 8.6], "avg_A": 10, "max_A": 40},     # ASSUMED
        "receiver": elec("rx_2g4_4ch", part="receiver"),
        "servo": {"kind": "load", "part": "steer_servo", "v_in": [4.8, 6.0], "A": 0.2, "max_A": 1.0, "actuator": True},
    },
    "wires": [
        {"from": "battery", "to": "xt60", "gauge": "12AWG", "length_mm": cable_length(WIRE_ROUTES["cable_bat_xt60_pos"]),
         "route": WIRE_ROUTES["cable_bat_xt60_pos"], "cable": "cable_bat_xt60_pos", "od_mm": 3.5},   # (+; the - beside it)
        {"from": "xt60", "to": "esc", "gauge": "12AWG", "length_mm": cable_length(WIRE_ROUTES["cable_xt60_esc_pos"]),
         "route": WIRE_ROUTES["cable_xt60_esc_pos"], "cable": "cable_xt60_esc_pos", "od_mm": 3.5},
        {"from": "esc", "to": "motor", "gauge": "14AWG", "length_mm": cable_length(WIRE_ROUTES["cable_esc_motor"]),
         "route": WIRE_ROUTES["cable_esc_motor"], "cable": "cable_esc_motor", "od_mm": 5.0},
        {"from": "esc", "to": "esc_bec", "gauge": "22AWG", "length_mm": 5},
        {"from": "esc_bec", "to": "receiver", "gauge": "26AWG", "length_mm": cable_length(WIRE_ROUTES["cable_esc_rx"]),
         "route": WIRE_ROUTES["cable_esc_rx"], "cable": "cable_esc_rx", "od_mm": 2.0},
        {"from": "receiver", "to": "servo", "gauge": "26AWG", "length_mm": cable_length(WIRE_ROUTES["cable_rx_servo"]),
         "route": WIRE_ROUTES["cable_rx_servo"], "cable": "cable_rx_servo", "od_mm": 2.0},
        {"from": "receiver", "to": "servo", "kind": "signal"},
        {"from": "receiver", "to": "esc", "kind": "signal"},
    ],
}

# ---- what it does: requirements and the numbers behind them ---------------------------------------------------------
TOP_SPEED = MOTOR_KV * V_PACK * LOADED / GEAR_RATIO / 60.0 * math.pi * 2 * R_WHEEL / 1000.0
_ground = min(p.bounding_box().min.Z for n, p in parts.items() if n.startswith("tire"))
CLEARANCE = min(p.bounding_box().min.Z for n, p in parts.items() if not n.startswith(("wheel", "tire"))) - _ground
_spr = []
for a in "fr":
    sp = SPRING[a]
    L_now = shock_len(XF, 1, 1, SUSP) - 16.0
    _spr.append((sp["k"] * (sp["L0"] - L_now), L_now - (sp["turns"] + 1) * sp["wire"]))
SPRING_N = min(f for f, _ in _spr)
COIL_MARGIN = min(c for _, c in _spr)
RIDE_HZ = {a: math.sqrt(SPRING[a]["k"] * 1000 * MR ** 2 / SPRING[a]["m_c"]) / (2 * math.pi) for a in "fr"}
_ratio = abs(solve_knuckle(1, 1.0, 0) + solve_knuckle(-1, 1.0, 0) - solve_knuckle(1, -1.0, 0) - solve_knuckle(-1, -1.0, 0)) / 4
FRONT_WHEEL_N = M_CAR * 9.81 * F_FRONT / 2
KINGPIN_NM = 0.9 * FRONT_WHEEL_N * (W_WHEEL / 3 / 1000.0)                  # tyre scrub on the spot, dirt mu ~0.9
ACTUATORS = {"STEER": {"output": "steer_deg", "model": "standard servo (MG996R class) at 6 V", "stall_Nm": STD_SERVO["stall_Nm_6V"],
                       "speed_dps": STD_SERVO["speed_dps_6V"], "travel": [-60.0, 60.0],
                       "load_Nm": round(2 * KINGPIN_NM * _ratio, 4), "rate_dps": round(25.0 / 0.2 / _ratio, 1), "safety": 2}}
OUTPUTS = {"steer_deg": round(STEER_DEG, 2), "steer_left_deg": round(DELTA[1], 2), "steer_right_deg": round(DELTA[-1], 2),
           "bump_steer_deg": round(BUMP_STEER, 3), "ground_clearance_mm": round(CLEARANCE, 1), "susp_mm": SUSP,
           "travel_bump_mm": BUMP, "travel_droop_mm": DROOP, "gear_ratio": round(GEAR_RATIO, 2),
           "top_speed_mps": round(TOP_SPEED, 1), "spring_force_min_N": round(SPRING_N, 2), "coil_margin_mm": round(COIL_MARGIN, 2),
           "damper_margin_mm": round(TIP_MARGIN, 2), "ride_hz_front": round(RIDE_HZ["f"], 1), "ride_hz_rear": round(RIDE_HZ["r"], 1),
           "spring_k_front": SPRING["f"]["k"], "spring_k_rear": SPRING["r"]["k"]}
REQUIRE = [{"output": "steer_deg", "min": 25.0, "when": {"STEER": LOCK}, "why": "full left lock"},
           {"output": "steer_deg", "max": -25.0, "when": {"STEER": -LOCK}, "why": "full right lock"},
           {"output": "ground_clearance_mm", "min": 25.0, "when": {"SUSP": 0}, "why": "clears grass, ruts and kerb edges"},
           {"output": "travel_bump_mm", "min": 15.0, "why": "soaks up jumps and kerbs"},
           {"output": "travel_droop_mm", "min": 8.0, "why": "the wheels follow dips and stay on the ground"},
           {"output": "top_speed_mps", "min": 8.0, "max": 15.0, "why": "what a brushed 540 on 2S does in a basher"},
           {"output": "bump_steer_deg", "min": -0.5, "max": 0.5, "when": {"STEER": 0}, "why": "runs straight over bumps"},
           {"output": "spring_force_min_N", "min": 0.5, "why": "every spring still pushes at full droop"},
           {"output": "coil_margin_mm", "min": 0.5, "why": "no spring goes coil-bound at full bump"},
           {"output": "damper_margin_mm", "min": 0.0, "why": "the shock neither bottoms nor pulls apart in its travel"},
           {"output": "ride_hz_front", "min": 3.5, "max": 9.0, "why": "off-road ride rate for a 1/10 car"},
           {"output": "ride_hz_rear", "min": 3.5, "max": 9.0, "why": "off-road ride rate for a 1/10 car"}]
GEAR_PAIRS = [("pinion", "idler"), ("idler", "spur")]
MOTOR_TQ = 60.0 / (2 * math.pi * MOTOR_KV) * 40.0                          # N m at 40 A (Kt from kv)
DRIVE = [{"name": f"rear {t}", "path": ["motor", "pinion", "idler", "spur", "spool", f"dogbone_pin_in_{t}r", f"dogbone_{t}r",
                                        f"dogbone_pin_out_{t}r", f"stub_axle_{t}r", f"axle_pin_{t}r", f"hub_{t}r", f"wheel_{t}r"],
          "torque_Nm": round(MOTOR_TQ / 2, 4), "ratio": GEAR_RATIO} for t in "lr"]
TRACTION = {"surface": "dirt"}
MOTION = [{"param": "STEER", "range": [-LOCK, LOCK], "steps": 4, "unit": "deg"},
          {"param": "SUSP", "range": [-DROOP, BUMP], "steps": 3, "unit": "mm"}]
PLACEHOLDER = {"motor": "540 can drawn as its envelope (can, face, shaft, tabs): no end bell or brush detail",
               "esc": "catalogue envelope, ASSUMED 46 x 36 x 31: measure the ESC you buy",
               "receiver": "catalogue envelope, ASSUMED 40 x 22 x 13: measure the receiver you buy"}
REFERENCES = {"deck": {"like": "a flat chassis plate with bolted arm mounts and shock towers, as on 1/10 2WD buggies"},
              "lower_arm_lf": {"like": "double wishbones with a coil-over per corner, the layout of most 1/10 off-road cars"},
              "spool": {"like": "a rear gearbox with outdrive cups and dogbones to the hubs, as on 1/10 2WD buggies (a spool here, no differential)"},
              "steer_servo": {"like": "servo driving the knuckles through two rod-end links, as on budget 1/10 cars (racing cars add a servo saver and bellcranks)"}}
BOM = {"battery": ("2S 7.4 V 5000 mAh hardcase LiPo, XT60 or bare leads (~$20)", ""),
       "steer_servo": ("standard servo, metal gears (MG996R class, ~$6)", ""),
       "motor": ("540 brushed motor, 27 T (~$7)", ""),
       "esc": ("60 A brushed ESC with 6 V BEC (QuicRun 1060 class, ~$13)", ""),
       "receiver": ("2.4 GHz surface radio: transmitter + 4-ch receiver (FlySky FS-GT2 class, ~$20)", ""),
       "pinion": ("15 T module 0.6 steel pinion, 3.175 mm bore (~$2)", ""),
       "bearing*": ("686 (6x13x5) and 685 (5x11x5) bearings, 10-pack (~$4)", ""),
       "screw_*": ("M3 socket head screw kit, 6-10 mm (~$4)", ""),
       "pin_*": ("3 mm steel rod, 300 mm, cut for hinge pins (~$1)", ""),
       "idler_pin": ("3 mm steel rod (from the hinge-pin rod)", ""),
       "dogbone*": ("4 mm steel rod for dogbones + 2 mm pins (~$2)", ""),
       "stub_axle*": ("5 and 6 mm steel rod for stub axles (~$2)", ""),
       "axle_pin*": ("2 mm steel pins (~$0.5)", ""),
       "hub_*": ("12 mm aluminium wheel hexes (~$2)", ""),
       "nut_*": ("M5 / M6 nylon lock nuts (~$0.5)", ""),
       "ball_stud*": ("M3 4.8 mm ball studs (~$2)", ""),
       "rod_end*": ("M3 4.8 mm rod ends (~$1.5)", ""),
       "turnbuckle*": ("M3 turnbuckles (~$1)", ""),
       "shock_spring*": ("1/10 shock springs, ~0.3-0.6 N/mm, 15 mm ID (~$3)", ""),
       "shock_shaft*": ("3 mm steel rod for shock shafts (~$0.5)", ""),
       "spool": ("6 mm steel shaft, D-flat, cut for the spool (~$1)", ""),
       "battery_strap": ("hook-and-loop battery strap (~$1)", ""),
       "xt60": ("XT60 pair (~$1)", ""),
       "cable*": ("12 AWG silicone wire red/black, servo extension (~$3)", "")}
# BOM total ~$95 (prices rough, Nov 2026): 20 + 6 + 7 + 13 + 20 + 2 + 4 + 4 + 1 + 2 + 2 + 0.5 + 2 + 0.5 + 2 + 1.5 + 1 + 3 + 0.5
#   + 1 + 1 + 1 + 3; printed parts and the POM sheet (~$6) not included
result = Compound(children=list(parts.values()))
