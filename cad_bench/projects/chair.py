# DESIGN SPEC: CHAIR - a solid beech dining chair.
# Must do:
#   - seat an adult (5th - 95th percentile): seat top 450 mm, 430 deep, 444 wide, back reclined ~102 deg to the seat,
#     a lumbar rail 220 mm above the seat, a top rail at shoulder-blade height, a rounded front edge;
#   - carry a 1300 N seat load and a 560 N push on the backrest without breaking or loosening (FEA on the side frame,
#     the back-leg joint's dowels against pull-out);
#   - not tip forward, sideways or backward under the loads of an EN 1022-style stability test (ASSUMED values below);
#   - not mark the floor (felt glides).
# Build: beech, joined the way chairs are: aprons and stretchers doweled (2 x 10 mm per apron end) and glued into the
#   legs; the back legs sawn from a wide board (raked foot, reclined post) carry the back rails on dowels; four corner
#   blocks screwed to the aprons stiffen the frame's corners and take the seat screws from below.
# World: x forward (toward the sitter's knees), y left, z up, floor z = 0.

import math
from build123d import *
from pcad import *

GLIDE_T = 3.0
SEAT_TOP, SEAT_T = 450.0, 18.0
SEAT_Z0 = SEAT_TOP - SEAT_T                   # 432: seat underside, top of the legs and aprons
LEG = 38.0                                    # leg section
LEG_X, LEG_Y = 190.0, 200.0                   # front leg centres, leg centre track
REAR_FOOT_X, REAR_SEAT_X, RECLINE = -215.0, -190.0, 12.0   # back leg centreline: foot, at seat height, post recline
POST_TOP = 880.0
APRON_T, APRON_H = 22.0, 80.0
AP_Z0, AP_Z1 = SEAT_Z0 - APRON_H, SEAT_Z0     # 348 .. 428
AP_Y = LEG_Y + LEG / 2 - 3.0                  # side apron outer face, 3 mm in from the leg face
STR_Z = 165.0                                 # side stretcher centre height
DOWEL_D, SIDE_DOWEL_D, SIDE_EMBED = 10.0, 12.0, 30.0
BEECH = 0.72                                  # g/cm3


def post_x(z):
    """back leg centreline x at height z (raked foot below the seat, reclined post above)"""
    if z <= SEAT_Z0:
        return REAR_FOOT_X + (REAR_SEAT_X - REAR_FOOT_X) * (z - GLIDE_T) / (SEAT_Z0 - GLIDE_T)
    return REAR_SEAT_X - (z - SEAT_Z0) * math.tan(math.radians(RECLINE))


def post_front(z):
    return post_x(z) + LEG / 2


def along(axis, r, a0, a1, c):
    """cylinder of radius r along axis ('x'|'y'|'z') from a0 to a1, centred on the other two coordinates c"""
    rot = {"x": Rot(0, 90, 0), "y": Rot(-90, 0, 0), "z": Rot(0, 0, 0)}[axis]
    m = (a0 + a1) / 2
    p = {"x": (m, c[0], c[1]), "y": (c[0], m, c[1]), "z": (c[0], c[1], m)}[axis]
    return Pos(*p) * rot * Cylinder(r, abs(a1 - a0))


TAPER = 9.0                                   # legs taper on their two inside faces from below the aprons to the foot
TAPER_Z0 = SEAT_Z0 - APRON_H - 10.0           # the taper starts 10 mm below the aprons (full section at the joints)


# (the two inside faces taper in by TAPER at the floor: the foot's centre, and its glide's, sit TAPER / 2 further out)
FOOT_OFF = TAPER / 2
GLIDE_R = (LEG - TAPER) / 2 - 2.0                # the glide inside the foot all round (25 mm on a 38 mm leg)


def taper_in(z):
    """how far an inside face has moved in at height z (0 at and above TAPER_Z0, TAPER at the floor)"""
    return TAPER * max(0.0, TAPER_Z0 - z) / (TAPER_Z0 - GLIDE_T)


def _yz_taper(s_, z1):
    """a slab over the leg's y range whose inside face (toward the chair's centre) tapers below TAPER_Z0"""
    yo, yi = s_ * (LEG_Y + LEG / 2 + 1), s_ * (LEG_Y - LEG / 2)
    pts = [(yo, GLIDE_T - 1), (yi + s_ * TAPER, GLIDE_T - 1), (yi, TAPER_Z0), (yi, z1 + 1), (yo, z1 + 1)]
    return extrude(Plane(origin=(0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * Polygon(*pts, align=None), 400, both=True)


parts = {}
# ---- legs -----------------------------------------------------------------------------------------------------------
for s, t in ((1, "l"), (-1, "r")):
    xb_, xf_ = LEG_X - LEG / 2, LEG_X + LEG / 2                    # front leg: back face (inside) tapers forward
    side = [(xf_, GLIDE_T), (xf_, SEAT_Z0), (xb_, SEAT_Z0), (xb_, TAPER_Z0), (xb_ + TAPER, GLIDE_T)]
    leg_f = Pos(0, s * LEG_Y, 0) * extrude(Plane.XZ * Polygon(*side, align=None), LEG / 2, both=True)
    parts[f"leg_f{t}"] = leg_f & _yz_taper(s, SEAT_Z0)
    zs = [GLIDE_T, SEAT_Z0, POST_TOP]
    back = [(post_x(z) - LEG / 2, z) for z in zs]
    front = [(post_x(z) + LEG / 2, z) for z in reversed(zs)]
    front = [(x - (taper_in(z) if z < TAPER_Z0 else 0.0), z) for x, z in front]
    front.insert(2, (post_x(TAPER_Z0) + LEG / 2, TAPER_Z0))          # back leg: front face (inside) tapers back
    prof = Plane.XZ * Polygon(*(back + front), align=None)          # Plane.XZ: local (x, y) -> world (x, z)
    parts[f"leg_r{t}"] = (Pos(0, s * LEG_Y - LEG / 2, 0) * extrude(prof, LEG)) & _yz_taper(s, POST_TOP)
    parts[f"glide_f{t}"] = Pos(LEG_X + FOOT_OFF, s * (LEG_Y + FOOT_OFF), 0) * Cylinder(GLIDE_R, GLIDE_T,
                                                                                    align=(Align.CENTER, Align.CENTER, Align.MIN))
    parts[f"glide_r{t}"] = Pos(post_x(GLIDE_T) - FOOT_OFF, s * (LEG_Y + FOOT_OFF), 0) * Cylinder(GLIDE_R, GLIDE_T,
                                                                                    align=(Align.CENTER, Align.CENTER, Align.MIN))

# ---- aprons and stretchers (cut to the legs they meet, so their ends fit the raked back legs) -----------------------
FA_X1 = LEG_X + LEG / 2 - 3.0                                     # front apron front face
BA_XC = post_x((AP_Z0 + AP_Z1) / 2)                               # back apron centred on the back legs
APRONS = {
    "apron_f": Pos(FA_X1 - APRON_T / 2, 0, (AP_Z0 + AP_Z1) / 2) * Box(APRON_T, 2 * (LEG_Y + 1), APRON_H),
    "apron_b": Pos(BA_XC, 0, (AP_Z0 + AP_Z1) / 2) * Box(APRON_T, 2 * (LEG_Y + 1), APRON_H),
}
for s, t in ((1, "l"), (-1, "r")):
    APRONS[f"apron_{t}"] = Pos(0, s * (AP_Y - APRON_T / 2), (AP_Z0 + AP_Z1) / 2) * Box(2 * LEG_X, APRON_T, APRON_H)
    APRONS[f"stretcher_{t}"] = Pos(0, s * LEG_Y, STR_Z) * Box(2 * LEG_X, 22.0, 30.0)
legs = [parts[n] for n in ("leg_fl", "leg_fr", "leg_rl", "leg_rr")]
for n, a in APRONS.items():
    for lg in legs:
        a = a - lg
    parts[n] = Part(max(a.solids(), key=lambda s_: s_.volume).wrapped)     # the piece between the legs


def dowel(name, axis, a0, a1, c, hosts, d_=DOWEL_D):
    d = along(axis, d_ / 2, a0, a1, c)
    parts[name] = d
    for h in hosts:
        parts[h] = parts[h] - d


# dowels: side aprons 2 x 12 mm, 30 deep (they carry the backrest's moment into the back legs); front and back aprons
# 2 x 10 mm, staggered in height so they pass the side aprons' dowels inside the leg; stretchers 1 x 10 mm
SIDE_DZ = (AP_Z0 + 18, AP_Z1 - 18)                # 366, 410
END_DZ = (AP_Z0 + 32, AP_Z1 - 32)                 # 380, 396
for s, t in ((1, "l"), (-1, "r")):
    yc = s * (AP_Y - APRON_T / 2)
    for k, z in enumerate(SIDE_DZ):
        xf = LEG_X - LEG / 2
        dowel(f"dowel_{t}f{k}", "x", xf - 30, xf + 30, (yc, z), [f"apron_{t}", f"leg_f{t}"], SIDE_DOWEL_D)
        xb = post_front(z)
        dowel(f"dowel_{t}b{k}", "x", xb - 30, xb + 30, (yc, z), [f"apron_{t}", f"leg_r{t}"], SIDE_DOWEL_D)
    yi = s * (LEG_Y - LEG / 2)
    for k, z in enumerate(END_DZ):
        for fb, x, leg in (("f", FA_X1 - APRON_T / 2, f"leg_f{t}"), ("b", BA_XC, f"leg_r{t}")):
            dowel(f"dowel_{fb}{t}{k}", "y", yi - 25, yi + 25, (x, z), [f"apron_{fb}", leg])
    xf, xb = LEG_X - LEG / 2 + taper_in(STR_Z), post_front(STR_Z) - taper_in(STR_Z)
    dowel(f"dowel_s{t}f", "x", xf - 25, xf + 25, (s * LEG_Y, STR_Z), [f"stretcher_{t}", f"leg_f{t}"])
    dowel(f"dowel_s{t}b", "x", xb - 25, xb + 25, (s * LEG_Y, STR_Z), [f"stretcher_{t}", f"leg_r{t}"])

# ---- back rails: lumbar and top, in the plane of the reclined posts, doweled into them -----------------------------
RAILS = {"rail_lumbar": (SEAT_TOP + 220.0, 70.0), "rail_top": (POST_TOP - 45.0, 60.0)}    # centre height, height
for n, (zc, h) in RAILS.items():
    rail = Pos(post_x(zc), 0, zc) * Rot(0, -RECLINE, 0) * Box(20.0, 2 * (LEG_Y - LEG / 2), h)
    if n == "rail_top":                                       # a crowned top rail: +CROWN at the middle, flush at the posts
        CROWN, half = 14.0, LEG_Y - LEG / 2
        rr = math.radians(RECLINE)
        n_ = Vector(math.cos(rr), 0, math.sin(rr))                # the rail's thickness direction (normal to the back)
        pl = Plane(origin=Vector(post_x(zc), 0, zc) - n_ * 10.0, x_dir=(0, 1, 0), z_dir=n_)   # y_dir: up the back
        top = ThreePointArc((-half, h / 2), (0, h / 2 + CROWN), (half, h / 2))
        prof_ = make_face(Wire([Line((-half, -h / 2), (-half, h / 2)), top, Line((half, h / 2), (half, -h / 2)),
                                Line((half, -h / 2), (-half, -h / 2))]))
        rail = extrude(pl * prof_, 20.0)
    parts[n] = rail
    for s, t in ((1, "l"), (-1, "r")):
        yi = s * (LEG_Y - LEG / 2)
        for k, dz in enumerate((-h / 4, h / 4)):
            z = zc + dz * math.cos(math.radians(RECLINE))
            x = post_x(zc) - dz * math.sin(math.radians(RECLINE))
            dowel(f"dowel_{n[5:]}_{t}{k}", "y", yi - 25, yi + 25, (x, z), [n, f"leg_r{t}"])

# ---- seat: 18 mm beech plywood, notched round the back legs, front edge rounded (no pressure line under the thighs) ----
SEAT_X0, SEAT_X1, SEAT_W = -205.0, 215.0, 444.0
seat = Pos((SEAT_X0 + SEAT_X1) / 2, 0, SEAT_Z0) * extrude(RectangleRounded(SEAT_X1 - SEAT_X0, SEAT_W, 20.0), SEAT_T)
seat = safe_fillet(seat, seat.edges().filter_by(Axis.Y).group_by(Axis.X)[-1], 10.0)      # front edge R10
for s, t in ((1, "l"), (-1, "r")):
    seat = seat - parts[f"leg_r{t}"]
parts["seat"] = seat

# ---- corner blocks: screwed to both aprons, the seat screwed up through them -----------------------------------------
BLK = 30.0
SIDE_IN = AP_Y - APRON_T                                          # side apron inner face |y|
for fb, x_in, sx in (("f", FA_X1 - APRON_T, -1), ("b", BA_XC + APRON_T / 2, 1)):
    for s, t in ((1, "l"), (-1, "r")):
        # block between the front/back apron (x_in, extending sx) and the side apron (SIDE_IN), notched round the leg
        leg_in_x = (LEG_X - LEG / 2) if fb == "f" else post_front(SEAT_Z0)
        leg_in_y = LEG_Y - LEG / 2
        xa, xb = sorted((x_in, x_in + sx * BLK))
        ya, yb = SIDE_IN - BLK, SIDE_IN
        blk = Pos((xa + xb) / 2, s * (ya + yb) / 2, SEAT_Z0 - 20.0) * Box(xb - xa, yb - ya, 40.0)
        for lg in legs:
            blk = blk - lg
        name = f"block_{fb}{t}"
        parts[name] = blk
        xm = x_in + sx * BLK                                         # block's inner x face
        ys_ = s * (SIDE_IN - 19.0)
        # into the front/back apron along x, into the side apron along y, up into the seat
        fasten_specs = [
            (f"screw_{name}_x", Pos(xm, ys_, SEAT_Z0 - 15.0) * Rot(0, 90 * sx, 0), 45, f"apron_{fb}"),
            (f"screw_{name}_y", Pos(x_in + sx * 22.0, s * (SIDE_IN - BLK), SEAT_Z0 - 28.0) * Rot(90 * s, 0, 0), 45,
             f"apron_{t}"),
            (f"screw_{name}_z", Pos(x_in + sx * 10.0, s * (SIDE_IN - 26.0), SEAT_Z0 - 40.0) * Rot(180, 0, 0), 50, "seat"),
        ]
        for sn, loc, L, host in fasten_specs:
            parts[sn] = loc * socket_head_screw("M4", L, thread="pilot")
            hole = loc * Pos(0, 0, -L) * Cylinder(clearance_hole_d("M4") / 2, L, align=(Align.CENTER, Align.CENTER, Align.MIN))
            pilot = loc * Pos(0, 0, -L) * Cylinder(tap_drill_d("M4") / 2, L, align=(Align.CENTER, Align.CENTER, Align.MIN))
            parts[name] = parts[name] - hole
            parts[host] = parts[host] - pilot

# ---- finish: every arris eased, as a chairmaker planes them (shoulder lines where a rail meets a leg stay crisp) ---
EASE_LEG, EASE_RAIL, EASE_SEAT = 3.0, 2.5, 3.0
_legs_now = [parts[n] for n in ("leg_fl", "leg_fr", "leg_rl", "leg_rr")]


def _at_a_leg(e):                                     # an edge lying on a leg's face: a shoulder line, keep it crisp
    c = e.center()
    return any(lg.distance_to(c) < 0.3 for lg in _legs_now)


for n in list(parts):
    if n.startswith(("apron", "stretcher", "rail")):
        parts[n] = edge_break(parts[n], EASE_RAIL, keep=_at_a_leg)
    elif n.startswith("block"):
        parts[n] = edge_break(parts[n], 1.0)
for n in ("leg_fl", "leg_fr", "leg_rl", "leg_rr"):
    parts[n] = edge_break(parts[n], EASE_LEG, keep=lambda e: e.center().Z > SEAT_Z0 - 0.5 and n.startswith("leg_f"))
parts["seat"] = edge_break(parts["seat"], EASE_SEAT, keep=_at_a_leg)     # the notches round the back legs stay crisp

# ---- function -------------------------------------------------------------------------------------------------------
g = 9.81
_dens = {n: (0.68 if n == "seat" else BEECH if not n.startswith(("screw", "glide")) else
             7.85 if n.startswith("screw") else 0.3) for n in parts}       # beech ply seat 0.68
_mass = {n: p.volume / 1000.0 * _dens[n] for n, p in parts.items()}
M_CHAIR = sum(_mass.values()) / 1000.0                            # kg
CG = sum((p.center(CenterOf.MASS) * _mass[n] for n, p in parts.items()), Vector()) * (1.0 / (M_CHAIR * 1000.0))
FOOT_FRONT_X = LEG_X + LEG / 2                                    # tipping edges: the glides' outer edges
FOOT_REAR_X = post_x(GLIDE_T) - FOOT_OFF - GLIDE_R
FOOT_SIDE_Y = LEG_Y + FOOT_OFF + GLIDE_R
W = M_CHAIR * g
# stability, EN 1022-style (ASSUMED loads): forward - 600 N down 60 mm in from the seat's front edge plus 20 N forward
# at seat height; sideways - 600 N 60 mm in from a side edge plus 20 N outward; rearward - 600 N down 175 mm from the
# seat's front edge, and the push at the top rail that tips it backward must exceed REAR_PUSH_MIN
f_x = SEAT_X1 - 60.0
FWD_MARGIN_NM = 600 * (FOOT_FRONT_X - f_x) / 1000 + W * (FOOT_FRONT_X - CG.X) / 1000 - 20 * SEAT_TOP / 1000
SIDE_MARGIN_NM = 600 * (FOOT_SIDE_Y - (SEAT_W / 2 - 60.0)) / 1000 + W * FOOT_SIDE_Y / 1000 - 20 * SEAT_TOP / 1000
r_x = SEAT_X1 - 175.0
z_push = RAILS["rail_top"][0]
REAR_TIP_N = (600 * (r_x - FOOT_REAR_X) + W * 1000 * (CG.X - FOOT_REAR_X) / 1000) / z_push
# back-leg joint: the backrest push P on both posts at the top rail is a moment at the side apron's dowels; the pair
# resists it as a couple (upper dowel in tension about the apron's lower edge in compression). Glued 12 mm beech
# dowel, 30 mm deep: pull-out ~ pi d L tau, tau ~ 3 MPa (ASSUMED, glue line across the grain)
BACK_PUSH = 560.0                                                 # N on the backrest (EN 1728 / 16139-style)
M_JOINT = BACK_PUSH / 2 * (z_push - AP_Z1) / 1000                 # N m per side
DOWEL_PULL = math.pi * SIDE_DOWEL_D * SIDE_EMBED * 3.0            # N
M_CAP = DOWEL_PULL * ((SIDE_DZ[1] - AP_Z0) + (SIDE_DZ[0] - AP_Z0)) / 1000
JOINT_SF = M_CAP / M_JOINT
seat_dir = Vector(1, 0, 0)
back_dir = Vector(-math.sin(math.radians(RECLINE)), 0, math.cos(math.radians(RECLINE)))
BACK_ANGLE = 90.0 + RECLINE
OUTPUTS = {"seat_height_mm": SEAT_TOP, "seat_depth_mm": round(SEAT_X1 - post_front(SEAT_TOP + 100), 1),
           "seat_width_mm": SEAT_W, "back_angle_deg": BACK_ANGLE, "lumbar_above_seat_mm": RAILS["rail_lumbar"][0] - SEAT_TOP,
           "back_top_above_seat_mm": POST_TOP - SEAT_TOP, "front_edge_r_mm": 10.0,
           "chair_mass_kg": round(M_CHAIR, 2), "fwd_tip_margin_Nm": round(FWD_MARGIN_NM, 1),
           "side_tip_margin_Nm": round(SIDE_MARGIN_NM, 1), "rear_tip_push_N": round(REAR_TIP_N, 1),
           "back_joint_safety": round(JOINT_SF, 2)}
REQUIRE = [{"output": "seat_height_mm", "min": 430, "max": 470, "why": "adult dining height (feet flat, thighs level)"},
           {"output": "seat_depth_mm", "min": 380, "max": 450, "why": "clears the back of the knee for short sitters"},
           {"output": "seat_width_mm", "min": 420, "why": "hip breadth, 95th percentile, plus clothing"},
           {"output": "back_angle_deg", "min": 100, "max": 108, "why": "upright dining posture with some recline"},
           {"output": "lumbar_above_seat_mm", "min": 180, "max": 260, "why": "the rail meets the lower back"},
           {"output": "back_top_above_seat_mm", "min": 380, "why": "supports up to the shoulder blades"},
           {"output": "fwd_tip_margin_Nm", "min": 0.0, "why": "sitting on the front edge does not tip it forward"},
           {"output": "side_tip_margin_Nm", "min": 0.0, "why": "leaning over the side does not tip it"},
           {"output": "rear_tip_push_N", "min": 150.0, "why": "leaning back hard against the top rail does not tip it"},
           {"output": "back_joint_safety", "min": 2.0, "why": "the back-leg dowels hold a 560 N backrest push"}]
_feet = [[LEG_X - LEG / 2, LEG_Y - LEG / 2, 0], [LEG_X + LEG / 2, LEG_Y + LEG / 2, GLIDE_T]]
STRUCTURE = [
    {"part": "leg_fl+leg_rl+apron_l+stretcher_l", "material": {"E": 12000, "yield": 50}, "safety": 1.5,
     "fixed": [{"box": [[LEG_X - 19, LEG_Y - 19, GLIDE_T - 1], [LEG_X + 19, LEG_Y + 19, GLIDE_T + 15]]},
               {"box": [[post_x(GLIDE_T) - 19, LEG_Y - 19, GLIDE_T - 1], [post_x(GLIDE_T) + 19, LEG_Y + 19, GLIDE_T + 15]]}],
     "loads": [{"at": [100.0, AP_Y - 11, AP_Z1], "r": 20, "force": [0, 0, -325]},
               {"at": [-100.0, AP_Y - 11, AP_Z1], "r": 20, "force": [0, 0, -325]}],
     "max_deflection_mm": 2.0, "name": "seat 1300 N (half per side frame)"},
    {"part": "leg_fl+leg_rl+apron_l+stretcher_l", "material": {"E": 12000, "yield": 50}, "safety": 1.5,
     "fixed": [{"box": [[LEG_X - 19, LEG_Y - 19, GLIDE_T - 1], [LEG_X + 19, LEG_Y + 19, GLIDE_T + 15]]},
               {"box": [[post_x(GLIDE_T) - 19, LEG_Y - 19, GLIDE_T - 1], [post_x(GLIDE_T) + 19, LEG_Y + 19, GLIDE_T + 15]]}],
     "loads": [{"at": [0.0, AP_Y - 11, AP_Z1], "r": 20, "force": [0, 0, -400]},
               {"at": [post_x(z_push), LEG_Y, z_push], "r": 15, "force": [-BACK_PUSH / 2, 0, 0]}],
     "max_deflection_mm": 15.0, "name": "backrest 560 N push with a sitter"},
]
MATERIALS = {**{n: "beech" for n in parts if not n.startswith(("screw", "glide", "seat"))}, "seat": "beech plywood",
             **{n: "steel" for n in parts if n.startswith("screw")}, **{n: "felt" for n in parts if n.startswith("glide")}}
DENSITY = {**{n: BEECH for n in parts if not n.startswith(("screw", "glide"))}, **{n: 0.3 for n in parts if n.startswith("glide")},
           "seat": 0.68}
PROCESS = {n: "wood" for n in parts if not n.startswith(("screw", "glide", "dowel"))}
PURCHASED = [n for n in parts if n.startswith(("screw", "glide", "dowel"))]
JOINS = [[f"glide_{a}{t}", f"leg_{a}{t}", "nail-in glide"] for a in "fr" for t in "lr"]
ROOT = "leg_rl"
COLORS = {**{n: "#c8a27a" for n in parts}, "seat": "#b88b5a", **{n: "#5d4037" for n in parts if n.startswith("glide")},
          **{n: "#9e9e9e" for n in parts if n.startswith("screw")}, **{n: "#e0c9a6" for n in parts if n.startswith("dowel")}}
SUPPORT = {"feet": [n for n in parts if n.startswith("glide")], "margin": 30}
FEATURE_PURPOSE = {"seat": [{"cuts": "all", "for": "notches round the back legs"}]}
SPEC = {"size": [None, 2 * (LEG_Y + LEG / 2) + 6, POST_TOP]}
result = Compound(children=list(parts.values()))
