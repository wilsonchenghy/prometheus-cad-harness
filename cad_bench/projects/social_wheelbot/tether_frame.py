# DESIGN SPEC: Ripple's tether frame for the first stands and balance tuning: four posts of 20 x 40 aluminium T-slot
# extrusion on locking casters, a crossbar in front of Ripple and one behind. A 25 mm webbing loop goes round the top
# of the torso, under the head (the head's overhang stops it sliding up, the torso's flare stops it sliding down);
# from its back a strap rises behind the head to the rear crossbar and catches a forward fall, from its front a strap
# rises ahead of the face to the front crossbar and catches a backward one. Each strap has its SLACK with
# Ripple upright: it can balance and recover (it leans ~11 deg after a hard shove in simulation) and is caught at
# CATCH_DEG. A helper rolls the frame along as Ripple drives. (Ripple's head sits right on its neck, so no strap can
# come down to it from straight above.)
# World: X forward (Ripple's face), Y left, Z up, floor z = 0, Ripple standing with its axles at x = 0.
import math

from build123d import *

EX = (20.0, 40.0)                          # extrusion section (20 x 40): 40 upright / deep
CASTER_H = 71.0                            # Blickle LPXA-TPA 50G-FI (50 mm, total lock): plate to floor
CASTER_IN = 15.0                           # casters set in from the rail ends: both slot-line holes land on the rail
Y_POST = 450.0                             # post centres |y| (clear width 880: Ripple's tyres span ~ 520)
X_FRONT, X_BACK = 450.0, -230.0            # the crossbars' x (the parked lean puts the dock's foot 212 behind)
POST_H = 1520.0
Z_FOOT = CASTER_H                          # bottom side rails sit on the casters
Z_TOP = Z_FOOT + EX[1] + POST_H            # top of the posts: the crossbars on them
LOOP_Z, LOOP_HALF = 745.0, (93.0, 80.0)    # the webbing loop round the torso (half length x, half width y there)
AXLE_Z = 100.0
SLACK = {"front": 75.0, "back": 40.0}      # mm with Ripple upright: both straps catch at ~15 deg
FRONT_ANCHOR = (X_FRONT, 0.0, Z_TOP - 6.0)
BACK_ANCHOR = (X_BACK, 0.0, Z_TOP - 6.0)
LOOP_FRONT, LOOP_BACK = (LOOP_HALF[0] + 3.0, 0.0, LOOP_Z), (-LOOP_HALF[0] - 3.0, 0.0, LOOP_Z)   # (on its 2 mm wall)


def rail(length, w, d):
    """a T-slot rail along +x from the origin, section w (y) x d (z), a slot down the middle of every 20 mm of face"""
    r = Box(length, w, d, align=(Align.MIN, Align.CENTER, Align.CENTER))
    for k in range(int(d // 20)):
        for sy in (1, -1):
            r -= Pos(length / 2, sy * w / 2, -d / 2 + 10.0 + 20.0 * k) * Box(length + 0.2, 6.0, 6.2)
    for k in range(int(w // 20)):
        for sz in (1, -1):
            r -= Pos(length / 2, -w / 2 + 10.0 + 20.0 * k, sz * d / 2) * Box(length + 0.2, 6.2, 6.0)
    return r


def caster():
    """Blickle LPXA-TPA 50G-FI swivel plate caster with total lock, from its datasheet: 50 x 19 mm TPE wheel, 71 mm
    high, 60 x 60 mm top plate with slotted holes for a 38-48 mm square pattern (6.35 mm), 25 mm swivel offset
    (fork shape, raceway and pedal drawn from the product photo). Plate top at z = 0, the floor at z = -CASTER_H;
    the wheel trails along -x. Mounted turned 45 deg: two diagonal slots sit on the rail's bottom T-slot line (2 M5
    T-nuts). The wheel ('G': a plain bearing): a polypropylene rim, its hub filling the fork, on a steel bearing
    sleeve round the axle, under a thermoplastic-rubber tread. Returns (body, rim, tread, sleeve)."""
    H, R, T, OFF = CASTER_H, 25.0, 19.0, 25.0
    plate = Pos(0, 0, -2.5) * extrude(RectangleRounded(60.0, 60.0, 5.0), 2.5)
    for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):          # the slots: the 38 to 48 mm square
        for k in (19.0, 21.5, 24.0):
            plate -= Pos(sx * k, sy * k, -3.0) * Cylinder(3.18, 4.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    plate = Rot(0, 0, 45) * plate
    race = Pos(0, 0, -8.5) * Cylinder(22.0, 6.0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    crown = Pos(0, 0, -11.0) * Box(30.0, 2 * (T / 2 + 4.0), 2.5, align=(Align.CENTER, Align.CENTER, Align.MIN))
    leg2d = Polygon((-15.0, -8.5), (15.0, -8.5), (-OFF + 9.0, -(H - R)), (-OFF - 9.0, -(H - R)), align=None) + \
        Pos(-OFF, -(H - R)) * Circle(9.0)
    legs = [Pos(0, sy * (T / 2 + 2.75), 0) * Rot(90, 0, 0) * extrude(leg2d, 1.25, both=True) for sy in (1, -1)]
    axle = Pos(-OFF, 0, -(H - R)) * Cylinder(4.0, T + 9.0, rotation=(90, 0, 0))
    pedal = Pos(-OFF - R - 6.0, 0, -(H - R) + 15.0) * Rot(0, -20, 0) * Box(16.0, 2 * (T / 2 + 4.0), 2.5)   # total lock
    arms = [Pos(-OFF - R + 11.0, sy * (T / 2 + 2.75), -(H - R) + 13.0) * Box(24.0, 2.5, 5.0) for sy in (1, -1)]  # pedal,
    body = plate + race + crown + legs[0] + legs[1] + axle + pedal + arms[0] + arms[1]      #  on arms from the fork legs
    at = Pos(-OFF, 0, -(H - R)) * Rot(90, 0, 0)
    hub_w = 2 * (T / 2 + 0.5)                            # (the hub, then a 1 mm washer each side, spans the fork's inside)
    rim = at * (Cylinder(R - 4.0, T) + Cylinder(8.0, hub_w) - Cylinder(5.0, hub_w + 1.0))
    tread = at * (fillet(Cylinder(R, T).edges(), 3.5) - Cylinder(R - 4.0, T + 1.0))
    sleeve = at * (Cylinder(5.0, hub_w) - Cylinder(4.0, hub_w + 1.0))
    washers = [at * Pos(0, 0, sz * (hub_w / 2 + 0.5)) * (Cylinder(8.0, 1.0) - Cylinder(4.1, 2.0)) for sz in (1, -1)]
    return body, rim, tread, sleeve, *washers


def strap(a, b, w=25.0, t=2.0):
    """a flat strap from a to b, its width across y"""
    a, b = Vector(*a), Vector(*b)
    d = b - a
    pl = Plane(origin=a, x_dir=(0, 1, 0), z_dir=d.normalized())
    return pl * Box(w, t, d.length, align=(Align.CENTER, Align.CENTER, Align.MIN))


parts = {}
L_SIDE = X_FRONT - X_BACK + EX[1]
for side, sy in (("l", 1), ("r", -1)):
    parts[f"rail_{side}"] = Pos(X_BACK - EX[1] / 2, sy * Y_POST, Z_FOOT + EX[1] / 2) * rail(L_SIDE, EX[0], EX[1])
    for end, x in (("f", X_FRONT), ("b", X_BACK)):
        parts[f"post_{side}_{end}"] = Pos(x, sy * Y_POST, Z_FOOT + EX[1]) * Rot(0, -90, 0) * Rot(90, 0, 0) * \
            rail(POST_H, EX[0], EX[1])
        _c = Pos(x - CASTER_IN if end == "f" else x + CASTER_IN, sy * Y_POST, Z_FOOT)
        (parts[f"caster_{side}_{end}"], parts[f"caster_wheel_{side}_{end}"], parts[f"tire_caster_{side}_{end}"],
         parts[f"bushing_caster_{side}_{end}"], parts[f"washer_caster_{side}_{end}_1"],
         parts[f"washer_caster_{side}_{end}_2"]) = (_c * q for q in caster())
for end, x in (("front", X_FRONT), ("back", X_BACK)):
    parts[f"crossbar_{end}"] = Pos(x, -(Y_POST + EX[0] / 2), Z_TOP + EX[1] / 2) * Rot(0, 0, 90) * \
        rail(2 * Y_POST + EX[0], EX[1], EX[1])
for end, x in (("front", X_FRONT), ("back", X_BACK)):   # low crossbars tie the base square
    parts[f"tie_{end}"] = Pos(x, -(Y_POST - EX[0] / 2), Z_FOOT + EX[1] / 2) * Rot(0, 0, 90) * \
        rail(2 * Y_POST - EX[0], EX[0], EX[1])
for end, a in (("front", FRONT_ANCHOR), ("back", BACK_ANCHOR)):   # the strap anchor (bought: a pad eye on 2 M5 T-nuts)
    parts[f"eyebolt_{end}"] = Pos(a[0], 0, Z_TOP) * (
        Pos(0, 0, -12.0) * Cylinder(3.0, 12.0, align=(Align.CENTER, Align.CENTER, Align.MIN)) +
        Pos(0, 0, -12.0 - 8.0) * Torus(8.0, 2.5, rotation=(90, 0, 0)))
_lx, _ly = LOOP_HALF
parts["loop"] = Pos(0, 0, LOOP_Z - 12.5) * (extrude(RectangleRounded(2 * _lx + 4.0, 2 * _ly + 4.0, 55.0), 25.0) -
                                            extrude(RectangleRounded(2 * _lx, 2 * _ly, 53.0), 25.0))
_drop = lambda a: (a[0], a[1], a[2] - 24.5)   # (the strap's top: at the eye's underside, Z_TOP - 30.5)
parts["strap_front"] = strap(LOOP_FRONT, _drop(FRONT_ANCHOR))
parts["strap_back"] = strap(LOOP_BACK, _drop(BACK_ANCHOR))


def catch_deg(loop_pt, anchor, forward, slack):
    """the lean (deg) at which a strap goes taut: Ripple pivots on its axles; the loop point swings with it"""
    L = math.dist(loop_pt, _drop(anchor)) + slack
    px, pz = loop_pt[0], loop_pt[2] - AXLE_Z
    for k in range(1, 900):
        th = math.radians(k * 0.05) * (1 if forward else -1)
        q = (px * math.cos(th) + pz * math.sin(th), 0.0, AXLE_Z - px * math.sin(th) + pz * math.cos(th))
        if math.dist(q, _drop(anchor)) >= L:
            return round(abs(math.degrees(th)), 1)
    return None


CATCH_FORWARD = catch_deg(LOOP_BACK, BACK_ANCHOR, True, SLACK["back"])          # the back strap holds a forward fall
CATCH_BACKWARD = catch_deg(LOOP_FRONT, FRONT_ANCHOR, False, SLACK["front"])     # the front strap a backward one
OUTPUTS = {"catch_forward_deg": CATCH_FORWARD, "catch_backward_deg": CATCH_BACKWARD,
           "strap_front_mm": round(math.dist(LOOP_FRONT, _drop(FRONT_ANCHOR)) + SLACK["front"]),
           "strap_back_mm": round(math.dist(LOOP_BACK, _drop(BACK_ANCHOR)) + SLACK["back"]),
           "clear_width_mm": round(2 * Y_POST - EX[0]), "frame_mm": [round(L_SIDE), round(2 * Y_POST + EX[0]), round(Z_TOP + EX[1])]}
COLORS = {**{n: "#b9bec6" for n in parts if n.startswith(("rail", "post", "crossbar", "tie"))},
          **{n: "#c4c8cd" for n in parts if n.startswith("caster_") and "wheel" not in n},   # (stainless)
          **{n: "#e6e6e2" for n in parts if n.startswith("caster_wheel")}, **{n: "#2a2c30" for n in parts if n.startswith("tire_caster")},
          **{n: "#9aa0a6" for n in parts if n.startswith("bushing_caster")}, **{n: "#c9ccd1" for n in parts if n.startswith("eyebolt")},
          **{n: "#e0a020" for n in parts if n.startswith(("strap", "loop"))}}
PURCHASED = list(parts)
MATERIALS = {**{n: "stainless steel" for n in parts if n.startswith("caster_") and "wheel" not in n},
             **{n: "polypropylene" for n in parts if n.startswith("caster_wheel")},
             **{n: "thermoplastic rubber (TPE), 85 Shore A" for n in parts if n.startswith("tire_caster")},
             **{n: "steel bushing (plain bearing)" for n in parts if n.startswith("bushing_caster")},
             **{n: "steel" for n in parts if n.startswith("washer_caster")}}
TRACTION = {"surface": "floor"}                  # (a lab floor: a smooth caster tread is right)
JOINS = [*[[f"caster_{s}_{e}", f"rail_{s}", "2 M5 screws into T-nuts in the rail's bottom slot"] for s in "lr" for e in "fb"],
         *[[f"caster_wheel_{s}_{e}", f"caster_{s}_{e}", "axle bolt and nut (the bought caster)"] for s in "lr" for e in "fb"],
         *[[f"tire_caster_{s}_{e}", f"caster_wheel_{s}_{e}", "moulded on (the bought caster)"] for s in "lr" for e in "fb"],
         *[[f"bushing_caster_{s}_{e}", f"caster_wheel_{s}_{e}", "press fit (the bought caster)"] for s in "lr" for e in "fb"],
         *[[f"crossbar_{e}", f"post_{s}_{e[0]}", "corner bracket, M5 screws into T-nuts"] for s in "lr" for e in ("front", "back")],
         *[[f"eyebolt_{e}", f"crossbar_{e}", "2 M5 screws into T-nuts in the bottom slot"] for e in ("front", "back")],
         *[[f"washer_caster_{s}_{e}_{k}", f"caster_{s}_{e}", "on the axle (the bought caster)"] for s in "lr" for e in "fb" for k in (1, 2)],
         ["strap_front", "loop", "sewn"], ["strap_back", "loop", "sewn"],
         ["strap_front", "eyebolt_front", "sewn round the eye"], ["strap_back", "eyebolt_back", "sewn round the eye"]]
