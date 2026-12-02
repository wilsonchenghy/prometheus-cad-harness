"""A styled helmet / robot head as a recipe: a few radii, each with a known effect on the look.

Learned from the owner's own head (cad_bench/projects/bimanual_head/source/typical-head.STEP, rebuilt to 0.07 mm by
typical_head_rebuild.py): it is not free sculpting. It is five moves, and every curve in it is one of these numbers.

  1. the crown, back and sides are ONE revolve about the left-right axis: a sphere (``crown_r``) across the middle
     that runs tangent into a tighter roll (``roll_r``) out to a flat side at ``half_width``.
       crown_r      the head's depth is 2 x crown_r and its height above the equator crown_r. Larger: a bigger,
                    flatter dome. The owner's: 125 (a 250 mm deep head).
       roll_r       how soft the temples are. Near crown_r: a ball. Small: a drum with rounded rims. The owner's: 80.
       half_width   under crown_r, or it is no longer a head. The owner's: 90 (72 % of crown_r).
  2. below the equator the face is the equator's outline carried straight down ``face_drop``, inside three walls:
       front_lean_r the front wall is a cylinder about a left-right axis: the face leans back as it goes down. Large:
                    nearly vertical, a flat mask. Small: a receding chin. The owner's: 300 (the chin is 29 mm behind
                    the brow, 120 down).
       side_lean_r  the side walls are cylinders about fore-aft axes: the jaw narrows. Large: a square jaw. Small: a
                    pointed one. The owner's: 200 (the jaw is 52 wide a side at the bottom, from 90).
  3. the underside is a plane rising from the chin to the nape (``under_deg`` from level; the owner's 42), with a
     small flat under the chin.
  4. one fillet (``chin_r``) on the chin's flat and on the two creases where the front wall meets a side. It must be
     made on the walls BEFORE the equator's outline is cut (after it the kernel cannot end the fillet). The owner's:
     30. A crease's fillet under about 0.15 x half_width reads as a hard jaw line, over 0.3 as a soft one.
  5. a wall (``wall``) by building the same thing drawn in, and the neck's opening from below (``neck_r`` at
     ``neck_z`` behind the face's centre).
The visor is the wall in front of a line drawn in the side view (``visor``: where it leaves the crown, the radius it
turns forward with, how far down it runs): see split().

Joins: sphere into roll and wall into roll are tangent, not curvature-continuous (cad_bench.surface_quality lists
them); the owner's head has them and reads clean, because each is along a line of the form.

    shell, visor, log = helmet(crown_r=125, roll_r=80, half_width=90)        # the owner's head
"""
import math

import build123d as bd
import numpy as np

OWNER = dict(crown_r=125.0, roll_r=80.0, half_width=90.0, face_drop=150.0, front_lean_r=300.0, front_lean_y=9.1,
             side_lean_r=200.0, side_lean_y=-2.4, under_deg=42.16, under_z=36.5, chin_r=30.0, wall=10.0,
             neck_r=66.7, neck_z=-40.0, back_z=-54.0, visor=(0.0, 60.0, -120.0))
_MIN = dict(align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))


def check(p):
    """what would not build or would not be a head: [reasons]"""
    bad = []
    if not p["roll_r"] < p["half_width"] < p["crown_r"]:
        bad.append("need roll_r < half_width < crown_r (the roll ends flat at half_width; the crown is the widest radius)")
    if p["front_lean_r"] < 1.2 * p["crown_r"] or p["side_lean_r"] < 1.2 * p["half_width"]:
        bad.append("a lean radius under 1.2 x the size it leans from folds the wall back on itself")
    if p["chin_r"] >= 0.45 * p["half_width"]:
        bad.append("chin_r over 0.45 x half_width leaves no flat under the chin")
    if p["wall"] >= 0.5 * p["chin_r"]:
        bad.append("the wall must be under half of chin_r (the inside's fillet is chin_r - wall)")
    return bad


def body(p, off=0.0, log=None):
    """the outer solid, or (off = the wall) the cavity: every surface drawn in by ``off``. Model frame: y up, z
    forward (the face), x across; the equator at y = 0"""
    log = [] if log is None else log
    R0, RT, W = p["crown_r"], p["roll_r"], p["half_width"]
    XS = (W - RT) / (1 - RT / R0)                                       # the sphere runs to |x| = XS, then the roll
    r0, rt, w = R0 - off, RT - off, W - off
    a = math.sqrt(R0 ** 2 - XS ** 2)
    cx, cr = XS * (1 - RT / R0), a * (1 - RT / R0)                      # the roll's centre: tangent to the sphere at XS
    xs, ys = cx + (XS - cx) * rt / RT, cr + (a - cr) * rt / RT
    am = math.atan2(ys - cr, xs - cx) / 2
    mid = lambda s: (s * (cx + rt * math.cos(am)), cr + rt * math.sin(am))
    arcs = lambda: [bd.ThreePointArc((-xs, ys), (0, r0), (xs, ys)), bd.ThreePointArc((xs, ys), mid(1), (w, cr))]
    dome = bd.revolve(bd.make_face(bd.Wire(arcs() + [
        bd.Line((w, cr), (w, 0)), bd.Line((w, 0), (-w, 0)), bd.Line((-w, 0), (-w, cr)),
        bd.ThreePointArc((-w, cr), mid(-1), (-xs, ys))])), bd.Axis.X, 360)
    bz, drop = p["back_z"], p["face_drop"] - off
    plan = bd.Plane.XZ * bd.make_face(bd.Wire(arcs() + [                 # (Plane.XZ: sketch (u, v) is (x, z))
        bd.Line((w, cr), (w, bz)), bd.Line((w, bz), (-w, bz)), bd.Line((-w, bz), (-w, cr)),
        bd.ThreePointArc((-w, cr), mid(-1), (-xs, ys))]))
    fy, fz, fr = p["front_lean_y"], R0 - p["front_lean_r"], p["front_lean_r"] - off
    sx0, sy, sr = p["side_lean_r"] - W, p["side_lean_y"], p["side_lean_r"] - off
    sides = None
    for sx in (-1, 1):
        c = bd.Pos(sx * sx0, sy, 0) * bd.Cylinder(sr, 8 * R0)
        sides = c if sides is None else sides & c
    ang = math.radians(p["under_deg"])
    n = np.array([0.0, math.cos(ang), math.sin(ang)])
    under = bd.Plane(origin=tuple(np.array([0.0, -p["face_drop"], p["under_z"]]) + n * off), z_dir=tuple(-n)) * bd.Box(
        8 * R0, 8 * R0, 4 * R0, **_MIN)
    walls = bd.Pos(0, 0, bz) * bd.Box(4 * R0, drop, 4 * R0, align=(bd.Align.CENTER, bd.Align.MAX, bd.Align.MIN))
    walls &= bd.Pos(0, fy, fz) * bd.Rot(0, 90, 0) * bd.Cylinder(fr, 4 * R0)
    walls = (walls & sides) - under
    on_front = lambda q: abs(math.hypot(q.Y - fy, q.Z - fz) - fr) < 1e-3
    on_side = lambda q: min(abs(math.hypot(q.X - s * sx0, q.Y - sy) - sr) for s in (-1, 1)) < 1e-3
    on_flat = lambda q: abs(q.Y + drop) < 1e-3
    pts = lambda e: [e.position_at(t) for t in (0.0, 0.3, 0.7, 1.0)]
    sel = [e for e in walls.edges() if all(on_flat(q) for q in pts(e)) or all(on_front(q) and on_side(q) for q in pts(e))]
    want = p["chin_r"] - off
    for r in (want, 0.8 * want, 0.6 * want):                            # (made on the plain walls: see the notes)
        try:
            got = walls.fillet(r, sel)
            if got.is_valid and len(got.solids()) == 1:
                walls = got
                log.append(f"off {off:g}: chin fillet r {r:g} built on {len(sel)} edges" + ("" if r == want else f" (asked {want:g})"))
                break
        except Exception:
            continue
    else:
        log.append(f"off {off:g}: the chin fillet did not build at {want:g} or down to {0.6 * want:g}: left sharp")
    block = walls & bd.extrude(plan, amount=drop)                       # (Plane.XZ's normal is -y: down)
    up = bd.Box(8 * R0, 4 * R0, 8 * R0, align=(bd.Align.CENTER, bd.Align.MIN, bd.Align.CENTER))      # y >= 0
    return (dome & up) + ((dome - up) & sides) + block


def split(head, visor):
    """(shell, visor): the visor is the wall in front of a line drawn in the side view. ``visor`` = (z_top, turn_r,
    y_bottom): down the plane z = z_top from the crown, round an arc of turn_r (about (y 0, z z_top)) to the plane
    z = z_top + turn_r, down that to y_bottom, where it is cut level"""
    z0, tr, yb = visor
    box = lambda y0, y1, z: bd.Pos(0, y0, z) * bd.Box(4000, y1 - y0, 4000, align=(bd.Align.CENTER, bd.Align.MIN, bd.Align.MIN))
    front = box(tr, 2000.0, z0) + (box(0.0, tr, z0) - bd.Pos(0, 0, z0) * bd.Rot(0, 90, 0) * bd.Cylinder(tr, 4000)) + box(yb, 0.0, z0 + tr)
    v = head & front                                                    # (the arc as a true cylinder: a polyline
    return head - v, v                                                  #  leaves slivers between the two parts)


def helmet(**kw):
    """(shell, visor, log): the head in its own frame (y up, z forward, the equator at y = 0), from OWNER's numbers
    with ``kw`` over them. Raises ValueError with the reasons if the numbers cannot make a head"""
    p = {**OWNER, **kw}
    bad = check(p)
    if bad:
        raise ValueError("; ".join(bad))
    log = []
    head = body(p, 0.0, log) - body(p, p["wall"], log)
    head -= bd.Pos(0, -p["face_drop"], p["neck_z"]) * bd.Rot(90, 0, 0) * bd.Cylinder(p["neck_r"], 1.5 * p["face_drop"])
    shell, visor = split(head, p["visor"])
    return shell, visor, log
