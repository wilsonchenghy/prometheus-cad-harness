"""
Does each part do its job? Checks that need a part's role, not just its shape.

    DRIVE = [{"name": "rear left", "path": ["motor", "pinion", "spur", "axle", "axle_pin", "hub", "wheel_rl"],
              "torque_Nm": 0.29}]              # optional: torque at path[0] (motor peak), for traction
    TRACTION = {"surface": "carpet"}           # floor | carpet | asphalt | dirt | grass | wet | mixed
    ROLES = {"wheel_rl": "wheel", "tire_rl": "tire"}   # optional: names containing wheel / tire / tyre are found

Drive paths: every step must pass torque. A declared gear pair (GEAR_PAIRS) meshes; any other step must touch, and
somewhere in the contact there must be a face that stops rotation about the shaft axis: a flat (hex, D, key, slot side)
or a pin crossing or offset from the axis. A round bore on a round shaft, or a shoulder pressed on a face, slips.
Wheels:
  - a tyre: an elastomer (rubber, foam, TPU, silicone) part on the rim, or the wheel itself elastomer: a hard wheel
    grips at mu ~0.3 and has no give;
  - tread where the surface needs it (carpet, dirt, grass, wet, mixed): the tyre's outer surface broken into blocks;
  - a wheel that is not driven runs on a bearing or bushing, not on a bare shaft;
  - something outboard holds it on (a nut, clip or pin).
Traction (two axles): the grip limit mu * g * (load on the driven wheels / weight), against the torque the drive can
put through the tyres; mu from the tyre material and surface (typical published values, +-20 %).
"""

from __future__ import annotations

import math
import re
from typing import Dict, List, Optional

import build123d as bd

ELASTOMER = re.compile(r"rubber|tpu|silicone|foam|urethane|elastomer|nbr|epdm|neoprene|tyre|tire", re.I)
BEARING_MAT = re.compile(r"bronze|brass|pom|acetal|delrin|ptfe|oilite|igus|bushing", re.I)
TREAD_SURFACES = {"carpet", "dirt", "grass", "wet", "mixed", "gravel", "sand", "snow"}
MU = {   # tyre family -> surface -> friction coefficient
    "rubber": {"floor": 0.7, "carpet": 0.8, "asphalt": 0.9, "dirt": 0.6, "grass": 0.45, "wet": 0.5, "mixed": 0.65},
    "foam": {"floor": 0.6, "carpet": 1.0, "asphalt": 0.8, "dirt": 0.4, "grass": 0.35, "wet": 0.3, "mixed": 0.6},
    "tpu": {"floor": 0.55, "carpet": 0.6, "asphalt": 0.65, "dirt": 0.45, "grass": 0.35, "wet": 0.35, "mixed": 0.5},
    "hard": {"floor": 0.3, "carpet": 0.35, "asphalt": 0.35, "dirt": 0.25, "grass": 0.2, "wet": 0.15, "mixed": 0.3},
}


def _family(mat: str) -> str:
    m = str(mat or "").lower()
    if "foam" in m:
        return "foam"
    if "tpu" in m or "urethane" in m:
        return "tpu"
    if ELASTOMER.search(m):
        return "rubber"
    return "hard"


def _main_axis(shape):
    """axis of the part's largest cylindrical face: (origin, unit direction, area)"""
    best = None
    for f in shape.faces():
        if f.geom_type == bd.GeomType.CYLINDER:
            a = f.area
            if best is None or a > best[2]:
                ax = f.axis_of_rotation
                best = (ax.position, ax.direction.normalized(), a)
    return best


def _gap_le(a, b, tol: float) -> bool:
    """is the gap between two shapes <= tol? meshed (the floating check's cached manifolds, ~50x faster than the exact
    B-rep distance), exact distance as a fallback"""
    try:
        from kinematics import _manifold, pair_gap
        ma, mb = _manifold(a), _manifold(b)
        if ma is not None and mb is not None:     # (once per relative placement of the pair: a MOTION pose's links
            return pair_gap(a, b, ma, mb, tol + 0.2) <= tol + 0.05     # and their screws keep theirs)
    except Exception:
        pass
    return a.distance_to(b) <= tol


def _near(a, b, pad=0.2, boxes=None) -> bool:
    x = boxes[id(a)] if boxes is not None and id(a) in boxes else a.bounding_box()
    y = boxes[id(b)] if boxes is not None and id(b) in boxes else b.bounding_box()
    return not (x.max.X + pad < y.min.X or x.min.X - pad > y.max.X or x.max.Y + pad < y.min.Y or x.min.Y - pad > y.max.Y
                or x.max.Z + pad < y.min.Z or x.min.Z - pad > y.max.Z)


def _touching_faces(a, b, tol=0.05):
    out = []
    try:                                     # b's exact box once, not once per face of a (51 ms each on a servo body:
        from pcad import cached_bbox         # 26 s of the dog's 30 s drive check, Nov 16)
        boxes = {id(b): cached_bbox(b)}
    except Exception:
        boxes = {id(b): b.bounding_box()}
    for f in a.faces():
        if not _near(f, b, boxes=boxes):
            continue
        try:
            if f.distance_to(b) <= tol:
                out.append(f)
        except Exception:
            pass
    return out


def _stops_rotation(f, axis) -> bool:
    o, d = axis[0], axis[1]
    t = f.geom_type
    if t == bd.GeomType.PLANE:
        return abs(f.normal_at().normalized().dot(d)) < 0.9            # a flat that is not a shoulder
    if t in (bd.GeomType.CYLINDER, bd.GeomType.CONE):
        ax = f.axis_of_rotation
        fd = ax.direction.normalized()
        if abs(fd.dot(d)) < 0.99:
            return True                                                  # a cross pin
        off = (ax.position - o) - d * (ax.position - o).dot(d)
        return off.length > 0.5                                          # a pin parallel to the axis, off it
    if t in (bd.GeomType.SPHERE, bd.GeomType.TORUS):
        return False
    return True                                                          # splines, teeth, free-form


def _step(name_a, a, name_b, b) -> Dict:
    fa, fb = _touching_faces(a, b), _touching_faces(b, a)
    if not fa and not fb:
        try:
            gap = a.distance_to(b)
        except Exception:
            gap = None
        return {"a": name_a, "b": name_b, "ok": False, "why": "they do not touch" + (f" ({gap:.2f} mm apart)" if gap else "")}
    axes = [x for x in (_main_axis(a), _main_axis(b)) if x]
    if not axes:
        return {"a": name_a, "b": name_b, "ok": True, "how": "no round faces"}
    axis = max(axes, key=lambda x: x[2])
    drivers = [f for f in fa + fb if _stops_rotation(f, axis)]
    if drivers:
        kinds = sorted({str(f.geom_type).split(".")[-1].lower() for f in drivers})
        return {"a": name_a, "b": name_b, "ok": True, "how": "+".join(kinds)}
    return {"a": name_a, "b": name_b, "ok": False,
            "why": "round on round (or pressed on a shoulder): nothing stops it turning on the shaft"}


# a declared join that passes torque by its fasteners (a servo horn screwed to a link: the screws are rarely modelled)
SCREWED = re.compile(r"\b(screw|screwed|bolt|bolted|rivet|riveted|key|keyed|spline|splined|cross[- ]pin|pinned|"
                     r"planet carrier)", re.I)   # (a positive torque joint: a planet carrier's pins drive it as the
#   planets orbit - a planetary's output was read as "round on round", Dec 9)


def drive_report(parts, drives, gear_pairs=None, joins=None) -> List[Dict]:
    """Each DRIVE path step must pass torque: a positive shape (flat, key, pin, teeth), a GEAR_PAIRS mesh, or a JOINS
    entry for the pair that is screwed / bolted (a horn screwed to a link: torque through its screws, which a model
    rarely includes; reported as declared, not measured)."""
    shapes = dict(parts)
    screwed = {}
    for j in joins or []:
        if isinstance(j, (list, tuple)) and len(j) >= 3 and SCREWED.search(str(j[2])):
            screwed[(str(j[0]), str(j[1]))] = screwed[(str(j[1]), str(j[0]))] = str(j[2])
    gears = set()
    for p in gear_pairs or []:
        a, b = (p[0], p[1]) if isinstance(p, (list, tuple)) else (p.get("a"), p.get("b"))
        gears |= {(a, b), (b, a)}
    out = []
    for k, d in enumerate(drives or []):
        path = [str(x) for x in d.get("path") or []]
        row = {"name": d.get("name") or f"drive {k + 1}", "path": path, "steps": [], "problems": []}
        out.append(row)
        missing = [n for n in path if n not in shapes]
        if missing:
            row["problems"].append(f"DRIVE {row['name']}: {missing} are not parts.")
            continue
        for a, b in zip(path, path[1:]):
            if (a, b) in gears:
                row["steps"].append({"a": a, "b": b, "ok": True, "how": "gear mesh (GEAR_PAIRS)"})
                continue
            st = _step(a, shapes[a], b, shapes[b])
            if not st["ok"] and (a, b) in screwed:
                st = {"a": a, "b": b, "ok": True, "how": f"declared in JOINS: {screwed[(a, b)]} (fasteners not modelled)"}
            row["steps"].append(st)
            if not st["ok"]:
                row["problems"].append(
                    f"Drive '{row['name']}' breaks between '{a}' and '{b}': {st['why']}. Torque needs a positive "
                    f"connection there: a hex or D-flat, a key, a cross pin or set screw on a flat, or declare a gear "
                    f"pair in GEAR_PAIRS.")
    return out


def _roles(parts, roles):
    roles = dict(roles or {})
    for n, _ in parts:
        if n in roles:
            continue
        low = n.lower()
        seq = [t for t in re.split(r"[^a-z]+", low) if t]
        if seq and seq[0] in LEADING_WORDS:            # screw_wheel_1, insert_wheel_x: fasteners on a wheel
            continue
        if re.search(r"flywheel|handwheel|reaction_?wheel|momentum_?wheel", low):
            roles[n] = "flywheel"                      # spins in air: no tyre, no ground (ROLES may say so too)
        elif "tire" in low or "tyre" in low:
            roles[n] = "tire"
        elif "wheel" in low:
            roles[n] = "wheel"
    return roles


def _outer_faces(shape, axis, tol=0.3):
    o, d = axis[0], axis[1]

    def rmax(f):
        best = 0.0
        for v in f.vertices():
            p = bd.Vector(v.X, v.Y, v.Z) - o
            best = max(best, (p - d * p.dot(d)).length)
        try:
            c = f.center() - o
            best = max(best, (c - d * c.dot(d)).length)
        except Exception:
            pass
        return best

    rs = [(f, rmax(f)) for f in shape.faces()]
    R = max(r for _, r in rs)
    return R, [f for f, r in rs if r > R - tol and f.geom_type == bd.GeomType.CYLINDER]


def wheel_report(parts, roles=None, materials=None, drives=None, traction=None, mass=None) -> Optional[Dict]:
    materials = materials or {}
    shapes = dict(parts)
    roles = _roles(parts, roles)
    wheels = [n for n, r in roles.items() if r == "wheel" and n in shapes]
    if not wheels:
        return None
    tires = [n for n, r in roles.items() if r == "tire" and n in shapes]
    driven = {n for d in drives or [] for n in (d.get("path") or [])}
    surface = str((traction or {}).get("surface", "mixed")).lower()
    bb_all = [s.bounding_box() for s in shapes.values()]
    centre = bd.Vector(sum((b.min.X + b.max.X) / 2 for b in bb_all) / len(bb_all),
                       sum((b.min.Y + b.max.Y) / 2 for b in bb_all) / len(bb_all),
                       sum((b.min.Z + b.max.Z) / 2 for b in bb_all) / len(bb_all))
    rows, problems, notes = [], [], []
    for w in wheels:
        ws = shapes[w]
        axis = _main_axis(ws)
        row = {"wheel": w}
        rows.append(row)
        if axis is None:
            problems.append(f"Wheel '{w}' has no round face to turn about.")
            continue
        tyre = next((t for t in tires if _near(shapes[t], ws) and _gap_le(shapes[t], ws, 0.1)), None)
        grip_part = tyre or (w if ELASTOMER.search(str(materials.get(w, ""))) else None)
        row["tire"] = tyre
        fam = _family(materials.get(grip_part, "")) if grip_part else "hard"
        row["tire_family"] = fam
        if grip_part is None:
            problems.append(f"Wheel '{w}' has no tyre: a hard {materials.get(w, 'plastic')} wheel grips at mu ~0.3 and "
                            f"has no give. Add a rubber or foam tyre part (name it tire_..., an elastomer material) on "
                            f"its rim.")
        else:
            R, outer = _outer_faces(shapes[grip_part], axis)
            row["outer_radius"] = round(R, 2)
            row["tread_blocks"] = len(outer)
            if surface in TREAD_SURFACES and len(outer) < 6:
                problems.append(f"Tyre on '{w}' is a smooth band ({len(outer)} face at its outer radius) for a "
                                f"'{surface}' surface: cut tread (grooves or blocks across it) so it bites; a slick "
                                f"only suits a clean dry floor or track.")
        if w not in driven:
            touching = [n for n, s in parts if n not in (w, tyre) and _near(s, ws) and _gap_le(s, ws, 0.05)]
            on_bearing = [n for n in touching if "bearing" in n.lower() or "bush" in n.lower()
                          or BEARING_MAT.search(str(materials.get(n, "")))]
            row["bearings"] = on_bearing
            if not on_bearing:
                problems.append(f"Wheel '{w}' is not driven but runs on {touching or 'nothing'} with no bearing or "
                                f"bushing: press two ball bearings into its hub (or a bronze / POM bushing).")
        o, d = axis[0], axis[1]
        wc = ws.bounding_box().center()
        side = 1.0 if (wc - centre).dot(d) >= 0 else -1.0
        out_dir = d * side
        holders = []
        for n, s in parts:
            if n in (w, tyre) or not _near(s, ws):
                continue
            try:
                if not _gap_le(s, ws, 0.05):           # meshed: an exact distance to a lofted body shell took minutes
                    continue
            except Exception:
                continue
            if (s.bounding_box().center() - wc).dot(out_dir) > 0.5:
                holders.append(n)
        row["retained_by"] = holders
        if not holders:
            problems.append(f"Nothing holds wheel '{w}' on: no part touches it on its outboard side. Add a nut, clip or "
                            f"pin outboard of it.")
    out = {"surface": surface, "wheels": rows, "problems": problems, "notes": notes}
    # ---- traction: two axles, the driven one carries a share of the weight -----------------------------------------
    if mass and mass.get("cg") and mass.get("total_g") and driven & set(wheels):
        try:
            cg = bd.Vector(*mass["cg"])
            ax_d = _main_axis(shapes[wheels[0]])[1]
            fwd = bd.Vector(0, 0, 1).cross(ax_d).normalized()
            pos = {w: shapes[w].bounding_box().center().dot(fwd) for w in wheels}
            dw = [w for w in wheels if w in driven]
            xd = sum(pos[w] for w in dw) / len(dw)
            other = [w for w in wheels if w not in driven]
            frac = 1.0
            if other:
                xo = sum(pos[w] for w in other) / len(other)
                frac = max(0.0, min(1.0, (cg.dot(fwd) - xo) / (xd - xo))) if abs(xd - xo) > 1 else 0.5
            fams = [r.get("tire_family", "hard") for r in rows if r["wheel"] in dw]
            mu = min(MU[f].get(surface, MU[f]["mixed"]) for f in fams)
            if surface in TREAD_SURFACES and any(r.get("tread_blocks", 0) < 6 for r in rows if r["wheel"] in dw):
                mu *= 0.6
            g = 9.81
            m = mass["total_g"] / 1000.0
            f_grip = mu * m * g * frac
            out["traction"] = {"mu": round(mu, 2), "driven_load_fraction": round(frac, 2),
                               "grip_N": round(f_grip, 1), "accel_max_mps2": round(f_grip / m, 2)}
            tq = sum(float(d.get("torque_Nm", 0) or 0) * float(d.get("ratio", 1) or 1) for d in drives or [])
            r_w = max((r.get("outer_radius") or 0) for r in rows) / 1000.0
            if tq > 0 and r_w > 0:
                f_drive = tq / r_w
                out["traction"]["drive_N"] = round(f_drive, 1)
                out["traction"]["limited_by"] = "grip (wheelspin at full power)" if f_drive > f_grip else "motor torque"
        except Exception as e:
            notes.append(f"traction not computed: {e}")
    return out


CONNECTOR_WORDS = {"screw", "screws", "bolt", "bolts", "nut", "nuts", "pin", "pins", "kingpin", "rivet", "standoff",
                   "standoffs", "insert", "washer", "clip", "circlip", "strap", "ziptie", "tie", "bearing", "bearings",
                   "bushing", "hub", "key", "dowel", "grub", "setscrew", "stud", "turnbuckle"}
STRUCTURAL_WORDS = {"block", "mount", "plate", "bracket", "housing", "holder", "carrier", "seat", "rod", "arm", "deck",
                    "frame", "box", "case", "post"}


LEADING_WORDS = {"screw", "screws", "bolt", "bolts", "nut", "nuts", "rivet", "standoff", "washer", "clip", "circlip",
                 "strap", "ziptie", "dowel", "grub", "setscrew", "insert"}


class _Conn:
    """a part is a connector when its name starts with a fastener word (screw_post_0) or has a connector word and no
    structural word (axle_pin_l, hub_rl; not bearing_block, kingpin_mount, tie_rod)"""
    @staticmethod
    def search(name):
        seq = [t for t in re.split(r"[^a-z]+", str(name).lower()) if t]
        if seq and seq[0] in LEADING_WORDS:          # screw_post_0, nut_rl, strap_battery
            return True
        toks = set(seq)
        return bool(toks & CONNECTOR_WORDS) and not (toks & STRUCTURAL_WORDS)


CONNECTOR = _Conn()


def attachment_report(parts, joins=None, boards=None, root: Optional[str] = None, joints=None,
                      tol: float = 0.5) -> Optional[Dict]:
    """Is every part held to the rest, not just touching it? Parts join through a connector part that touches both
    (a screw, bolt, pin, standoff, strap, bearing, hub, ...: named so), a declared join (JOINS = [["lid", "box",
    "snap-fit lip"], ...]: glue, press fit, snap, a screw thread, weld, ball link), a catalogue board's mount (boards.py checks its
    holes), or a tyre on its wheel. Starting from the root (the largest part), whatever cannot be reached that way
    is held by nothing. ROOT = "deck" names the chassis (default: the part touching the most others)."""
    names = [n for n, _ in parts]
    if len(names) < 3:
        return None
    shapes = dict(parts)
    touch: Dict[str, set] = {n: set() for n in names}
    boxes = {id(s_): s_.bounding_box() for s_ in shapes.values()}      # once per part, not once per pair (50 s on 130)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if not _near(shapes[a], shapes[b], tol, boxes):
                continue
            try:
                if _gap_le(shapes[a], shapes[b], tol):              # the floating check's contact tolerance
                    touch[a].add(b)
                    touch[b].add(a)
            except Exception:
                pass
    conn = {n for n in names if CONNECTOR.search(n)}
    boards = set(boards or [])
    edges: Dict[str, set] = {n: set() for n in names}

    def link(a, b):
        edges[a].add(b)
        edges[b].add(a)

    for c in conn:                                   # a connector joins everything it touches
        for t in touch[c]:
            link(c, t)
    for b in boards:                                  # a board's mount is checked by boards.py
        for t in touch[b]:
            link(b, t)
    for n in names:                                   # tyres are bonded to their rims
        if re.search(r"tire|tyre", n, re.I):
            for t in touch[n]:
                if "wheel" in t.lower() or "rim" in t.lower():
                    link(n, t)
    for j in joints or []:                            # a declared joint's actuator holds its part (checked by JOINTS)
        if isinstance(j, dict) and j.get("part") in shapes:
            for t in touch[j["part"]]:
                link(j["part"], t)
    for j in joins or []:
        if isinstance(j, (list, tuple)) and len(j) >= 2 and j[0] in shapes and j[1] in shapes:
            link(j[0], j[1])
    root = root if root in shapes else max((n for n in names if n not in conn),
                                           key=lambda n: (len(touch[n]), shapes[n].volume))   # the chassis
    seen, stack = {root}, [root]
    while stack:
        for m in edges[stack.pop()]:
            if m not in seen:
                seen.add(m)
                stack.append(m)
    loose = [n for n in names if n not in seen]
    problems = []
    for n in loose:
        nb = sorted(touch[n])
        problems.append(f"'{n}' is not fastened to anything: it " + (f"only rests against {nb}" if nb else "touches nothing")
                        + ". Screw, bolt, pin or strap it (model the fastener: a part named screw_/bolt_/pin_/...), or "
                        "declare how it is held in JOINS = [['" + n + "', '" + (nb[0] if nb else "part") + "', 'glue | press fit | snap-fit | screw thread | bayonet | weld | ball link | runs on a pin | held by its gear meshes (a floating planet carrier) | grip | removable']].")
    pairs = sorted({tuple(sorted((a, b))) for a in edges for b in edges[a]})
    return {"root": root, "loose": loose, "problems": problems, "edges": [list(p) for p in pairs]}


_VA: Dict[int, list] = {}


def _placed_volume_area(shape):
    """(volume, area) of a shape; a rigidly placed copy of a solid already measured (a MOTION pose turns the same leg
    link to the next angle: its TShape is the one before, only its Location differs) reuses that solid's numbers, as
    a rigid move keeps them: the per-pose rigid-link check spent 11 s of the dog's sweep on exact integrals of the
    same links (Nov 16). Anything else is measured."""
    from OCP.TopLoc import TopLoc_Location
    w = shape.wrapped if hasattr(shape, "wrapped") else shape
    loc = w.Location()
    t = loc.Transformation()
    rigid = abs(t.ScaleFactor() - 1.0) < 1e-12 and not t.IsNegative()
    bare = w.Located(TopLoc_Location()) if rigid else None
    if bare is not None:
        for b_, va in _VA.get(hash(bare), ()):
            if b_.IsSame(bare) and b_.Orientation() == bare.Orientation():
                return va
    va = (float(shape.volume), float(shape.area))
    if bare is not None:
        if len(_VA) > 8192:
            _VA.clear()
        _VA.setdefault(hash(bare), []).append((bare, va))      # (held: the TShape is not freed and reused)
    return va


def integrity_fn(base_parts, edges, flex=(), tol: float = 0.5):
    """A per-pose check for MOTION: a rigid part keeps its shape (volume and area within 0.2 %) and parts held
    together (the fastening graph's edges: screws, pins, ball links, bearings, declared JOINS) stay within tol of each
    other. A program that rebuilds a link at a new length each pose, or lets a linkage come apart, fails here."""
    from pcad import geom_key
    base = dict(base_parts)
    keys = {n: geom_key(s) for n, s in base_parts}
    inv = {}
    flex = set(flex or [])

    def invariants(n):
        if n not in inv:                     # (through the same cache as the poses' copies: a forked pose measures
            inv[n] = _placed_volume_area(base[n])        # a link once, not once for the base and once moved)
        return inv[n]

    def fn(ps):
        cur = dict(ps)
        moved = {n for n, s in ps if n in keys and geom_key(s) != keys[n]}
        if not moved:
            return {}
        out = {}
        bad = []
        for n in sorted(moved - flex):
            v0, a0 = invariants(n)
            try:
                v1, a1 = _placed_volume_area(cur[n])
            except Exception:
                continue
            if abs(v1 - v0) > max(1.0, 2e-3 * abs(v0)) or abs(a1 - a0) > max(1.0, 2e-3 * abs(a0)):
                bad.append({"part": n, "volume": [round(v0, 1), round(v1, 1)], "area": [round(a0, 1), round(a1, 1)]})
        if bad:
            out["deformed"] = bad
        sep = []
        for a, b in edges or []:
            if a in cur and b in cur and (a in moved or b in moved):
                try:
                    if _gap_le(cur[a], cur[b], tol):
                        continue
                    d = float(cur[a].distance_to(cur[b]))
                except Exception:
                    continue
                if d > tol:
                    sep.append({"a": a, "b": b, "gap": round(d, 2)})
        if sep:
            out["separated"] = sep
        return out
    return fn


def _spheres(shape):
    """[(centre, radius, area, convex)] for the spherical faces of a shape (convex: a ball; concave: a socket)"""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    out = []
    for f in shape.faces():
        if f.geom_type != bd.GeomType.SPHERE:
            continue
        try:
            sp = BRepAdaptor_Surface(f.wrapped).Sphere()
            c = sp.Location()
            centre = bd.Vector(c.X(), c.Y(), c.Z())
            p = f.center()
            convex = (p - centre).dot(f.normal_at(p)) > 0
            out.append((centre, sp.Radius(), f.area, convex))
        except Exception:
            pass
    return out


# a ball joint, not a ball carriage / bearing / screw / detent that happens to say "ball"
_BALL_JOINT = re.compile(r"\bball\b(?!\s*-?\s*(carriage|bearing|screw|slide|spline|transfer|detent|plunger|chain|cage)s?\b)", re.I)


def ball_joint_report(parts, joins) -> List[Dict]:
    """A declared ball joint (JOINS method containing "ball") must be one: a ball (convex spherical face) on one part
    and, on the other, a socket (concave spherical face) on the same centre and radius that wraps more than half of
    it, so the joint cannot pull apart. A stick touching a sphere is not a ball joint."""
    shapes = dict(parts)
    out = []
    for j in joins or []:
        if not (isinstance(j, (list, tuple)) and len(j) >= 3 and _BALL_JOINT.search(str(j[2]))):
            continue
        a, b = j[0], j[1]
        if a not in shapes or b not in shapes:
            continue
        ok = False
        best = 0.0
        sa, sb = _spheres(shapes[a]), _spheres(shapes[b])
        for balls, sockets in ((sa, sb), (sb, sa)):
            for c1, r1, _, cx1 in balls:
                if not cx1:
                    continue
                cover = sum(ar for c2, r2, ar, cx2 in sockets
                            if not cx2 and abs(r2 - r1) < 0.15 and (c2 - c1).length < 0.15) / (4 * math.pi * r1 * r1)
                best = max(best, cover)
                ok = ok or cover > 0.5
        row = {"a": a, "b": b, "socket_cover": round(best, 3), "ok": ok}
        if not ok:
            row["problem"] = (f"Ball joint '{a}'-'{b}' is not a ball joint: " +
                              ("no socket on one part wraps a ball on the other" if best == 0 else
                               f"the socket wraps only {best * 100:.0f} % of the ball") +
                              ": a rod end must cup more than half the ball (past its equator) or the link falls off. "
                              "Use pcad.ball_stud + rod_end (+ turnbuckle).")
        out.append(row)
    return out
