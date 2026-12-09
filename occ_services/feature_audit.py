"""
Feature audit: does every hole in a printed part earn its place? Run by an agent, not read by a person.

    from occ_services.feature_audit import audit
    audit(parts, joints=JOINTS, order=ASSEMBLY, bought=PURCHASED) -> [{"part", "kind", "d", "at", "why"}]

Two tests, both on the assembled model:
- Access / clearance holes (larger than M4 clearance): plug the hole and re-run the checks it could serve. It is
  justified if the plug hits another part in the modelled pose (it clears a servo, horn, pin, screw ...), or hits a
  part that moves relative to it anywhere in a joint's range (a swept clearance), or if plugging it blocks a
  screw's driver path in the declared build order (a driver bore). A hole that breaks none of these is flagged:
  nothing in the model needs it.
- Fastener holes (M2-M3 clearance, pilots, inserts): a fastener hole must meet a mating part at one of its ends
  (the part it screws into, or the part whose screw comes through). A hole with air at both ends fastens nothing.

What it cannot see: purposes outside the model (bolts into a robot that is not modelled, a finger ring, a cable path).
Those show up as findings until the program declares them, per hole size, so one excuse cannot cover a different hole:
    FEATURE_PURPOSE = {"torso_mount": [{"d": 4.5, "for": "M4 bolts into the torso"},       # holes of that size
                                       {"at": [0, -8, 14], "for": "cable slot"}],             # the cut at that point
                       "finger": [{"cuts": "all", "for": "fin-ray cells"}]}                 # every window/slot/pocket,
                                                                                            # round ones over 7 mm too
"""

from __future__ import annotations

import os
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from kinematics import _is_fastener, _manifold, _access_holes, _screw_holes, screw_access, sweep_joints

BIG_MIN, BIG_MAX = 4.3, 40.0


def _cyl_mesh(o, d, r, t0, t1, seg: int = 32):
    """Manifold cylinder of radius r along axis (o, d) from t0 to t1."""
    import manifold3d
    L = max(t1 - t0, 0.05)
    c = manifold3d.Manifold.cylinder(L, r, r, seg)
    z = np.array([0, 0, 1.0])
    v = np.cross(z, d)
    sn, cs = np.linalg.norm(v), float(z @ d)
    if sn < 1e-9:
        R = np.eye(3) if cs > 0 else np.diag([1, -1, -1.0])
    else:
        K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]]) / sn
        a = np.arctan2(sn, cs)
        R = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
    return c.transform(np.hstack([R, (o + d * t0)[:, None]]))


def _hull_manifold(shape):
    """the convex hull of a shape's tessellation as a manifold (a cut's plug is a prism: its hull is the plug, or a
    little more), or None"""
    try:
        import manifold3d
        import trimesh
        v, _ = shape.tessellate(0.05, 0.3)
        h = trimesh.Trimesh(np.array([(p.X, p.Y, p.Z) for p in v])).convex_hull
        m = manifold3d.Manifold(manifold3d.Mesh(vert_properties=np.asarray(h.vertices, dtype=np.float32),
                                                tri_verts=np.asarray(h.faces, dtype=np.uint32)))
        return m if m.status() == manifold3d.Error.NoError and not m.is_empty() else None
    except Exception:
        return None


def _hits(probe, mfs: Dict[str, object], skip: Sequence[str], min_vol: float = 0.05) -> List[str]:
    pb = probe.bounding_box()
    out = []
    for n, m in mfs.items():
        if n in skip or m is None:
            continue
        ob = m.bounding_box()
        if any(pb[k] > ob[k + 3] or ob[k] > pb[k + 3] for k in range(3)):
            continue
        if (probe ^ m).volume() >= min_vol:
            out.append(n)
    return out


def audit(parts: List[Tuple[str, object]], joints: Optional[List[Dict]] = None, order: Optional[Sequence] = None,
          bought: Sequence[str] = (), purpose: Optional[Dict[str, List[str]]] = None,
          budget_s: float = 240.0, envelopes: Optional[Dict[str, object]] = None,
          vented: Sequence[str] = ()) -> List[Dict]:
    """envelopes: {label: solid} of room other checks need kept free (a board's plug, view or air path): an opening
    that clears one serves it. vented: parts whose openings are declared vents (THERMAL zone walls)."""
    t_start = time.time()
    purpose = purpose or {}
    env_mfs = {k: _manifold(v) for k, v in (envelopes or {}).items()}
    by_name = dict(parts)
    mfs = {n: _manifold(s) for n, s in parts}
    printed = [n for n, _ in parts if n not in bought and not _is_fastener(n)]
    base_access, base_owners = set(), set()
    probes = None
    env: Dict = {}
    base_swept, base_bad_ = set(), set()             # (the joints' sweep as built: only the joints a part being audited
                                                      #  needs - every joint swept was most of an edit's 99 s, Dec 8)
    def base_bad(rel):
        todo = [j for j in rel if id(j) not in base_swept]
        if todo:
            bj = sweep_joints(parts, todo, budget_s=90.0, fine=False)   # coarse: "does plugging it collide?"
            base_bad_.update(r.get("joint") for r in bj if r.get("ok") is False)
            base_swept.update(id(j) for j in todo)
        return base_bad_
    findings = []

    def sig(b):
        return {(x["part"], tuple(x["at"])) for x in b}

    def serves(name, plug, plug_b) -> bool:
        """Does filling this cavity (plug: its mesh; plug_b: the same as a B-rep solid) break anything?"""
        nonlocal base_access, probes
        import build123d as bd
        if _hits(plug, mfs, skip=[name]):                     # 1. it clears something in the modelled pose
            return True
        if env_mfs and _hits(plug, env_mfs, skip=[]):         # 1b. it clears a plug, view or air path
            return True
        pl_ = []

        def plugged_():                                       # (the part with the opening filled: an OCC boolean -
            if not pl_:                                       #  slow on a lofted shell - made only when a joint or a
                try:                                          #  driver line needs it, Dec 8)
                    pl_.append(by_name[name] + plug_b)
                except Exception:                             # OCC fuse failure: the checks mesh the parts
                    pl_.append(bd.Compound([by_name[name], plug_b]))
            return pl_[0]
        rel = [j for j in joints or [] if _may_meet(j, name, plug, by_name, mfs, env)]
        if rel:                                               # 2. something sweeps through it (a joint's range)
            trial = [(n, plugged_() if n == name else s) for n, s in parts]
            try:
                rep = sweep_joints(trial, rel, budget_s=90.0, focus={name}, fine=False)
            except Exception:
                rep = []
            if any(r.get("ok") is False and r.get("joint") not in base_bad(rel) for r in rep):
                return True
        if probes is None:                                    # 3. a driver path (only if it crosses a driver line)
            probes = _driver_probes(parts, bought)
        owners = {pn for pn, pr in probes if _hits(plug, {"p": pr}, skip=[])}
        if not owners:
            return False
        new_owners = owners - base_owners                     # (the screws as built: only those parts' - the whole
        if new_owners:                                        #  model's every time was the rest of it)
            base_access |= sig(screw_access(parts, skip=list(bought), joints=None, order=order, budget_s=60.0,
                                            only=new_owners))
            base_owners.update(new_owners)
        trial = [(n, (plugged_() if n == name else s)) for n, s in parts]
        acc = screw_access(trial, skip=list(bought), joints=None, order=order, budget_s=60.0, only=owners)
        return bool(sig(acc) - base_access)                   # a screw of those parts lost its driver path

    all_mfs = dict(mfs)

    def opens_out(p0, dirn, r) -> bool:
        """Does a screw hole face the outside of the whole assembly: nothing at all (this part included) along
        ``dirn`` from p0 for 400 mm? A screw hole with nothing behind it that faces out is almost always a mounting
        hole. (Not used for larger holes and cuts: a useless window in an outer wall faces out too; only a
        declaration tells those apart.)"""
        probe = _cyl_mesh(np.asarray(p0, dtype=float), np.asarray(dirn, dtype=float), max(0.4, r * 0.5), 0.5, 400.0)
        return not _hits(probe, all_mfs, skip=[], min_vol=0.05)

    def declared(name, dia=None, at=None, region=None) -> bool:
        for e in purpose.get(name, []):
            if not isinstance(e, dict):
                continue
            if dia is not None and "d" in e and abs(float(e["d"]) - dia) < 0.15:
                return True
            if at is not None and "at" in e and np.linalg.norm(np.subtract(e["at"], at)) < 3.0:
                return True
            if region is not None and "at" in e and _in_box(e["at"], region, 1.0):
                return True                                   # any point inside the cut (its centre, its face...)
            if e.get("cuts") == "all" and (dia is None or dia > 7.0):     # the openings are the part's function (fin-ray
                return True                           # cells, a wheel's round spoke windows); never a screw-sized hole
        return False

    cache = _PartCache(parts, joints, order, bought, purpose, envelopes, vented)
    for name in printed:
        key = cache.key(name)
        hit = cache.get(key)
        STATS["hit" if hit is not None else ("miss" if key else "nokey")] += 1
        if hit is not None:                               # (this part and every part near it as before: its findings
            findings += hit                               #  stand; an edit re-audits only what it reached)
            continue
        mine = []
        shp = by_name[name]
        # ---- access / clearance holes: plug and re-check ----
        for o, d, dia, t0, t1 in _screw_holes(shp, BIG_MIN + 1e-6, BIG_MAX):
            if time.time() - t_start > budget_s:
                findings += mine + [{"part": name, "kind": "budget", "why": "audit time budget exhausted"}]
                return findings
            at = [round(float(x), 1) for x in o + d * (t0 + t1) / 2]
            if t1 - t0 < 0.3 or declared(name, dia=dia, at=at):
                continue                          # a countersink sliver, or declared: serves something outside the model
            import build123d as bd
            plug = _cyl_mesh(o, d, dia / 2 - 0.05, t0 + 0.05, t1 - 0.05)
            plug_b = bd.Solid.make_cylinder(dia / 2 - 0.05, t1 - t0 - 0.1,
                                            bd.Plane(origin=tuple(float(x) for x in o + d * (t0 + 0.05)),
                                                     z_dir=tuple(float(x) for x in d)))
            if not serves(name, plug, plug_b):
                mine.append({"part": name, "kind": "unused hole", "d": round(float(dia), 2), "at": at,
                                 "why": f"Ø{dia:.1f} hole in {name} at {at}: plugging it hits no part (static or swept) "
                                        f"and blocks no screw's driver path. Remove it, or declare its purpose in "
                                        f"FEATURE_PURPOSE (an outside-facing hole may be for something not modelled: "
                                        f"say what)."})
        # ---- windows, slots and pockets: any other opening in a face ----
        for cut in ([] if name in vented else _cut_features(shp)):
            if time.time() - t_start > budget_s:
                findings += mine + [{"part": name, "kind": "budget", "why": "audit time budget exhausted"}]
                return findings
            if declared(name, at=cut["at"], region=cut["plug"].bounding_box()):
                continue
            pm = _manifold(cut["plug"]) or _hull_manifold(cut["plug"])   # a plug that will not mesh closed: its hull
            if pm is None:
                mine.append({"part": name, "kind": "error", "why": f"the {cut['kind']} in {name} at {cut['at']} "
                                 "could not be meshed to test it"})
                continue
            if not serves(name, pm, cut["plug"]):
                sz = " x ".join(f"{v:g}" for v in cut["size"])
                mine.append({"part": name, "kind": "unused cut", "size": cut["size"], "at": cut["at"],
                                 "why": f"{sz} mm {cut['kind']} in {name} at {cut['at']}: filling it hits no part "
                                        f"(static or swept) and blocks no screw's driver path. Remove it, or declare "
                                        f"its purpose (FEATURE_PURPOSE {{'at': {cut['at']}, 'for': ...}})."})
        # ---- fastener holes: something must meet them at one end ----
        for o, d, dia, t0, t1 in _screw_holes(shp):
            at = [round(float(x), 1) for x in o + d * (t0 + t1) / 2]
            if declared(name, dia=dia, at=at):
                continue
            ok = False
            for t_end, sgn in ((t1, 1.0), (t0, -1.0)):
                a = t_end if sgn > 0 else t_end - 6.0
                ring = _cyl_mesh(o, d, dia / 2 + 2.0, a, a + 6.0) - _cyl_mesh(o, d, dia / 2 + 0.3, a - 1, a + 7.0)
                core = _cyl_mesh(o, d, dia / 2 - 0.2, a, a + 6.0)
                if _hits(ring, mfs, skip=[name], min_vol=0.2) or _hits(core, mfs, skip=[name], min_vol=0.05):
                    ok = True
                    break
            if not ok and (opens_out(o + d * t1, d, dia / 2) or opens_out(o + d * t0, -d, dia / 2)):
                mine.append({"part": name, "kind": "mounting hole", "d": round(float(dia), 2), "at": at,
                                 "why": f"Ø{dia:.1f} fastener hole in {name} at {at} faces the outside of the assembly "
                                        f"with nothing modelled on it: a mounting hole? declare it (FEATURE_PURPOSE "
                                        f"{{'d': {dia:.1f}, 'for': 'mount ...'}}) or remove it."})
                continue
            if not ok:
                mine.append({"part": name, "kind": "orphan fastener hole", "d": round(float(dia), 2), "at": at,
                                 "why": f"Ø{dia:.1f} fastener hole in {name} at {at}: no part meets it at either end, so "
                                        f"it fastens nothing. Remove it or add the part it should hold."})
        findings += mine
        cache.put(key, mine)
    return findings



STATS = {"hit": 0, "miss": 0, "nokey": 0}


class _PartCache:
    """each printed part's findings kept by what they depend on: its own geometry, the geometry of every part within
    60 mm of it (the 30 mm driver reach, what a joint sweeps past it), the joints, the order, its declared purposes and
    this module's code. A full round after an edit re-audited every part (95 s on the Microduck, Dec 8); now only the
    parts the edit reached. (A hole's "faces the outside" probe runs 400 mm: a change further off than 60 mm that
    closes or opens that line is not seen until the part or a neighbour changes.)"""
    def __init__(self, parts, joints, order, bought, purpose, envelopes, vented):
        import inspect
        import re
        self.ic = None
        try:
            import incr_cache as ic
            if not ic.enabled():
                return
            r = lambda v: re.sub(r" at 0x[0-9a-fA-F]+", "", repr(v))
            self.base = (inspect.getsource(sys.modules[__name__]), r(joints), r(order), r(sorted(map(str, bought))),
                         r(sorted((envelopes or {}).keys())))
            self.purpose, self.vented = purpose or {}, set(vented or ())
            self.keys = {n: ic.strong_key(s) for n, s in parts}
            from pcad import cached_bbox
            self.boxes = {n: cached_bbox(s) for n, s in parts}
            self.ic = ic
        except Exception:
            self.ic = None

    def key(self, name):
        if self.ic is None:
            return None
        try:
            b, g = self.boxes[name], 60.0
            near = sorted((n, k) for n, k in self.keys.items() if n != name and not (
                self.boxes[n].max.X < b.min.X - g or self.boxes[n].min.X > b.max.X + g or
                self.boxes[n].max.Y < b.min.Y - g or self.boxes[n].min.Y > b.max.Y + g or
                self.boxes[n].max.Z < b.min.Z - g or self.boxes[n].min.Z > b.max.Z + g))
            return self.ic.digest("feature_audit_part", self.base, name, self.keys[name], near,
                                  repr(self.purpose.get(name)), name in self.vented)
        except Exception:
            return None

    def get(self, key):
        return self.ic.get_json("feature_audit_part", key) if key and self.ic else None

    def put(self, key, value):
        if key and self.ic:
            try:
                self.ic.put_json("feature_audit_part", key, value)
            except Exception:
                pass


def _driver_probes(parts, bought, reach: float = 30.0) -> List[Tuple[str, object]]:
    """The straight driver paths screw_access tests: (holed part, a thin cylinder out of one end of a screw hole)."""
    out = []
    for n, shp in parts:
        if n in bought or _is_fastener(n):
            continue
        for o, d, dia, t0, t1 in _access_holes(shp):
            out.append((n, _cyl_mesh(o, d, dia * 0.42, t1 + 0.4, t1 + 0.4 + reach)))
            out.append((n, _cyl_mesh(o, d, dia * 0.42, t0 - 0.4 - reach, t0 - 0.4)))
    return out


def _joint_names(j: Dict):
    p = j.get("part")
    ns = set([p] if isinstance(p, str) else (p or [])) | set(j.get("carry") or [])
    return ns


def _may_meet(j: Dict, host: str, plug, by_name, mfs, env) -> bool:
    """Cheap bound: can any part moving relative to `host` in joint j reach the plug? Revolute joints compare the
    radial and axial ranges about the axis (a rotation keeps both); slides compare boxes swept along the slide.
    Joints with coupled parts are always swept."""
    from kinematics import _resolve_axis
    if j.get("coupled"):
        return True
    G = _joint_names(j)
    if not G <= set(by_name):
        return True
    other = [n for n in by_name if n not in G] if host in G else sorted(G)     # the side moving relative to host
    a0, a1 = [float(x) for x in j.get("range", [0, 90])]
    pv = np.asarray(plug.to_mesh().vert_properties)[:, :3]
    if j.get("type", "revolute") == "slide":
        d = np.asarray(j.get("direction", [1, 0, 0]), dtype=float)
        d = d / np.linalg.norm(d)
        lo, hi = pv.min(0), pv.max(0)
        for n in other:
            m = mfs.get(n)
            if m is None:
                return True
            b = np.asarray(m.bounding_box(), dtype=float)
            blo, bhi = b[:3], b[3:]
            ends = [blo + d * a0, bhi + d * a0, blo + d * a1, bhi + d * a1]
            slo, shi = np.min(ends, 0), np.max(ends, 0)
            if np.all(slo <= hi + 0.1) and np.all(lo <= shi + 0.1):
                return True
        return False
    key = ("ax", id(j))
    if key not in env:
        try:
            env[key] = _resolve_axis(j, by_name, sorted(G))
        except Exception:
            env[key] = None
    if env[key] is None:
        return True
    p, d = env[key]

    def ranges(v, pad):
        w = v - p
        a = w @ d
        r = np.linalg.norm(w - np.outer(a, d), axis=1)
        return max(0.0, r.min() - pad), r.max() + pad, a.min() - pad, a.max() + pad
    pr0, pr1, pa0, pa1 = ranges(pv, 0.6)
    for n in other:
        m = mfs.get(n)
        if m is None:
            return True
        ck = ("rng", id(j), n)
        if ck not in env:
            mesh = m.to_mesh()
            v = np.asarray(mesh.vert_properties)[:, :3]
            t = np.asarray(mesh.tri_verts)
            edge = float(np.max(np.linalg.norm(v[t[:, 0]] - v[t[:, 1]], axis=1))) if len(t) else 0.0
            env[ck] = ranges(v, 0.0)[:2] + ranges(v, 0.0)[2:] + (edge,)
        r0, r1, q0, q1, edge = env[ck]
        r0 = max(0.0, r0 - edge)                     # a facet can pass closer to the axis than its corners
        if r0 <= pr1 and pr0 <= r1 and q0 <= pa1 and pa0 <= q1:
            return True
    return False


def _cut_features(shape, max_depth: float = 20.0) -> List[Dict]:
    """Non-round openings (windows, slots, pockets): inner loops of planar faces whose inside is empty just below the
    face (a boss footprint is also an inner loop, but has material there). Each comes with a plug solid: the loop
    extruded into the part by the smaller of the wall thickness beside it and the cavity depth, minus the part."""
    import build123d as bd
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.gp import gp_Pnt
    from OCP.TopAbs import TopAbs_IN
    clf = BRepClass3d_SolidClassifier(shape.wrapped)

    def solid_at(p) -> bool:
        clf.Perform(gp_Pnt(float(p[0]), float(p[1]), float(p[2])), 1e-4)
        return clf.State() == TopAbs_IN

    def run(p, d, want: bool, step: float = 0.25) -> float:
        """Distance from p along d until solid_at == want (max_depth if never): 1 mm steps, then the last one in
        ``step`` (the same answer to a step; a quarter of the classifier calls, which were most of an audit)"""
        t = 1.0
        while t < max_depth:
            if solid_at(p + d * t) == want:
                u = t - 1.0 + step
                while u < t and solid_at(p + d * u) != want:
                    u += step
                return min(u, t)
            t += 1.0
        return max_depth
    out = []
    for f in shape.faces():
        if f.geom_type != bd.GeomType.PLANE:
            continue
        for w in f.inner_wires():
            es = w.edges()
            if all(e.geom_type == bd.GeomType.CIRCLE for e in es) and len({round(e.radius, 2) for e in es}) == 1:
                continue                                      # a round hole: audited as a hole
            try:
                wf = bd.Face(w)
            except Exception:
                continue
            c = wf.center()
            n = f.normal_at(c)
            nv = np.array([n.X, n.Y, n.Z])
            cp = np.array([c.X, c.Y, c.Z])
            if solid_at(cp - nv * 0.3):
                continue                                      # material below: a boss footprint, not an opening
            if any(_in_box(cp, o["plug"].bounding_box(), 0.6) for o in out):
                continue                                      # the far end of an opening already found
            # wall thickness just outside the loop, and cavity depth inside it
            bb = w.bounding_box()
            probe = None
            for v in w.vertices()[:8]:
                q = np.array([v.X, v.Y, v.Z])
                r = q - cp
                r = r - nv * (r @ nv)
                if np.linalg.norm(r) < 1e-6:
                    continue
                q = q + r / np.linalg.norm(r) * 0.8 - nv * 0.05
                if solid_at(q):
                    probe = q
                    break
            wall = run(probe, -nv, False) if probe is not None else 4.0
            depth = run(cp - nv * 0.3, -nv, True) + 0.3
            dd = max(0.3, min(wall, depth))
            try:
                plug = bd.extrude(wf, amount=dd - 0.05, dir=tuple(-nv))
                pb = plug.bounding_box()                      # (empty inside, the usual case: the part need not be cut
                pts = [cp - nv * (dd / 2)] + [np.array([pb.min.X, pb.min.Y, pb.min.Z]) * (1 - a) +   # out of it -
                       np.array([pb.max.X, pb.max.Y, pb.max.Z]) * a for a in (0.25, 0.5, 0.75)]   # a boolean with
                if any(solid_at(q) for q in pts):             # the whole part per opening was most of the audit)
                    plug = plug - shape
                if plug.volume < 1.0:
                    continue
            except Exception:
                continue
            sz = sorted([round(v, 1) for v in (bb.size.X, bb.size.Y, bb.size.Z)], reverse=True)[:2] + [round(dd, 1)]
            kind = "pocket" if depth < wall - 0.2 else ("slot" if sz[0] > 2.5 * max(sz[1], 1e-6) else "window")
            out.append({"at": [round(float(x), 1) for x in cp], "size": sz, "kind": kind, "plug": plug,
                        "n": [float(x) for x in nv]})
    return out


def _in_box(p, bb, pad: float) -> bool:
    return (bb.min.X - pad <= p[0] <= bb.max.X + pad and bb.min.Y - pad <= p[1] <= bb.max.Y + pad
            and bb.min.Z - pad <= p[2] <= bb.max.Z + pad)
