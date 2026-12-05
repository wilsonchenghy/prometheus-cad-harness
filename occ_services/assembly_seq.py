"""
Assembly sequence: can the parts be put together by straight moves, one at a time or in small groups?

Found backwards, as a disassembly: repeatedly take out a part that translates free along one of the six axis
directions, or failing those along its own principal axes (a dowel square to an arm link at 55 deg, the link's tube
along it: a mechanism's parts are built in their links' frames, not the world's), without hitting what is left (swept in steps like boards._removal: an overlap over OVERLAP_MM3 is a hit,
parts that only touch are fine); when no single part comes out, a slab of parts (every part on one side of a split
of the centres along an axis) that slides off the rest together: a group that must go in at once, glued / clamped
in one go (a chair's side frame sliding off the cross aprons' dowels). Screws, nuts, bolts and washers come out
first (along their own axis; they are the knock-down hardware this check asks for). The reverse is the build order.
"""
from __future__ import annotations

import math
import time
from typing import Dict, List, Sequence

import numpy as np

OVERLAP_MM3 = 1.0
OVERLAP_SHARE = 0.002             # (or this share of the smaller part: a servo's faceted boss grazing its holder's
                                  #  slot, ~10 mm3 over 38 mm, is meshing, not a jam; a dowel's first 0.5 mm is far more)
PAD = 0.05                       # bounding boxes closer than this into each other only touch
FASTENER_PREFIX = ("screw", "nut", "bolt", "washer", "standoff")   # (threaded hardware: it goes in by turning)
# +z first: the part on top comes off first (it goes on last)
DIRS = [(2, 1), (0, 1), (0, -1), (1, 1), (1, -1), (2, -1)]


def _frame(shapes, box, root=None):
    """the design's own axes when it is built tilted (from the root part's largest flat faces: ``root`` its index, the
    program's ROOT; else the biggest part by its own volume), as rows of a rotation taking them onto x, y, z; None when they
    are the world's (within 1 deg). The root first: an arm posed reaching out has a link bigger than its
    base, and the link's tilted axes made every straight move of the base's parts run askew (a desk arm, Dec 5)"""
    try:
        def _vol(k):                               # by the part's own volume, not its box: a tilted cradle on a flat
            try:                                   # base has the bigger box and would tilt the whole design's frame
                return float(shapes[k].volume)     # (the phone stand's ballast plates then read as stuck)
            except Exception:                      # noqa: BLE001
                return float(np.prod(box[k][1] - box[k][0]))
        big = shapes[root if root is not None else int(np.argmax([_vol(k) for k in range(len(shapes))]))]
        fs = sorted((f for f in big.faces() if f.geom_type in ("PLANE", "Plane") or str(f.geom_type).endswith("PLANE")),
                    key=lambda f: -f.area)
        n1 = np.array(tuple(fs[0].normal_at()))
        n2 = next(np.array(tuple(f.normal_at())) for f in fs[1:] if abs(np.dot(tuple(f.normal_at()), n1)) < 0.05)
    except Exception:
        return None
    n1, n2 = n1 / np.linalg.norm(n1), n2 / np.linalg.norm(n2)
    R = np.array([n2, np.cross(n1, n2), n1])
    if all(np.max(np.abs(r)) > math.cos(math.radians(1.0)) for r in R):
        return None
    return R


def sequence(parts: Dict[str, object], budget_s: float = 20.0, max_tests: int = 20000, give=(), root=None,
             groups=()) -> Dict:
    """give: pairs of parts that may pass each other on the way in (a snap-fit's clips, a press fit: they deform);
    root: the part the design is built on (ROOT): its axes are the moves' axes; groups: the bench sub-assemblies the
    program declares (ASSEMBLY's nested lists, first part first): parts still locked together at the end that all
    belong to one are put together on the bench, in that group's own frame (its first part's axes), not the world's:
    a servo slides into the holder of a link posed at 35 deg along the link, as it is built"""
    from kinematics import _manifold
    from pcad import cached_bbox
    names = [n for n in parts if not n.lower().startswith(FASTENER_PREFIX)]
    shapes = [parts[n] for n in names]
    box = []
    for s in shapes:
        b = cached_bbox(s)
        box.append((np.array([b.min.X, b.min.Y, b.min.Z]), np.array([b.max.X, b.max.Y, b.max.Z])))
    mesh = [_manifold(s) for s in shapes]
    R = _frame(shapes, box, names.index(root) if root in names else None)                     # (a design built tilted, a macropad at its typing angle: its own axes)
    if R is not None and all(m is not None for m in mesh):
        mesh = [m.transform([list(R[k]) + [0.0] for k in range(3)]) for m in mesh]
        box = [(np.array(m.bounding_box()[:3]), np.array(m.bounding_box()[3:])) for m in mesh]
    lo, hi = np.array([b[0] for b in box]), np.array([b[1] for b in box])
    centre = (lo + hi) / 2
    t_end, tests, rest0 = time.monotonic() + budget_s, [0], {}

    def vol(i, j, v) -> float:
        tests[0] += 1
        if mesh[i] is not None and mesh[j] is not None:
            return (mesh[i].translate(list(v)) ^ mesh[j]).volume()
        import build123d as bd
        from kinematics import _overlap        # (no closed mesh: the exact boolean)
        return _overlap(shapes[i].moved(bd.Location(tuple(v))), shapes[j])

    flex = {frozenset(p) for p in give}
    tol = {}
    size = [m.volume() if m is not None else float(np.prod(b[1] - b[0])) for m, b in zip(mesh, box)]

    def hit(i, j, v) -> bool:                  # (over the overlap at rest: a faceted dowel in a faceted hole)
        if frozenset((names[i], names[j])) in flex:
            return False
        if (i, j) not in rest0:
            apart = any(lo[i][k] + PAD > hi[j][k] or lo[j][k] + PAD > hi[i][k] for k in range(3))
            rest0[(i, j)] = 0.0 if apart else vol(i, j, (0, 0, 0))
        if (i, j) not in tol:
            tol[(i, j)] = max(OVERLAP_MM3, OVERLAP_SHARE * min(size[i], size[j]))
        return vol(i, j, v) > rest0[(i, j)] + tol[(i, j)]

    def blocker(group, a, s, rest):
        """the first part of rest the group hits sliding along axis a, sign s (None: it comes out)"""
        todo = []
        for i in group:
            for j in rest:
                # the distances over which i's box, moved, overlaps j's box along a (and they overlap across a)
                if any(lo[i][k] + PAD > hi[j][k] or lo[j][k] + PAD > hi[i][k] for k in range(3) if k != a):
                    continue
                d0 = (lo[j][a] - hi[i][a]) if s > 0 else (lo[i][a] - hi[j][a])
                d1 = (hi[j][a] - lo[i][a]) if s > 0 else (hi[i][a] - lo[j][a])
                d0, d1 = max(d0 + PAD, 0.0), d1 - PAD
                if d1 <= d0:
                    continue
                thin = max(1.0, 0.8 * min(hi[i][a] - lo[i][a], hi[j][a] - lo[j][a]))
                # ponytail: fixed samples (thin over a long sweep skips some), exact swept volume if that bites
                ds = sorted({min(d0 + 0.5, d1), *np.linspace(d0, d1, int(min(8, max(2, (d1 - d0) / thin))) + 1)[1:]})
                todo += [(r, d0, i, j, d) for r, d in enumerate(ds)]
        for _, _, i, j, d in sorted(todo, key=lambda t: t[:2]):  # every pair's first move first: an engaged peg
            v = np.zeros(3)                                       # shows on the first 0.5 mm
            v[a] = s * d
            if hit(i, j, v):
                return j
            if time.monotonic() > t_end or tests[0] > max_tests:
                raise TimeoutError
        return None

    own_axes: Dict[int, list] = {}

    def own_dirs(i):
        """the part's own principal axes (both senses) that are not world axes: a pin, a tube, a link built tilted"""
        if i not in own_axes:
            vs = []
            try:
                pp = shapes[i].principal_properties
                ms = [float(m) for _, m in pp]
                for k_, (ax, m) in enumerate(pp):
                    if any(abs(m - ms[o]) <= 0.05 * max(ms) for o in range(3) if o != k_):
                        continue                          # (two equal moments: that axis is arbitrary, a square
                    v = np.array(tuple(ax), float)        #  post's in-plane axes; only a well-defined axis counts)
                    v /= np.linalg.norm(v)
                    if R is not None:
                        v = R @ v
                    if np.max(np.abs(v)) > math.cos(math.radians(1.0)):
                        continue                          # (a world axis: DIRS tried it)
                    vs += [v, -v]
            except Exception:                             # noqa: BLE001
                vs = []
            own_axes[i] = vs
        return own_axes[i]

    def blocker_v(group, v, rest):
        """blocker() along any unit vector v: sampled moves to where the boxes are surely apart"""
        todo = []
        av = np.abs(v)
        for i in group:
            for j in rest:
                D = float(np.linalg.norm(hi[i] - lo[i]) + np.linalg.norm(hi[j] - lo[j])) + PAD
                slo, shi = np.minimum(lo[i], lo[i] + v * D), np.maximum(hi[i], hi[i] + v * D)
                if any(slo[k] + PAD > hi[j][k] or lo[j][k] + PAD > shi[k] for k in range(3)):
                    continue                              # its sweep's box misses j's
                thin = max(1.0, 0.8 * min(float(av @ (hi[i] - lo[i])), float(av @ (hi[j] - lo[j]))))
                ds = sorted({0.5, *np.linspace(0.0, D, int(min(12, max(2, D / thin))) + 1)[1:]})
                todo += [(r, i, j, d) for r, d in enumerate(ds)]
        for _, i, j, d in sorted(todo, key=lambda t: t[0]):
            if hit(i, j, v * d):
                return j
            if time.monotonic() > t_end or tests[0] > max_tests:
                raise TimeoutError
        return None

    left, out, seen = set(range(len(names))), [], {}
    timed_out = False
    try:
        while len(left) > 1:
            found = None
            for i in sorted(left, key=lambda k: -hi[k][2]):
                for a, s in DIRS:
                    b = seen.get((i, a, s))
                    if b is not None and b in left:
                        continue                         # still blocked by the same part
                    b = blocker([i], a, s, [j for j in left if j != i])
                    if b is None:
                        found = [i]
                        break
                    seen[(i, a, s)] = b
                if not found:                            # its own axes (a pin square to a tilted link)
                    for k, v in enumerate(own_dirs(i)):
                        b = seen.get((i, "own", k))
                        if b is not None and b in left:
                            continue
                        b = blocker_v([i], v, [j for j in left if j != i])
                        if b is None:
                            found = [i]
                            break
                        seen[(i, "own", k)] = b
                if found:
                    break
            if not found:                                # slabs, smallest first (a slab and its complement are the
                cands = []                               # same move, so only the smaller side is tried)
                for a in range(3):
                    order = sorted(left, key=lambda k: centre[k][a])
                    for k in range(2, len(order) - 1):
                        g, s = (order[:k], -1) if k <= len(order) - k else (order[k:], 1)
                        cands.append((len(g), a, s, g))
                for _, a, s, g in sorted(cands, key=lambda c: c[0]):
                    gs = set(g)
                    if blocker(g, a, s, [j for j in left if j not in gs]) is None:
                        found = g
                        break
            if not found:
                break
            out.append(found)
            left -= set(found)
    except TimeoutError:
        timed_out = True
    stuck = sorted(names[i] for i in left) if len(left) > 1 and not timed_out else []
    if stuck:
        for g in groups:                                 # a declared bench sub-assembly: checked again on its own
            members = [n for n in g if n in parts]
            if set(stuck) <= set(members) and len(members) < len(names):
                for r in [m for m in members if m in stuck] + [m for m in members if m not in stuck]:
                    # (in the frame of each of its parts in turn: a servo slides into a link's holder along the
                    #  servo's own axes, which a tapered beam's largest flat face misses by its taper)
                    sub = sequence({n: parts[n] for n in members}, budget_s=max(1.0, t_end - time.monotonic()),
                                   max_tests=max(1, max_tests - tests[0]), give=give, root=r)
                    if not sub["stuck"] and not sub["timed_out"]:
                        stuck = []
                        break
                if not stuck:
                    break
    if len(left) == 1:
        out.append(sorted(left))
    build = [names[g[0]] if len(g) == 1 else sorted(names[i] for i in g) for g in reversed(out)]
    if len(left) > 1:
        build.insert(0, sorted(names[i] for i in left))
    return {"order": build, "glue_ups": [sorted(names[i] for i in g) for g in reversed(out) if len(g) > 1],
            "stuck": stuck, "steps": len(build), "timed_out": timed_out, "tests": tests[0]}
