"""
Wearer fit for armour and other worn shells: what touches the wearer, where there is room for a drive, and whether a
moving part clears everything over its swing - in seconds to a few minutes, without the full tier (its MOTION check
ran out of time on the helmet, ~20 min).

    python -m cad_bench.wearfit program.py --wearer=wearer_head                 # every part against the wearer
    python -m cad_bench.wearfit program.py --wearer=wearer_head --room=y --x=-100:120:10 --z=1520:1810:10
    python -m cad_bench.wearfit program.py --moving=FACE_MOVING --pose=up --angles=0,25,50,75,95
    python -m cad_bench.wearfit program.py --pairs=servo_l:crown_top,cap_l:crown_top          # exact, with where
    python -m cad_bench.wearfit program.py --poses='[{"CHEST_OPEN": 0}, {"CHEST_OPEN": 17.5}, {"CHEST_OPEN": 35}]'

  overlaps : each part's exact overlap with the wearer (cm3) and where (the pieces' boxes) - a liner 1-3 mm into the
             cheeks shows as four pieces at the cheekbones.
  room     : a table of the free distance from the wearer's surface out to the first fixed shell along an axis, over a
             grid in the other two (Oct 15, the helmet refit: 7 mm beside the temple, 44-69 mm 25 mm higher under the
             crown - the pivot moved there and the servo fitted). '.' = no shell that way (an opening, a moving part).
  swing    : the moving parts turned by the program's own pose function (``pose(shape, angle)``) at each angle against
             every other part, by mesh with the exact B-rep for parts that will not mesh; pairs in JOINS are skipped.
  pairs    : exact overlap volumes and the boxes of the pieces, for named pairs.
  poses    : the program re-run at each pose (its literals set): what moved is found by itself (rigid transforms vs
             the first pose), grouped, and checked against the rest - no pose function needed (pose_check).

Lessons this came from (the Mk VII helmet, docs/handoff/iron_man.md "Wearer fit"): anchor a worn shell on the wearer, not on
the next shell (a helmet scaled about the chest's neck ring sank 45 mm onto the head); map the room before placing a
drive (a coaxial servo needs its whole case height beside the axis); a part grown about its centre is not always a
padding room (the cheeks, square to the growth, stayed inside the liner - cut by the wearer itself too).
"""
from __future__ import annotations

import math
import runpy
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))


def load(program: str) -> dict:
    """the program's namespace (its own directory on the path, as the harness runs it)"""
    sys.path.insert(0, str(Path(program).resolve().parent))
    return runpy.run_path(program)


def _boxes(shape):
    if shape is None:
        return []
    out = []
    for s in (shape.solids() if hasattr(shape, "solids") else [shape]):
        b = s.bounding_box()
        out.append((round(float(s.volume), 1), [round(v, 1) for v in (b.min.X, b.max.X, b.min.Y, b.max.Y, b.min.Z, b.max.Z)]))
    return out


def exact_pair(a, b):
    """(volume mm3, [(piece volume, [x0, x1, y0, y1, z0, z1])...]) of a & b"""
    x = a & b
    if x is None:
        return 0.0, []
    v = float(x.volume)
    return (v, _boxes(x)) if v > 1e-3 else (0.0, [])


def overlaps(parts: dict, wearer: str, min_mm3: float = 0.5, skip=()):
    """[(name, mm3, pieces)] of every part overlapping the wearer (bounding boxes first)"""
    W = parts[wearer]
    wb = W.bounding_box()
    out = []
    for n, s in parts.items():
        if n == wearer or n in skip:
            continue
        b = s.bounding_box()
        if b.max.X < wb.min.X or b.min.X > wb.max.X or b.max.Y < wb.min.Y or b.min.Y > wb.max.Y or \
                b.max.Z < wb.min.Z or b.min.Z > wb.max.Z:
            continue
        try:
            v, pcs = exact_pair(s, W)
        except Exception:                                    # noqa: BLE001
            continue
        if v > min_mm3:
            out.append((n, v, pcs))
    return sorted(out, key=lambda r: -r[1])


def _mesh(shape):
    """the shape's mesh; a face no mesher will triangulate at the usual tolerance (a sliver B-spline face a lap left,
    Oct 16) is retried finer, then healed (ShapeFix) - one bad face failed every check that reads meshes"""
    import trimesh
    for tol in ((0.4, 0.3), (0.1, 0.1), (0.05, 0.05)):
        try:
            v, f = shape.tessellate(*tol)
            break
        except AttributeError:
            continue
    else:
        # face by face, the faces no mesher will triangulate left out (slivers; reported)
        ms, bad = [], []
        for i, fc in enumerate(shape.faces()):
            try:
                v_, f_ = fc.tessellate(0.4, 0.3)
                if len(f_):
                    ms.append(trimesh.Trimesh(np.array([[p.X, p.Y, p.Z] for p in v_]), np.array(f_)))
            except AttributeError:
                bad.append(round(fc.area, 2))
        print(f"wearfit._mesh: {len(bad)} face(s) not meshed, left out (mm2: {bad[:5]})", flush=True)
        return trimesh.util.concatenate(ms)
    return trimesh.Trimesh(np.array([[p.X, p.Y, p.Z] for p in v]), np.array(f))


def room(parts: dict, wearer: str, fixed, axis: str = "y", u=np.arange(-100, 121, 10.0), w=np.arange(1520, 1811, 10.0),
         origin: float = 0.0):
    """{w: [free mm per u]} along +axis from the wearer's outermost surface to the first fixed shell beyond it; the
    other two axes are (u, w) in x, y, z order with ``axis`` left out (y: u = x, w = z)"""
    import trimesh
    ax = "xyz".index(axis)
    others = [i for i in range(3) if i != ax]
    H = _mesh(parts[wearer])
    S = trimesh.util.concatenate([_mesh(parts[n]) for n in fixed])
    d = np.zeros(3)
    d[ax] = 1.0
    table = {}
    for wv in w:
        row = []
        for uv in u:
            o = np.zeros(3)
            o[others[0]], o[others[1]], o[ax] = uv, wv, origin
            hh = H.ray.intersects_location(o[None], d[None])[0]
            yh = hh[:, ax].max() if len(hh) else origin
            o2 = o.copy()
            o2[ax] = yh + 0.1
            sh = S.ray.intersects_location(o2[None], d[None])[0]
            row.append(float(sh[:, ax].min() - yh) if len(sh) else math.nan)
        table[float(wv)] = row
    return table


def swing(parts: dict, moving, pose, angles, joins=(), min_mm3: float = 20.0, skip_prefix=()):
    """{angle: [(a, b, mm3)]}: the moving parts at each angle against the rest (mesh; exact for parts that will not
    mesh), less pairs in ``joins``"""
    from kinematics import mesh_interference
    J = {frozenset((j[0], j[1])) for j in joins}
    mov = set(moving)
    fixed = [(n, s) for n, s in parts.items() if n not in mov and not n.startswith(tuple(skip_prefix))]
    out = {}
    for a in angles:
        poses = [(n, pose(parts[n], a)) for n in mov if n in parts] + fixed
        hits = [r for r in mesh_interference(poses, focus=mov) if frozenset((r["a"], r["b"])) not in J and r["volume"] > min_mm3]
        out[a] = [(r["a"], r["b"], round(r["volume"])) for r in hits]
    return out


def pose_check(path: str, poses, extra: dict = None, min_mm3: float = 20.0, tol: float = 0.05):
    """{pose index: [(a, b, mm3, flags)]} for a program re-run at each pose (``poses``: [{LITERAL: value}], the first
    the closed one): the parts that moved are found by comparing with the first pose (moved = a rigid transform
    other than identity, or a changed shape), grouped by their transform, and checked against everything else -
    pairs inside one rigid group are skipped after the first pose (they move together); JOINS pairs are skipped.
    ``extra``: {name: shape} added at every pose (a wearer the program does not carry). The chest's and the legs'
    doors (Oct 15) were checked this way."""
    import itertools
    from kinematics import mesh_interference
    from posing import rigid, run_posed
    base, out = None, {}
    for i, pose in enumerate(poses):
        g = run_posed(path, pose)
        P = dict(g["parts"])
        P.update(extra or {})
        J = {frozenset((j[0], j[1])) for j in (g.get("JOINS") or [])}
        if base is None:
            base = P
            focus, skip = None, set()
        else:
            groups, focus = {}, set()
            for n, sh in P.items():
                b0 = base.get(n)
                if b0 is None:
                    focus.add(n)
                    continue
                M = rigid(b0, sh, tol)
                if M is None:
                    focus.add(n)
                    groups.setdefault(("shape", n), set()).add(n)
                elif np.abs(M - np.eye(4)).max() > 1e-3:
                    focus.add(n)
                    groups.setdefault(tuple(np.round(M, 3).ravel()), set()).add(n)
            skip = {frozenset(p) for G in groups.values() for p in itertools.combinations(sorted(G), 2)}
        hits = mesh_interference(list(P.items()), focus=focus, skip=skip)
        out[i] = [(r["a"], r["b"], round(r["volume"]), "unreliable" if r.get("unreliable") else "")
                  for r in hits if frozenset((r["a"], r["b"])) not in J and r["volume"] > min_mm3]
    return out


def outside(parts: dict, shell, inner, centre, tol: float = 0.5, step: float = 1.5, fill: int = 4):
    """{part: (fraction of its mesh vertices beyond the shell, the farthest one's distance out mm)} for the parts
    ``inner`` that must stay hidden inside the shell ``shell`` (names), by the shell's outer radius about ``centre``
    on a grid of directions (``step`` deg; seams and bores filled from the ``fill`` cells round them, so a ray out
    through a gap does not read as "no shell"). A part wholly outside the shell overlaps nothing, so the overlap
    checks pass it (Oct 15: the faceplate's servos and horns stood out of the dome's upper sides - "spikes" - after a
    check had called the helmet clear)."""
    import trimesh
    from scipy.ndimage import maximum_filter
    S = trimesh.util.concatenate([_mesh(parts[n]) for n in shell])
    C = np.asarray(centre, float)
    az = np.radians(np.arange(-180.0, 180.0, step))
    el = np.radians(np.arange(-89.0, 89.01, step))
    A, E = np.meshgrid(az, el, indexing="ij")
    U = np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1).reshape(-1, 3)
    loc, idx, _ = S.ray.intersects_location(np.tile(C, (len(U), 1)), U, multiple_hits=True)
    R = np.zeros(len(U))
    if len(idx):
        np.maximum.at(R, idx, np.linalg.norm(loc - C, axis=1))
    R = maximum_filter(R.reshape(A.shape), size=2 * fill + 1, mode="wrap")
    out = {}
    for n in inner:
        if n not in parts:
            continue
        V = np.asarray(_mesh(parts[n]).vertices)
        d = V - C
        r = np.linalg.norm(d, axis=1)
        a = np.arctan2(d[:, 1], d[:, 0])
        e = np.arcsin(np.clip(d[:, 2] / r, -1, 1))
        ia = np.clip(np.round((a - az[0]) / np.radians(step)).astype(int), 0, len(az) - 1)
        ie = np.clip(np.round((e - el[0]) / np.radians(step)).astype(int), 0, len(el) - 1)
        beyond = r - R[ia, ie]
        bad = beyond > tol
        out[n] = (float(bad.mean()), float(beyond.max()) if bad.any() else 0.0)
    return out


def _rng(s, d):
    if not s:
        return d
    a, b, st = (float(x) for x in s.split(":"))
    return np.arange(a, b + 1e-9, st)


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    opt = lambda k, d=None: next((a.split("=", 1)[1] for a in argv if a.startswith(f"--{k}=")), d)
    prog = next(a for a in argv if not a.startswith("--"))
    g = load(prog)
    P = g["parts"]
    joins = g.get("JOINS") or []
    wearer = opt("wearer")
    if opt("poses"):                                   # --poses='[{"CHEST_OPEN": 0}, {"CHEST_OPEN": 35}]'
        import json
        for i, hits in pose_check(prog, json.loads(opt("poses"))).items():
            print(f"pose {i}:", hits or "clear", flush=True)
        return 0
    if opt("pairs"):
        for pr in opt("pairs").split(","):
            a, b = pr.split(":")
            v, pcs = exact_pair(P[a], P[b])
            print(f"{a} x {b}: {v:.1f} mm3", *(f"\n   {pv} mm3 at {bx}" for pv, bx in pcs))
    if opt("moving"):
        mv = g[opt("moving")] if opt("moving") in g else opt("moving").split("+")
        pose = g[opt("pose", "pose")]
        angles = [float(a) for a in opt("angles", "0,25,50,75,95").split(",")]
        for a, hits in swing(P, mv, pose, angles, joins).items():
            print(f"{a:g} deg:", hits or "clear", flush=True)
    if wearer and opt("room"):
        ax = opt("room")
        mov = set(g.get(opt("moving"), []) if opt("moving") else [])
        fixed = [n for n in P if n != wearer and n not in mov and not n.startswith(("wearer", "liner"))]
        u, w = _rng(opt("x"), np.arange(-100, 121, 10.0)), _rng(opt("z"), np.arange(1520, 1811, 10.0))
        t = room(P, wearer, fixed, ax, u, w)
        print(f"free mm along +{ax} from {wearer} to the fixed shell; cols", [int(x) for x in u])
        for wv in sorted(t, reverse=True):
            print(int(wv), " ".join("  ." if math.isnan(r) else f"{r:3.0f}" for r in t[wv]))
    elif wearer:
        for n, v, pcs in overlaps(P, wearer):
            print(f"{n:20s} {v / 1000:7.2f} cm3", *(f"\n   {pv} mm3 at {bx}" for pv, bx in pcs[:4]))
        print("(nothing else touches the wearer)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
