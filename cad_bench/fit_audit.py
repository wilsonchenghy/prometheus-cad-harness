"""every overlap in the whole assembly, at the saved pose and through every joint's range, in one pass (~30 s): the
design exported once (GLB from its warm server, one watertight mesh a body), booleans on the meshes (manifold3d).

    python -m cad_bench.fit_audit DESIGN.sc [--joints LJ1,TP] [--steps 9] [--no-sweep] [--allow 'a|b' ...]

Why: the sign-off checked the pairs its engineer thought of; the bimanual was SIGNED (Dec 20) with its waist yoke
through the torso's floor (70,000 mm3), J0's plates inside solid shoulder sockets (100,000) and its arm covers solid
round the beams (200,000) - every pair nobody named. Here nobody names pairs. Reported:
- FIT: two bodies (also of ONE part file) sharing more than --tol mm3 AND thicker than --depth mm (mean thickness of the
  shared piece: coincident curved faces mesh a little apart, and that is not a clash)
- SCREW: a drawn screw with most of itself inside material - no hole was made for it (a tapped hole overlaps by its thread)
- SWEEP: a joint's moving side against the rest, stepped through its limits; what already touches at home is not repeated.
  Only between links up to 2 joints apart does it fail: further apart (a folded forearm turned across the chest) it is
  the arm's workspace - the other joints decide it, the controller's self-collision check keeps out of it - printed REACH
Bought parts (an occurrence of > 20 bodies, or named *motor*) are not checked inside themselves.
``--allow 'regexA|regexB'``: a pair meant to share space, with its reason in the design's review. exit 1 on any finding.
Writes DESIGN.fit.json (cad_bench.signoff refuses to sign without a clean one newer than the design)."""
import argparse
import collections
import json
import re
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))


def export(design, params=None):
    """[(occurrence, body, vertices mm Z up, faces)] and the joints as posed"""
    import scraft
    import trimesh
    D = Path(design).resolve()
    glb = Path(tempfile.mkdtemp()) / "a.glb"
    r = scraft._daemon_batch(D, params or {}, [{"command": "file.export", "params": {"path": str(glb), "format": "glb"}},
                                               {"command": "joint.list"}, {"command": "component.list"}])
    if not r or not glb.exists():
        raise SystemExit("fit_audit: the design did not export (no warm SolidCraft server?)")
    occ = {o.get("id"): o.get("name", "").split(":")[0] for c in r[2].get("components", [])
           for o in c.get("occurrences") or []}
    joints = []
    for j in r[1].get("joints", []):
        v = (j.get("values") or [{}])[0]
        joints.append({"name": j["name"], "type": j.get("type"), "a": occ.get(j.get("a"), j.get("a")),
                       "b": occ.get(j.get("b"), j.get("b")), "frame": j.get("frame_a"), "value": v.get("value"),
                       "limits": v.get("limits"), "expression": v.get("expression")})
    s = trimesh.load(glb)
    par = {b: a for a, b in s.graph.transforms.edge_data}
    out = []
    for n in s.graph.nodes_geometry:
        if "#probe" in n:
            continue
        T, g = s.graph[n]
        m = s.geometry[g]
        v = trimesh.transformations.transform_points(m.vertices, T)
        m = trimesh.Trimesh(np.c_[v[:, 0], -v[:, 2], v[:, 1]] * 1000.0, m.faces, process=True)   # (GLB: Y up, metres)
        W = np.array([[1.0, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])     # (its part file's frame, in mm)
        P = W @ T
        P[:3, 3] *= 1000.0
        P[:3, :3] /= np.linalg.norm(P[:3, 0])
        m.metadata["pose"] = P
        out.append((par.get(n, "").split(":")[0], re.sub(r" \(\d+\)$", "", n), m))
    glb.unlink()
    return out, joints


def mounts(bodies):
    """every actuator held by its maker's own holes (vendor_parts.MOUNTS), both sides: a real screw sitting in at least
    four of the output's and of the back's -> what is missing. Why: the bimanual was signed with its shoulders bolted to
    nothing and every other joint on a circle its motor does not have (Dec 22)"""
    import vendor_parts as vp
    size = {(98, 62): "damiao_j8009p", (57, 53): "damiao_j4340", (57, 46): "damiao_j4310"}
    screws = [(o, n, m) for o, n, m in bodies if "screw" in n]
    lo, hi = (np.array([getattr(m, "bounds")[k] for _, _, m in screws]).reshape(-1, 3) for k in (0, 1))
    by = collections.defaultdict(list)
    for o, _, m in bodies:
        if "motor_" in o:
            by[o].append(m)
    out = []
    for o, ms in by.items():
        T = ms[0].metadata.get("pose")
        if T is None:
            continue
        inv = np.linalg.inv(T)
        v = np.vstack([m.vertices for m in ms]) @ inv[:3, :3].T + inv[:3, 3]
        key = size.get((round(np.ptp(v[:, 0])), round(np.ptp(v[:, 2]))))
        if not key:
            continue
        for side, (sz, r, n, ph, z, dep) in vp.MOUNTS[key].items():
            s_, good = (1.0 if side == "output" else -1.0), 0
            for k in range(n):
                a = np.radians(ph + 360.0 * k / n)
                c = np.array([r * np.cos(a), r * np.sin(a), z - s_ * min(dep, float(sz[1:])) / 2])     # (half in)
                w = T[:3, :3] @ c + T[:3, 3]
                for q in np.nonzero(((lo < w + 0.1) & (hi > w - 0.1)).all(1))[0]:
                    u = screws[q][2].vertices @ inv[:3, :3].T + inv[:3, 3]
                    near = u[s_ * (z - u[:, 2]) > 0.2]          # (the thread in the hole, not its head)
                    d = np.hypot(near[:, 0] - c[0], near[:, 1] - c[1])
                    tip = (z - u[:, 2]).max() if s_ > 0 else (u[:, 2] - z).max()
                    if len(d) and abs(2 * d.max() - float(sz[1:])) < 0.6 and tip <= dep + 0.05:
                        good += 1
                        break
            if good < 4:
                out.append(f"{o}: {side} held by {good} of its maker's {n} x {sz} on r {r} ({dep} deep)")
    return out


def _man(m):
    import manifold3d as mf
    return mf.Manifold(mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))


def _depth(c):
    return 2.0 * c.volume() / max(c.surface_area(), 1e-9)     # (a thin sheet's thickness; a lump: about a third of it)


def _pairs(lo, hi, lo2, hi2, g=0.02):
    return np.argwhere((lo[:, None] < hi2[None] - g).all(2) & (hi[:, None] > lo2[None] + g).all(2))


def fits(bodies, tol, depth, allow):
    big = collections.Counter(o for o, _, _ in bodies)
    bought = {o for o, k in big.items() if k > 20 and "motor" in o or o.startswith("swerve") or "motor" in o}
    lo = np.array([m.bounds[0] for _, _, m in bodies])
    hi = np.array([m.bounds[1] for _, _, m in bodies])
    M, found, screws, open_ = {}, collections.defaultdict(lambda: [0.0, 0.0, None]), [], set()

    def man(i):
        if i not in M:
            M[i] = _man(bodies[i][2])
        return M[i]
    for i, j in _pairs(lo, hi, lo, hi):
        if i >= j or (bodies[i][0] == bodies[j][0] and bodies[i][0] in bought):
            continue
        (oa, na, ma), (ob, nb, mb) = bodies[i], bodies[j]
        sa, sb = "screw" in na, "screw" in nb
        A, B = man(i), man(j)
        if A.is_empty() or B.is_empty():
            open_.update(f"{bodies[k][0]}/{bodies[k][1]}" for k, X in ((i, A), (j, B)) if X.is_empty())
            continue
        c = A ^ B
        v = c.volume()
        if v <= (0.5 if sa or sb else tol):
            continue
        a, b = sorted((f"{oa}/{na}", f"{ob}/{nb}"))
        if any(re.search(x, a) and re.search(y, b) or re.search(x, b) and re.search(y, a) for x, y in allow):
            continue
        if sa or sb:
            sv = (A if sa else B).volume()
            if v > 0.6 * sv and not (sa and sb):
                screws.append((round(v / sv, 2), a, b))
            continue
        dp = _depth(c)
        if dp > depth:
            f = found[(a, b)]
            f[0] += v
            f[1] = max(f[1], dp)
            f[2] = [round(float(x), 1) for x in c.bounding_box()]
    return ([{"a": a, "b": b, "mm3": round(v), "thick": round(dp, 2), "box": bx}
             for (a, b), (v, dp, bx) in sorted(found.items(), key=lambda kv: -kv[1][0])],
            [{"inside": r, "a": a, "b": b} for r, a, b in sorted(screws, reverse=True)], sorted(open_))


def slides(bodies, rules, tol, depth, allow):
    """parts a design moves by a parameter, not a joint (a gripper's fingers), at both ends of their travel: DESIGN.travel
    .json [{"move": regex on occurrence, "by": [dx, dy, dz], "against": regex}]. Why: open, the fingers ran into their new
    cover's screw posts - no joint, so no sweep looked (Dec 22)"""
    out = []
    for r in rules:
        q = []
        for o, n, m in bodies:
            if re.search(r["move"], o):
                m = m.copy()
                m.apply_translation(r["by"])
                q.append((o, n, m))
            elif re.search(r["against"], f"{o}/{n}"):
                q.append((o, n, m))
        for f in fits(q, tol, depth, allow)[0]:
            if bool(re.search(r["move"], f["a"])) != bool(re.search(r["move"], f["b"])):
                out.append({**f, "move": r["move"], "by": r["by"]})
    return out


def _rot(o, z, ang):
    import trimesh
    return trimesh.transformations.rotation_matrix(ang, z, o)


def tree(joints):
    kids = collections.defaultdict(list)
    for j in joints:
        kids[j["a"]].append(j["b"])

    def sub(c):
        out = {c}
        for k in kids.get(c, []):
            out |= sub(k)
        return out
    return sub


def apart(joints, a, b):
    """how many moving joints lie between two occurrences on the joint tree"""
    up = {j["b"]: (j["a"], j["type"] != "rigid") for j in joints}

    def chain(x):
        out, k = {x: 0}, 0
        while x in up:
            x, mv = up[x]
            k += mv
            out[x] = k
        return out
    ca, cb = chain(a), chain(b)
    return min((ca[x] + cb[x] for x in ca if x in cb), default=99)


def sweeps(bodies, joints, steps, tol, only=None):
    """each driven joint alone, from the saved pose, over its limits: its subtree against the rest. A mirrored right
    side (RJ*) repeats the left's and is skipped when the left's is swept"""
    import manifold3d as mf
    sub = tree(joints)
    by = collections.defaultdict(list)
    for o, n, m in bodies:
        if "screw" not in n:
            by[o].append((n, m))
    solid = {}
    for o, l in by.items():                          # (one manifold an occurrence; a bought part's many bodies each
        for n, m in l:                               #  hulled: what moves past it cannot enter it either way)
            hull = "motor" in o or o.startswith("swerve")
            X = _man(m.convex_hull if hull else m) if len(m.faces) > 3 else None
            if X is not None and not X.is_empty():
                solid.setdefault(o, []).append(X)
        if o in solid:
            solid[o] = mf.Manifold.batch_boolean(solid[o], mf.OpType.Add) if len(solid[o]) > 1 else solid[o][0]
    bad = []
    names = {j["name"] for j in joints}
    for j in joints:
        nm = j["name"]
        if j["type"] not in ("revolute", "slider") or not j.get("limits") or (only and nm not in only):
            continue
        if not only and nm.startswith("R") and "L" + nm[1:] in names:
            continue
        mv = sorted(o for o in sub(j["b"]) if o in solid)
        st = sorted(o for o in solid if o not in sub(j["b"]))
        o = np.array(j["frame"]["origin"], float)
        z = np.array(j["frame"]["z"], float)
        z /= np.linalg.norm(z)
        lo, hi = (float(x) for x in j["limits"])
        v0 = float(j["value"] or 0.0)
        base = {}
        slo = np.array([solid[s].bounding_box()[:3] for s in st])
        shi = np.array([solid[s].bounding_box()[3:] for s in st])
        n = max(2, int(steps * (hi - lo) / 90.0) + 1) if j["type"] == "revolute" else 5
        worst = {}
        for v in [v0] + list(np.linspace(lo, hi, n)):
            T = _rot(o, z, np.radians(v - v0)) if j["type"] == "revolute" else np.eye(4)
            if j["type"] == "slider":
                T[:3, 3] = z * (v - v0)
            W = [solid[x].transform(T[:3]) for x in mv]
            wlo = np.array([w.bounding_box()[:3] for w in W])
            whi = np.array([w.bounding_box()[3:] for w in W])
            for a, b in _pairs(wlo, whi, slo, shi):
                vol = (W[a] ^ solid[st[b]]).volume()
                k = (mv[a], st[b])
                if v == v0 and k not in base:
                    base[k] = vol
                if vol > base.get(k, 0.0) * 1.5 + tol and vol > worst.get(k, (0,))[0]:
                    worst[k] = (vol, v)
        bad += [{"joint": nm, "a": a, "b": b, "mm3": round(v), "at": round(float(q), 1)}
                for (a, b), (v, q) in sorted(worst.items(), key=lambda kv: -kv[1][0])]
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design")
    ap.add_argument("--tol", type=float, default=5.0)
    ap.add_argument("--depth", type=float, default=0.12)
    ap.add_argument("--steps", type=float, default=9, help="steps a 90 deg of travel")
    ap.add_argument("--joints")
    ap.add_argument("--no-sweep", action="store_true")
    ap.add_argument("--allow", action="append", default=[])
    ap.add_argument("--set", action="append", default=[], help="NAME=VALUE: a pose")
    a = ap.parse_args()
    af = Path(str(a.design).rsplit(".sc", 1)[0] + ".fit_allow")      # (the design's own allowed pairs: 'A|B  # reason')
    rules = a.allow + ([x.split("#")[0].strip() for x in af.read_text().splitlines()] if af.exists() else [])
    allow = [tuple(x.split("|", 1)) for x in rules if "|" in x]
    t = time.time()
    bodies, joints = export(a.design, dict(x.split("=", 1) for x in a.set))
    t1 = time.time()
    F, SC, op = fits(bodies, a.tol, a.depth, allow)
    t2 = time.time()
    SW = [] if a.no_sweep else sweeps(bodies, joints, a.steps, 20.0, a.joints.split(",") if a.joints else None)
    SW = [w for w in SW if not any(re.search(x, w["a"]) and re.search(y, w["b"]) or re.search(x, w["b"]) and
                                   re.search(y, w["a"]) for x, y in allow)]
    RE = [w for w in SW if apart(joints, w["a"], w["b"]) > 2]
    SW = [w for w in SW if w not in RE]
    tv = Path(str(a.design).rsplit(".sc", 1)[0] + ".travel.json")
    SL = slides(bodies, json.loads(tv.read_text()), a.tol, a.depth, allow) if tv.exists() and not a.no_sweep else []
    for w in SL:
        print(f"SWEEP {w['mm3']:>8} mm3 {w['move']} moved {w['by']}: {w['a']} x {w['b']}")
    left = {(d["a"], d["b"]) for d in F + SC}
    flip = lambda x: re.sub(r"_R(?=_|$)", "_L", re.sub(r"(^|/)R_", r"\1L_", x))
    right = lambda d: d["a"].startswith("R_") and tuple(sorted((flip(d["a"]), flip(d["b"])))) in left   # (a repeat of
    #   the left's; a finding on the right ALONE is printed: a mirrored part's holes were on the wrong side)
    for f in F:
        if not right(f):
            print(f"FIT   {f['mm3']:>8} mm3 {f['thick']:>6} thick  {f['a']}  x  {f['b']}  {f['box']}")
    for f in SC:
        if not right(f):
            print(f"SCREW {f['inside']:.0%} inside  {f['a']}  x  {f['b']}")
    for w in SW:
        print(f"SWEEP {w['mm3']:>8} mm3 {w['joint']} at {w['at']}: {w['a']} x {w['b']}")
    if RE:
        far = {}
        for w in RE:
            far.setdefault((w["joint"], w["at"]), []).append(f"{w['a']} x {w['b']}")
        print(f"REACH {len(RE)} pairs meet only in a pose: " + "; ".join(
            f"{j} at {v}: {x[0]}" + (f" + {len(x) - 1}" if len(x) > 1 else "") for (j, v), x in list(far.items())[:4]))
    if op:
        print(f"not closed, not checked: {len(op)}: {', '.join(op[:6])}")
    MT = mounts(bodies)
    for x in MT:
        if not (x.startswith("R_") and "L_" + x[2:] in MT):
            print("MOUNT", x)
    ok = not (F or SC or SW or MT or SL)
    if not a.joints and not a.set:
        Path(str(a.design).rsplit(".sc", 1)[0] + ".fit.json").write_text(json.dumps(
            {"ok": ok and not a.no_sweep, "fit": F, "screws": SC, "mounts": MT, "sweep": SW + SL, "reach": RE, "open": op}, indent=1))
    print(f"{'CLEAN' if ok else 'NOT CLEAN'}: {len(bodies)} bodies, {len(joints)} joints; export {t1 - t:.0f} s, fits "
          f"{t2 - t1:.0f} s, sweep {time.time() - t2:.0f} s")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
