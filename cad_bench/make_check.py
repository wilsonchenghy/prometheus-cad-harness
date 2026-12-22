"""can each made part be MADE: its size against the printer, its thinnest wall, one closed body - every made part of
an assembly, from its export (the same meshes as cad_bench.fit_audit), ~20 s; writes DESIGN.make.md, the build list
(part, quantity, how, material, size, mass).

    python -m cad_bench.make_check DESIGN.sc [--bed 340,320,340  (a Bambu H2S)] [--wall 1.2] [--plan DESIGN.make.json]

Why: "can this be manufactured" was answered from memory (the owner, Dec 20). DESIGN.make.json, kept by the designer:
{"regex on occurrence/body": ["how", "material", density g/cm3]} - a made part no line covers fails: nobody decided how it
is made. Bought parts are lines with how = "buy"; "print" parts are held to the bed (on any side, turned on
the plate), "print" walls to --wall. The wall: see ``wall``."""
import argparse
import collections
import json
import re
import sys
from pathlib import Path

import numpy as np


def wall(m, n=1500, edge=3.0):
    """the thinnest wall away from the part's own edges, and where: rays inward from the surface, points within
    ``edge`` mm of a sharp edge left out (a bevelled rim reads as thin as you like, and a wall pinched to 0.5 in the
    middle of a torso shell hid behind that noise - Dec 22), the 1st percentile of the rest"""
    import trimesh
    from scipy.spatial import cKDTree
    np.random.seed(0)
    p, f = trimesh.sample.sample_surface(m, n)
    sharp = m.face_adjacency_angles > 0.45
    if sharp.any():
        e = m.vertices[m.face_adjacency_edges[sharp]]
        pts = [e[:, 0] + (e[:, 1] - e[:, 0]) * t for t in np.linspace(0, 1, 9)]
        far = cKDTree(np.vstack(pts)).query(p)[0] > edge
        if far.sum() < 60:                             # (a small part, all edges: nothing to call a wall)
            return 99.0, None
        p, f = p[far], f[far]
    d = -m.face_normals[f]
    loc, ri, _ = m.ray.intersects_location(p + d * 0.02, d, multiple_hits=False)
    t = np.linalg.norm(loc - p[ri], axis=1)
    if not len(t):
        return 99.0, None
    q = np.percentile(t, 1)
    return float(q), [round(float(x)) for x in p[ri][np.argmin(np.abs(t - q))]]


def fits_bed(m, bed):
    """lying on any of its 3 sides, turned by any angle on the plate"""
    v = m.convex_hull.vertices
    L, W, H = bed
    for k in range(3):
        if np.ptp(v[:, k]) > H:
            continue
        q = np.delete(v, k, 1)
        for a in np.radians(np.arange(0.0, 180.0, 2.0)):
            if np.ptp(q @ [np.cos(a), np.sin(a)]) <= L and np.ptp(q @ [-np.sin(a), np.cos(a)]) <= W:
                return True
    return False


def main():
    from cad_bench import fit_audit as fa
    ap = argparse.ArgumentParser()
    ap.add_argument("design")
    ap.add_argument("--bed", default="340,320,340")
    ap.add_argument("--wall", type=float, default=1.1)
    ap.add_argument("--plan")
    a = ap.parse_args()
    stem = str(a.design).rsplit(".sc", 1)[0]
    plan = json.loads(Path(a.plan or stem + ".make.json").read_text())
    bed = [float(x) for x in a.bed.split(",")]
    bodies, _ = fa.export(a.design)
    rows, bad, screws = {}, [], collections.Counter()
    for o, n, m in bodies:
        if "screw" in n:
            screws[re.sub(r"_\d+$", "", n)] += 1
            continue
        key = f"{o}/{n}"
        rule = next((v for k, v in plan.items() if re.search(k, key)), None)
        if rule is None:
            bad.append(f"{key}: no line in the plan says how it is made")
            continue
        how, mat, rho = rule
        base = re.sub(r"^[LR]_", "", o) + "/" + re.sub(r"_[LR]_.*$|_" + re.escape(o) + "$|^[LR]_", "", n)
        if how == "buy":
            base = re.sub(r"^[LR]_", "", o) if "motor" in o or o.startswith("swerve") else base
        r = rows.setdefault(base, {"how": how, "mat": mat, "kg": 0.0, "n": set(), "size": np.zeros(3), "wall": 99.0})
        r["n"].add(o + ("" if how == "buy" else "/" + n))
        r["kg"] += abs(m.volume) * rho * 1e-6
        size = np.sort(m.extents)
        r["size"] = np.maximum(r["size"], size)
        if how != "buy" and o[:2] != "R_":
            if m.body_count > 1 and how == "print":
                bad.append(f"{key}: {m.body_count} separate pieces")
            if how == "print":
                t, at = wall(m)
                r["wall"] = min(r["wall"], t)
                if t < a.wall:
                    bad.append(f"{key}: a wall {t:.2f} thin at {at} (under {a.wall})")
                if not fits_bed(m, bed):
                    bad.append(f"{key}: {size.round()} does not fit the printer {bed}")
    out = [f"# {Path(stem).name}: build list (cad_bench.make_check)", "",
           "| part | qty | how | material | size mm | kg each |", "|---|---|---|---|---|---|"]
    for k, r in sorted(rows.items(), key=lambda kv: (kv[1]["how"], kv[0])):
        q = len(r["n"])
        out.append(f"| {k} | {q} | {r['how']} | {r['mat']} | {' x '.join(str(round(float(x))) for x in r['size'][::-1])}"
                   f" | {r['kg'] / q:.2f} |")
    out += ["", "Screws drawn: " + ", ".join(f"{k[6:]} x{v}" for k, v in sorted(screws.items()))]
    if bad:
        out += ["", "## To fix", *("- " + b for b in bad)]
    Path(stem + ".make.md").write_text("\n".join(out) + "\n")
    for b in bad:
        print("MAKE ", b)
    print(f"{'MAKEABLE' if not bad else 'NOT MAKEABLE'}: {len(rows)} kinds of part, {sum(screws.values())} screws -> {stem}.make.md")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
