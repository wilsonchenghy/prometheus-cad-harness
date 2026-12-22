"""
Does every link hold its own motor? Each made part bolted on at both ends of a joint chain is clamped at one screw
group and loaded at the furthest other one: its joints' PEAK torque about their own axes, their rated torque (about what
holding the payload at full stretch asks) about the others (FEA, occ_services/structure.py). Why: the bimanual's elbow bracket passed the fit, making and torque checks with a 2.5 mm
web carrying the whole forearm - 78 MPa at the elbow motor's peak, its material gives at 70 (Dec 22).

    python -m cad_bench.strength_check DESIGN.sc --motors 'J[01]$=DM8009,J[234]$=DM4340' [--only elbow3]

The parts, their making and material come from DESIGN.make.json (make_check's plan). A mirrored R_ side is skipped.
Writes DESIGN.strength.json (cad_bench.signoff refuses to sign without a clean one newer than the design).
"""

from __future__ import annotations

import argparse
import collections
import concurrent.futures as cf
import json
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))
MATERIALS = {"PA6-CF": {"E": 6000.0, "yield": 70.0, "nu": 0.35}, "PETG": "PETG", "PLA": "PLA", "6061": "6061-T6",
             "7075": "7075-T6", "steel": "steel"}


def spread(points, moment):
    """forces at ``points`` (N, mm) that add up to nothing but ``moment`` (N m)"""
    r = np.asarray(points, float)
    r = r - r.mean(0)
    A = np.zeros((6, 3 * len(r)))
    for i, (x, y, z) in enumerate(r):
        A[:3, 3 * i:3 * i + 3] = np.eye(3)
        A[3:, 3 * i:3 * i + 3] = [[0, -z, y], [z, 0, -x], [-y, x, 0]]
    return np.linalg.lstsq(A, np.r_[0, 0, 0, np.asarray(moment, float) * 1000.0], rcond=None)[0].reshape(-1, 3)


def groups_on(m, fasteners, reach=0.6):
    """{group: [(point on the part, box)]} of the screws, pins and bearings that touch ``m``; a pin or bearing
    joins the nearest screw group: a joint held both sides"""
    import trimesh
    from scipy.spatial import cKDTree
    out, pins = collections.defaultdict(list), []
    skin = trimesh.sample.sample_surface(m, int(min(60_000, m.area)), seed=0)[0]      # (~1 mm apart: exact distances to
    tree = cKDTree(skin)                                                             #  every screw took minutes)
    for n, s in fasteners:
        if (s.bounds[0] > m.bounds[1] + reach).any() or (s.bounds[1] < m.bounds[0] - reach).any():
            continue
        d, i = tree.query(s.vertices)
        if d.min() > reach + 2.0:
            continue
        near = np.argsort(d)[:60]
        p, d, _ = trimesh.proximity.closest_point(m, s.vertices[near])
        if d.min() > reach:
            continue
        at = skin[tree.query(p[d <= reach].mean(0))[1]]
        (pins if n.startswith(("pin", "brg")) else out[re.sub(r"([xyz][pm])?(_\d+)?$", "", n)]).append((at, s.bounds))
    out = {k: v for k, v in out.items() if len(v) > 2}
    for q in pins if out else []:
        k = min(out, key=lambda k: np.linalg.norm(np.mean([a for a, _ in out[k]], 0) - q[0]))
        out[k].append(q)
    return out


def _closed(m):
    """``m`` with its split seams joined (manifold3d), or as it was"""
    import manifold3d as mf
    import trimesh
    q = mf.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32), tolerance=0.01)
    q.merge()
    k = mf.Manifold(q)
    if k.is_empty():
        return m
    o = k.to_mesh()
    return trimesh.Trimesh(o.vert_properties[:, :3], o.tri_verts)


def one(job):
    try:
        return _one(job)
    except Exception as e:                           # noqa: BLE001  (one part's failure is reported, not the run's)
        import traceback
        return job[0], f"{type(e).__name__}: {e} ({traceback.format_exc().strip().splitlines()[-3].strip()})"


def _one(job):
    import structure
    import trimesh
    name, vf, mat, fixed, load, torque, cells = job
    m = trimesh.Trimesh(*vf)                          # (its ray tree does not survive the trip to a worker)
    worst = None
    for k, ax in enumerate("xyz"):
        M = np.zeros(3)
        M[k] = torque[k]
        F = spread([a for a, _ in load], M)
        r = structure.solve_case(m, {"material": mat, "max_cells": cells,
                                     "fixed": [{"at": list(a), "r": 5.0} for a, _ in fixed],
                                     "loads": [{"at": list(a), "r": 5.0, "force": list(f)} for (a, _), f in zip(load, F)]})
        if worst is None or r["margin"] < worst["margin"]:
            worst = {**r, "axis": ax, "Nm": torque[k]}
    return name, worst


def main():
    from cad_bench import fit_audit as fa
    from cad_bench.signoff import MOTORS
    ap = argparse.ArgumentParser()
    ap.add_argument("design")
    ap.add_argument("--motors", required=True)
    ap.add_argument("--safety", type=float, default=2.0)
    ap.add_argument("--only", default="")
    ap.add_argument("--cells", type=int, default=25_000)
    a = ap.parse_args()
    plan = json.loads(Path(str(a.design).rsplit(".sc", 1)[0] + ".make.json").read_text())
    rules = [r.split("=") for r in a.motors.split(",")]
    bodies, joints = fa.export(a.design)
    peak = collections.defaultdict(lambda: np.zeros(3))          # (each part's torque about x, y, z)
    for j in joints:
        t = next((MOTORS[v] for k, v in rules if re.search(k, j["name"])), None)
        if t and j["frame"]:
            z = np.abs(np.asarray(j["frame"]["z"], float))
            for o in (j["a"], j["b"]):
                peak[o] = np.maximum(peak[o], np.where(z > 0.7, t[1], t[0]))
    fast = [(n, m) for o, n, m in bodies if n.startswith(("screw_", "pin_", "brg_")) and not o.startswith("R_")]
    jobs, skipped = [], []
    for o, n, m in bodies:
        key = f"{o}/{n}"
        how, mat, _ = next((v for k, v in plan.items() if re.search(k, key)), ("buy", "", 0))
        if how == "buy" or o.startswith("R_") or not peak[o].any() or n.startswith(("screw_", "pin_")) or a.only not in key:
            continue
        g = groups_on(m, fast)
        if len(g) < 2:
            print(f"     {key}: bolted at one end only ({', '.join(g) or 'no screw group'}), not a link")
            continue
        if not m.is_watertight:
            m = _closed(m)
        mt = next((v for k, v in MATERIALS.items() if k in mat), None)
        if mt is None or not m.is_watertight:
            skipped.append(f"{key}: {'no strength for ' + repr(mat) if mt is None else 'mesh not closed'}")
            continue
        c = {k: np.mean([p for p, _ in v], 0) for k, v in g.items()}
        i, j = max(((i, j) for i in c for j in c if i < j), key=lambda q: np.linalg.norm(c[q[0]] - c[q[1]]))
        jobs.append((f"{key} ({i[6:]} -> {j[6:]})", (np.array(m.vertices), np.array(m.faces)), mt, g[i], g[j], peak[o], a.cells))
    bad, rows = 0, []
    with cf.ProcessPoolExecutor(3) as ex:
        for name, r in ex.map(one, jobs):
            if isinstance(r, str):
                skipped.append(f"{name}: {r}")
                continue
            ok = r["margin"] >= a.safety
            bad += not ok
            rows.append({"part": name, "Nm": r["Nm"], "MPa": r["vm_peak_MPa"], "margin": r["margin"]})
            print(f"{'ok  ' if ok else 'WEAK'} {name}: {r['Nm']:.0f} N m about {r['axis']} -> {r['vm_peak_MPa']} MPa at "
                  f"{[round(float(v)) for v in r['at']]}, margin {r['margin']}, bends {r['max_disp_mm']} mm", flush=True)
    for s in skipped:
        print("NOT CHECKED", s)
    good = not bad and not skipped and bool(jobs or not peak)       # (a design with no motored joint has no case)
    Path(str(a.design).rsplit(".sc", 1)[0] + ".strength.json").write_text(json.dumps(
        {"ok": good and not a.only, "rows": rows, "not_checked": skipped}, indent=1, default=float))
    print(f"{'STRONG' if good else 'NOT PROVEN'}: {len(jobs)} links at peak torque, {bad} weak")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
