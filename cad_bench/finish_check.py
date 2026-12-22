"""
Does it look like a finished product? What anyone sees from outside, measured from 14 directions with every body drawn
in its own colour: bought mechanism left showing (motors, rails, racks, connectors), screw heads on show, and hard
edges on made parts. Then each area beside a reference photo, answered in writing. Why: every other sign-off check asks
if a part fits, can be made and holds; "looks" was one sentence the designer wrote about their own work, so a gripper
with bare rails and a shoulder cut off square were both signed (Dec 22, the owner, beside OpenArm).

    python -m cad_bench.finish_check DESIGN.sc [--only 'L_'] [--px 1.0]

DESIGN.finish.json (optional): {"allow": {"regex on occurrence/body": "why it is meant to show"},
  "areas": [{"name": "shoulder", "view": "1,-0.7,0.2", "target": "x,y,z,dist", "ref": "refs/shoulder.png"}]}
Each area is drawn beside its reference -> DESIGN.finish.png; DESIGN.finish.md holds one line an area, written after
looking: "shoulder: ahead|level|behind - why". A "behind", a missing line or a finding fails; signoff needs it clean.
"""

from __future__ import annotations

import argparse
import collections
import json
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

MECH = r"motor|(?<!t)rail|carriage|pinion|(?<![a-z])rack|brg_|belt|pulley|battery|swerve|flange_|d455"
SCREW = r"screw_"
MECH_CM2, SCREWS, EDGE_MM = 3.0, 6, 25.0     # (seen from one side: a coin of mechanism, screw heads a part, a hard edge)
VIEWS = [(x, y, z) for x in (-1, 0, 1) for y in (-1, 0, 1) for z in (-0.5, 0.5) if x or y][:16] + [(0, 0.01, 1), (0, 0.01, -1)]


def ids_and_normals(bodies, px):
    """for each view: the body index and the depth and normal of every pixel (orthographic, ``px`` mm a pixel)"""
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy
    V = np.vstack([m.vertices for m in bodies])
    n0 = np.cumsum([0] + [len(m.vertices) for m in bodies])
    F = np.vstack([m.faces + o for m, o in zip(bodies, n0)])
    who = np.repeat(np.arange(len(bodies)), [len(m.faces) for m in bodies])
    fn = np.vstack([m.face_normals for m in bodies])
    pd = vtk.vtkPolyData()
    pts = vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(V.astype(np.float32), deep=1))
    cells = vtk.vtkCellArray()
    cells.SetData(numpy_to_vtkIdTypeArray(np.arange(0, 3 * len(F) + 1, 3, dtype=np.int64), deep=1),
                  numpy_to_vtkIdTypeArray(F.astype(np.int64).ravel(), deep=1))
    pd.SetPoints(pts)
    pd.SetPolys(cells)
    k = np.arange(1, len(F) + 1)
    pd.GetCellData().SetScalars(numpy_to_vtk(np.c_[k & 255, k >> 8 & 255, k >> 16 & 255].astype(np.uint8), deep=1))
    mp = vtk.vtkPolyDataMapper()
    mp.SetInputData(pd)
    ac = vtk.vtkActor()
    ac.SetMapper(mp)
    ac.GetProperty().LightingOff()
    ren, win = vtk.vtkRenderer(), vtk.vtkRenderWindow()
    ren.AddActor(ac)
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(0)
    win.AddRenderer(ren)
    lo, hi = V.min(0), V.max(0)
    c, R = (lo + hi) / 2, np.linalg.norm(hi - lo) / 2
    n = int(min(2 * R / px, 3000))
    win.SetSize(n, n)
    cam = ren.GetActiveCamera()
    cam.ParallelProjectionOn()
    cam.SetParallelScale(R)
    for d in VIEWS:
        d = np.asarray(d, float) / np.linalg.norm(d)
        cam.SetPosition(*(c + d * 3 * R))
        cam.SetFocalPoint(*c)
        cam.SetViewUp(0, 0, 1)
        cam.SetClippingRange(R, 5 * R)
        win.Render()
        f = vtk.vtkWindowToImageFilter()
        f.SetInput(win)
        f.ReadFrontBufferOff()
        f.Update()
        a = vtk_to_numpy(f.GetOutput().GetPointData().GetScalars()).reshape(n, n, -1).astype(np.int64)
        t = a[..., 0] + (a[..., 1] << 8) + (a[..., 2] << 16) - 1
        z = vtk.vtkFloatArray()
        win.GetZbufferData(0, 0, n - 1, n - 1, z)
        yield t, 2 * R / n, np.where(t >= 0, who[t], -1), np.where((t >= 0)[..., None], fn[t], 0.0), \
            vtk_to_numpy(z).reshape(n, n) * 4 * R


def hard_edges(who, nor, dep, mm, r=1.2, turn=70.0):
    """pixels where one body's skin turns ``turn`` deg or more outward inside ``r`` mm: a corner no
    hand has broken (a 1 mm round shows a pixel half way: at 50 it counted as sharp)"""
    s = max(1, int(round(r / mm)))
    out = np.zeros(who.shape, bool)
    for ax in (0, 1):
        a, b = (slice(None, -s), slice(s, None))
        A = (a, slice(None)) if ax == 0 else (slice(None), a)
        B = (b, slice(None)) if ax == 0 else (slice(None), b)
        same = (who[A] == who[B]) & (who[A] >= 0) & (np.abs(dep[A] - dep[B]) < 4 * r)
        bend = np.einsum("...i,...i", nor[A], nor[B]) < np.cos(np.radians(turn))
        m = same & bend
        # outward only: the middle stands in front of the line between points further out on either side
        q = 4 * s
        D = dep if ax == 0 else dep.T
        M = m if ax == 0 else m.T
        i, j = np.nonzero(M)
        k = (i - q >= 0) & (i + s + q < D.shape[0])
        i, j = i[k], j[k]
        W = who if ax == 0 else who.T
        ok = (W[i - q, j] == W[i, j]) & (W[i + s + q, j] == W[i, j]) & \
            ((D[i - q, j] + D[i + s + q, j]) / 2 - np.minimum(D[i, j], D[i + s, j]) > 0.4)
        o = out if ax == 0 else out.T
        o[i[ok], j[ok]] = True
    return out


def look(bodies, px, allow=()):
    """the findings: [(kind, 'occurrence/body', amount, unit)], worst first"""
    from scipy import ndimage
    names = [f"{o}/{n}" for o, n, _ in bodies]
    mech, screws, edges = collections.Counter(), collections.Counter(), collections.Counter()   # (each: its worst side)
    kind = np.array([2 if re.search(SCREW, n.split("/")[1]) else 1 if re.search(MECH, n) else 0 for n in names] + [3])
    mid = np.vstack([m.triangles_center for _, _, m in bodies])
    at = {}
    for tri, mm, who, nor, dep in ids_and_normals([m for _, _, m in bodies], px):
        M, S = collections.Counter(), collections.Counter()
        for i, c in zip(*np.unique(who[who >= 0], return_counts=True)):
            cm2 = c * mm * mm / 100.0
            o, b = names[i].split("/")
            if kind[i] == 1 and not any(re.search(a, names[i]) for a in allow):
                M[o if len(b) < 3 or re.search(MECH, o) else f"{o}/{b}"] += cm2
            elif kind[i] == 2 and cm2 > 0.05:
                S[o] += 1
        mech |= M
        screws |= S
        E = hard_edges(who, nor, dep, mm) & (kind[who] == 0)
        lab, k = ndimage.label(E, np.ones((3, 3)))
        for q, s in enumerate(ndimage.find_objects(lab), 1):
            L = np.hypot(s[0].stop - s[0].start, s[1].stop - s[1].start) * mm
            if L >= EDGE_MM:
                b = np.bincount(who[s][lab[s] == q]).argmax()
                if L > edges[names[b]]:
                    edges[names[b]] = L
                    at[names[b]] = np.median(mid[tri[s][lab[s] == q]], 0).round().astype(int).tolist()
    F = [("MECHANISM", n, v, "cm2 showing") for n, v in mech.items() if v > MECH_CM2]
    F += [("SCREWS", o, v, "heads showing") for o, v in screws.items() if v > SCREWS]
    F += [("EDGE", n, v, f"mm of hard edge at {at[n]}") for n, v in edges.items()]
    F = [f for f in F if not any(re.search(a, f[1]) for a in allow)]
    return sorted(F, key=lambda f: (("MECHANISM", "EDGE", "SCREWS").index(f[0]), -f[2]))


def sheet(design, areas, out):
    """each area drawn in the studio light beside its reference"""
    from concurrent.futures import ThreadPoolExecutor
    from PIL import Image, ImageDraw, ImageOps
    base = Path(design).parent
    tmp = Path(str(design) + ".studio")
    tmp.mkdir(exist_ok=True)

    def shot(a):
        p = tmp / f"finish_{re.sub(r'[^a-z0-9]', '_', a['name'].lower())}.png"
        subprocess.run([sys.executable, "-m", "cad_bench.sc_studio", str(design), str(p), f"--view={a['view']}", "--size", "560",
                        "--spp", "16", f"--target={a['target']}"], capture_output=True, cwd=str(Path(__file__).resolve().parents[1]))
        return p
    with ThreadPoolExecutor(3) as ex:
        ps = list(ex.map(shot, areas))
    S = Image.new("RGB", (1130, 590 * len(areas)), "white")
    for i, (a, p) in enumerate(zip(areas, ps)):
        ImageDraw.Draw(S).text((8, 590 * i + 8), f"{a['name']}: reference | ours", fill="black")
        for x, f in ((0, base / a["ref"]), (570, p)):
            S.paste(ImageOps.pad(Image.open(f).convert("RGB"), (560, 560), color="white"), (x, 590 * i + 28))
    S.save(out)


def answers(text, areas):
    """{area: 'ahead' | 'level' | 'behind' | ''} from the written comparison"""
    out = {}
    for a in areas:
        m = re.search(rf"^\W*{re.escape(a['name'])}\W*:\s*(ahead|level|behind)\b\W+\w.{{12,}}", text, re.I | re.M)
        out[a["name"]] = m.group(1).lower() if m else ""
    return out


def problems(design) -> list:
    """what signoff refuses on: no report newer than the design, a finding, an area behind its reference"""
    b = str(design).rsplit(".sc", 1)[0]
    r, cfg, md = Path(b + ".finish_report.json"), Path(b + ".finish.json"), Path(b + ".finish.md")
    new = lambda p: p.exists() and p.stat().st_mtime >= Path(design).stat().st_mtime
    if not new(r):
        return [f"no {r.name} newer than the design: python -m cad_bench.finish_check DESIGN"]
    F = json.loads(r.read_text())["findings"]
    out = [f"{r.name}: {len(F)} finish findings ({F[0][0].lower()}: {F[0][1]}, ...): fix, or allow with the reason"] if F else []
    areas = json.loads(cfg.read_text()).get("areas", []) if cfg.exists() else []
    if not areas:
        return out + [f"{cfg.name} has no areas: compare it with a finished product of its kind, area by area"]
    if not new(md):
        return out + [f"no {md.name} newer than the design: look at DESIGN.finish.png, then write each area's line"]
    kept = {a["name"] for a in areas if a.get("approved")}   # (the owner's pick stays, behind or not: say so to them)
    for n, v in answers(md.read_text(), areas).items():
        if not v or v == "behind" and n not in kept:
            out.append(f"{md.name}: {n} {'has no answer with its reason' if not v else 'is behind its reference: redraw it'}")
    return out


def main():
    from cad_bench import fit_audit as fa
    ap = argparse.ArgumentParser()
    ap.add_argument("design")
    ap.add_argument("--only", default="", help="occurrences to look at (the rest still hide what is behind them)")
    ap.add_argument("--px", type=float, default=1.0)
    ap.add_argument("--no-sheet", action="store_true")
    a = ap.parse_args()
    b = a.design.rsplit(".sc", 1)[0]
    cfg = json.loads(Path(b + ".finish.json").read_text()) if Path(b + ".finish.json").exists() else {}
    bodies, _ = fa.export(a.design)
    F = [f for f in look(bodies, a.px, cfg.get("allow", {})) if re.search(a.only, f[1])]
    left = {f[1] for f in F}
    F = [f for f in F if not (f[1].startswith("R_") and "L_" + f[1][2:] in left)]       # (a repeat of the left's)
    for k, n, v, u in F:
        print(f"{k:9s} {v:6.1f} {u:38s} {n}")
    if not a.only:
        Path(b + ".finish_report.json").write_text(json.dumps({"findings": F}, indent=1, default=float))
    if cfg.get("areas") and not a.no_sheet:
        sheet(a.design, cfg["areas"], b + ".finish.png")
        print("beside the references (look, then write each area's line in .finish.md):", b + ".finish.png")
    print(f"{'FINISHED' if not F else 'NOT FINISHED'}: {len(bodies)} bodies from {len(VIEWS)} sides, {len(F)} findings")
    return 1 if F else 0


if __name__ == "__main__":
    sys.exit(main())
