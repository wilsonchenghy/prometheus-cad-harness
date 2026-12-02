"""
Tier 12: recreate an object from a photo.

The generator sees only a product-style colour photo of an object from one viewpoint, plus one real dimension for
scale. It never sees the model behind the photo. The recreation is scored against that hidden ground-truth model
with geometric metrics, so the score is objective:

    vol_iou       exact volumetric IoU by mesh booleans (both meshes centred on their bbox centres, best of 4 yaw
                  rotations about Z)
    sil_seen      silhouette IoU from the photo's own viewpoint
    sil_unseen    mean silhouette IoU from front / top / right / back-iso views the generator never saw
    chamfer       mean surface distance as a fraction of the ground-truth bbox diagonal (lower is better)
    size_err      mean relative error of the sorted bbox dimensions
    score         0.45 vol_iou + 0.2 sil_unseen + 0.1 sil_seen + 0.25 max(0, 1 - 10 chamfer)
                  (silhouettes alone reward a bounding box: a pin-fin heat sink's side views are nearly full)
    shape_score   the same score after scaling the candidate to the ground truth's bbox diagonal

    python -m cad_bench.photo_bench prepare                 # build ground truth, write photos + prompts
    python -m cad_bench.photo_bench prompts                 # print the generator prompts
    python -m cad_bench.photo_bench compare <id> prog.py    # generator-side: its render from the photo's viewpoint
                                                            #   beside the photo, an outline overlay and the outline
                                                            #   IoU (uses the photo only, never the ground truth)
    python -m cad_bench.photo_bench run <run> [ids]         # score generations/<run>/R*.py
    python -m cad_bench.photo_bench select <run> <run> ...  # best-of-N: pick per task by photo outline IoU
"""

from __future__ import annotations

import asyncio
import json
import math
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

BENCH = Path(__file__).resolve().parent
sys.path.insert(0, str(BENCH.parent))
TASK_DIR = BENCH / "photo_tasks"          # public: photo.png + task.json per task
GT_DIR = BENCH / "photo_gt"               # hidden from generators: gt.stl per task

PHOTO_DIR = (1.0, -1.2, 0.8)              # camera looks from this direction toward the object (Z up)
PHOTO2_DIR = (-1.0, -0.3, -0.7)           # second view for the multi-view variant (from below-left)


@dataclass
class PhotoTask:
    id: str
    title: str
    source: str        # ground-truth program (an all-pass arena generation)
    scale_hint: str    # the one real dimension the generator is told (taken from the source task's prompt)


T = PhotoTask
TASKS: List[PhotoTask] = [
    T("R01", "L bracket", "a1/A03.py", "the vertical leg is 40 mm tall"),
    T("R02", "Pipe flange", "a1/A07.py", "the flange disc is 115 mm in diameter"),
    T("R03", "V-belt pulley", "a1/A10.py", "the pulley's outer diameter is 60 mm"),
    T("R04", "Heat sink", "a1/A13.py", "the base plate is 40 mm across"),
    T("R05", "Phone stand", "a1/A15.py", "the stand is 70 mm wide"),
    T("R06", "Knurled knob", "a1/S07.py", "the knob is 30 mm in diameter"),
    T("R07", "Propeller", "a1/S01.py", "the propeller is 120 mm in diameter (blade tip circle)"),
    T("R08", "Quadcopter frame", "a1/A19.py", "the motor-to-motor diagonal is 250 mm"),
    T("R09", "Gearbox housing", "t0/H01.py", "the box is 120 x 80 mm outside its walls (tabs not included)"),
    T("R10", "Crankshaft", "t0/H03.py", "the crankshaft is 90 mm long overall"),
    T("R11", "Bench vise", "t0/M06.py", "the base is 120 mm long"),
    T("R12", "Universal joint", "t0/M05.py", "each yoke hub is 20 mm in diameter"),
    T("R13", "GoPro mount", "t0/K04.py", "the prongs are 3 mm thick"),
    T("R14", "Camera slider", "t2/X02.py", "the rails are 400 mm long"),
    T("R15", "Pan-tilt gimbal", "t3/Y04.py", "the servos are STS3215 (45 x 24 x 35 mm bodies)"),
    # professional parts: the LeRobot SO-101 leader arm (TheRobotStudio/SO-ARM100, Apache-2.0), sculpted rather than
    # boxy; ground truth is the official STEP
    T("R16", "Robot arm link (SO-101 upper arm)", "step:Upper_arm_SO101.step", "the link is 142 mm long overall"),
    T("R17", "Robot arm link (SO-101 under arm)", "step:Under_arm_SO101.step", "the link is 131 mm long overall"),
    T("R18", "Servo bracket (SO-101 rotation-pitch)", "step:Rotation_Pitch_SO101.step", "the bracket's largest dimension is 84 mm"),
    T("R19", "Robot arm base (SO-101)", "step:Base_SO101.step", "the base is 111 mm long overall"),
    T("R20", "Leader arm handle (SO-101)", "step:Leader_Specific/Handle_SO101.step", "the handle is 88 mm long overall"),
]
SO101_STEP_DIR = Path("/home/user/therobotstudio/so-arm100/STEP/SO101")   # git clone of TheRobotStudio/SO-ARM100
BY_ID = {t.id: t for t in TASKS}


def prompt_for(t: PhotoTask) -> str:
    return (f"Recreate the object in the photo ({t.title.lower()}) as a build123d program, as faithfully as you can: "
            f"overall shape, proportions, every visible feature (holes, fillets, ribs, teeth, slots), and the parts "
            f"of an assembly as separate parts. For scale: {t.scale_hint}. Z is up; the camera looks at the object "
            f"from direction {list(PHOTO_DIR)} (front-right, above). Parts are coloured individually; dark grey "
            f"parts are purchased components.")


# ---------------------------------------------------------------- meshes and metrics

def _build(code: str, out: Path) -> Dict:
    from occ_services.studio import build
    return asyncio.run(build(code, out))


def _parts_meshes(res: Dict, out: Path):
    from occ_services.printability import load_glb_part
    from occ_services.render_mesh import load_mesh
    glbs = [(p["name"], out / p["glb"]) for p in (res.get("parts") or []) if isinstance(p, dict) and p.get("glb")]
    glbs = [(n, g) for n, g in glbs if g.exists()]
    if len(glbs) > 1:
        return [(n, load_glb_part(str(g))) for n, g in glbs]
    return [("model", load_mesh(str(out / "model.stl")))]


def _centred(mesh):
    m = mesh.copy()
    lo, hi = m.bounds
    m.apply_translation(-(lo + hi) / 2)
    return m


def _yaw(mesh, k: int):
    import trimesh
    m = mesh.copy()
    m.apply_transform(trimesh.transformations.rotation_matrix(k * math.pi / 2, (0, 0, 1)))
    return m


VIEW_DIRS = {"photo": PHOTO_DIR, "front": (0, -1, 0), "top": (0, 0, 1), "right": (1, 0, 0), "back_iso": (-1, 1.2, 0.8)}


def _basis(d: Sequence[float]):
    d = np.asarray(d, float)
    d /= np.linalg.norm(d)
    up = np.array([0, 0, 1.0]) if abs(d[2]) < 0.99 else np.array([0, 1.0, 0])
    u = np.cross(up, d)
    u /= np.linalg.norm(u)
    v = np.cross(d, u)
    return u, v


def _silhouette(mesh, d, half: float, n: int = 200) -> np.ndarray:
    """Binary silhouette of a centred mesh seen along -d, on an n x n grid spanning [-half, half]^2."""
    from PIL import Image, ImageDraw
    u, v = _basis(d)
    V = np.asarray(mesh.vertices)
    px = np.stack([(V @ u + half) / (2 * half) * n, (half - V @ v) / (2 * half) * n], 1)
    img = Image.new("1", (n, n), 0)
    dr = ImageDraw.Draw(img)
    for f in np.asarray(mesh.faces):
        dr.polygon([tuple(px[i]) for i in f], fill=1)
    return np.asarray(img, bool)


def _iou(a: np.ndarray, b: np.ndarray) -> float:
    u = np.logical_or(a, b).sum()
    return float(np.logical_and(a, b).sum() / u) if u else 0.0


def _manifold(mesh):
    import manifold3d
    try:
        mf = manifold3d.Manifold(manifold3d.Mesh(vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
                                                 tri_verts=np.asarray(mesh.faces, dtype=np.uint32)))
        return mf if mf.status() == manifold3d.Error.NoError and mf.volume() > 0 else None
    except Exception:
        return None


def _vol_iou(a, b, rng, n_pts: int = 6000) -> float:
    """Exact volumetric IoU by mesh booleans; point sampling only if a mesh is not a closed manifold."""
    ma, mb = _manifold(a), _manifold(b)
    if ma is not None and mb is not None:
        inter = (ma ^ mb).volume()
        union = ma.volume() + mb.volume() - inter
        return float(inter / union) if union > 0 else 0.0
    lo, hi = np.minimum(a.bounds[0], b.bounds[0]), np.maximum(a.bounds[1], b.bounds[1])
    pts = rng.uniform(lo, hi, size=(n_pts, 3))
    ia, ib = a.contains(pts), b.contains(pts)
    u = np.logical_or(ia, ib).sum()
    return float(np.logical_and(ia, ib).sum() / u) if u else 0.0


def score_meshes(gen, gt, seed: int = 0) -> Dict:
    from scipy.spatial import cKDTree
    gt = _centred(gt)
    rng = np.random.default_rng(seed)
    best = None
    for k in range(4):
        g = _centred(_yaw(gen, k))
        viou = _vol_iou(g, gt, rng)
        if best is None or viou > best[0]:
            best = (viou, k, g)
    viou, k, g = best
    half = 0.55 * float(max(np.abs(np.concatenate([g.bounds, gt.bounds])).max(), 1e-6)) * math.sqrt(3)
    sil = {name: _iou(_silhouette(g, d, half), _silhouette(gt, d, half)) for name, d in VIEW_DIRS.items()}
    sa, _ = __import__("trimesh").sample.sample_surface(g, 6000, seed=seed)
    sb, _ = __import__("trimesh").sample.sample_surface(gt, 6000, seed=seed)
    diag = float(np.linalg.norm(gt.extents))
    chamfer = float((cKDTree(sb).query(sa)[0].mean() + cKDTree(sa).query(sb)[0].mean()) / 2 / diag)
    se = np.sort(g.extents)
    st = np.sort(gt.extents)
    size_err = float(np.mean(np.abs(se - st) / np.maximum(st, 1e-6)))
    unseen = float(np.mean([sil[v] for v in ("front", "top", "right", "back_iso")]))
    score = 0.45 * viou + 0.2 * unseen + 0.1 * sil["photo"] + 0.25 * max(0.0, 1 - 10 * chamfer)
    return {"vol_iou": round(viou, 3), "sil_seen": round(sil["photo"], 3), "sil_unseen": round(unseen, 3),
            "sil": {k2: round(v, 3) for k2, v in sil.items()}, "chamfer": round(chamfer, 4),
            "size_err": round(size_err, 3), "yaw_deg": 90 * k, "score": round(score, 3)}


# ---------------------------------------------------------------- commands

def prepare(ids: Sequence[str] = ()) -> None:
    from occ_services.render_mesh import color_render
    for t in TASKS:
        if ids and t.id not in ids:
            continue
        if t.source.startswith("step:"):
            code = (f"from build123d import *\nresult = import_step({str(SO101_STEP_DIR / t.source[5:])!r})\n"
                    "_bb = result.bounding_box()\nresult = Pos(-_bb.center().X, -_bb.center().Y, -_bb.min.Z) * result\n")
        else:
            code = (BENCH / "generations" / t.source).read_text()
        with tempfile.TemporaryDirectory() as tmp:
            res = _build(code, Path(tmp))
            if not res.get("ok"):
                print(t.id, "GT BUILD FAILED", res.get("error"))
                continue
            parts = _parts_meshes(res, Path(tmp))
            (TASK_DIR / t.id).mkdir(parents=True, exist_ok=True)
            (GT_DIR / t.id).mkdir(parents=True, exist_ok=True)
            color_render(parts, purchased=res.get("purchased") or (), direction=PHOTO_DIR, size=900).save(TASK_DIR / t.id / "photo.png")
            # a second view (from below-left), used only by the multi-view variant; it is none of the scoring views
            color_render(parts, purchased=res.get("purchased") or (), direction=PHOTO2_DIR, size=900).save(TASK_DIR / t.id / "photo2.png")
            (GT_DIR / t.id / "gt.stl").write_bytes((Path(tmp) / "model.stl").read_bytes())   # same export as scoring uses
        (TASK_DIR / t.id / "task.json").write_text(json.dumps({"id": t.id, "title": t.title, "prompt": prompt_for(t),
                                                               "photo": "photo.png", "view_dir": PHOTO_DIR}, indent=1))
        print(t.id, t.title, "ok")


def _object_mask(img, bg=(246, 247, 250), tol=10) -> np.ndarray:
    a = np.asarray(img.convert("RGB"), dtype=int)
    return (np.abs(a - np.array(bg)).max(axis=2) > tol)


def _fit_mask(mask: np.ndarray, n: int = 400) -> np.ndarray:
    """Crop to the object and scale it (keeping its aspect ratio) so its bbox diagonal is 0.8 n, centred on an n x n
    canvas: two views of the same object then overlap regardless of framing."""
    from PIL import Image
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return np.zeros((n, n), bool)
    crop = mask[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
    h, w = crop.shape
    k = 0.8 * n / math.hypot(h, w)
    im = Image.fromarray(crop.astype(np.uint8) * 255).resize((max(1, int(w * k)), max(1, int(h * k))))
    out = np.zeros((n, n), bool)
    a = np.asarray(im) > 127
    y0, x0 = (n - a.shape[0]) // 2, (n - a.shape[1]) // 2
    out[y0:y0 + a.shape[0], x0:x0 + a.shape[1]] = a
    return out


def compare(task_id: str, prog: Path, out_png: Optional[Path] = None) -> Tuple[Path, float]:
    """Generator-side tool: the candidate rendered from the photo's viewpoint next to the photo, plus an outline
    overlay (red = only in the photo, blue = only in the model) and the outline IoU after matching the two
    framings. Uses only the photo, never the ground truth."""
    from PIL import Image
    from occ_services.render_mesh import color_render
    with tempfile.TemporaryDirectory() as tmp:
        res = _build(prog.read_text(), Path(tmp))
        if not res.get("ok"):
            raise SystemExit(f"build failed: {res.get('error')}")
        img = color_render(_parts_meshes(res, Path(tmp)), purchased=res.get("purchased") or (), direction=PHOTO_DIR, size=900)
    from occ_services.studio import check_feedback
    for msg in check_feedback(res):
        if "rounding call" in msg:
            print("NOTE:", msg)
    photo = Image.open(TASK_DIR / task_id / "photo.png").convert("RGB")
    mp, mm = _fit_mask(_object_mask(photo)), _fit_mask(_object_mask(img))
    iou = _iou(mp, mm)
    ov = np.full(mp.shape + (3,), 255, np.uint8)
    ov[mp & mm] = (170, 170, 170)
    ov[mp & ~mm] = (220, 40, 40)
    ov[mm & ~mp] = (40, 90, 220)
    h = 600
    a = photo.resize((int(photo.width * h / photo.height), h))
    b = img.convert("RGB").resize((int(img.width * h / img.height), h))
    c = Image.fromarray(ov).resize((h, h))
    sheet = Image.new("RGB", (a.width + b.width + c.width + 60, h), (255, 255, 255))
    sheet.paste(a, (0, 0))
    sheet.paste(b, (a.width + 30, 0))
    sheet.paste(c, (a.width + b.width + 60, 0))
    out_png = out_png or prog.with_suffix(".compare.png")
    sheet.save(out_png)
    return out_png, iou


def score_both(gen, gt) -> Dict:
    """Absolute score, plus shape_score: the same metric after scaling the candidate so its bbox diagonal matches
    the ground truth's (separates understanding the shape from estimating its size)."""
    r = score_meshes(gen, gt)
    g = gen.copy()
    g.apply_scale(float(np.linalg.norm(gt.extents) / max(np.linalg.norm(gen.extents), 1e-9)))
    r["shape_score"] = score_meshes(g, gt)["score"]
    return r


def evaluate(t: PhotoTask, prog: Path) -> Dict:
    from occ_services.render_mesh import load_mesh
    rec = {"id": t.id, "title": t.title}
    with tempfile.TemporaryDirectory() as tmp:
        res = _build(prog.read_text(), Path(tmp))
        rec["build_ok"] = bool(res.get("ok"))
        if not res.get("ok") or not (Path(tmp) / "model.stl").exists():
            rec.update({"error": res.get("error"), "score": 0.0})
            return rec
        gen = load_mesh(str(Path(tmp) / "model.stl"))
    rec.update(score_both(gen, load_mesh(str(GT_DIR / t.id / "gt.stl"))))
    return rec


def run(run_name: str, ids: Sequence[str] = ()) -> None:
    gen = BENCH / "generations" / run_name
    out = BENCH / "results" / run_name
    out.mkdir(parents=True, exist_ok=True)
    resf = out / "photo_results.json"
    recs = {r["id"]: r for r in json.loads(resf.read_text())} if resf.exists() else {}
    for t in TASKS:
        p = gen / f"{t.id}.py"
        if not p.exists() or (ids and t.id not in ids):
            continue
        try:
            r = evaluate(t, p)
        except Exception as e:
            r = {"id": t.id, "title": t.title, "build_ok": False, "error": str(e), "score": 0.0}
        recs[t.id] = r
        print(f"{t.id} {t.title:18s} score={r['score']:.3f} shape={r.get('shape_score')} vIoU={r.get('vol_iou')} seen={r.get('sil_seen')} "
              f"unseen={r.get('sil_unseen')} chamfer={r.get('chamfer')} size_err={r.get('size_err')} {r.get('error') or ''}")
    rs = sorted(recs.values(), key=lambda r: r["id"])
    resf.write_text(json.dumps(rs, indent=1, default=str))
    n = max(len(rs), 1)
    summ = {"n": len(rs), "build_rate": sum(r["build_ok"] for r in rs) / n, "mean_score": sum(r["score"] for r in rs) / n}
    for k in ("shape_score", "vol_iou", "sil_seen", "sil_unseen", "chamfer", "size_err"):
        v = [r[k] for r in rs if k in r]
        summ[f"mean_{k}"] = sum(v) / len(v) if v else None
    (out / "photo_summary.json").write_text(json.dumps(summ, indent=1))
    print(json.dumps(summ, indent=1))


def photo_iou(task_id: str, prog: Path) -> float:
    """Outline IoU between the photo and the candidate rendered from the photo's camera (framing matched). Uses only
    the photo, so a product can use it to choose between candidates."""
    from PIL import Image
    from occ_services.render_mesh import color_render
    with tempfile.TemporaryDirectory() as tmp:
        res = _build(prog.read_text(), Path(tmp))
        if not res.get("ok"):
            return 0.0
        img = color_render(_parts_meshes(res, Path(tmp)), purchased=res.get("purchased") or (), direction=PHOTO_DIR, size=900)
    photo = Image.open(TASK_DIR / task_id / "photo.png").convert("RGB")
    return _iou(_fit_mask(_object_mask(photo)), _fit_mask(_object_mask(img)))


def select(runs: Sequence[str], ids: Sequence[str] = ()) -> None:
    """Best-of-N without ground truth: for every task, pick the candidate (one per run) with the highest photo
    outline IoU, and report its ground-truth score next to the mean and best candidate score."""
    rows = []
    for t in TASKS:
        if ids and t.id not in ids:
            continue
        cands = []
        for r in runs:
            p = BENCH / "generations" / r / f"{t.id}.py"
            resf = BENCH / "results" / r / "photo_results.json"
            if not p.exists() or not resf.exists():
                continue
            sc = {x["id"]: x for x in json.loads(resf.read_text())}.get(t.id, {}).get("score", 0.0)
            cands.append((photo_iou(t.id, p), sc, r))
        if not cands:
            continue
        pick = max(cands)
        mean = sum(c[1] for c in cands) / len(cands)
        rows.append((t.id, pick[1], mean, max(c[1] for c in cands), pick[2], pick[0]))
        print(f"{t.id} picked {pick[2]:10s} (outline IoU {pick[0]:.3f}) score {pick[1]:.3f} | mean of {len(cands)} {mean:.3f} | best {rows[-1][3]:.3f}")
    n = max(len(rows), 1)
    print(json.dumps({"n": len(rows), "picked": sum(r[1] for r in rows) / n, "mean_candidate": sum(r[2] for r in rows) / n,
                      "oracle_best": sum(r[3] for r in rows) / n}, indent=1))


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    cmd = sys.argv[1]
    if cmd == "prepare":
        prepare(sys.argv[2:])
    elif cmd == "prompts":
        for t in TASKS:
            print(f"{t.id} {t.title}: {prompt_for(t)}")
    elif cmd == "compare":
        png, iou = compare(sys.argv[2], Path(sys.argv[3]))
        print(png)
        print(f"outline IoU with the photo (framing matched): {iou:.3f}  (red = only in the photo, blue = only in your model)")
    elif cmd == "select":
        runs = [a for a in sys.argv[2:] if not a.startswith("R")]
        select(runs, [a for a in sys.argv[2:] if a.startswith("R")])
    elif cmd == "run":
        run(sys.argv[2], sys.argv[3:])
    else:
        print(__doc__)


if __name__ == "__main__":
    main()
