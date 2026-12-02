"""
Benchmark runner: build every generated program, score it, render it.

    python -m cad_bench.run cadprompt <run_name> [--ids 000123 ...] [--jobs 4]

Generated programs live in ``cad_bench/generations/<run_name>/<task_id>.py``
and follow the normal Prometheus build123d contract (global ``result``; an
optional ``SPEC`` dict for self-checks). Each is executed in the sandboxed
``occ_runner`` subprocess exactly as the production pipeline does, then the
exported STL is compared with the ground truth (see ``metrics.py``).

Outputs ``cad_bench/results/<run_name>/``:
    results.json        per-task metrics + build info
    summary.json        aggregate metrics (overall / simple / complex)
    img/<id>.png        side-by-side renders: generated (top) vs ground truth
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

BACKEND = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BACKEND))

from cad_bench.cadprompt import load_tasks  # noqa: E402
from cad_bench.metrics import compare  # noqa: E402
from occ_services.occ_runner import RUNNER_RESULT_MARKER  # noqa: E402

RUNNER = BACKEND / "occ_services" / "occ_runner.py"
GEN_ROOT = Path(__file__).resolve().parent / "generations"
RES_ROOT = Path(__file__).resolve().parent / "results"


def build(code: str, out_dir: Path, timeout: int = 120) -> Dict:
    job = {"code": code, "out_dir": str(out_dir), "deflection": 0.05 if False else 0.1,
           "cpu_seconds": timeout, "mem_bytes": 4 * 1024 ** 3}
    t0 = time.time()
    try:
        p = subprocess.run([sys.executable, str(RUNNER)], input=json.dumps(job).encode(),
                           capture_output=True, timeout=timeout + 10, cwd=str(BACKEND))
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "timeout", "build_s": time.time() - t0}
    out = p.stdout.decode(errors="replace")
    i = out.rfind(RUNNER_RESULT_MARKER)
    if i < 0:
        return {"ok": False, "error": "runner produced no result", "traceback": p.stderr.decode(errors="replace")[-3000:],
                "build_s": time.time() - t0}
    res = json.loads(out[i + len(RUNNER_RESULT_MARKER):])
    res["build_s"] = time.time() - t0
    return res


def _render_pair(gen_stl: Optional[Path], gt_stl: Path, out_png: Path, title: str) -> None:
    from PIL import Image, ImageDraw
    from occ_services.render_mesh import contact_sheet, load_mesh, _font
    views = ("iso", "front", "top", "right")
    size = 260
    gt = contact_sheet(load_mesh(str(gt_stl)), views=views, size=size, cols=4)
    if gen_stl and gen_stl.exists():
        gen = contact_sheet(load_mesh(str(gen_stl)), views=views, size=size, cols=4)
    else:
        gen = Image.new("RGB", gt.size, (255, 235, 235))
        ImageDraw.Draw(gen).text((20, 20), "BUILD FAILED", fill=(180, 0, 0), font=_font(28))
    sheet = Image.new("RGB", (gt.width + 110, gt.height * 2), (255, 255, 255))
    sheet.paste(gen, (110, 0))
    sheet.paste(gt, (110, gt.height))
    d = ImageDraw.Draw(sheet)
    d.text((8, gt.height // 2 - 10), "GENERATED", fill=(0, 70, 160), font=_font(15))
    d.text((8, gt.height + gt.height // 2 - 10), "GROUND\nTRUTH", fill=(0, 120, 0), font=_font(15))
    d.text((8, 6), title, fill=(90, 90, 90), font=_font(13))
    sheet.save(out_png)


def evaluate_one(task_id: str, code_path: str, gt_stl: str, out_dir: str, render: bool = True) -> Dict:
    import trimesh
    from occ_services.render_mesh import load_mesh
    code = Path(code_path).read_text()
    rec: Dict = {"id": task_id}
    with tempfile.TemporaryDirectory() as tmp:
        res = build(code, Path(tmp))
        rec["build_ok"] = bool(res.get("ok"))
        rec["error"] = res.get("error")
        rec["traceback"] = (res.get("traceback") or "")[-1500:] or None
        rec["build_s"] = round(res.get("build_s", 0), 2)
        rec["volume"] = res.get("model_volume")
        rec["solids"] = res.get("model_solid_count")
        rec["valid_brep"] = res.get("model_is_valid")
        rec["spec_report"] = res.get("spec_report")
        stl = Path(tmp) / "model.stl"
        keep = Path(out_dir) / "stl" / f"{task_id}.stl"
        if rec["build_ok"] and stl.exists():
            keep.parent.mkdir(parents=True, exist_ok=True)
            keep.write_bytes(stl.read_bytes())
            try:
                gen = load_mesh(str(stl))
                gt = load_mesh(gt_stl)
                rec.update(compare(gen, gt))
            except Exception as e:
                rec["metric_error"] = f"{type(e).__name__}: {e}"
        if render:
            img_dir = Path(out_dir) / "img"
            img_dir.mkdir(parents=True, exist_ok=True)
            try:
                _render_pair(keep if keep.exists() else None, Path(gt_stl), img_dir / f"{task_id}.png",
                             f"{task_id}  IoU={rec.get('iou', float('nan')):.3f}  PCD={rec.get('pcd', float('nan')):.4f}")
            except Exception as e:
                rec["render_error"] = str(e)
    return rec


def summarise(records: List[Dict], complexity: Dict[str, str], total: Optional[int] = None) -> Dict:
    def agg(rs):
        n = len(rs)
        ok = [r for r in rs if r.get("build_ok") and "pcd" in r]
        s = {"n": n, "compile_rate": (len(ok) / n) if n else 0.0}
        for k in ("pcd", "hausdorff", "iogt", "iou", "iou_abs", "pcd_rot", "iou_rot", "iogt_rot", "iou_abs_rot", "dim_ratio_err"):
            vals = np.array([r[k] for r in ok if k in r and r[k] is not None and not math.isnan(r[k])])
            if len(vals):
                s[f"{k}_median"] = float(np.median(vals))
                s[f"{k}_mean"] = float(np.mean(vals))
        # failures count as IoU 0 in this stricter aggregate
        s["iou_mean_fail0"] = float(np.mean([r.get("iou", 0.0) if r.get("build_ok") else 0.0 for r in rs])) if n else 0.0
        s["iou_rot_mean_fail0"] = float(np.mean([r.get("iou_rot", 0.0) if r.get("build_ok") else 0.0 for r in rs])) if n else 0.0
        s["iou_gt_0.9"] = float(np.mean([(r.get("iou_rot", 0.0) or 0) >= 0.9 for r in rs])) if n else 0.0
        return s
    out = {"all": agg(records)}
    for c in ("simple", "complex"):
        out[c] = agg([r for r in records if complexity.get(r["id"]) == c])
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("suite", choices=["cadprompt"])
    ap.add_argument("run")
    ap.add_argument("--ids", nargs="*")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 0))
    ap.add_argument("--no-render", action="store_true")
    args = ap.parse_args(argv)

    gen_dir = GEN_ROOT / args.run
    out_dir = RES_ROOT / args.run
    out_dir.mkdir(parents=True, exist_ok=True)
    tasks = {t.id: t for t in load_tasks()}
    todo = sorted(p.stem for p in gen_dir.glob("*.py"))
    if args.ids:
        todo = [i for i in todo if i in args.ids]
    todo = [i for i in todo if i in tasks]

    res_file = out_dir / "results.json"
    records = {}
    if res_file.exists():
        records = {r["id"]: r for r in json.loads(res_file.read_text())}

    t0 = time.time()
    with ProcessPoolExecutor(max_workers=args.jobs) as ex:
        futs = {ex.submit(evaluate_one, i, str(gen_dir / f"{i}.py"), str(tasks[i].gt_stl), str(out_dir),
                          not args.no_render): i for i in todo}
        for f in as_completed(futs):
            i = futs[f]
            try:
                r = f.result()
            except Exception as e:
                r = {"id": i, "build_ok": False, "error": f"harness: {e}"}
            r["complexity"] = tasks[i].complexity
            records[i] = r
            flag = "ok " if r.get("build_ok") else "ERR"
            print(f"{flag} {i} iou={r.get('iou', float('nan')):.3f} iou_rot={r.get('iou_rot', float('nan')):.3f} "
                  f"pcd={r.get('pcd', float('nan')):.4f} {r.get('error') or ''}", flush=True)

    recs = sorted(records.values(), key=lambda r: r["id"])
    res_file.write_text(json.dumps(recs, indent=1))
    summary = summarise(recs, {i: t.complexity for i, t in tasks.items()})
    summary["elapsed_s"] = round(time.time() - t0, 1)
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=1))
    a = summary["all"]
    print(json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in a.items()}, indent=1))


if __name__ == "__main__":
    main()
