"""a port against its reference, surface to surface: `python -m cad_bench.surface_match DESIGN.sc 'REF_GLOB'
[--scale 0.83] [--bodies a,b] [--skip neck]`. Samples each side's surfaces and measures the distance to the other:
mean / p95 / max both ways (ours -> reference finds extra or misplaced surface, reference -> ours what is missing),
then each reference part's distance to ours - the parts still to port stand out. Why: a one-to-one port (the Pioneer
helmet into SolidCraft, Dec 10) is judged by numbers, not by eye alone - by eye it "looked close" at 54 mm p95.
Reference files: .brep / .step / .stp, in the design's frame once scaled."""
import argparse
import glob
import os
import sys
from pathlib import Path

import numpy as np


def _mesh(shape, tol=0.3):
    import trimesh
    v, f = shape.tessellate(tol, 0.3)
    return trimesh.Trimesh([(p.X, p.Y, p.Z) for p in v], f)


def match(design, ref_glob, scale=1.0, bodies=None, skip=(), n=6000):
    sys.path[:0] = [str(Path(__file__).resolve().parent.parent / "occ_services")]
    import scraft
    import trimesh
    from build123d import import_brep, import_step
    ref = {}
    for f in sorted(glob.glob(os.path.expanduser(ref_glob))):
        k = os.path.splitext(os.path.basename(f))[0]
        if any(s in k for s in skip):
            continue
        sh = import_brep(f) if f.endswith(".brep") else import_step(f)
        ref[k] = _mesh(sh.scale(scale) if scale != 1 else sh)
    parts = scraft.parts(str(design))
    our = {k: _mesh(v) for k, v in parts.items() if (not bodies or k in bodies) and "#probe" not in k
           and not k.startswith("screw")}
    R, O = trimesh.util.concatenate(list(ref.values())), trimesh.util.concatenate(list(our.values()))

    def dist(a, b, m):
        pts, _ = trimesh.sample.sample_surface(a, m, seed=1)
        return trimesh.proximity.closest_point(b, pts)[1], pts
    out = {}
    for lab, (a, b) in (("ours_to_ref", (O, R)), ("ref_to_ours", (R, O))):
        dd, pts = dist(a, b, n)
        out[lab] = {"mean": float(dd.mean()), "p95": float(np.percentile(dd, 95)), "max": float(dd.max()),
                    "worst_at": pts[dd.argmax()].round(1).tolist()}
    out["ref_parts"] = {k: float(dist(m, O, 1500)[0].mean()) for k, m in ref.items()}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design")
    ap.add_argument("ref_glob")
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--bodies", default="")
    ap.add_argument("--skip", default="")
    a = ap.parse_args()
    r = match(a.design, a.ref_glob, a.scale, [b for b in a.bodies.split(",") if b], [s for s in a.skip.split(",") if s])
    for k in ("ours_to_ref", "ref_to_ours"):
        v = r[k]
        print(f"{k:12s} mean {v['mean']:.2f}  p95 {v['p95']:.2f}  max {v['max']:.2f} mm  worst at {v['worst_at']}")
    print("reference parts, mean distance to ours (worst first):")
    for k, v in sorted(r["ref_parts"].items(), key=lambda kv: -kv[1])[:12]:
        print(f"   {k:24s} {v:.2f}")


if __name__ == "__main__":
    main()
