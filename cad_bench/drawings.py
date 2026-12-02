"""
Drawing-to-CAD track: render ground-truth parts as engineering drawings.

    python -m cad_bench.drawings make <out_dir> [--n 30] [--seed 7]

Picks a deterministic subset of CADPrompt test tasks (never the dev split),
renders a third-angle drawing (front/top/right + iso, overall dimensions, hole
callouts) of each ground-truth STL and writes ``<out_dir>/<id>.png`` plus
``tasks.json``. A generator then reconstructs each part from the image alone;
the normal runner scores it (orientation is defined by the drawing, so the
non-rotated metrics are the meaningful ones here).
"""
import argparse
import json
import random
from pathlib import Path

from cad_bench.cadprompt import load_tasks
from occ_services.render_mesh import load_mesh, render_drawing

DEV = set(json.loads((Path(__file__).resolve().parent / "dev_split.json").read_text()))


def pick(n: int, seed: int):
    tasks = [t for t in load_tasks() if t.id not in DEV]
    rng = random.Random(seed)
    simple = [t for t in tasks if t.complexity == "simple"]
    complex_ = [t for t in tasks if t.complexity == "complex"]
    return sorted(rng.sample(simple, n // 2) + rng.sample(complex_, n - n // 2), key=lambda t: t.id)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["make"])
    ap.add_argument("out")
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--seed", type=int, default=7)
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    chosen = pick(a.n, a.seed)
    for t in chosen:
        render_drawing(load_mesh(str(t.gt_stl)), size=1000, title=f"PART {t.id}").save(out / f"{t.id}.png")
    (out / "tasks.json").write_text(json.dumps([t.id for t in chosen], indent=1))
    print(len(chosen), "drawings ->", out)


if __name__ == "__main__":
    main()
