"""
Render generated models WITHOUT ground truth, for the self-critique step.

    python -m cad_bench.selfview <run_name> <out_dir> [--per-sheet 6] [--ids ...]

This is what the production vision critic sees: only the model built from the
generated code (iso / front / top / right) plus its measured size, never the
reference. Keeps the benchmark's repair round free of ground-truth leakage.
"""

import argparse
import json
import math
from pathlib import Path

from PIL import Image, ImageDraw

from occ_services.render_mesh import contact_sheet, load_mesh, _font

RES_ROOT = Path(__file__).resolve().parent / "results"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("out")
    ap.add_argument("--per-sheet", type=int, default=6)
    ap.add_argument("--ids", nargs="*")
    a = ap.parse_args()
    res = RES_ROOT / a.run
    recs = {r["id"]: r for r in json.loads((res / "results.json").read_text())}
    ids = a.ids or sorted(recs)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    size = 230
    rows = []
    for i in ids:
        stl = res / "stl" / f"{i}.stl"
        if stl.exists():
            m = load_mesh(str(stl))
            sheet = contact_sheet(m, views=("iso", "front", "top", "right"), size=size, cols=4)
            ext = " x ".join(f"{e:.4g}" for e in m.extents)
        else:
            sheet = Image.new("RGB", (4 * size, size), (255, 230, 230))
            ext = "BUILD FAILED"
        lab = Image.new("RGB", (sheet.width, 22), (240, 240, 250))
        ImageDraw.Draw(lab).text((6, 3), f"{i}   size {ext}", fill=(0, 0, 0), font=_font(14))
        row = Image.new("RGB", (sheet.width, sheet.height + 22), "white")
        row.paste(lab, (0, 0))
        row.paste(sheet, (0, 22))
        rows.append(row)
    n = a.per_sheet
    for k in range(math.ceil(len(rows) / n)):
        chunk = rows[k * n:(k + 1) * n]
        img = Image.new("RGB", (chunk[0].width, sum(r.height for r in chunk)), "white")
        y = 0
        for r in chunk:
            img.paste(r, (0, y))
            y += r.height
        img.save(out / f"sheet_{k:02d}.png")
    print(f"{math.ceil(len(rows) / n)} sheets -> {out}")


if __name__ == "__main__":
    main()
