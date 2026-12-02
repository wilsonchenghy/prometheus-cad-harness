"""Compare ground-truth-free selectors for best-of-N on tier 12: outline IoU, colour agreement, edge match.
    python cad_bench/photo_selectors.py <run> <run> ...   (from the repository root)
import json, sys, tempfile, colorsys
from pathlib import Path
import numpy as np
from PIL import Image
sys.path.insert(0, "."); sys.path.insert(0, "occ_services")
from cad_bench import photo_bench as pb
from occ_services.render_mesh import color_render
from scipy import ndimage

N = 320
def fit_rgb(img):
    a = np.asarray(img.convert("RGB"))
    m = pb._object_mask(img)
    ys, xs = np.nonzero(m)
    crop = img.convert("RGB").crop((xs.min(), ys.min(), xs.max() + 1, ys.max() + 1))
    w, h = crop.size
    k = 0.8 * N / np.hypot(w, h)
    crop = crop.resize((max(1, int(w * k)), max(1, int(h * k))), Image.LANCZOS)
    out = Image.new("RGB", (N, N), (246, 247, 250))
    out.paste(crop, ((N - crop.width) // 2, (N - crop.height) // 2))
    return np.asarray(out).astype(float)

def classes(a):
    fg = pb._object_mask(Image.fromarray(a.astype(np.uint8)))
    r, g, b = a[..., 0] / 255, a[..., 1] / 255, a[..., 2] / 255
    mx, mn = np.maximum(np.maximum(r, g), b), np.minimum(np.minimum(r, g), b)
    sat = (mx - mn) / (mx + 1e-6)
    hue = np.zeros_like(mx)
    d = mx - mn + 1e-9
    hue = np.where(mx == r, ((g - b) / d) % 6, np.where(mx == g, (b - r) / d + 2, (r - g) / d + 4)) / 6
    cls = np.where(sat > 0.25, (hue * 8).astype(int) % 8, np.where(mx > 0.45, 8, 9))   # 8 hues, light grey, dark
    return np.where(fg, cls, -1)

def edges(a):
    gray = a.mean(2)
    fg = pb._object_mask(Image.fromarray(a.astype(np.uint8)))
    loc = ndimage.uniform_filter(gray, 5)
    e = (gray < 0.6 * loc) & fg
    e |= fg ^ ndimage.binary_erosion(fg)
    return e

def scores(photo, cand):
    P, C = fit_rgb(photo), fit_rgb(cand)
    mp, mc = pb._object_mask(Image.fromarray(P.astype(np.uint8))), pb._object_mask(Image.fromarray(C.astype(np.uint8)))
    miou = (mp & mc).sum() / max((mp | mc).sum(), 1)
    cp, cc = classes(P), classes(C)
    union = (cp >= 0) | (cc >= 0)
    col = ((cp == cc) & (cp >= 0)).sum() / max(union.sum(), 1)
    ep, ec = edges(P), edges(C)
    dp, dc = ndimage.distance_transform_edt(~ep), ndimage.distance_transform_edt(~ec)
    ed = 0.5 * (dp[ec].mean() if ec.any() else 50) + 0.5 * (dc[ep].mean() if ep.any() else 50)
    return miou, col, np.exp(-ed / 3.0)

runs = sys.argv[1:]
rows = {}
for t in pb.TASKS:
    photo = Image.open(pb.TASK_DIR / t.id / "photo.png")
    for r in runs:
        p = pb.BENCH / "generations" / r / f"{t.id}.py"
        gt = {x["id"]: x for x in json.loads((pb.BENCH / "results" / r / "photo_results.json").read_text())}[t.id]["score"]
        with tempfile.TemporaryDirectory() as tmp:
            res = pb._build(p.read_text(), Path(tmp))
            if not res.get("ok"):
                rows.setdefault(t.id, []).append((0, 0, 0, gt, r)); continue
            img = color_render(pb._parts_meshes(res, Path(tmp)), purchased=res.get("purchased") or (), direction=pb.PHOTO_DIR, size=900)
        rows.setdefault(t.id, []).append((*scores(photo, img), gt, r))
    print(t.id, [(round(a, 3), round(b, 3), round(c, 3), round(g, 3)) for a, b, c, g, _ in rows[t.id]], flush=True)
# rows: per task, (mask IoU, colour, edges, ground-truth score, run)
names = ["mask IoU", "colour", "edges", "mask+colour", "mask+colour+edges"]
def sel(c, i):
    a, b, e = c[0], c[1], c[2]
    return [a, b, e, a + b, a + b + e][i]
for i, n in enumerate(names):
    picked = np.mean([max(v, key=lambda c: sel(c, i))[3] for v in rows.values()])
    print(f"{n:20s} picked {picked:.3f}")
print("mean candidate", np.mean([np.mean([c[3] for c in v]) for v in rows.values()]), "oracle", np.mean([max(c[3] for c in v) for v in rows.values()]))
