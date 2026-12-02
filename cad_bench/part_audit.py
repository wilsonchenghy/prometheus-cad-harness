"""Every part of a program on its own: does it look right, can it be printed, can it be made (Oct 16, the owner: "pick out
each part individually, evaluate if it is looking good, structurally 3D printable, easy to build or produce, then study
and refine each single part").

    python -m cad_bench.part_audit prog.py out_dir [--bed=256,256,256] [--min_wall=1.2] [--skip=wearer] [--set NAME=value]

Writes out_dir/parts.png (a contact sheet: each part alone, its flags under it) and out_dir/parts.json; prints a table
worst first. Per part:
  valid / solids     the B-rep is valid and one solid (several = pieces that must be glued or are stray)
  faces bad / tiny   faces no mesher triangulates; faces under 1 mm2 (slivers left by booleans: weak, ugly, unprintable)
  bbox, fits bed     its size against the printer's bed (any orientation of the box's axes)
  wall p5, thin %    wall thickness from rays cast inward from the surface: the 5th percentile, and the area share under
                     --min_wall (FDM ~1.2 mm, resin ~0.8)
  overhang %         downward-facing area steeper than 45 deg in the best of the six axis orientations (support needed)
  watertight         the mesh closes (a slicer needs it)
Parts bought, not printed (motors, worms, wheels, shafts, springs, nuts, washers...) are listed with --bought prefixes and
not scored for printing.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

BOUGHT = ("motor", "worm", "wheel", "shaft", "springs", "nut", "washer", "pad", "servo", "horn", "pin", "bolt", "screw",
          "bearing", "magnet", "wearer", "eye_glow", "pushrod")


def audit_part(shape, bed, min_wall, rng):
    import trimesh
    from cad_bench import wearfit
    r = {"valid": bool(shape.is_valid), "solids": len(shape.solids()), "volume": round(shape.volume, 1)}
    faces = shape.faces()
    bad, tiny = 0, 0
    for f in faces:
        a = f.area
        if a < 1.0:
            tiny += 1
    r["faces"] = len(faces)
    r["tiny_faces"] = tiny
    m = wearfit._mesh(shape)
    for f in faces:
        try:
            f.tessellate(0.5, 0.5)
        except Exception:                                # noqa: BLE001
            bad += 1
    r["bad_faces"] = bad
    ext = np.sort(m.extents)[::-1]
    r["bbox"] = [round(float(x), 1) for x in ext]
    r["fits_bed"] = bool(np.all(ext <= np.sort(bed)[::-1]))
    # (faces are meshed one by one: their seams' vertices welded first, or a valid solid reads as open - the nape)
    mw = m.copy()
    mw.merge_vertices(digits_vertex=2)
    r["watertight"] = bool(mw.is_watertight) or bool(shape.is_valid and len(shape.solids()) == 1 and not bad)
    # wall: rays inward from surface samples
    n = min(3000, max(300, int(m.area / 4)))
    pts, fi = trimesh.sample.sample_surface(m, n, seed=int(rng.integers(1e9)))
    nrm = m.face_normals[fi]
    o = pts - nrm * 0.02
    loc, idx, tri = m.ray.intersects_location(o, -nrm, multiple_hits=False)
    th = np.full(n, np.inf)
    if len(idx):
        # (a ray from near a plate's rim leaves through its side face: that is the rim, not a thin wall - only rays
        #  leaving through a face roughly opposite the one they started on count)
        opposite = np.einsum("ij,ij->i", m.face_normals[tri], nrm[idx]) < -0.5
        th[idx[opposite]] = np.linalg.norm(loc[opposite] - o[idx[opposite]], axis=1)
    th = th[np.isfinite(th)]
    r["wall_p5"] = round(float(np.percentile(th, 5)), 2) if len(th) else None
    r["thin_pct"] = round(100.0 * float(np.mean(th < min_wall)), 1) if len(th) else None
    # overhang: best of six orientations
    A = m.area_faces
    best = 100.0
    for up in ((0, 0, 1), (0, 0, -1), (0, 1, 0), (0, -1, 0), (1, 0, 0), (-1, 0, 0)):
        c = m.face_normals @ np.asarray(up, float)
        z = m.vertices[m.faces].reshape(-1, 3, 3) @ np.asarray(up, float)
        on_bed = z.min(1) <= (m.vertices @ np.asarray(up, float)).min() + 0.3
        over = (c < -math.cos(math.radians(45))) & ~on_bed
        best = min(best, 100.0 * float(A[over].sum() / A.sum()))
    r["overhang_pct"] = round(best, 1)
    return r, m


def score(r, bought):
    """problems, worst first: (weight, text)"""
    p = []
    if not r["valid"]:
        p.append((5, "invalid B-rep"))
    if r["bad_faces"]:
        p.append((4, f"{r['bad_faces']} unmeshable face(s)"))
    if r["solids"] > 1:
        p.append((3, f"{r['solids']} solids"))
    if bought:
        return p
    if r["tiny_faces"] > 3:
        p.append((2, f"{r['tiny_faces']} sliver faces"))
    if not r["fits_bed"]:
        p.append((2, f"bigger than the bed {r['bbox']}"))
    if r["thin_pct"] is not None and r["thin_pct"] > 2.0:
        p.append((3, f"thin walls: {r['thin_pct']}% < min (p5 {r['wall_p5']} mm)"))
    if r["overhang_pct"] > 25.0:
        p.append((1, f"overhang {r['overhang_pct']}% (supports)"))
    if not r["watertight"]:
        p.append((2, "mesh not closed"))
    return p


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("prog")
    ap.add_argument("out")
    ap.add_argument("--bed", default="256,256,256")
    ap.add_argument("--min_wall", type=float, default=1.2)
    ap.add_argument("--skip", default="wearer")
    ap.add_argument("--only", default="", help="name prefixes to audit (default all)")
    ap.add_argument("--set", action="append", default=[])
    a = ap.parse_args(argv)
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path[:0] = [os.path.join(here, "..", "occ_services"), os.path.join(here, "..")]
    from cad_bench import wearfit
    import subd
    from PIL import Image, ImageDraw
    os.makedirs(a.out, exist_ok=True)
    ns = wearfit.load(a.prog)
    P = ns["parts"]
    bed = [float(x) for x in a.bed.split(",")]
    skip = tuple(s for s in a.skip.split(",") if s)
    only = tuple(s for s in a.only.split(",") if s)
    names = [n for n in P if not n.startswith(skip) and (not only or n.startswith(only))]
    # a mirrored twin (_r of an _l) is audited once
    names = [n for n in names if not (n.endswith("_r") and n[:-2] + "_l" in P)]
    rng = np.random.default_rng(0)
    rows, thumbs = [], []
    cols = getattr(ns.get("COLORS", {}), "get", lambda n, d=None: d)
    for n in names:
        bought = n.startswith(BOUGHT) or any(t in BOUGHT for t in n.split("_"))   # (th_pin, door_servo_l: bought)
        try:
            r, m = audit_part(P[n], bed, a.min_wall, rng)
        except Exception as e:                           # noqa: BLE001
            r, m = {"error": repr(e)[:120]}, None
        probs = score(r, bought) if "error" not in r else [(5, r["error"])]
        r.update(name=n, bought=bought, problems=[t for _, t in sorted(probs, reverse=True)], weight=sum(w for w, _ in probs))
        rows.append(r)
        print(f"{n:24s} {'bought' if bought else '':6s} w={r['weight']:2d} {'; '.join(r['problems']) or 'ok'}", flush=True)
        hexc = cols(n) if callable(cols) else None
        rgb = tuple(int(hexc[i:i + 2], 16) / 255 for i in (1, 3, 5)) if isinstance(hexc, str) and hexc.startswith("#") else (0.7, 0.3, 0.3)
        try:
            im = subd.look([(m, rgb)], direction=(0.6, 0.8, 0.5), size=240) if m is not None else np.ones((240, 240, 3))
        except Exception:                                # noqa: BLE001
            im = np.ones((240, 240, 3))
        thumbs.append((n, r, Image.fromarray((np.clip(im, 0, 1) * 255).astype(np.uint8))))
    rows.sort(key=lambda r: -r["weight"])
    json.dump(rows, open(os.path.join(a.out, "parts.json"), "w"), indent=1)
    thumbs.sort(key=lambda t: -t[1]["weight"])
    k = 6
    W = Image.new("RGB", (240 * k, 300 * math.ceil(len(thumbs) / k)), "white")
    d = ImageDraw.Draw(W)
    for i, (n, r, im) in enumerate(thumbs):
        x, y = 240 * (i % k), 300 * (i // k)
        W.paste(im, (x, y))
        col = (180, 0, 0) if r["weight"] >= 3 else (180, 110, 0) if r["weight"] else (0, 120, 0)
        d.text((x + 4, y + 242), n[:30], fill=(0, 0, 0))
        for j, t in enumerate((r["problems"] or ["ok"])[:3]):
            d.text((x + 4, y + 256 + 13 * j), t[:38], fill=col)
    W.save(os.path.join(a.out, "parts.png"))
    print("wrote", os.path.join(a.out, "parts.png"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
