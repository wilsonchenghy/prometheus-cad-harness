"""
Structured 3-view sketches: the model writes the geometry, this tool draws it and checks it.

    python -m cad_bench.sketch_tool render sketch.json out.png    # draw a dimensioned third-angle sheet
    python -m cad_bench.sketch_tool check  sketch.json             # coherence report (JSON)

Sketch format (mm, part coordinates; X right, Y back, Z up):
{
  "title": "...",
  "views": {
    "top":   {"outlines": [[[x, y], ...], ...], "hidden": [[[x, y], ...]], "circles": [[x, y, d], ...]},   # (X, Y)
    "front": {"outlines": [[[x, z], ...]], "hidden": [...], "circles": [[x, z, d], ...]},                  # (X, Z)
    "right": {"outlines": [[[y, z], ...]], "hidden": [...], "circles": [[y, z, d], ...]}                   # (Y, Z)
  },
  "dims": [{"view": "front", "from": [x0, z0], "to": [x1, z1], "text": "46"}, ...],
  "notes": ["4x M3 through", ...]
}
Outlines are closed polylines of visible edges (outer silhouette first, then inner visible edges); hidden are dashed.

Coherence (what a draughtsman checks): the views must agree on the shared extents (front and top: X; front and right:
Z; top and right: Y); every edge position along a shared axis (a polyline vertex or circle extreme) must reappear in the
other view that shares the axis (edge projection, the main term); every circle must have a matching feature there; and
dimension texts must match the drawn geometry they span.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Dict, List, Tuple

AXES = {"top": ("X", "Y"), "front": ("X", "Z"), "right": ("Y", "Z")}


def _pts(view: Dict) -> List[Tuple[float, float]]:
    out = [tuple(p) for poly in view.get("outlines", []) + view.get("hidden", []) for p in poly]
    for c in view.get("circles", []):
        out += [(c[0] - c[2] / 2, c[1] - c[2] / 2), (c[0] + c[2] / 2, c[1] + c[2] / 2)]
    return out


def extents(sk: Dict) -> Dict[str, Dict[str, Tuple[float, float]]]:
    ext = {}
    for name, (a, b) in AXES.items():
        v = sk.get("views", {}).get(name)
        if not v:
            continue
        p = _pts(v)
        if not p:
            continue
        ext[name] = {a: (min(q[0] for q in p), max(q[0] for q in p)), b: (min(q[1] for q in p), max(q[1] for q in p))}
    return ext


def check(sk: Dict, tol: float = 0.5) -> Dict:
    """Coherence report: extent agreement per shared axis, projected-feature agreement, dimension agreement."""
    ext = extents(sk)
    issues, ok_pairs, pairs = [], 0, 0
    for axis in ("X", "Y", "Z"):
        vs = [n for n in ext if axis in ext[n]]
        for i in range(len(vs)):
            for j in range(i + 1, len(vs)):
                pairs += 1
                a, b = ext[vs[i]][axis], ext[vs[j]][axis]
                d = max(abs(a[0] - b[0]), abs(a[1] - b[1]))
                if d > tol:
                    issues.append(f"{axis} extent: {vs[i]} {a[0]:.1f}..{a[1]:.1f} vs {vs[j]} {b[0]:.1f}..{b[1]:.1f}")
                else:
                    ok_pairs += 1
    # projected features: each circle's shared coordinate must appear as a feature coordinate in the other view
    feat, feat_ok = 0, 0
    views = sk.get("views", {})

    def coords(view, k):
        v = views.get(view, {})
        s = set()
        for poly in v.get("outlines", []) + v.get("hidden", []):
            for p in poly:
                s.add(p[k])
        for c in v.get("circles", []):
            s |= {c[k], c[k] - c[2] / 2, c[k] + c[2] / 2}
        return s
    for name, (a, b) in AXES.items():
        for c in views.get(name, {}).get("circles", []):
            for k, ax in ((0, a), (1, b)):
                for other, (oa, ob) in AXES.items():
                    if other == name or ax not in (oa, ob):
                        continue
                    ok_ = ob if oa != ax else oa
                    kk = 0 if oa == ax else 1
                    cs = coords(other, kk)
                    if not cs:
                        continue
                    feat += 1
                    if any(abs(c[k] - x) <= max(tol, c[2] / 2 + tol) for x in cs):
                        feat_ok += 1
                    else:
                        issues.append(f"circle at {ax}={c[k]:.1f} in {name} has no matching feature in {other}")
    # dimensions vs geometry
    dim_ok, dims = 0, 0
    for d in sk.get("dims", []):
        try:
            val = float(str(d["text"]).replace("Ø", "").replace("R", "").split()[0])
        except Exception:
            continue
        dims += 1
        span = math.dist(d["from"], d["to"])
        if abs(span - val) <= max(tol, 0.02 * val):
            dim_ok += 1
        else:
            issues.append(f"dimension '{d['text']}' in {d.get('view')} spans {span:.1f} mm of drawn geometry")
    # edge projection: every vertex coordinate along a shared axis should appear (vertex or circle extreme) in the
    # other view that shares the axis, as it does in a real third-angle drawing
    def vcoords(view, k):
        v = views.get(view, {})
        s_ = set()
        for poly in v.get("outlines", []) + v.get("hidden", []):
            for p in poly:
                s_.add(round(p[k], 1))
        for c in v.get("circles", []):
            s_ |= {round(c[k], 1), round(c[k] - c[2] / 2, 1), round(c[k] + c[2] / 2, 1)}
        return s_
    proj_hit, proj_n = 0, 0
    for a_ in AXES:
        for b_ in AXES:
            if a_ >= b_:
                continue
            shared = set(AXES[a_]) & set(AXES[b_])
            for ax in shared:
                ka, kb = AXES[a_].index(ax), AXES[b_].index(ax)
                A_, B_ = vcoords(a_, ka), vcoords(b_, kb)
                for src, dst, sn, dn in ((A_, B_, a_, b_), (B_, A_, b_, a_)):
                    miss = [x for x in src if not any(abs(x - y) <= tol for y in dst)]
                    proj_n += len(src)
                    proj_hit += len(src) - len(miss)
                    if miss:
                        issues.append(f"{len(miss)} edge position(s) along {ax} in {sn} have no counterpart in {dn}: "
                                      + ", ".join(f"{m:g}" for m in sorted(miss)[:6]))
    n_views = sum(1 for n in AXES if n in views)
    elements = sum(len(views.get(n, {}).get(k, [])) for n in AXES for k in ("outlines", "hidden", "circles"))
    proj = proj_hit / proj_n if proj_n else 0.0
    score = ((ok_pairs / pairs if pairs else 0) * 0.3 + proj * 0.4 + (feat_ok / feat if feat else 1) * 0.15
             + (dim_ok / dims if dims else 0) * 0.15)
    return {"views": n_views, "elements": elements, "dims": dims, "extent_pairs_ok": f"{ok_pairs}/{pairs}",
            "projected_features_ok": f"{feat_ok}/{feat}", "edge_projection": round(proj, 3), "dims_ok": f"{dim_ok}/{dims}",
            "coherence": round(score, 3), "issues": issues[:30]}


def render(sk: Dict, out: Path, px_per_mm: float = None) -> None:
    """Third-angle sheet: TOP above FRONT, RIGHT beside FRONT, shared axes aligned, dims in blue."""
    from PIL import Image, ImageDraw
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from occ_services.render_mesh import _font
    ext = extents(sk)
    get = lambda v, a, i: ext.get(v, {}).get(a, (0, 0))[i]
    X0 = min(get("top", "X", 0), get("front", "X", 0)); X1 = max(get("top", "X", 1), get("front", "X", 1))
    Y0 = min(get("top", "Y", 0), get("right", "Y", 0)); Y1 = max(get("top", "Y", 1), get("right", "Y", 1))
    Z0 = min(get("front", "Z", 0), get("right", "Z", 0)); Z1 = max(get("front", "Z", 1), get("right", "Z", 1))
    W, H = 1400, 1100
    gap = 90
    k = px_per_mm or min((W - 3 * gap) / max(X1 - X0 + Y1 - Y0, 1), (H - 3 * gap - 60) / max(Y1 - Y0 + Z1 - Z0, 1))
    fx0, fz0 = gap, 60 + gap + (Y1 - Y0) * k + gap          # front view origin (left, top)
    origin = {"front": (fx0 - X0 * k, fz0 + Z1 * k, 1, -1),  # screen = ox + u*k*sx, oy + v*k*sy
              "top": (fx0 - X0 * k, 60 + gap + Y1 * k, 1, -1),
              "right": (fx0 + (X1 - X0) * k + gap - Y0 * k, fz0 + Z1 * k, 1, -1)}
    im = Image.new("RGB", (W, H), (255, 255, 255))
    d = ImageDraw.Draw(im)
    f = _font(16)
    d.text((20, 15), sk.get("title", "sketch"), fill=(0, 0, 0), font=_font(22))

    def S(view, p):
        ox, oy, sx, sy = origin[view]
        return (ox + p[0] * k * sx, oy + p[1] * k * sy)
    for view in ("top", "front", "right"):
        v = sk.get("views", {}).get(view)
        if not v:
            continue
        lx, ly = S(view, (ext[view][AXES[view][0]][0], ext[view][AXES[view][1]][1]))
        d.text((lx, ly - 26), view.upper(), fill=(90, 90, 90), font=f)
        for poly in v.get("hidden", []):
            pts = [S(view, p) for p in poly]
            for a, b in zip(pts, pts[1:] + pts[:1]):
                n = max(1, int(math.dist(a, b) / 8))
                for t in range(0, n, 2):
                    d.line([(a[0] + (b[0] - a[0]) * t / n, a[1] + (b[1] - a[1]) * t / n),
                            (a[0] + (b[0] - a[0]) * min(t + 1, n) / n, a[1] + (b[1] - a[1]) * min(t + 1, n) / n)], fill=(120, 120, 120), width=1)
        for poly in v.get("outlines", []):
            pts = [S(view, p) for p in poly]
            d.line(pts + pts[:1], fill=(20, 20, 20), width=2)
        for c in v.get("circles", []):
            x, y = S(view, (c[0], c[1]))
            r = c[2] / 2 * k
            d.ellipse((x - r, y - r, x + r, y + r), outline=(20, 20, 20), width=2)
    for dm in sk.get("dims", []):
        if dm.get("view") not in origin:
            continue
        a, b = S(dm["view"], dm["from"]), S(dm["view"], dm["to"])
        d.line([a, b], fill=(20, 90, 200), width=1)
        for p in (a, b):
            d.ellipse((p[0] - 3, p[1] - 3, p[0] + 3, p[1] + 3), fill=(20, 90, 200))
        d.text(((a[0] + b[0]) / 2 + 4, (a[1] + b[1]) / 2 - 18), str(dm["text"]), fill=(20, 90, 200), font=f)
    y = 20
    for n in sk.get("notes", []):                      # notes in the top-right corner, clear of the views
        d.text((W - 460, y), "• " + n[:60], fill=(60, 60, 60), font=f)
        y += 20
    im.save(out)


def main():
    cmd, path = sys.argv[1], Path(sys.argv[2])
    sk = json.loads(path.read_text())
    if cmd == "render":
        render(sk, Path(sys.argv[3]))
        print(sys.argv[3])
    print(json.dumps(check(sk), indent=1))


if __name__ == "__main__":
    main()
