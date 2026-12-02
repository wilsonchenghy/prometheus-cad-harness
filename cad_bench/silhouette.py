"""Silhouette fitting against a reference photo: lay the model's outline over a photo of the thing it copies, read
the difference at every height in millimetres, and fit the form to it.

    from cad_bench.silhouette import ref_mask, model_mask, register, compare, overlay
    R = ref_mask("photo.jpg")                                   # the subject cut out of its background (bool image)
    M, grid = model_mask(shapes, view="front", mm_per_px=2.0)   # parallel rays: the model seen from the front
    T = register(R, M, grid, anchor="height")                   # the photo's pixels to the model's mm (scale, offset)
    rows = compare(R, M, grid, T)                               # per height z: [(left, right) mm of each run] ref and model
    overlay(photo, M, grid, T, "out.png")                       # the model's outline drawn on the photo

A front photo fixes widths, not depths (a side photo fixes those); a camera close to the subject adds perspective
(a few %). The colour rules suit a painted armour on a dark booth (Iron Man in the Hall of Armor); give a traced
mask (a PNG, white inside) for anything else.
"""
import numpy as np


def ref_mask(path, rules="armour", min_area=0.02):
    """the subject cut out of a photo: colour rules (red / gold / bright silver against a dark, grey background), closed
    and filled, the largest connected piece kept. ``path`` may be a mask PNG instead (white inside)"""
    from PIL import Image
    from scipy import ndimage as ndi
    im = Image.open(path).convert("RGB")
    a = np.asarray(im).astype(float) / 255.0
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    if rules == "mask":
        m = a.mean(-1) > 0.5
    else:
        v = a.max(-1)
        s = (v - a.min(-1)) / np.maximum(v, 1e-6)
        red = (r > 1.35 * g) & (r > 1.35 * b) & (v > 0.12)
        gold = (r > 1.1 * b) & (g > 1.05 * b) & (s > 0.3) & (v > 0.3)
        silver = (v > 0.55) & (s < 0.22)
        m = red | gold | silver
    m = ndi.binary_opening(m, iterations=2)
    m = ndi.binary_closing(m, iterations=6)
    m = ndi.binary_fill_holes(m)
    lab, n = ndi.label(m)
    if n:
        sizes = ndi.sum(m, lab, range(1, n + 1))
        m = lab == (1 + int(np.argmax(sizes)))
    if rules == "armour":
        # GrabCut seeded by the colour mask (sure: the mask shrunk; maybe: its box grown; outside: background): the
        # colour rules alone lost the shadowed lower legs and caught the booth's lights
        import cv2
        r0, r1, c0, c1 = _extent(m)
        h, w = m.shape
        gm = np.full(m.shape, cv2.GC_BGD, np.uint8)
        gm[max(0, r0 - h // 40): min(h, r1 + h // 6), max(0, c0 - w // 20): min(w, c1 + w // 20)] = cv2.GC_PR_BGD
        gm[ndi.binary_dilation(m, iterations=6) & (gm == cv2.GC_PR_BGD)] = cv2.GC_PR_FGD
        gm[ndi.binary_erosion(m, iterations=4)] = cv2.GC_FGD
        img = (np.asarray(im)[..., ::-1]).copy()
        bgd, fgd = np.zeros((1, 65), np.float64), np.zeros((1, 65), np.float64)
        cv2.grabCut(img, gm, None, bgd, fgd, 5, cv2.GC_INIT_WITH_MASK)
        m = (gm == cv2.GC_FGD) | (gm == cv2.GC_PR_FGD)
        v = a.max(-1)
        s_ = (v - a.min(-1)) / np.maximum(v, 1e-6)
        m &= ~((v < 0.2) & (s_ < 0.35))                     # (the dark booth between the legs: shadowed red stays)
        m = ndi.binary_opening(m, iterations=2)
        thin = max(3, w // 40)                              # (the booth's light strips: runs narrower than 2.5 %)
        for i in range(h):
            for c0_, c1_ in runs(m[i]):
                if c1_ - c0_ + 1 < thin:
                    m[i, c0_: c1_ + 1] = False
        lab, n = ndi.label(m)                               # (every piece of size: the dark neck and knees split
        if n:                                               #  the figure into head, body and legs)
            sizes = ndi.sum(m, lab, range(1, n + 1))
            m = np.isin(lab, 1 + np.nonzero(sizes > 0.002 * m.size)[0])
    return m


def model_mask(shapes, view="front", mm_per_px=2.0, pad=20.0, camera=None):
    """the model's silhouette by parallel rays (Mitsuba): ``view`` "front" looks along -x (image right = -y, the
    subject's own right on the viewer's left), "side" along -y. Returns (mask, grid): grid = (u0, z0, mm_per_px) for
    image column / row -> (u, z) mm, row 0 at the top.
    ``camera`` = (distance mm, eye height mm): a photo's perspective instead, the rays from an eye that far in front of
    the subject's middle plane, at that height, through each grid point on that plane (a photo from close up makes the
    near and the eye-level parts larger: the head and chest of a figure shot at chest height; ``fit_camera`` finds it)"""
    import os
    import tempfile
    import mitsuba as mi
    import trimesh
    mi.set_variant("llvm_ad_rgb" if "llvm_ad_rgb" in mi.variants() else "scalar_rgb")
    tmp = tempfile.mkdtemp(prefix="sil_")
    sd, lo, hi = {"type": "scene"}, [], []
    for i, s in enumerate(shapes):
        if isinstance(s, trimesh.Trimesh):
            m = s
        else:
            try:
                v, t = s.tessellate(1.0, 0.5)
            except Exception:                                  # noqa: BLE001
                try:
                    v, t = s.tessellate(3.0, 1.0)
                except Exception:                              # noqa: BLE001
                    continue
            m = trimesh.Trimesh(np.array([(q.X, q.Y, q.Z) for q in v]), np.array(t), process=False)
        p = os.path.join(tmp, f"m{i}.ply")
        m.export(p)
        sd[f"m{i}"] = {"type": "ply", "filename": p}
        lo.append(m.bounds[0])
        hi.append(m.bounds[1])
    scene = mi.load_dict(sd)
    import shutil
    shutil.rmtree(tmp, ignore_errors=True)
    lo, hi = np.min(lo, 0) - pad, np.max(hi, 0) + pad
    ua = 1 if view == "front" else 0                         # (the image's horizontal axis: y from the front, x side)
    d = np.zeros(3)
    d[0 if view == "front" else 1] = -1.0
    us = np.arange(hi[ua], lo[ua], -mm_per_px) if view == "front" else np.arange(lo[ua], hi[ua], mm_per_px)
    zs = np.arange(hi[2], lo[2], -mm_per_px)
    U, Z = np.meshgrid(us, zs)
    O = np.zeros(U.shape + (3,))
    O[..., ua] = U
    O[..., 2] = Z
    O[..., 0 if view == "front" else 1] = (hi[0] + 50.0) if view == "front" else (hi[1] + 50.0)
    O = O.reshape(-1, 3)
    D = np.tile(d, (len(O), 1))
    if camera is not None:
        dist, eye_h = camera
        ax = 0 if view == "front" else 1                        # (the depth axis)
        mid = (lo[ax] + hi[ax]) / 2
        P = O.copy()
        P[:, ax] = mid                                           # (the grid on the subject's middle plane)
        E = np.zeros(3)
        E[ax] = mid + dist
        E[2] = eye_h
        D = P - E
        D /= np.linalg.norm(D, axis=1, keepdims=True)
        O = np.tile(E, (len(P), 1))
    ray = mi.Ray3f(mi.Point3f(*[O[:, i].astype(np.float32) for i in range(3)]),
                   mi.Vector3f(*[D[:, i].astype(np.float32) for i in range(3)]))
    hit = np.array(scene.ray_intersect(ray).is_valid(), bool).reshape(U.shape)
    return hit, (float(us[0]), float(zs[0]), mm_per_px, -1.0 if view == "front" else 1.0)


def _extent(m):
    rows = np.nonzero(m.any(1))[0]
    cols = np.nonzero(m.any(0))[0]
    return rows[0], rows[-1], cols[0], cols[-1]


def register(R, M, grid, anchor="height", head_frac=0.12):
    """the photo's pixel (col, row) -> model (u, z) mm: a scale and an offset. anchor "height": the subject's top to
    bottom matched to the model's; "head": the head's width (the top ``head_frac`` of the height) matched, the top
    matched. Returns T = (scale mm/px, u_at_col0, z_at_row0, sign)"""
    u0, z0, mpp, sgn = grid
    r0, r1, _, _ = _extent(R)
    m0, m1, _, _ = _extent(M)
    zt, zb = z0 - m0 * mpp, z0 - m1 * mpp                    # (the model's top and bottom, mm)
    if anchor == "head":
        def head_w(mask, top, bot, k):
            band = mask[top: top + max(3, int((bot - top) * head_frac))]
            cols = np.nonzero(band.any(0))[0]
            return cols[-1] - cols[0] + 1, (cols[-1] + cols[0]) / 2
        wr, cr = head_w(R, r0, r1, 1)
        wm, cm = head_w(M, m0, m1, 1)
        scale = wm * mpp / wr
    else:
        scale = (zt - zb) / max(r1 - r0, 1)
        rows = np.nonzero(R[r0: r0 + max(3, int((r1 - r0) * head_frac))].any(0))[0]
        cr = (rows[0] + rows[-1]) / 2
        mrows = np.nonzero(M[m0: m0 + max(3, int((m1 - m0) * head_frac))].any(0))[0]
        cm = (mrows[0] + mrows[-1]) / 2
    u_c = u0 + sgn * cm * mpp                                # (the heads' centres line up)
    return (scale, u_c - sgn * cr * scale, zt + r0 * scale, sgn)


def runs(row):
    """[(start, end)] of the True runs in a 1-D bool array"""
    d = np.diff(np.r_[0, row.astype(int), 0])
    return list(zip(np.nonzero(d == 1)[0], np.nonzero(d == -1)[0] - 1))


def compare(R, M, grid, T, step_mm=20.0, min_mm=6.0):
    """per height z (every ``step_mm``): the reference's and the model's runs across the image ((u_left, u_right) mm,
    runs narrower than ``min_mm`` dropped). Returns [(z, ref_runs, model_runs)]"""
    u0, z0, mpp, sgn = grid
    scale, uc0, zr0, _ = T
    out = []
    zt, zb = z0, z0 - M.shape[0] * mpp
    for z in np.arange(zt, zb, -step_mm):
        mr = int(round((z0 - z) / mpp))
        rr = int(round((zr0 - z) / scale))
        if not (0 <= mr < M.shape[0] and 0 <= rr < R.shape[0]):
            continue
        mrun = [(u0 + sgn * a * mpp, u0 + sgn * b * mpp) for a, b in runs(M[mr]) if (b - a) * mpp >= min_mm]
        rrun = [(uc0 + sgn * a * scale, uc0 + sgn * b * scale) for a, b in runs(R[rr]) if (b - a) * scale >= min_mm]
        out.append((float(z), rrun, mrun))
    return out


def overlay(photo, M, grid, T, out_png, color=(0, 255, 255)):
    """the model's outline (cyan) drawn on the photo"""
    from PIL import Image
    from scipy import ndimage as ndi
    im = Image.open(photo).convert("RGB")
    a = np.asarray(im).copy()
    u0, z0, mpp, sgn = grid
    scale, uc0, zr0, _ = T
    edge = M & ~ndi.binary_erosion(M, iterations=1)
    rr, cc = np.nonzero(edge)
    z = z0 - rr * mpp
    u = u0 + sgn * cc * mpp
    pr = np.round((zr0 - z) / scale).astype(int)
    pc = np.round((u - uc0) / (sgn * scale)).astype(int)
    ok = (pr >= 0) & (pr < a.shape[0]) & (pc >= 0) & (pc < a.shape[1])
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            a[np.clip(pr[ok] + dr, 0, a.shape[0] - 1), np.clip(pc[ok] + dc, 0, a.shape[1] - 1)] = color
    Image.fromarray(a).save(out_png)
    return out_png


def widths_at(R, M, grid, T, stations):
    """the reference's and the model's front widths (mm) at named heights: ``stations`` [(label, z, how)], how
    "max" (the overall half-width there: shoulders), a number u (the run through u, e.g. 0 for a body's middle
    beside hanging arms: its half-width; or a leg's offset: that run's width). Returns {label: (ref, model)}"""
    rows = {int(round(z)): (rr, mr) for z, rr, mr in compare(R, M, grid, T, step_mm=10.0)}

    def run_at(rs, u):
        r = [q for q in rs if min(q) - 15.0 <= u <= max(q) + 15.0]
        return max(r, key=lambda q: abs(q[0] - q[1])) if r else None
    out = {}
    for label, z, how in stations:
        if not rows:
            break
        rr, mr = rows[min(rows, key=lambda k: abs(k - z))]
        if how == "max":
            v = [max([abs(x) for q in rs for x in q] or [0.0]) for rs in (rr, mr)]
        else:
            v = []
            for rs in (rr, mr):
                q = run_at(rs, how) or run_at(rs, -how)
                v.append(0.0 if q is None else (abs(q[0] - q[1]) if how else max(abs(q[0]), abs(q[1]))))
        out[label] = (round(float(v[0])), round(float(v[1])))
    return out



def iou(R, M, grid, T):
    """overlap (intersection over union) of the reference's mask and the model's on the model's grid"""
    u0, z0, mpp, sgn = grid
    scale, uc0, zr0, _ = T
    rows, cols = np.indices(M.shape)
    z = z0 - rows * mpp
    u = u0 + sgn * cols * mpp
    pr = np.round((zr0 - z) / scale).astype(int)
    pc = np.round((u - uc0) / (sgn * scale)).astype(int)
    ok = (pr >= 0) & (pr < R.shape[0]) & (pc >= 0) & (pc < R.shape[1])
    Rm = np.zeros(M.shape, bool)
    Rm[ok] = R[pr[ok], pc[ok]]
    return float((Rm & M).sum() / max((Rm | M).sum(), 1))


def fit_camera(R, shapes, dists=(1500.0, 2500.0, 4000.0, None), heights=(900.0, 1200.0, 1500.0), mm_per_px=4.0):
    """the photo's camera: the (distance, eye height) whose perspective silhouette of the model best overlaps the
    reference's (registered by height), None for parallel rays. Returns ((dist, height) or None, iou, table)"""
    table = []
    for dist in dists:
        for h in (heights if dist else (None,)):
            cam = (dist, h) if dist else None
            M, grid = model_mask(shapes, "front", mm_per_px, camera=cam)
            T = register(R, M, grid, anchor="height")
            table.append((cam, round(iou(R, M, grid, T), 4)))
    best = max(table, key=lambda t: t[1])
    return best[0], best[1], table
