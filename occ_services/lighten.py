"""
Lightening a plate-like printed part with triangular rib pockets, laid out by truss topology optimization and
checked with a 2D finite-element stiffness solve.

    from occ_services.lighten import lighten_plate
    part2, report = lighten_plate(part, axis="Y", slab=(-8, 0), supports=[(x, z), ...], loads=[((x, z), (fx, fz))],
                                  keep=[face_or_polygon ...], frame=4.0, rib=3.0)

1. The plate's outline is the part's section at mid-slab (plane normal = ``axis``); holes in it keep a solid ring.
2. Ground structure: nodes at the supports, the loads, along an inset frame and on an interior grid; candidate bars
   join nodes whose segment stays inside the plate. Bar areas are optimized for minimum compliance under a material
   budget (optimality criteria); bars under a few % of the largest are dropped.
3. Pockets = the plate inset by the frame, minus the kept bars (as ribs), the hole rings and any keep region (where
   other features attach to the plate). Pocket corners are rounded; pockets go through the slab.
4. Check: plane-stress FE on a pixel grid of the plate, solid vs pocketed, same supports and loads, reports the
   stiffness kept and the mass saved. The pockets are a measured trade, which is what the feature audit needs to
   accept them (FEATURE_PURPOSE {"cuts": "all"} with this report as the reason).

In-plane (membrane) loads only: out-of-plane bending of the plate is not modelled. Plates are axis-aligned.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

AX = {"X": 0, "Y": 1, "Z": 2}


# ---------------------------------------------------------------- 2D geometry helpers (no shapely here)

def _rings_of_face(face, uv: Tuple[int, int], step: float = 0.8) -> List[np.ndarray]:
    """The face's boundary as closed 2D polylines in (u, v) = the plane's two in-plane world axes."""
    rings = []
    for w in [face.outer_wire()] + list(face.inner_wires()):
        pts = []
        for e in w.order_edges() if hasattr(w, "order_edges") else w.edges():
            n = max(2, int(e.length / step))
            for i in range(n):
                p = e @ (i / n)
                pts.append((tuple(p)[uv[0]], tuple(p)[uv[1]]))
        rings.append(np.array(pts))
    return rings


def _hull2d(pts: np.ndarray) -> np.ndarray:
    """Convex hull (counter-clockwise) of 2D points."""
    P = sorted(set((round(float(x), 5), round(float(y), 5)) for x, y in pts))
    if len(P) < 3:
        return np.array(P)
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in P:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(P):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return np.array(lo[:-1] + hi[:-1])


def _inside(pts: np.ndarray, rings: List[np.ndarray]) -> np.ndarray:
    """Even-odd point-in-polygon for many points against several rings."""
    x, y = pts[:, 0], pts[:, 1]
    inside = np.zeros(len(pts), dtype=bool)
    for r in rings:
        x0, y0 = r[:, 0], r[:, 1]
        x1, y1 = np.roll(x0, -1), np.roll(y0, -1)
        for a0, b0, a1, b1 in zip(x0, y0, x1, y1):
            cond = (b0 > y) != (b1 > y)
            xi = a0 + (y - b0) * (a1 - a0) / ((b1 - b0) if b1 != b0 else 1e-12)
            inside ^= cond & (x < xi)
    return inside


def _seg_inside(p, q, rings, clear: float, n: int = 12, skip_p: float = 0.0, skip_q: float = 0.0) -> bool:
    """Is the segment p-q inside the region (and ``clear`` of its edges)? The first skip_p / last skip_q mm are not
    tested: a bar from a hole centre starts in the hole, inside its solid ring."""
    L = np.linalg.norm(q - p)
    if L <= skip_p + skip_q + 1e-6:
        return True
    t = np.linspace(skip_p / L, 1 - skip_q / L, n)[:, None]
    pts = p + (q - p) * t
    if not _inside(pts, rings).all():
        return False
    if clear > 0:                                             # keep the bar's centreline clear of the edges
        d = np.array([q[1] - p[1], p[0] - q[0]], dtype=float)
        d /= (np.linalg.norm(d) or 1.0)
        for s in (clear, -clear):
            if not _inside(pts + d * s, rings).all():
                return False
    return True


# ---------------------------------------------------------------- truss layout

def _truss_layout(nodes: np.ndarray, bars: List[Tuple[int, int]], fixed: List[int], loads: Dict[int, np.ndarray],
                  frame_bars: set, volfrac_len: float, iters: int = 60) -> np.ndarray:
    """Minimum-compliance bar areas (optimality criteria), total material sum(A*L) = volfrac_len (in mm^2*mm)."""
    nb, nn = len(bars), len(nodes)
    L = np.array([np.linalg.norm(nodes[j] - nodes[i]) for i, j in bars])
    C = np.array([(nodes[j] - nodes[i]) / l for (i, j), l in zip(bars, L)])
    A = np.full(nb, volfrac_len / L.sum())
    from scipy.sparse import coo_matrix
    from scipy.sparse.linalg import spsolve
    dofs_fixed = set()
    for k in fixed:
        dofs_fixed |= {2 * k, 2 * k + 1}
    free = np.array([d for d in range(2 * nn) if d not in dofs_fixed])
    F = np.zeros(2 * nn)
    for k, f in loads.items():
        F[2 * k:2 * k + 2] += f
    rows, cols = [], []
    for (i, j) in bars:
        dd = [2 * i, 2 * i + 1, 2 * j, 2 * j + 1]
        rows += [a for a in dd for _ in dd]
        cols += [b for _ in dd for b in dd]
    rows, cols = np.array(rows), np.array(cols)
    kb = [np.outer(np.r_[c, -c], np.r_[c, -c]) for c in C]
    fb = np.array([b in frame_bars for b in range(nb)])
    for _ in range(iters):
        Ae = np.maximum(A, 1e-4 * A.max())
        vals = np.concatenate([(Ae[b] / L[b]) * kb[b].ravel() for b in range(nb)])
        K = coo_matrix((vals, (rows, cols)), shape=(2 * nn, 2 * nn)).tocsr()
        from scipy.sparse import identity
        reg = 1e-9 * (Ae / L).max() * identity(len(free), format="csr")   # unreached nodes / pin mechanisms
        U = np.zeros(2 * nn)
        U[free] = spsolve(K[free][:, free] + reg, F[free])
        ue = np.array([np.r_[U[2 * i:2 * i + 2], U[2 * j:2 * j + 2]] for i, j in bars])
        e = np.einsum("bi,bij,bj->b", ue, np.array(kb), ue) / L   # strain energy per unit area
        dens = e / L                                                # per unit volume
        lo, hi = 1e-9, 1e9
        for _ in range(60):                                         # bisection on the Lagrange multiplier
            lam = math.sqrt(lo * hi)
            An = np.clip(A * np.sqrt(np.maximum(dens, 0) / lam), np.maximum(A * 0.5, 1e-6), A * 1.8)
            An[fb] = np.maximum(An[fb], A[fb])                      # the frame stays
            if (An * L).sum() > volfrac_len:
                lo = lam
            else:
                hi = lam
        A = An
    return A


# ---------------------------------------------------------------- continuum check (plane stress, Q4 on a pixel grid)

def _q4_ke(nu: float = 0.35) -> np.ndarray:
    k = np.array([1 / 2 - nu / 6, 1 / 8 + nu / 8, -1 / 4 - nu / 12, -1 / 8 + 3 * nu / 8,
                  -1 / 4 + nu / 12, -1 / 8 - nu / 8, nu / 6, 1 / 8 - 3 * nu / 8])
    return 1 / (1 - nu ** 2) * np.array([
        [k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7]], [k[1], k[0], k[7], k[6], k[5], k[4], k[3], k[2]],
        [k[2], k[7], k[0], k[5], k[6], k[3], k[4], k[1]], [k[3], k[6], k[5], k[0], k[7], k[2], k[1], k[4]],
        [k[4], k[5], k[6], k[7], k[0], k[1], k[2], k[3]], [k[5], k[4], k[3], k[2], k[1], k[0], k[7], k[6]],
        [k[6], k[3], k[4], k[1], k[2], k[7], k[0], k[5]], [k[7], k[2], k[1], k[4], k[3], k[6], k[5], k[0]]])


def fe_compliance(solid: np.ndarray, h: float, origin: np.ndarray, supports: List[Tuple[np.ndarray, float]],
                  loads: List[Tuple[np.ndarray, float, np.ndarray]]) -> float:
    """Compliance F.u of a pixel plate (solid[iy, ix] True = material, pixel size h, lower-left corner origin).
    supports: (centre, radius) regions whose nodes are fixed; loads: (centre, radius, force) spread over the
    material nodes in that region. Void pixels get 1e-6 stiffness."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.linalg import spsolve
    ny, nx = solid.shape
    nn = (nx + 1) * (ny + 1)
    node = lambda ix, iy: iy * (nx + 1) + ix
    ke = _q4_ke()
    E = np.where(solid, 1.0, 1e-6).ravel()
    iy, ix = np.divmod(np.arange(nx * ny), nx)
    n1, n2, n3, n4 = node(ix, iy), node(ix + 1, iy), node(ix + 1, iy + 1), node(ix, iy + 1)
    edof = np.stack([2 * n1, 2 * n1 + 1, 2 * n2, 2 * n2 + 1, 2 * n3, 2 * n3 + 1, 2 * n4, 2 * n4 + 1], 1)
    rows = np.repeat(edof, 8, axis=1).ravel()
    cols = np.tile(edof, (1, 8)).ravel()
    vals = (E[:, None] * ke.ravel()[None, :]).ravel()
    K = coo_matrix((vals, (rows, cols)), shape=(2 * nn, 2 * nn)).tocsr()
    gx, gy = np.meshgrid(np.arange(nx + 1), np.arange(ny + 1))
    P = np.stack([origin[0] + gx.ravel() * h, origin[1] + gy.ravel() * h], 1)
    touched = np.zeros(nn, dtype=bool)                          # nodes of material pixels
    touched[np.unique(edof[solid.ravel()][:, ::2] // 2)] = True
    fixed = np.zeros(nn, dtype=bool)
    for c, r in supports:
        fixed |= (np.linalg.norm(P - c, axis=1) <= r) & touched
    F = np.zeros(2 * nn)
    for c, r, f in loads:
        sel = np.nonzero((np.linalg.norm(P - c, axis=1) <= r) & touched & ~fixed)[0]
        if len(sel):
            F[2 * sel] += f[0] / len(sel)
            F[2 * sel + 1] += f[1] / len(sel)
    free_nodes = touched & ~fixed
    free = np.nonzero(np.repeat(free_nodes, 2))[0]
    U = np.zeros(2 * nn)
    U[free] = spsolve(K[free][:, free], F[free])
    return float(F @ U)


# ---------------------------------------------------------------- the skill

def lighten_plate(part, axis: str, slab: Tuple[float, float], supports: Sequence[Tuple[float, float]],
                  loads: Sequence[Tuple[Tuple[float, float], Tuple[float, float]]], keep: Sequence = (),
                  frame: float = 4.0, rib: float = 3.0, ring: float = 3.0, grid: float = 14.0,
                  volfrac: float = 0.35, min_pocket: float = 30.0, corner_r: float = 1.5,
                  load_r: float = 6.0, support_r: float = 5.0, fe_pixel: float = 1.0,
                  pattern: str = "optimized", iso_width: float = 3.0) -> Tuple[object, Dict]:
    """Returns (lightened part, report). ``supports`` / ``loads`` are in the plate's (u, v) coordinates (the two
    world axes other than ``axis``, in X, Y, Z order); ``keep`` are build123d faces (in world space, on the plate) that
    stay solid, e.g. where a gusset or holder is attached."""
    import build123d as bd
    a = AX[axis.upper()]
    uv = tuple(i for i in range(3) if i != a)
    mid = (slab[0] + slab[1]) / 2
    # the plate outline: section at mid-slab
    size = 4000.0
    cut = [0.0, 0.0, 0.0]
    cut[a] = mid
    dims = [size, size, size]
    dims[a] = 0.02
    sec = part & bd.Pos(*cut) * bd.Box(*dims)
    faces = sorted(sec.faces(), key=lambda f: -f.area)
    faces = [f for f in faces if abs(tuple(f.normal_at())[a]) > 0.99]
    if not faces:
        raise ValueError("no plate section at that slab")
    face = faces[0]
    rings = _rings_of_face(face, uv)
    outer, holes = rings[0], rings[1:]
    hole_c = [(h.mean(0), np.max(np.linalg.norm(h - h.mean(0), axis=1))) for h in holes]
    keep_rings = []
    for k in keep:
        for kf in (k.faces() if hasattr(k, "faces") else [k]):
            keep_rings.append(_rings_of_face(kf, uv)[0])

    # ---- ground structure
    lo, hi = outer.min(0), outer.max(0)
    inset_rings = [outer]                                     # inside test for bars uses the true outline + holes
    dom = [outer] + holes
    nodes = []
    for s in supports:
        nodes.append(np.array(s, dtype=float))
    for (p, f) in loads:
        nodes.append(np.array(p, dtype=float))
    n_fixed = list(range(len(supports)))
    loads_d = {len(supports) + i: np.array(f, dtype=float) for i, (p, f) in enumerate(loads)}
    # frame nodes: the outline inset by frame/2, resampled
    per = np.concatenate([outer, outer[:1]])
    seg = np.linalg.norm(np.diff(per, axis=0), axis=1)
    cum = np.r_[0, np.cumsum(seg)]
    n_frame = max(8, int(cum[-1] / grid))
    ctr = outer.mean(0)
    frame_idx = []
    for s_ in np.linspace(0, cum[-1], n_frame, endpoint=False):
        k = np.searchsorted(cum, s_) - 1
        t = (s_ - cum[k]) / (seg[k] or 1)
        p = per[k] + (per[k + 1] - per[k]) * t
        q = p + (ctr - p) / (np.linalg.norm(ctr - p) or 1) * (frame / 2)
        if _inside(q[None], dom)[0]:
            frame_idx.append(len(nodes))
            nodes.append(q)
    # interior grid
    gx = np.arange(lo[0] + grid, hi[0] - grid / 2, grid)
    gy = np.arange(lo[1] + grid, hi[1] - grid / 2, grid)
    for x in gx:
        for y in gy:
            q = np.array([x, y])
            if _inside(q[None], dom)[0] and all(np.linalg.norm(q - c) > r + ring + 1 for c, r in hole_c) \
                    and all(np.linalg.norm(q - n) > grid * 0.5 for n in nodes):
                nodes.append(q)
    nodes = np.array(nodes)
    n_special = len(supports) + len(loads)
    sk_r = [0.0] * len(nodes)
    for k in range(n_special):                               # the solid ring round a support / load hole
        near = [r for c, r in hole_c if np.linalg.norm(c - nodes[k]) < r + 0.5]
        sk_r[k] = (max(near) + ring) if near else max(support_r, load_r)
    bars = []
    for i in range(len(nodes)):
        for j in range(i + 1, len(nodes)):
            d = np.linalg.norm(nodes[j] - nodes[i])
            if 1.0 < d <= 2.6 * grid and _seg_inside(nodes[i], nodes[j], dom, clear=rib / 2,
                                                      skip_p=sk_r[i], skip_q=sk_r[j]):
                bars.append((i, j))
    fset = set(frame_idx)
    frame_bars = {b for b, (i, j) in enumerate(bars) if i in fset and j in fset and
                  np.linalg.norm(nodes[j] - nodes[i]) <= 1.5 * cum[-1] / n_frame}
    area = abs(0.5 * np.sum(outer[:, 0] * np.roll(outer[:, 1], -1) - np.roll(outer[:, 0], -1) * outer[:, 1]))
    thick = abs(slab[1] - slab[0])
    if pattern == "isogrid":                                   # the baseline: a regular triangular lattice
        tri = []
        k = 0
        for y in np.arange(lo[1], hi[1] + grid, grid * math.sqrt(3) / 2):
            for x in np.arange(lo[0] - grid, hi[0] + grid, grid):
                tri.append(np.array([x + (grid / 2 if k % 2 else 0.0), y]))
            k += 1
        tri = np.array(tri)
        nodes = np.array(tri)
        bars = [(i, j) for i in range(len(nodes)) for j in range(i + 1, len(nodes))
                if abs(np.linalg.norm(nodes[j] - nodes[i]) - grid) < 1e-6]
        A = np.full(len(bars), iso_width * thick)
        keep_b = list(range(len(bars)))
    else:
        A = _truss_layout(nodes, bars, n_fixed, loads_d, frame_bars, volfrac * area * thick)
        keep_b = [b for b in range(len(bars)) if A[b] > 0.04 * A.max() and b not in frame_bars]

    # ---- pockets (2D, in the plate plane), then cut through the slab
    plane = bd.Plane(origin=tuple(cut), x_dir=tuple(np.eye(3)[uv[0]]), z_dir=tuple(np.eye(3)[a]))
    to2 = lambda p: (float(p[0]), float(p[1]))
    # round material that must stay (rings round holes, pads at supports and loads, attached features), drawn first
    # and closed (grown then shrunk by r_close) so neighbouring features merge with fillets instead of leaving bumps
    wmax = max(A[b] for b in keep_b) if keep_b else 1.0
    with bd.BuildSketch(bd.Plane.XY) as mat:
        for c, r in hole_c:
            with bd.Locations((c[0], c[1])):
                bd.Circle(r + ring)
        for s_ in list(supports) + [p for p, f in loads]:
            with bd.Locations((s_[0], s_[1])):
                bd.Circle(max(support_r, load_r))
        for kr in keep_rings:
            # an attached feature keeps its convex footprint plus a rim: pocket edges run clear of it in straight
            # lines instead of tracing every notch of its outline
            hull = _hull2d(kr)
            bd.Polygon(*[to2(p) for p in hull], align=None)
            bd.offset(bd.Polygon(*[to2(p) for p in hull], align=None, mode=bd.Mode.PRIVATE), amount=frame / 2,
                      kind=bd.Kind.ARC, mode=bd.Mode.ADD)          # (offset's default mode REPLACEs the sketch)
    r_close = max(2 * rib, 6.0)
    material = mat.sketch
    try:
        closed = bd.offset(bd.offset(material, amount=r_close, kind=bd.Kind.ARC), amount=-r_close, kind=bd.Kind.ARC)
        if closed is not None and closed.area >= material.area - 1e-6:
            material = closed
    except Exception:
        pass
    with bd.BuildSketch(bd.Plane.XY) as sk:
        bd.Polygon(*[to2(p) for p in outer], align=None)
        bd.offset(amount=-frame, kind=bd.Kind.ARC, mode=bd.Mode.REPLACE)
        bd.add(material, mode=bd.Mode.SUBTRACT)
        for b in keep_b:                                           # ribs after the closing: it would fill a fine grid
            i, j = bars[b]
            p, q = nodes[i], nodes[j]
            w = max(rib, A[b] / thick)                             # the optimized cross-section, never under rib
            c = (p + q) / 2
            ang = math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))
            with bd.Locations(bd.Location((c[0], c[1], 0), (0, 0, ang))):
                bd.SlotOverall(np.linalg.norm(q - p) + w, w, mode=bd.Mode.SUBTRACT)
    # pocket clean-up, one radius family: an opening (shrink, grow back by the same radius) drops slivers narrower
    # than 2 r and rounds every pocket corner with a true arc R r
    r_open = max(corner_r, rib)
    pockets = []
    for f in sk.sketch.faces():
        try:
            shrunk = bd.offset(f, amount=-r_open, kind=bd.Kind.ARC)
            for g in (shrunk.faces() if shrunk is not None else []):
                grown = bd.offset(g, amount=r_open, kind=bd.Kind.ARC)
                pockets += [q for q in grown.faces() if q.area >= min_pocket]
        except Exception:
            if f.area >= min_pocket:
                pockets.append(f)
    cutters = [plane * f for f in pockets]
    out = part
    removed = 0.0
    prisms = [bd.extrude(c, amount=thick / 2 + 0.2, both=True) for c in cutters]
    batched = None
    if len(prisms) > 1:                                    # every pocket in one cut (a chain re-cuts the plate each time)
        try:
            batched = out - prisms
            if not batched.is_valid or batched.volume <= 0:
                batched = None
        except Exception:
            batched = None
    if batched is not None:
        removed, out = out.volume - batched.volume, batched
    else:                                                  # one at a time: a pocket that will not cut is left out
        for prism in prisms:
            before = out.volume
            try:
                out = out - prism
            except Exception:
                continue
            removed += before - out.volume

    # ---- FE check: solid vs pocketed plate (same outline, holes, supports, loads)
    h = fe_pixel
    nxp, nyp = int(math.ceil((hi[0] - lo[0]) / h)), int(math.ceil((hi[1] - lo[1]) / h))
    cx = lo[0] + (np.arange(nxp) + 0.5) * h
    cy = lo[1] + (np.arange(nyp) + 0.5) * h
    PX, PY = np.meshgrid(cx, cy)
    pts = np.stack([PX.ravel(), PY.ravel()], 1)
    solid = _inside(pts, dom).reshape(nyp, nxp)
    pocket_rings = [_rings_of_face(f, (0, 1)) for f in pockets]
    holed = solid.copy()
    for pr in pocket_rings:
        holed &= ~_inside(pts, pr).reshape(nyp, nxp)
    sup = [(np.array(s, dtype=float), support_r) for s in supports]
    lds = [(np.array(p, dtype=float), load_r, np.array(f, dtype=float)) for p, f in loads]
    c0 = fe_compliance(solid, h, lo, sup, lds)
    c1 = fe_compliance(holed, h, lo, sup, lds)
    report = {"pockets": len(cutters), "mass_removed_mm3": round(removed, 1),
              "plate_mass_saved": round(1 - holed.sum() / max(solid.sum(), 1), 3),
              "stiffness_kept": round(c0 / c1, 3) if c1 > 0 else None,
              "bars": len(keep_b), "nodes": len(nodes), "model": "in-plane (membrane) FE, pixel %.1f mm" % h}
    return out, report
