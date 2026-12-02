"""
2.5D topology optimisation for plate-like printed parts (links, brackets, fork plates).

    part, info = topopt_plate(120, 40, 6, supports=[(10, 20, 5)], loads=[(110, 20, 0, -50, 5)],
                              holes=[(10, 20, 2.2), (110, 20, 2.2)], volfrac=0.4)

Minimum-compliance SIMP on a 2D grid (plane stress, 4-node elements, density filter, optimality-criteria update,
after Andreassen et al. 2011, "Efficient topology optimization in MATLAB using 88 lines of code"). The density
field is traced into closed polylines (marching squares), simplified, and extruded, so the result is an ordinary
build123d Part that can be filleted, drilled and fused like any other.

Coordinates are in mm in the plate's own XY plane; the plate spans [0, width] x [0, height] (or the bbox of
`outline`) and is extruded along +Z by `thickness`.
  supports  (x, y, r): nodes within r are fixed (a bolt or a bearing seat)
  loads     (x, y, fx, fy, r): force in N spread over the nodes within r (a pin or boss)
  holes     (x, y, r): kept empty
  keep      (x, y, r): kept solid (rings around holes: pass a larger r than the hole)
  outline   optional polygon [(x, y), ...]: the design domain; default is the full rectangle
Every support and load is also surrounded by a solid ring (r + ring) so the traced part always has material at its
interfaces.
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


# ---------------------------------------------------------------- solver

def _ke(nu: float = 0.3) -> np.ndarray:
    k = np.array([1 / 2 - nu / 6, 1 / 8 + nu / 8, -1 / 4 - nu / 12, -1 / 8 + 3 * nu / 8,
                  -1 / 4 + nu / 12, -1 / 8 - nu / 8, nu / 6, 1 / 8 - 3 * nu / 8])
    return 1 / (1 - nu ** 2) * np.array([
        [k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7]],
        [k[1], k[0], k[7], k[6], k[5], k[4], k[3], k[2]],
        [k[2], k[7], k[0], k[5], k[6], k[3], k[4], k[1]],
        [k[3], k[6], k[5], k[0], k[7], k[2], k[1], k[4]],
        [k[4], k[5], k[6], k[7], k[0], k[1], k[2], k[3]],
        [k[5], k[4], k[3], k[2], k[1], k[0], k[7], k[6]],
        [k[6], k[3], k[4], k[1], k[2], k[7], k[0], k[5]],
        [k[7], k[2], k[1], k[4], k[3], k[6], k[5], k[0]]])


def _point_in_poly(px: np.ndarray, py: np.ndarray, poly: Sequence[Tuple[float, float]]) -> np.ndarray:
    inside = np.zeros(px.shape, bool)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        cross = ((y1 > py) != (y2 > py)) & (px < (x2 - x1) * (py - y1) / (y2 - y1 + 1e-30) + x1)
        inside ^= cross
    return inside


def simp(nelx: int, nely: int, h: float, x0: float, y0: float, supports, loads, active: np.ndarray,
         solid: np.ndarray, volfrac: float, penal: float = 3.0, rmin: float = 1.5, iters: int = 60,
         move: float = 0.2, x_init: Optional[np.ndarray] = None) -> Tuple[np.ndarray, float]:
    """Returns (density[nely, nelx] with row 0 at the TOP, final compliance)."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.linalg import spsolve
    Emin, E0 = 1e-9, 1.0
    ndof = 2 * (nelx + 1) * (nely + 1)
    KE = _ke()
    # node numbering: column-major, node (ix, iy) with iy counted from the top -> n = ix * (nely + 1) + iy
    edof = np.zeros((nelx * nely, 8), dtype=int)
    for elx in range(nelx):
        for ely in range(nely):
            el = ely + elx * nely
            n1 = (nely + 1) * elx + ely
            n2 = (nely + 1) * (elx + 1) + ely
            edof[el] = [2 * n1 + 2, 2 * n1 + 3, 2 * n2 + 2, 2 * n2 + 3, 2 * n2, 2 * n2 + 1, 2 * n1, 2 * n1 + 1]
    iK = np.kron(edof, np.ones((8, 1))).flatten()
    jK = np.kron(edof, np.ones((1, 8))).flatten()
    # node coordinates
    ix, iy = np.meshgrid(np.arange(nelx + 1), np.arange(nely + 1), indexing="ij")
    nx = (x0 + ix * h).flatten()
    ny = (y0 + (nely - iy) * h).flatten()
    act = active.T.flatten()                        # element order: column-major (ely fastest)
    touches = np.zeros((nelx + 1) * (nely + 1), bool)   # nodes on at least one design element (not in a hole)
    touches[(edof[act][:, ::2] // 2).flatten()] = True
    fixed = set()
    for (sx, sy, r) in supports:
        idx = np.nonzero((np.hypot(nx - sx, ny - sy) <= max(r, h * 0.75)) & touches)[0]
        for i in idx:
            fixed.update((2 * i, 2 * i + 1))
    f = np.zeros(ndof)
    for (lx, ly, fx, fy, r) in loads:
        idx = np.nonzero((np.hypot(nx - lx, ny - ly) <= max(r, h * 0.75)) & touches)[0]
        if len(idx) == 0:
            d = np.where(touches, np.hypot(nx - lx, ny - ly), np.inf)
            idx = [int(np.argmin(d))]
        for i in idx:
            f[2 * i] += fx / len(idx)
            f[2 * i + 1] -= fy / len(idx)          # grid y runs downward
    free = np.setdiff1d(np.arange(ndof), sorted(fixed))
    # density filter
    rr = int(math.ceil(rmin))
    iH, jH, sH = [], [], []
    for i1 in range(nelx):
        for j1 in range(nely):
            e1 = i1 * nely + j1
            for i2 in range(max(i1 - rr + 1, 0), min(i1 + rr, nelx)):
                for j2 in range(max(j1 - rr + 1, 0), min(j1 + rr, nely)):
                    w = max(0.0, rmin - math.hypot(i1 - i2, j1 - j2))
                    if w > 0:
                        iH.append(e1); jH.append(i2 * nely + j2); sH.append(w)
    H = coo_matrix((sH, (iH, jH)), shape=(nelx * nely, nelx * nely)).tocsc()
    Hs = np.asarray(H.sum(1)).flatten()
    sol = solid.T.flatten() & act
    n_act = max(int(act.sum()), 1)
    x = np.where(act, volfrac, 0.0)
    x[sol] = 1.0
    if x_init is not None:                          # evaluate a given layout (iters=1, move=0 -> its compliance)
        x = np.where(act, x_init.T.flatten(), 0.0)
    xPhys = x.copy()
    c = 0.0
    for _ in range(iters):
        sK = ((KE.flatten()[np.newaxis]).T * (Emin + xPhys ** penal * (E0 - Emin))).flatten(order="F")
        K = coo_matrix((sK, (iK, jK)), shape=(ndof, ndof)).tocsc()
        K = K[free, :][:, free]
        u = np.zeros(ndof)
        u[free] = spsolve(K, f[free])
        ue = u[edof]
        ce = np.einsum("ij,jk,ik->i", ue, KE, ue)
        c = float(((Emin + xPhys ** penal * (E0 - Emin)) * ce).sum())
        dc = (-penal * xPhys ** (penal - 1) * (E0 - Emin)) * ce
        dv = np.ones(nelx * nely)
        dc = np.asarray(H * (dc[np.newaxis].T / Hs[np.newaxis].T))[:, 0]
        dv = np.asarray(H * (dv[np.newaxis].T / Hs[np.newaxis].T))[:, 0]
        l1, l2 = 0.0, 1e9
        target = volfrac * n_act
        while (l2 - l1) / (l1 + l2 + 1e-30) > 1e-3:
            lmid = 0.5 * (l2 + l1)
            xnew = np.maximum(0.0, np.maximum(x - move, np.minimum(1.0, np.minimum(x + move, x * np.sqrt(np.maximum(-dc, 0) / dv / lmid)))))
            xnew[~act] = 0.0
            xnew[sol] = 1.0
            xPhys = np.asarray(H * xnew[np.newaxis].T / Hs[np.newaxis].T)[:, 0]
            xPhys[~act] = 0.0
            xPhys[sol] = 1.0
            if xPhys.sum() > target:
                l1 = lmid
            else:
                l2 = lmid
        x = xnew
    return xPhys.reshape((nelx, nely)).T, c


# ---------------------------------------------------------------- contour tracing

def _marching_squares(field: np.ndarray, level: float) -> List[np.ndarray]:
    """Closed iso-contours of a field that is padded with zeros (so every contour closes). Returns loops of (col, row)
    points."""
    f = np.pad(field, 1, constant_values=0.0)
    ny, nx = f.shape
    segs = []

    def interp(p1, p2, v1, v2):
        t = (level - v1) / (v2 - v1) if v2 != v1 else 0.5
        return (p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1]))

    for j in range(ny - 1):
        for i in range(nx - 1):
            v = (f[j, i], f[j, i + 1], f[j + 1, i + 1], f[j + 1, i])
            p = ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))
            idx = sum(1 << k for k in range(4) if v[k] >= level)
            if idx in (0, 15):
                continue
            e = {}
            for k in range(4):
                a, b = k, (k + 1) % 4
                if (v[a] >= level) != (v[b] >= level):
                    e[k] = interp(p[a], p[b], v[a], v[b])
            ks = sorted(e)
            if len(ks) == 2:
                segs.append((e[ks[0]], e[ks[1]]))
            else:   # saddle: decide by the centre value
                centre = sum(v) / 4
                if (centre >= level) == (v[0] >= level):
                    segs += [(e[0], e[1]), (e[2], e[3])] if v[0] >= level else [(e[3], e[0]), (e[1], e[2])]
                else:
                    segs += [(e[3], e[0]), (e[1], e[2])] if v[0] >= level else [(e[0], e[1]), (e[2], e[3])]
    # chain segments into loops
    key = lambda q: (round(q[0], 6), round(q[1], 6))
    adj: Dict = {}
    for a, b in segs:
        adj.setdefault(key(a), []).append(key(b))
        adj.setdefault(key(b), []).append(key(a))
    loops, seen = [], set()
    for start in list(adj):
        if start in seen:
            continue
        loop = [start]
        seen.add(start)
        prev, cur = None, start
        while True:
            nxt = [q for q in adj[cur] if q != prev and (q not in seen or (q == start and len(loop) > 2))]
            if not nxt:
                break
            q = nxt[0]
            if q == start:
                break
            loop.append(q)
            seen.add(q)
            prev, cur = cur, q
        if len(loop) >= 4:
            loops.append(np.array(loop) - 1.0)   # undo the pad
    return loops


def _simplify(pts: np.ndarray, tol: float) -> np.ndarray:
    """Douglas-Peucker on a closed loop."""
    def dp(a):
        if len(a) < 3:
            return a
        s, e = a[0], a[-1]
        d = e - s
        n = np.hypot(*d)
        # 2-D cross product by hand: NumPy 2 rejects np.cross on 2-vectors
        dist = np.abs(d[0] * (a - s)[:, 1] - d[1] * (a - s)[:, 0]) / n if n > 1e-12 else np.hypot(*(a - s).T)
        k = int(np.argmax(dist))
        if dist[k] > tol:
            return np.vstack([dp(a[:k + 1])[:-1], dp(a[k:])])
        return np.vstack([s, e])
    far = int(np.argmax(np.hypot(*(pts - pts[0]).T)))
    return np.vstack([dp(pts[:far + 1])[:-1], dp(np.vstack([pts[far:], pts[:1]]))[:-1]])


def _area(p: np.ndarray) -> float:
    return 0.5 * float(np.dot(p[:, 0], np.roll(p[:, 1], -1)) - np.dot(p[:, 1], np.roll(p[:, 0], -1)))


# ---------------------------------------------------------------- public API

def topopt_plate(width: float = None, height: float = None, thickness: float = 5.0, supports=(), loads=(), holes=(),
                 keep=(), outline: Optional[Sequence[Tuple[float, float]]] = None, volfrac: float = 0.4,
                 nelx: int = 120, iters: int = 60, ring: float = 2.5, min_feature: float = None, level: float = 0.5,
                 smooth: float = None, curve: str = "polyline", blur: float = 1.0):
    """Topology-optimised plate as a build123d Part (extruded along +Z from z = 0). Returns (part, info) where info
    has the density field, the compliance and the solid fraction of the traced part."""
    from build123d import Circle, Part, Polyline, Pos, extrude, make_face, Plane
    if outline is None:
        outline = [(0, 0), (width, 0), (width, height), (0, height)]
    xs, ys = [p[0] for p in outline], [p[1] for p in outline]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    h = (x1 - x0) / nelx
    nely = max(4, int(round((y1 - y0) / h)))
    # element centres (row 0 = top)
    cx = x0 + (np.arange(nelx) + 0.5) * h
    cy = y1 - (np.arange(nely) + 0.5) * h
    CX, CY = np.meshgrid(cx, cy)
    active = _point_in_poly(CX, CY, outline)
    solid = np.zeros_like(active)
    for (hx, hy, r) in holes:
        active &= np.hypot(CX - hx, CY - hy) > r
    for (kx, ky, r) in list(keep) + [(s[0], s[1], s[2] + ring) for s in supports] + [(l[0], l[1], l[4] + ring) for l in loads]:
        solid |= np.hypot(CX - kx, CY - ky) <= r
    solid &= active
    rmin = (min_feature / h / 2 if min_feature else 1.6)
    dens, comp = simp(nelx, nely, h, x0, y1 - nely * h, supports, loads, active, solid, volfrac, rmin=max(rmin, 1.2), iters=iters)
    field = np.where(active, dens, 0.0)
    trace = field
    if blur:                                  # smooth the density before tracing: organic outlines, no staircase
        from scipy.ndimage import gaussian_filter
        trace = np.where(active, gaussian_filter(field, blur), 0.0)
        trace[solid] = np.maximum(trace[solid], 1.0)
    loops = _marching_squares(trace, level)
    tol = smooth if smooth is not None else 0.15 * h
    polys = []
    for lp in loops:
        pts = np.column_stack([x0 + (lp[:, 0] + 0.5) * h, y1 - (lp[:, 1] + 0.5) * h])
        pts = _simplify(pts, tol)
        if len(pts) >= 3 and abs(_area(pts)) > (2 * h) ** 2:
            polys.append(pts)
    # even-odd nesting: a loop inside an odd number of other loops is a hole
    def inside(p, q):
        return bool(_point_in_poly(np.array([p[0][0]]), np.array([p[0][1]]), [tuple(v) for v in q])[0])
    part = None
    order = sorted(polys, key=lambda p: -abs(_area(p)))
    for i, p in enumerate(order):
        depth = sum(1 for j, q in enumerate(order) if j != i and abs(_area(q)) > abs(_area(p)) and inside(p, q))
        face = None
        if curve == "spline" and len(p) >= 5:          # smooth, moulded outline through the simplified trace
            try:
                from build123d import Spline, Wire
                sp = Spline(*[tuple(v) for v in p], periodic=True)
                face = make_face(Wire([sp]))
                if not face.is_valid or face.area <= 0:
                    face = None
            except Exception:
                face = None
        if face is None:
            face = make_face(Polyline(*[tuple(v) for v in p], close=True))
        solid_p = extrude(face, thickness)
        if depth % 2 == 0:
            part = solid_p if part is None else part + solid_p
        elif part is not None:
            part = part - solid_p
    for (hx, hy, r) in holes:
        if part is not None:
            part = part - Pos(hx, hy, -1) * extrude(Circle(r), thickness + 2)
    info = {"density": field, "compliance": comp, "cell": h, "loops": len(polys),
            "solid_fraction": float(field[active].mean()) if active.any() else 0.0}
    return part, info
