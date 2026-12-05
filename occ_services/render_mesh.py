"""
Dependency-light headless renderer for CAD meshes (numpy + Pillow only).

The previous verification path rendered with trimesh's pyglet viewer, which
needs an OpenGL context (a display or xvfb) and silently disabled verification
when one wasn't available. This module rasterizes triangles in pure numpy so
renders work everywhere the backend runs, and adds two CAD-specific outputs:

  * ``render_views``   — shaded views with crisp black feature edges
                         (what a CAD viewport looks like)
  * ``render_drawing`` — a third-angle orthographic engineering drawing
                         (front / top / right + iso) with visible lines solid,
                         hidden lines dashed, and overall dimensions annotated.

Both work on any ``trimesh.Trimesh`` so they serve generated models and
ground-truth STL files alike.
"""

from __future__ import annotations

import io
import math
import threading
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageFont

try:
    import trimesh
except Exception:  # pragma: no cover - trimesh is a hard dependency of the backend
    trimesh = None


# ---------------------------------------------------------------------------
# Camera helpers
# ---------------------------------------------------------------------------

def _look_rotation(direction: Sequence[float], up: Sequence[float]) -> np.ndarray:
    """Rotation whose rows are the camera (right, up, back) axes.

    ``direction`` points from the camera toward the object.
    """
    d = np.asarray(direction, dtype=float)
    d = d / np.linalg.norm(d)
    u = np.asarray(up, dtype=float)
    if abs(np.dot(d, u / np.linalg.norm(u))) > 0.999:
        u = np.array([0.0, 1.0, 0.0]) if abs(d[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    right = np.cross(d, u)
    right /= np.linalg.norm(right)
    true_up = np.cross(right, d)
    back = -d
    return np.stack([right, true_up, back])


# Named views: (direction camera->object, up vector). Z is up in build123d.
VIEWS: Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]] = {
    "iso": ((-1.0, 1.0, -0.8), (0, 0, 1)),        # from +X,-Y,+Z looking in
    "iso_back": ((1.0, -1.0, -0.8), (0, 0, 1)),
    "iso_below": ((-1.0, 1.0, 0.8), (0, 0, 1)),
    "front": ((0.0, 1.0, 0.0), (0, 0, 1)),        # looking along +Y (sees XZ)
    "back": ((0.0, -1.0, 0.0), (0, 0, 1)),
    "top": ((0.0, 0.0, -1.0), (0, 1, 0)),         # looking down -Z (sees XY)
    "bottom": ((0.0, 0.0, 1.0), (0, -1, 0)),
    "right": ((-1.0, 0.0, 0.0), (0, 0, 1)),       # looking along -X (sees YZ)
    "left": ((1.0, 0.0, 0.0), (0, 0, 1)),
}


# ---------------------------------------------------------------------------
# Mesh utilities
# ---------------------------------------------------------------------------

def load_mesh(path: str) -> "trimesh.Trimesh":
    m = trimesh.load(path, force="mesh")
    if isinstance(m, trimesh.Scene):
        m = m.dump(concatenate=True)
    return m


def feature_edges(mesh: "trimesh.Trimesh", angle_deg: float = 25.0) -> np.ndarray:
    """Edges (vertex index pairs) that are creases, boundaries or open edges. Kept in the mesh's own cache (trimesh
    clears it when the mesh changes): a drawing and a view sheet ask for the same mesh's edges a dozen times."""
    key = f"_feature_edges_{float(angle_deg)!r}"
    try:
        hit = mesh._cache[key]
    except Exception:                                     # noqa: BLE001  (not a trimesh, or no cache)
        hit = None
    if hit is not None:
        return hit.copy()
    out = _feature_edges(mesh, angle_deg)
    try:
        mesh._cache[key] = out.copy()
    except Exception:                                     # noqa: BLE001
        pass
    return out


def _unique_rows_counts(e: np.ndarray):
    """np.unique(e, axis=0, return_counts=True) for (n, 2) non-negative ints, through a 1-D key (same rows, same
    lexicographic order; ~10x faster on a quarter-million-face mesh)"""
    e = np.asarray(e)
    if e.ndim != 2 or e.shape[1] != 2 or not len(e) or e.min() < 0 or not np.issubdtype(e.dtype, np.integer):
        return np.unique(e, axis=0, return_counts=True)
    m = int(e[:, 1].max()) + 1
    if int(e[:, 0].max()) >= (2 ** 62) // max(m, 1):
        return np.unique(e, axis=0, return_counts=True)
    k = e[:, 0].astype(np.int64) * m + e[:, 1].astype(np.int64)
    u, counts = np.unique(k, return_counts=True)
    return np.stack([u // m, u % m], axis=1).astype(e.dtype), counts


def _feature_edges(mesh, angle_deg):
    edges = []
    try:
        adj = mesh.face_adjacency
        angles = mesh.face_adjacency_angles
        sharp = adj_edges = mesh.face_adjacency_edges
        sharp = adj_edges[angles > math.radians(angle_deg)]
        edges.append(sharp)
    except Exception:
        pass
    try:
        # Boundary edges: appear in exactly one face.
        e = mesh.edges_sorted
        uniq, counts = _unique_rows_counts(e)
        edges.append(uniq[counts == 1])
    except Exception:
        pass
    if not edges:
        return np.zeros((0, 2), dtype=int)
    return np.concatenate(edges, axis=0)


def silhouette_edges(mesh: "trimesh.Trimesh", view_dir: np.ndarray) -> np.ndarray:
    """Edges where one adjacent face points toward the camera and the other away."""
    try:
        adj = mesh.face_adjacency
        n = mesh.face_normals
        facing = n @ view_dir < 0
        mask = facing[adj[:, 0]] != facing[adj[:, 1]]
        return mesh.face_adjacency_edges[mask]
    except Exception:
        return np.zeros((0, 2), dtype=int)


# ---------------------------------------------------------------------------
# Rasterizer
# ---------------------------------------------------------------------------

class _Raster:
    """Orthographic z-buffer rasterizer."""

    def __init__(self, w: int, h: int):
        self.w, self.h = w, h
        self.depth = np.full((h, w), np.inf, dtype=np.float64)
        self.face = np.full((h, w), -1, dtype=np.int64)

    def draw_triangles(self, pts: np.ndarray, depth: np.ndarray, tris: np.ndarray,
                       near: Optional[float] = None) -> None:
        """pts: (V,2) pixel coords; depth: (V,) smaller = closer; tris: (F,3).

        ``near`` clips away fragments closer than that depth (section views). Compiled (numba) when available:
        the same pixel-centre coverage test, about 100x faster than the per-triangle numpy loop kept as fallback.
        """
        k = _raster_kernel()
        if k is not None:
            k(np.ascontiguousarray(pts, dtype=np.float64), np.ascontiguousarray(depth, dtype=np.float64),
              np.ascontiguousarray(tris, dtype=np.int64), self.w, self.h, self.depth, self.face,
              -np.inf if near is None else float(near))
            return
        w, h = self.w, self.h
        P = pts[tris]            # (F,3,2)
        D = depth[tris]          # (F,3)
        xmin = np.clip(np.floor(P[:, :, 0].min(1)).astype(int), 0, w - 1)
        xmax = np.clip(np.ceil(P[:, :, 0].max(1)).astype(int), 0, w - 1)
        ymin = np.clip(np.floor(P[:, :, 1].min(1)).astype(int), 0, h - 1)
        ymax = np.clip(np.ceil(P[:, :, 1].max(1)).astype(int), 0, h - 1)
        (x0, y0), (x1, y1), (x2, y2) = P[:, 0].T, P[:, 1].T, P[:, 2].T
        area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
        valid = np.abs(area) > 1e-12
        for i in np.nonzero(valid)[0]:
            xs = np.arange(xmin[i], xmax[i] + 1)
            ys = np.arange(ymin[i], ymax[i] + 1)
            if xs.size == 0 or ys.size == 0:
                continue
            gx, gy = np.meshgrid(xs + 0.5, ys + 0.5)
            a = area[i]
            w0 = ((x1[i] - gx) * (y2[i] - gy) - (x2[i] - gx) * (y1[i] - gy)) / a
            w1 = ((x2[i] - gx) * (y0[i] - gy) - (x0[i] - gx) * (y2[i] - gy)) / a
            w2 = 1.0 - w0 - w1
            inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
            if not inside.any():
                continue
            z = w0 * D[i, 0] + w1 * D[i, 1] + w2 * D[i, 2]
            sub_d = self.depth[ys[0]:ys[-1] + 1, xs[0]:xs[-1] + 1]
            sub_f = self.face[ys[0]:ys[-1] + 1, xs[0]:xs[-1] + 1]
            if near is not None:
                inside &= z >= near
            closer = inside & (z < sub_d)
            sub_d[closer] = z[closer]
            sub_f[closer] = i


_KERNELS: Dict[str, object] = {}
# numba's default threading layer (workqueue) aborts the whole process when two threads run its parallel kernels at
# once, and the renders run in a thread pool: one call at a time (each call already uses every core)
_PAR_LOCK = threading.RLock()


def _locked(kernel):
    def call(*a):
        with _PAR_LOCK:
            return kernel(*a)
    return call


def _raster_kernel():
    """numba z-buffer kernel with _Raster's exact coverage rule (None without numba). The image is cut into bands of
    rows shared out among the threads; each band takes the triangles in their order, so every pixel sees the same
    triangles in the same order as a single pass would (the same picture, bit for bit)."""
    if "raster" in _KERNELS:
        return _KERNELS["raster"]
    try:
        import numba
    except Exception:
        _KERNELS["raster"] = None
        return None

    @numba.njit(cache=True, parallel=True)
    def raster_bands(pts, dep, tris, W, H, zb, fid, near, nt):
        n = tris.shape[0]
        ylo = np.empty(n, np.int64)
        yhi = np.empty(n, np.int64)
        for i in numba.prange(n):
            a, b, c = tris[i, 0], tris[i, 1], tris[i, 2]
            x0, y0, x1, y1, x2, y2 = pts[a, 0], pts[a, 1], pts[b, 0], pts[b, 1], pts[c, 0], pts[c, 1]
            area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
            if abs(area) <= 1e-12:
                ylo[i] = H
                yhi[i] = -1
                continue
            ylo[i] = min(max(int(np.floor(min(y0, y1, y2))), 0), H - 1)
            yhi[i] = min(max(int(np.ceil(max(y0, y1, y2))), 0), H - 1)
        nb = nt * 8
        bh = (H + nb - 1) // nb
        for t in numba.prange(nt):
            for band in range(t, nb, nt):
                by0 = band * bh
                by1 = min(H, by0 + bh) - 1
                if by0 > by1:
                    continue
                for i in range(n):
                    if yhi[i] < by0 or ylo[i] > by1:
                        continue
                    a, b, c = tris[i, 0], tris[i, 1], tris[i, 2]
                    x0, y0, x1, y1, x2, y2 = pts[a, 0], pts[a, 1], pts[b, 0], pts[b, 1], pts[c, 0], pts[c, 1]
                    area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
                    xmin = min(max(int(np.floor(min(x0, x1, x2))), 0), W - 1)
                    xmax = min(max(int(np.ceil(max(x0, x1, x2))), 0), W - 1)
                    for y in range(max(ylo[i], by0), min(yhi[i], by1) + 1):
                        gy = y + 0.5
                        for x in range(xmin, xmax + 1):
                            gx = x + 0.5
                            w0 = ((x1 - gx) * (y2 - gy) - (x2 - gx) * (y1 - gy)) / area
                            w1 = ((x2 - gx) * (y0 - gy) - (x0 - gx) * (y2 - gy)) / area
                            w2 = 1.0 - w0 - w1
                            if w0 < -1e-6 or w1 < -1e-6 or w2 < -1e-6:
                                continue
                            z = w0 * dep[a] + w1 * dep[b] + w2 * dep[c]
                            if z < near:
                                continue
                            if z < zb[y, x]:
                                zb[y, x] = z
                                fid[y, x] = i

    def raster(pts, dep, tris, W, H, zb, fid, near):
        raster_bands(pts, dep, tris, W, H, zb, fid, near, numba.get_num_threads())
    _KERNELS["raster"] = _locked(raster)
    return _KERNELS["raster"]


def _minmax_kernel():
    """numba: per-column (min, max) of an (N, k) array, in parallel (None without numba)"""
    if "minmax" in _KERNELS:
        return _KERNELS["minmax"]
    try:
        import numba
    except Exception:
        _KERNELS["minmax"] = None
        return None

    @numba.njit(cache=True, parallel=True)
    def minmax(a, nchunk):
        n, k = a.shape
        lo = np.empty((nchunk, k))
        hi = np.empty((nchunk, k))
        step = (n + nchunk - 1) // nchunk
        for c in numba.prange(nchunk):
            for j in range(k):
                lo[c, j] = np.inf
                hi[c, j] = -np.inf
            for i in range(c * step, min(n, (c + 1) * step)):
                for j in range(k):
                    x = a[i, j]
                    if x < lo[c, j]:
                        lo[c, j] = x
                    if x > hi[c, j]:
                        hi[c, j] = x
        mn = np.empty(k)
        mx = np.empty(k)
        for j in range(k):
            mn[j] = lo[:, j].min()
            mx[j] = hi[:, j].max()
        return mn, mx
    _KERNELS["minmax"] = _locked(minmax)
    return _KERNELS["minmax"]


def _col_minmax(a: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """(a.min(0), a.max(0)) of a non-empty (N, k) float array"""
    k = _minmax_kernel()
    if k is None or len(a) < 4096:
        return a.min(axis=0), a.max(axis=0)
    return k(a, 64)


def _ao_kernel():
    """numba: color_render's screen-space occlusion sum, the same arithmetic in the same order per pixel (None
    without numba)"""
    if "ao" in _KERNELS:
        return _KERNELS["ao"]
    try:
        import numba
    except Exception:
        _KERNELS["ao"] = None
        return None

    @numba.njit(cache=True, parallel=True)
    def ao(zz, rrs, den, lim):
        h, w = zz.shape
        occ = np.zeros((h, w))
        DX = np.array([1, 0, 1, 1])                    # the lines (1, 0), (0, 1), (1, 1), (1, -1)
        DY = np.array([0, 1, 1, -1])
        for y in numba.prange(h):
            for x in range(w):
                s = 0.0
                z0 = zz[y, x]
                for k in range(rrs.shape[0]):
                    rr = rrs[k]
                    for j in range(4):
                        dx, dy = DX[j], DY[j]
                        ya, xa, yb, xb = y + dy * rr, x + dx * rr, y - dy * rr, x - dx * rr
                        if ya < 0 or ya >= h or xa < 0 or xa >= w or yb < 0 or yb >= h or xb < 0 or xb >= w:
                            continue                       # a neighbour off the picture: NaN, counted as 0
                        d = z0 - 0.5 * (zz[ya, xa] + zz[yb, xb])
                        if d != d:
                            continue
                        q = d / den[k]
                        if q < 0.0:
                            q = 0.0
                        elif q > 1.0:
                            q = 1.0
                        if not (d < lim[k]):
                            q = 0.0
                        s += q
                occ[y, x] = s
        return occ
    _KERNELS["ao"] = _locked(ao)
    return _KERNELS["ao"]


def _vis_kernel():
    """numba: per-sample visibility of edge samples against the 3x3 minimum of the z-buffer."""
    if "vis" in _KERNELS:
        return _KERNELS["vis"]
    try:
        import numba
    except Exception:
        _KERNELS["vis"] = None
        return None

    @numba.njit(cache=True)
    def vis(xs, ys, ds, zbuf, slack):
        h, w = zbuf.shape
        out = np.zeros(xs.shape[0], dtype=np.bool_)
        for k in range(xs.shape[0]):
            ix, iy = int(xs[k]), int(ys[k])
            best = np.inf
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    jx, jy = ix + dx, iy + dy
                    if 0 <= jx < w and 0 <= jy < h:
                        if zbuf[jy, jx] < best:
                            best = zbuf[jy, jx]
            out[k] = ds[k] <= best + slack
        return out
    _KERNELS["vis"] = _locked(vis)
    return _KERNELS["vis"]


def _project(mesh, view: str, size: int, margin: float = 0.08,
             fit_extent: Optional[float] = None, center: Optional[np.ndarray] = None):
    direction, up = VIEWS[view]
    R = _look_rotation(direction, up)
    v = np.asarray(mesh.vertices, dtype=float)
    c = mesh.bounds.mean(0) if center is None else center
    cam = (v - c) @ R.T          # x right, y up, z toward camera
    if center is None:           # centre the projected outline (the projected bbox centre can sit off-centre)
        cam[:, :2] -= (cam[:, :2].min(0) + cam[:, :2].max(0)) / 2
    if fit_extent is None:
        ext = np.ptp(cam[:, :2], axis=0).max()
    else:
        ext = fit_extent
    ext = ext if ext > 1e-12 else 1.0
    scale = size * (1 - 2 * margin) / ext
    px = np.empty((len(v), 2))
    px[:, 0] = size / 2 + cam[:, 0] * scale
    px[:, 1] = size / 2 - cam[:, 1] * scale
    depth = -cam[:, 2]
    return px, depth, R, scale


def _edge_visibility(px, depth, edges, zbuf, samples_per_px: float = 1.0, near: Optional[float] = None):
    """Split each edge into sampled segments tagged visible/hidden via the z-buffer.

    With ``near``, samples in front of the clip plane are dropped entirely.
    """
    h, w = zbuf.shape
    tol = 1e-3 * (np.nanmax(depth) - np.nanmin(depth) + 1e-9) + 1e-9
    edges = np.asarray(edges, dtype=np.int64).reshape(-1, 2)
    if len(edges) == 0:
        return []
    p0, p1 = px[edges[:, 0]], px[edges[:, 1]]
    d0, d1 = depth[edges[:, 0]], depth[edges[:, 1]]
    ns = np.maximum(2, (np.hypot(*(p1 - p0).T) * samples_per_px).astype(int) + 1)
    # all edges' samples in one batch (t = 0..1 in n steps per edge, as np.linspace would give)
    idx = np.repeat(np.arange(len(edges)), ns)
    start = np.concatenate([[0], np.cumsum(ns)[:-1]])
    t = (np.arange(ns.sum()) - start[idx]) / (ns[idx] - 1)
    XS = p0[idx, 0] + (p1[idx, 0] - p0[idx, 0]) * t
    YS = p0[idx, 1] + (p1[idx, 1] - p0[idx, 1]) * t
    DS = d0[idx] + (d1[idx] - d0[idx]) * t
    k = _vis_kernel()
    if k is not None:
        VIS = k(XS, YS, DS, np.ascontiguousarray(zbuf, dtype=np.float64), tol * 20)
    else:
        from scipy.ndimage import minimum_filter
        zmin = minimum_filter(zbuf, size=3, mode="constant", cval=np.inf)
        ix = XS.astype(int)
        iy = YS.astype(int)
        inb = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        best = np.full(len(XS), np.inf)
        best[inb] = zmin[iy[inb], ix[inb]]
        VIS = DS <= best + tol * 20
    KEEP = np.ones(len(XS), dtype=bool) if near is None else DS >= near
    # run-length segments, all edges at once: a run starts at an edge's first sample or where (visible, kept) changes;
    # it is drawn from its first sample to the next run's first (the edge's last sample at the end), if kept
    VIS = np.asarray(VIS, dtype=bool)
    state = VIS.astype(np.int8) * 2 + KEEP.astype(np.int8)
    first = np.zeros(len(XS), dtype=bool)
    first[start] = True
    brk = first.copy()
    brk[1:] |= state[1:] != state[:-1]
    st = np.flatnonzero(brk)
    nxt = np.append(st[1:], len(XS))                   # the next run's first sample (or the end)
    last = (start + ns - 1)[idx[st]]                   # the edge's last sample
    en = np.minimum(nxt, last)
    sel = KEEP[st]
    st, en = st[sel], en[sel]
    return list(zip(XS[st].tolist(), YS[st].tolist(), XS[en].tolist(), YS[en].tolist(), VIS[st].tolist()))


def _shade(mesh, R, raster: _Raster, base_rgb=(150, 170, 200)) -> np.ndarray:
    h, w = raster.depth.shape
    img = np.full((h, w, 3), 255, dtype=np.float64)
    mask = raster.face >= 0
    if not mask.any():
        return img.astype(np.uint8)
    normals = np.asarray(mesh.face_normals) @ R.T  # camera space
    light1 = np.array([0.4, 0.6, 0.7]); light1 /= np.linalg.norm(light1)
    light2 = np.array([-0.6, -0.2, 0.5]); light2 /= np.linalg.norm(light2)
    n = normals[raster.face[mask]]
    # two-sided lighting keeps inverted normals readable
    lam = 0.25 + 0.6 * np.abs(n @ light1) + 0.2 * np.clip(n @ light2, 0, 1)
    lam = np.clip(lam, 0, 1.15)
    base = np.asarray(base_rgb, dtype=float)
    img[mask] = np.clip(base[None, :] * lam[:, None] + 30, 0, 255)
    return img.astype(np.uint8)


def _draw_segments(draw: ImageDraw.ImageDraw, segs, ss: int, visible_color=(20, 20, 20),
                   hidden_color=(120, 120, 120), show_hidden=False, width=1):
    # hidden first so coincident visible lines win
    if show_hidden:
        for x0, y0, x1, y1, vis in segs:
            if not vis:
                _dashed(draw, (x0 * ss, y0 * ss), (x1 * ss, y1 * ss), hidden_color, width=max(1, width - 1))
    for x0, y0, x1, y1, vis in segs:
        if vis:
            draw.line([(x0 * ss, y0 * ss), (x1 * ss, y1 * ss)], fill=visible_color, width=width)


def _dashed(draw, p0, p1, color, width=1, dash=6.0, gap=4.0):
    x0, y0 = p0
    x1, y1 = p1
    L = math.hypot(x1 - x0, y1 - y0)
    if L < 1e-9:
        return
    ux, uy = (x1 - x0) / L, (y1 - y0) / L
    s = 0.0
    while s < L:
        e = min(s + dash, L)
        draw.line([(x0 + ux * s, y0 + uy * s), (x0 + ux * e, y0 + uy * e)], fill=color, width=width)
        s = e + gap


def _font(size: int):
    for name in ("DejaVuSans.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", "Arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except Exception:
            continue
    return ImageFont.load_default()


# ---------------------------------------------------------------------------
# Public API
# ---------------------------------------------------------------------------

def render_view(mesh, view: str = "iso", size: int = 512, edges: bool = True,
                label: Optional[str] = None) -> Image.Image:
    """Shaded render with feature edges for one named view."""
    raster = _Raster(size, size)
    px, depth, R, _ = _project(mesh, view, size)
    raster.draw_triangles(px, depth, np.asarray(mesh.faces))
    img = Image.fromarray(_shade(mesh, R, raster))
    if edges:
        view_dir = -R[2]
        e = np.concatenate([feature_edges(mesh), silhouette_edges(mesh, view_dir)])
        if len(e):
            e = np.unique(np.sort(e, axis=1), axis=0)
            segs = _edge_visibility(px, depth, e, raster.depth)
            _draw_segments(ImageDraw.Draw(img), segs, 1, visible_color=(25, 25, 35))
    if label:
        ImageDraw.Draw(img).text((8, 6), label, fill=(60, 60, 60), font=_font(14))
    return img


def render_views(mesh, views: Sequence[str] = ("iso", "iso_back", "top", "front"),
                 size: int = 512) -> List[Tuple[str, bytes]]:
    out = []
    for v in views:
        img = render_view(mesh, v, size=size, label=v)
        buf = io.BytesIO()
        img.save(buf, format="PNG")
        out.append((v, buf.getvalue()))
    return out


def contact_sheet(mesh, views: Sequence[str] = ("iso", "iso_back", "front", "top", "right", "iso_below"),
                  size: int = 360, cols: int = 3) -> Image.Image:
    imgs = [render_view(mesh, v, size=size, label=v) for v in views]
    rows = math.ceil(len(imgs) / cols)
    sheet = Image.new("RGB", (cols * size, rows * size), (255, 255, 255))
    for i, im in enumerate(imgs):
        sheet.paste(im, ((i % cols) * size, (i // cols) * size))
        ImageDraw.Draw(sheet).rectangle(
            [(i % cols) * size, (i // cols) * size, (i % cols + 1) * size - 1, (i // cols + 1) * size - 1],
            outline=(210, 210, 210))
    return sheet


PART_RGB = [(159, 182, 209), (217, 166, 107), (143, 191, 154), (199, 146, 184), (224, 207, 122),
            (134, 195, 204), (201, 161, 143), (169, 169, 201)]


def exploded_view(parts: Sequence[Tuple[str, "trimesh.Trimesh"]], view: str = "iso", size: int = 900,
                  factor: float = 0.8, labels: bool = True, title: Optional[str] = None,
                  offsets: Optional[Dict[str, Sequence[float]]] = None) -> Image.Image:
    """Assembly with every part pushed away from the assembly centre (by ``factor`` x its offset) and
    coloured per part, so hidden parts (servos in cradles, gears in housings) become visible. ``offsets``: the
    program's EXPLODE ({part: (dx, dy, dz)} mm; parts it leaves out stay put) instead of that rule."""
    if trimesh is None or not parts:
        return Image.new("RGB", (size, size), (255, 255, 255))
    allb = np.array([m.bounds for _, m in parts])
    c = (allb[:, 0].min(0) + allb[:, 1].max(0)) / 2
    vol = np.prod(allb[:, 1] - allb[:, 0], axis=1)
    moved, face_part = [], []
    for i, (name, m) in enumerate(parts):
        if offsets is not None:
            mm = m.copy()
            mm.apply_translation(np.asarray(offsets.get(name, (0.0, 0.0, 0.0)), float))
            moved.append(mm)
            face_part.append(np.full(len(mm.faces), i))
            continue
        pc = m.bounds.mean(0)
        off = factor * (pc - c)
        # nested parts (a servo in its cradle, a cap on it): push out of the container they mostly sit in
        best, share = None, 0.0
        for k in range(len(parts)):
            if k == i or vol[k] <= vol[i]:
                continue
            lo, hi = np.maximum(allb[i, 0], allb[k, 0]), np.minimum(allb[i, 1], allb[k, 1])
            inter = float(np.prod(np.clip(hi - lo, 0, None)))
            f = inter / (vol[i] or 1.0)
            if f > share:
                best, share = k, f
        if best is not None and share > 0.5:
            d = pc - allb[best].mean(0)
            if np.linalg.norm(d) < 1e-6 * (np.linalg.norm(allb[best, 1] - allb[best, 0]) + 1):
                ext = allb[best, 1] - allb[best, 0]
                d = np.eye(3)[int(np.argmin(ext))]            # concentric: leave along the container's thinnest axis
            off = off + d / np.linalg.norm(d) * 1.1 * float(np.max(allb[i, 1] - allb[i, 0]))
        mm = m.copy()
        mm.apply_translation(off)
        moved.append(mm)
        face_part.append(np.full(len(mm.faces), i))
    mesh = trimesh.util.concatenate(moved)
    fp = np.concatenate(face_part)
    raster = _Raster(size, size)
    px, depth, R, scale = _project(mesh, view, size, margin=0.06)
    raster.draw_triangles(px, depth, np.asarray(mesh.faces))
    img = np.full((size, size, 3), 255, dtype=np.float64)
    mask = raster.face >= 0
    if mask.any():
        n = np.asarray(mesh.face_normals) @ R.T
        l1 = np.array([0.4, 0.6, 0.7]); l1 /= np.linalg.norm(l1)
        l2 = np.array([-0.6, -0.2, 0.5]); l2 /= np.linalg.norm(l2)
        f = raster.face[mask]
        lam = np.clip(0.3 + 0.55 * np.abs(n[f] @ l1) + 0.2 * np.clip(n[f] @ l2, 0, 1), 0, 1.15)
        base = np.array(PART_RGB, dtype=float)[fp[f] % len(PART_RGB)]
        img[mask] = np.clip(base * lam[:, None] + 15, 0, 255)
    out = Image.fromarray(img.astype(np.uint8))
    e = np.concatenate([feature_edges(mesh), silhouette_edges(mesh, -R[2])])
    if len(e):
        e = np.unique(np.sort(e, axis=1), axis=0)
        _draw_segments(ImageDraw.Draw(out), _edge_visibility(px, depth, e, raster.depth), 1, visible_color=(35, 40, 50))
    d = ImageDraw.Draw(out)
    if labels:
        small = _font(max(10, size // 70))
        cen = (np.asarray(mesh.vertices) - mesh.bounds.mean(0))
        offs = 0
        for i, mm in enumerate(moved):
            q = mm.bounds.mean(0)
            v = (q - mesh.bounds.mean(0)) @ R.T
            x, y = size / 2 + v[0] * scale, size / 2 - v[1] * scale
            name = parts[i][0]
            w = d.textlength(name, font=small)
            d.rectangle([x - w / 2 - 3, y - 8, x + w / 2 + 3, y + 8], fill=(255, 255, 255))
            d.text((x - w / 2, y - 7), name, fill=(30, 30, 30), font=small)
    d.text((10, 8), title or f"EXPLODED ({len(parts)} parts)", fill=(0, 0, 0), font=_font(max(12, size // 60)))
    return out


def _fmt(x: float) -> str:
    if x == 0:
        return "0"
    mag = abs(x)
    if mag >= 100:
        return f"{x:.1f}".rstrip("0").rstrip(".")
    if mag >= 1:
        return f"{x:.2f}".rstrip("0").rstrip(".")
    return f"{x:.4f}".rstrip("0").rstrip(".")


def _dim_line(draw, p0, p1, text, font, offset_dir, color=(0, 90, 180)):
    """Draw a linear dimension between two points, offset perpendicular."""
    (x0, y0), (x1, y1) = p0, p1
    ox, oy = offset_dir
    a = (x0 + ox, y0 + oy)
    b = (x1 + ox, y1 + oy)
    draw.line([p0, a], fill=color, width=1)
    draw.line([p1, b], fill=color, width=1)
    draw.line([a, b], fill=color, width=1)
    # arrow heads
    L = math.hypot(b[0] - a[0], b[1] - a[1]) or 1.0
    ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
    for (px_, py_), sgn in ((a, 1), (b, -1)):
        tip = (px_, py_)
        base = (px_ + sgn * ux * 9, py_ + sgn * uy * 9)
        nx, ny = -uy * 3.5, ux * 3.5
        draw.polygon([tip, (base[0] + nx, base[1] + ny), (base[0] - nx, base[1] - ny)], fill=color)
    mx, my = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    tw = draw.textlength(text, font=font)
    if abs(ux) > abs(uy):
        draw.rectangle([mx - tw / 2 - 2, my - 17, mx + tw / 2 + 2, my - 2], fill=(255, 255, 255))
        draw.text((mx - tw / 2, my - 17), text, fill=color, font=font)
    else:
        draw.rectangle([mx - tw - 6, my - 8, mx - 3, my + 8], fill=(255, 255, 255))
        draw.text((mx - tw - 5, my - 8), text, fill=color, font=font)


def _circle_callouts(mesh, view: str, px_of, font, draw, max_callouts=4, color=(170, 60, 0)):
    """Detect circular edges visible end-on in this view and annotate their diameters."""
    try:
        direction, _ = VIEWS[view]
        d = np.asarray(direction, dtype=float)
        d /= np.linalg.norm(d)
        # Use planar faces perpendicular to the view axis; boundary loops of their
        # facets that are circular show up as holes / bosses.
        found = []
        for c, rm, rs, n in _facet_loops(mesh, d):
            if rm <= 0 or rs / rm > 0.02:
                continue
            found.append((c, rm))
        # dedupe by (projected center, radius)
        uniq = []
        for c, r in sorted(found, key=lambda t: -t[1]):
            if any(abs(r - r2) < 1e-6 * max(1, r) and np.linalg.norm((c - c2) - np.dot(c - c2, d) * d) < 1e-6 * max(1, r)
                   for c2, r2 in uniq):
                continue
            uniq.append((c, r))
        # group equal radii for "N x ⌀d" callouts
        groups: Dict[float, List[np.ndarray]] = {}
        for c, r in uniq:
            key = round(r, 6)
            groups.setdefault(key, []).append(c)
        labels = 0
        for r, centers in sorted(groups.items(), key=lambda t: -t[0]):
            if labels >= max_callouts:
                break
            c = centers[0]
            cx, cy = px_of(c)
            text = (f"{len(centers)}x " if len(centers) > 1 else "") + f"Ø{_fmt(2 * r)}"
            tx, ty = cx + 18, cy - 22 - 16 * labels
            draw.line([(cx, cy), (tx, ty + 8)], fill=color, width=1)
            draw.text((tx + 2, ty), text, fill=color, font=font)
            labels += 1
    except Exception:
        return


def _facet_loops(mesh, d) -> list:
    """the boundary loops (12+ edges) of the planar facets facing along unit ``d``: [(centre, mean radius, radius
    spread, facet normal)], in facet order. The diameter callouts and the hole table both look for round loops along
    the same axes; kept in the mesh's own cache (cleared when the mesh changes)."""
    key = "_facet_loops_" + repr(tuple(np.round(np.asarray(d, float), 9).tolist()))
    try:
        hit = mesh._cache[key]
    except Exception:                                     # noqa: BLE001
        hit = None
    if hit is not None:
        return hit
    out = []
    verts = mesh.vertices.view(np.ndarray)
    facets, normals = mesh.facets, mesh.facets_normal     # cached properties read once: each access re-hashes the mesh
    rows = mesh.edges_sorted.reshape((-1, 6))
    from trimesh import grouping
    nn = np.asarray(normals, float).reshape((-1, 3))
    along = np.nonzero(np.abs(np.abs(nn @ np.asarray(d, float)) - 1) <= 1e-3)[0] if len(nn) else []
    for fi in along:                                      # (only the facets facing along d: a mesh of 1.6 M triangles
        n = normals[fi]                                   #  has ~750 k facets, and a Python test of each took 12 s)
        # this facet's boundary edges, as trimesh's facets_boundary has them (it builds them for every facet)
        fe = rows[facets[fi]].reshape((-1, 2))
        boundary = fe[grouping.group_rows(fe, require_count=1)]
        if len(boundary) < 12:
            continue
        for loop in trimesh.graph.connected_components(boundary, min_len=12):   # split boundary edges into loops
            pts = verts[loop]
            c = pts.mean(0)
            r = np.linalg.norm(pts - c, axis=1)
            out.append((c, r.mean(), r.std(), n))
    try:
        mesh._cache[key] = out
    except Exception:                                     # noqa: BLE001
        pass
    return out


def _holes_along(mesh, axis_vec) -> List[Tuple[np.ndarray, float]]:
    """Through/blind holes whose axis is parallel to axis_vec: (centre on the entry face, radius).

    Circular boundary loops on planar facets perpendicular to the axis; a loop is a
    hole (not a boss) when the material just under the facet at the loop centre is
    absent.
    """
    d = np.asarray(axis_vec, dtype=float)
    d /= np.linalg.norm(d)
    key = (id(mesh), len(mesh.faces), tuple(np.round(d, 9)))
    if key in _HOLES_MEMO:
        return list(_HOLES_MEMO[key])
    scale = float(mesh.extents.max()) or 1.0
    out = []
    cands, probes = [], []
    try:
        for c, rm, rs, n in _facet_loops(mesh, d):
            if rm <= 0 or rs / rm > 0.02 or rm > 0.45 * scale:
                continue
            cands.append((c, float(rm)))
            probes.append(c - n * 1e-3 * scale)
        if probes:                               # one batched inside test (one ray query), not one per loop
            try:
                inside = _inside_along(mesh, np.asarray(probes), d)
            except Exception:
                try:
                    inside = np.asarray(mesh.contains(np.asarray(probes)), dtype=bool)
                except Exception:
                    inside = np.zeros(len(probes), dtype=bool)
            out = [cr for cr, ins in zip(cands, inside) if not ins]
    except Exception:
        return []
    uniq: List[Tuple[np.ndarray, float]] = []
    for c, r in sorted(out, key=lambda t: (-t[1], tuple(np.round(t[0], 6)))):
        off = lambda a, b: np.linalg.norm((a - b) - np.dot(a - b, d) * d)
        if any(abs(r - r2) < 1e-3 * scale and off(c, c2) < 1e-3 * scale for c2, r2 in uniq):
            continue
        uniq.append((c, r))
    if len(_HOLES_MEMO) > 64:
        _HOLES_MEMO.clear()
    _HOLES_MEMO[key] = list(uniq)
    return uniq


_HOLES_MEMO: Dict[tuple, List] = {}


def _inside_along(mesh, pts: np.ndarray, d: np.ndarray) -> np.ndarray:
    """Point-in-closed-mesh by ray parity along direction d (compiled; trimesh's generic contains() builds millions
    of rtree candidates on a large mesh). The rays are nudged off exact edges/vertices by a tiny irrational offset."""
    k = _parity_kernel()
    d = d / np.linalg.norm(d)
    a = np.cross(d, [1.0, 0, 0] if abs(d[0]) < 0.9 else [0, 1.0, 0])
    a /= np.linalg.norm(a)
    b = np.cross(d, a)
    V = np.asarray(mesh.vertices, dtype=np.float64)
    F = np.asarray(mesh.faces, dtype=np.int64)
    uvt = np.stack([V @ a, V @ b, V @ d], axis=1)
    eps = 1e-6 * (float(mesh.extents.max()) or 1.0)
    P = np.stack([pts @ a + eps * 0.7548776662, pts @ b + eps * 0.5698402910, pts @ d], axis=1)
    if k is None:                    # (no numba: the same parity in numpy, one probe at a time over the faces whose
        return _parity_numpy(uvt, F, P) % 2 == 1      # box holds it; trimesh's contains() took 8 GB on a robot dog)
    return k(np.ascontiguousarray(uvt), F, np.ascontiguousarray(P)) % 2 == 1


def _parity_numpy(uvt, F, P):
    """the parity kernel's count without numba: faces crossed by the ray +t from each probe"""
    T = uvt[F]                                           # (faces, 3 corners, u v t)
    u, v, t = T[..., 0], T[..., 1], T[..., 2]
    den = (v[:, 1] - v[:, 2]) * (u[:, 0] - u[:, 2]) + (u[:, 2] - u[:, 1]) * (v[:, 0] - v[:, 2])
    ok = np.abs(den) >= 1e-18
    umin, umax, vmin, vmax = u.min(1), u.max(1), v.min(1), v.max(1)
    cnt = np.zeros(len(P), dtype=np.int64)
    for q, (pu, pv, pt) in enumerate(P):
        s = np.nonzero(ok & (pu >= umin) & (pu <= umax) & (pv >= vmin) & (pv <= vmax))[0]
        if not len(s):
            continue
        us, vs, ts, dn = u[s], v[s], t[s], den[s]
        l0 = ((vs[:, 1] - vs[:, 2]) * (pu - us[:, 2]) + (us[:, 2] - us[:, 1]) * (pv - vs[:, 2])) / dn
        l1 = ((vs[:, 2] - vs[:, 0]) * (pu - us[:, 2]) + (us[:, 0] - us[:, 2]) * (pv - vs[:, 2])) / dn
        l2 = 1.0 - l0 - l1
        hit = (l0 >= 0) & (l1 >= 0) & (l2 >= 0) & (l0 * ts[:, 0] + l1 * ts[:, 1] + l2 * ts[:, 2] > pt)
        cnt[q] = int(hit.sum())
    return cnt


def _parity_kernel():
    if "parity" in _KERNELS:
        return _KERNELS["parity"]
    try:
        import numba
    except Exception:
        _KERNELS["parity"] = None
        return None

    @numba.njit(cache=True)
    def parity(uvt, F, P):
        n = P.shape[0]
        cnt = np.zeros(n, dtype=np.int64)
        for f in range(F.shape[0]):
            i, j, k = F[f, 0], F[f, 1], F[f, 2]
            u0, v0, t0 = uvt[i, 0], uvt[i, 1], uvt[i, 2]
            u1, v1, t1 = uvt[j, 0], uvt[j, 1], uvt[j, 2]
            u2, v2, t2 = uvt[k, 0], uvt[k, 1], uvt[k, 2]
            den = (v1 - v2) * (u0 - u2) + (u2 - u1) * (v0 - v2)
            if abs(den) < 1e-18:
                continue
            umin, umax = min(u0, u1, u2), max(u0, u1, u2)
            vmin, vmax = min(v0, v1, v2), max(v0, v1, v2)
            for q in range(n):
                pu, pv = P[q, 0], P[q, 1]
                if pu < umin or pu > umax or pv < vmin or pv > vmax:
                    continue
                l0 = ((v1 - v2) * (pu - u2) + (u2 - u1) * (pv - v2)) / den
                l1 = ((v2 - v0) * (pu - u2) + (u0 - u2) * (pv - v2)) / den
                l2 = 1.0 - l0 - l1
                if l0 < 0 or l1 < 0 or l2 < 0:
                    continue
                if l0 * t0 + l1 * t1 + l2 * t2 > P[q, 2]:
                    cnt[q] += 1
        return cnt
    _KERNELS["parity"] = _locked(parity)
    return _KERNELS["parity"]


def hole_table(mesh, max_rows: int = 14) -> List[Dict]:
    """Holes along X, Y and Z with coordinates from the part's minimum corner. Kept in the mesh's own cache: a round
    draws the same mesh three times (drawing.png, the PDF sheet, its 3-column retry) and asks twice per drawing."""
    key = f"_hole_table_{max_rows}"
    try:
        hit = mesh._cache[key]
    except Exception:                                     # noqa: BLE001
        hit = None
    if hit is not None:
        return [dict(r) for r in hit]
    rows = _hole_table(mesh, max_rows)
    try:
        mesh._cache[key] = [dict(r) for r in rows]
    except Exception:                                     # noqa: BLE001
        pass
    return rows


def _hole_table(mesh, max_rows: int) -> List[Dict]:
    b0 = mesh.bounds[0]
    rows = []
    for axis, vec in (("Z", (0, 0, 1)), ("Y", (0, 1, 0)), ("X", (1, 0, 0))):
        for c, r in _holes_along(mesh, vec):
            rel = c - b0
            coords = {"X": rel[0], "Y": rel[1], "Z": rel[2]}
            coords[axis] = None   # position along the hole axis is its entry face; omit
            rows.append({"axis": axis, "d": 2 * r, "centre": c, **coords})
    rows = rows[:max_rows]
    for i, row in enumerate(rows):
        row["id"] = f"H{i + 1}"
    return rows


def z_levels(mesh, max_levels: int = 6) -> List[float]:
    """Heights (from the bottom) of significant horizontal planar faces, excluding top and bottom."""
    return axis_levels(mesh, 2, max_levels)


def axis_levels(mesh, ax: int, max_levels: int = 6) -> List[float]:
    """Positions (from the min side) of significant planar faces perpendicular to axis ``ax`` (0=X, 1=Y, 2=Z),
    excluding the two ends: shoulder/step positions a machinist needs to dimension."""
    b0, b1 = mesh.bounds
    scale = float(mesh.extents.max()) or 1.0
    try:
        areas = mesh.facets_area
        normals = mesh.facets_normal
    except Exception:
        return []
    if len(areas) == 0:
        return []
    levels = []
    amax = float(np.max(areas))
    verts, faces, facets = mesh.vertices.view(np.ndarray), mesh.faces.view(np.ndarray), mesh.facets
    nn = np.asarray(normals, float).reshape((-1, 3))
    keep = np.nonzero((np.abs(np.abs(nn[:, ax]) - 1) <= 1e-3) & (np.asarray(areas) >= 0.01 * amax))[0]
    for fi in keep:                                       # (the same test, vectorised: ~750 k facets took 3 s)
        z = float(verts[faces[facets[fi]].ravel()][:, ax].mean())
        if z - b0[ax] < 1e-3 * scale or b1[ax] - z < 1e-3 * scale:
            continue
        if not any(abs(z - l) < 2e-3 * scale for l in levels):
            levels.append(z)
    return sorted(l - b0[ax] for l in levels)[:max_levels]


def _section_view(mesh) -> str:
    """Which view to cut: the section plane should contain the dominant bore axis (the largest hole),
    so the cut shows the bore's profile along its length rather than a ring. Y-axis bores -> right view."""
    try:
        rows = hole_table(mesh)
    except Exception:
        rows = []
    if rows:
        big = max(rows, key=lambda r: r["d"])
        if big["axis"] == "Y":
            return "right"
    return "front"


def _section_front(mesh, cell: int, fit: float, center: np.ndarray, margin: float = 0.2, view: str = "front"):
    """Front view cut on the XZ mid-plane (y = centre), looking toward +Y.

    No mesh slicing (that would need shapely): fragments in front of the plane
    are clipped in the rasterizer, and wherever the first surface behind the
    plane faces away from the camera we are looking at the inside of the solid,
    i.e. cut material, which gets hatched. Returns (image, cut_share) where
    cut_share = cut area / silhouette area; ~1 means the section adds nothing.
    """
    px, depth, R, scale = _project(mesh, view, cell, margin=margin, fit_extent=fit, center=center)
    faces = np.asarray(mesh.faces)
    full = _Raster(cell, cell)
    full.draw_triangles(px, depth, faces)
    cut = _Raster(cell, cell)
    cut.draw_triangles(px, depth, faces, near=0.0)
    view_dir = -R[2]
    away = (np.asarray(mesh.face_normals) @ view_dir) > 0
    hit = cut.face >= 0
    mat = np.zeros_like(hit)
    mat[hit] = away[cut.face[hit]]
    sil = int((full.face >= 0).sum()) or 1
    share = float(mat.sum()) / sil
    img = np.full((cell, cell, 3), 255, dtype=np.uint8)
    yy, xx = np.mgrid[0:cell, 0:cell]
    hatch = ((xx + yy) % 9) < 1.6
    img[mat] = (205, 212, 222)
    img[mat & hatch] = (60, 70, 90)
    # outline of the cut region
    m = mat
    inner = m.copy()
    inner[1:, :] &= m[:-1, :]
    inner[:-1, :] &= m[1:, :]
    inner[:, 1:] &= m[:, :-1]
    inner[:, :-1] &= m[:, 1:]
    edge = m & ~inner
    img[edge] = (0, 0, 0)
    out = Image.fromarray(img)
    e = np.concatenate([feature_edges(mesh), silhouette_edges(mesh, view_dir)])
    e = np.unique(np.sort(e, axis=1), axis=0) if len(e) else e
    if len(e):
        segs = _edge_visibility(px, depth, e, cut.depth, near=0.0)
        _draw_segments(ImageDraw.Draw(out), segs, 1, visible_color=(0, 0, 0), show_hidden=False, width=2)
    return out, share, px, R, scale


def render_drawing(mesh, size: int = 1100, title: Optional[str] = None,
                   show_hidden: bool = True, dimensions: bool = True,
                   hole_callouts: bool = True, section: Optional[bool] = None) -> Image.Image:
    """Third-angle orthographic engineering drawing with an iso view.

    Layout (third-angle projection):  TOP   | ISO
                                      FRONT | RIGHT
    With a section (``section=None`` adds one automatically when the mid-plane
    cut differs from the outline, i.e. the part has internal features) a third
    column holds the hole table and SECTION A-A (front view cut at mid-Y).
    All orthographic views share one scale so they can be measured.
    """
    cell = size // 2
    ext = mesh.extents
    b0, b1 = mesh.bounds
    center = (b0 + b1) / 2
    # common scale for orthographic views
    fit = float(max(ext.max(), 1e-9))
    sec_img = None
    sec_view = _section_view(mesh) if section is not False else "front"
    if section is not False:
        try:
            sec_img, share, *_ = _section_front(mesh, cell, fit, center, view=sec_view)
            if section is None and share > 0.92:
                sec_img = None
        except Exception:
            sec_img = None
    width = size + (cell if sec_img is not None else 0)
    if section is None:                                   # (the sheet asks: its size depends on the column count)
        try:
            mesh._cache["_drawing_has_section"] = sec_img is not None
        except Exception:                                 # noqa: BLE001
            pass
    img = Image.new("RGB", (width, size), (255, 255, 255))
    draw = ImageDraw.Draw(img)
    font = _font(max(11, size // 75))
    small = _font(max(10, size // 90))
    layout = {"top": (0, 0), "front": (0, 1), "right": (1, 1)}
    holes = hole_table(mesh) if hole_callouts else []
    view_axis = {"top": "Z", "front": "Y", "right": "X"}
    for view, (cx, cy) in layout.items():
        sub = Image.new("RGB", (cell, cell), (255, 255, 255))
        raster = _Raster(cell, cell)
        px, depth, R, scale = _project(mesh, view, cell, margin=0.2, fit_extent=fit, center=center)
        raster.draw_triangles(px, depth, np.asarray(mesh.faces))
        view_dir = -R[2]
        e = np.concatenate([feature_edges(mesh), silhouette_edges(mesh, view_dir)])
        e = np.unique(np.sort(e, axis=1), axis=0) if len(e) else e
        segs = _edge_visibility(px, depth, e, raster.depth) if len(e) else []
        sd = ImageDraw.Draw(sub)
        _draw_segments(sd, segs, 1, visible_color=(0, 0, 0), hidden_color=(130, 130, 130),
                       show_hidden=show_hidden, width=2)

        def px_of(p, R=R, scale=scale):
            q = (np.asarray(p) - center) @ R.T
            return cell / 2 + q[0] * scale, cell / 2 - q[1] * scale

        if dimensions:
            # horizontal + vertical overall extents in this view
            corners = np.array([[x, y, z] for x in (b0[0], b1[0]) for y in (b0[1], b1[1]) for z in (b0[2], b1[2])])
            pc = np.array([px_of(p) for p in corners])
            xmin, ymin = pc.min(0)
            xmax, ymax = pc.max(0)
            cam_axes = np.abs(R[:2])
            hor_axis = int(np.argmax(cam_axes[0]))
            ver_axis = int(np.argmax(cam_axes[1]))
            _dim_line(sd, (xmin, ymax), (xmax, ymax), _fmt(ext[hor_axis]), small, (0, 28))
            _dim_line(sd, (xmin, ymin), (xmin, ymax), _fmt(ext[ver_axis]), small, (-28, 0))
        if hole_callouts:
            _circle_callouts(mesh, view, px_of, small, sd)
            for h in holes:
                if h["axis"] != view_axis[view]:
                    continue
                hx, hy = px_of(h["centre"])
                sd.text((hx + 4, hy + 3), h["id"], fill=(120, 40, 140), font=small)
        if dimensions and view == "front":
            levels = z_levels(mesh)
            if levels:
                pr = np.array([px_of(p) for p in (b0, b1)])
                x_right = pr[:, 0].max() + 10
                for lv in levels:
                    _, ly = px_of(np.array([b1[0], b0[1], b0[2] + lv]))
                    sd.line([(x_right - 6, ly), (x_right + 6, ly)], fill=(0, 90, 180), width=1)
                    sd.text((x_right + 8, ly - 7), _fmt(lv), fill=(0, 90, 180), font=small)
        if sec_img is not None and view == "top" and sec_view == "front":
            ax0, ay = px_of(np.array([b0[0], center[1], center[2]]))
            ax1, _ = px_of(np.array([b1[0], center[1], center[2]]))
            ax0, ax1 = ax0 - 22, ax1 + 22
            _dashed(sd, (ax0, ay), (ax1, ay), (200, 30, 30), width=1, dash=14, gap=4)
            for ax in (ax0, ax1):   # arrows point the viewing direction (+Y is up on the top view)
                sd.line([(ax, ay), (ax, ay - 16)], fill=(200, 30, 30), width=2)
                sd.polygon([(ax - 5, ay - 12), (ax + 5, ay - 12), (ax, ay - 20)], fill=(200, 30, 30))
                sd.text((ax - 4, ay + 2), "A", fill=(200, 30, 30), font=font)
        if sec_img is not None and view == "top" and sec_view == "right":
            ax_, ay0 = px_of(np.array([center[0], b1[1], center[2]]))
            _, ay1 = px_of(np.array([center[0], b0[1], center[2]]))
            ay0, ay1 = ay0 - 22, ay1 + 22
            _dashed(sd, (ax_, ay0), (ax_, ay1), (200, 30, 30), width=1, dash=14, gap=4)
            for ay in (ay0, ay1):   # right-view section looks toward -X: arrows point left
                sd.line([(ax_, ay), (ax_ - 16, ay)], fill=(200, 30, 30), width=2)
                sd.polygon([(ax_ - 12, ay - 5), (ax_ - 12, ay + 5), (ax_ - 20, ay)], fill=(200, 30, 30))
                sd.text((ax_ + 3, ay - 7), "A", fill=(200, 30, 30), font=font)
        if dimensions and view in ("front", "right"):
            # step positions along the view's horizontal axis (X on FRONT, Y on RIGHT), ticked above the outline
            hax = 0 if view == "front" else 1
            lv = axis_levels(mesh, hax)
            if lv:
                pr = np.array([px_of(p) for p in (b0, b1)])
                y_top = pr[:, 1].min() - 10
                for k, l in enumerate(lv):
                    q = np.array(b0, dtype=float); q[hax] += l
                    lx, _ = px_of(q)
                    row = y_top - 14 * (k % 2)
                    sd.line([(lx, y_top - 4), (lx, y_top + 6)], fill=(0, 120, 90), width=1)
                    sd.text((lx - 10, row - 14), _fmt(l), fill=(0, 120, 90), font=small)
        sd.text((8, 6), view.upper(), fill=(0, 0, 0), font=font)
        img.paste(sub, (cx * cell, cy * cell))
    iso = render_view(mesh, "iso", size=cell, edges=True, label="ISO")
    table_img = iso
    if sec_img is not None:
        ImageDraw.Draw(sec_img).text((8, 6), "SECTION A-A", fill=(200, 30, 30), font=font)
        img.paste(sec_img, (2 * cell, cell))
        table_img = Image.new("RGB", (cell, cell), (255, 255, 255))
    if holes:
        # hole table in the lower part of the iso cell (coordinates from the part's minimum corner)
        idr = ImageDraw.Draw(table_img)
        row_h = max(13, size // 80)
        n = len(holes)
        y0 = cell - 8 - row_h * (n + 1) if table_img is iso else 44
        if table_img is not iso:
            idr.text((12, 10), "HOLE TABLE", fill=(0, 0, 0), font=font)
        idr.rectangle([6, y0 - 4, cell - 6, cell - 4], fill=(255, 255, 255), outline=(170, 170, 170))
        cols = [12, 60, 140, 215, 290, 365]
        for x, head in zip(cols, ["HOLE", "Ø", "X", "Y", "Z", "AXIS"]):
            idr.text((x, y0), head, fill=(90, 90, 90), font=small)
        for i, h in enumerate(holes):
            y = y0 + row_h * (i + 1)
            vals = [h["id"], _fmt(h["d"]), "" if h["X"] is None else _fmt(h["X"]), "" if h["Y"] is None else _fmt(h["Y"]),
                    "" if h["Z"] is None else _fmt(h["Z"]), h["axis"]]
            for x, v in zip(cols, vals):
                idr.text((x, y), v, fill=(120, 40, 140) if x == cols[0] else (30, 30, 30), font=small)
    img.paste(iso, (cell, 0))
    if table_img is not iso:
        img.paste(table_img, (2 * cell, 0))
        draw.line([(2 * cell, 0), (2 * cell, size)], fill=(180, 180, 180), width=1)
    draw.line([(cell, 0), (cell, size)], fill=(180, 180, 180), width=1)
    draw.line([(0, cell), (width, cell)], fill=(180, 180, 180), width=1)
    draw.rectangle([0, 0, width - 1, size - 1], outline=(0, 0, 0), width=2)
    title = " ".join(title.split())[:80] if title else title
    footer = (title + "   " if title else "") + "Third-angle projection · hidden lines dashed · X→right, Y→back, Z→up · hole & step positions from the part's min corner (green: along X/Y, blue: Z)"
    draw.text((10, size - 22), footer, fill=(80, 80, 80), font=small)
    return img


def png_bytes(img: Image.Image) -> bytes:
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return buf.getvalue()


def drawing_sheet(mesh, title: str = "", part_no: str = "", material: str = "", date: str = "") -> Image.Image:
    """A3-landscape style sheet: the drawing plus a title block (for PDF export).

    The sheet is a raster (not to scale); dimensions are the source of truth.
    """
    W, H = 2339, 1654                        # A3 @ ~200 dpi, landscape
    sheet = Image.new("RGB", (W, H), (255, 255, 255))
    d = ImageDraw.Draw(sheet)
    margin = 40
    d.rectangle([margin, margin, W - margin, H - margin], outline=(0, 0, 0), width=4)
    block_w = 560
    avail_w, avail_h = W - 2 * margin - block_w - 40, H - 2 * margin - 20
    try:                                    # a drawing of this mesh already made this round (drawing.png) knows
        has_sec = mesh._cache["_drawing_has_section"]     # whether the 3-column layout (a section) is coming
    except Exception:                       # noqa: BLE001
        has_sec = None
    size = avail_h
    if has_sec:                             # 3 columns: width = 1.5 x size, fitted to the width (as the retry below)
        size = int(avail_h * avail_w / (avail_h + avail_h // 2)) // 2 * 2
    drw = render_drawing(mesh, size=size, title=None)
    if drw.width > avail_w:                 # 3-column layout (with a section): shrink to fit
        k = avail_w / drw.width
        drw = render_drawing(mesh, size=int(avail_h * k) // 2 * 2, title=None)
    sheet.paste(drw, (margin + 10, margin + 10 + (avail_h - drw.height) // 2))
    # title block on the right
    x0 = W - margin - 10 - block_w
    x1 = W - margin - 10
    big, med, small = _font(34), _font(24), _font(20)
    y = margin + 20
    d.text((x0, y), "PROMETHEUS", fill=(0, 0, 0), font=big)
    y += 50
    d.text((x0, y), "Generated CAD drawing", fill=(90, 90, 90), font=small)
    y += 50
    ext = mesh.extents
    rows = [
        ("PART", title or "untitled"),
        ("PART NO.", part_no or "-"),
        ("MATERIAL", material or "-"),
        ("UNITS", "mm"),
        ("PROJECTION", "third-angle"),
        ("SCALE", "not to scale (use dimensions)"),
        ("ENVELOPE", " x ".join(_fmt(float(e)) for e in ext)),
        ("VOLUME", f"{_fmt(abs(float(mesh.volume)) / 1000.0)} cm3" if mesh.is_watertight else "-"),
        ("DATE", date or ""),
    ]
    row_h = 74
    for label, value in rows:
        d.rectangle([x0, y, x1, y + row_h], outline=(0, 0, 0), width=2)
        d.text((x0 + 12, y + 8), label, fill=(90, 90, 90), font=small)
        value = " ".join(str(value).split())          # titles can come from multi-line prompts
        text = value
        while d.textlength(text, font=med) > (x1 - x0 - 24) and len(text) > 4:
            text = text[:-2]
        d.text((x0 + 12, y + 36), text if text == str(value) else text[:-1] + "…", fill=(0, 0, 0), font=med)
        y += row_h
    y += 30
    notes = ["NOTES", "1. Break sharp edges 0.2-0.5 unless noted.", "2. Hole positions are from the part's minimum corner",
             "   (see hole table).", "3. Tolerances: general +/-0.1 mm unless noted."]
    for i, line in enumerate(notes):
        d.text((x0, y + i * 32), line, fill=(0, 0, 0) if i == 0 else (60, 60, 60), font=med if i == 0 else small)
    return sheet


def save_pdf(img: Image.Image, path: str) -> None:
    img.convert("RGB").save(path, "PDF", resolution=200.0)


PALETTE = [(232, 120, 40), (236, 238, 242), (60, 130, 200), (90, 170, 110), (240, 190, 50), (200, 80, 80)]
PURCHASED_RGB = (48, 48, 56)


def parse_colors(spec) -> Dict[str, tuple]:
    """COLORS = {part: "#rrggbb" | (r, g, b) 0-255} from a program -> {part: (r, g, b)}; bad entries are skipped."""
    out = {}
    for k, v in dict(spec or {}).items():
        try:
            if isinstance(v, str):
                h = v.lstrip("#")
                out[str(k)] = tuple(int(h[i:i + 2], 16) for i in (0, 2, 4))
            else:
                out[str(k)] = tuple(int(round(float(c))) for c in v)[:3]
        except Exception:
            continue
    return out



def color_render(parts: Sequence[Tuple[str, "trimesh.Trimesh"]], purchased: Sequence[str] = (),
                 direction: Sequence[float] = (1.0, -1.2, 0.8), size: int = 1000, ss: int = 2,
                 frame: Optional[Tuple[Sequence[float], float]] = None, colors: Optional[Dict[str, tuple]] = None,
                 crop: bool = True, ao: float = 0.0, alpha: Optional[Dict[str, float]] = None,
                 highlight: Optional[Sequence[str]] = None, seams: float = 0.0) -> Image.Image:
    """Product-style render of an assembly: each printed part in its own colour, purchased parts dark grey,
    soft two-light shading with a specular hint, dark outlines at part and depth boundaries.
    ``frame`` = (centre, extent) fixes the camera (animation frames that do not jump), ``colors`` fixes a part's
    colour by name, ``crop`` trims the empty border. ``seams`` (0..1) darkens the line where one part meets another
    of the same colour (LEGO tiles side by side show a groove; without it a tiled roof reads as one slab).
    Rendering the same parts again (other views, steps, subsets): build a ColorScene once and call its render."""
    scene = ColorScene(parts, purchased=purchased, colors=colors, alpha=alpha)
    hl = None
    if highlight:
        names = set(highlight)
        hl = [i for i, n in enumerate(scene.names) if n in names]
    return scene.render(direction=direction, size=size, ss=ss, frame=frame, crop=crop, ao=ao, highlight=hl,
                        seams=seams)


def ink_box(im: Image.Image, below: int = 240):
    """((y0, x0), (y1, x1)): the first and last rows and columns with a pixel darker than `below` in any channel
    (the drawn model on the pale background), or None for a blank picture"""
    dark = (np.asarray(im) < below).any(2)
    rows, cols = np.flatnonzero(dark.any(1)), np.flatnonzero(dark.any(0))
    if not len(rows):
        return None
    return (rows[0], cols[0]), (rows[-1], cols[-1])


def _ranges(starts: np.ndarray, lens: np.ndarray) -> np.ndarray:
    """concatenated aranges [s, s + n) for each (s, n), in order"""
    lens = np.asarray(lens, dtype=np.int64)
    tot = int(lens.sum())
    if tot == 0:
        return np.zeros(0, dtype=np.int64)
    before = np.cumsum(lens) - lens
    return np.repeat(np.asarray(starts, dtype=np.int64) - before, lens) + np.arange(tot, dtype=np.int64)


def _own_face_rgb(m) -> Optional[np.ndarray]:
    """(n_faces, 3) 0..255 face colours a mesh carries itself (printability.load_glb_part keeps a multi-colour GLB's:
    a catalogue board's connectors, chips and PCB), or None"""
    v = getattr(m, "visual", None)
    if getattr(v, "kind", None) != "face":
        return None
    fc = np.asarray(v.face_colors)[:, :3]
    if len(fc) != len(m.faces) or len(np.unique(fc[:: max(1, len(fc) // 2000)], axis=0)) < 2:
        return None
    return fc.astype(float)


CREASE_DEG = 32.0            # a mesh edge whose faces turn less than this is a curved surface's facet line: shaded
                             # smooth across it; a sharper one is an edge of the part and stays a crease


def corner_normals(V: np.ndarray, F: np.ndarray, fn: np.ndarray, crease_deg: float = CREASE_DEG,
                   max_pairs: int = 60_000_000) -> Optional[np.ndarray]:
    """(F, 3, 3) unit normals at each triangle's three corners: the mean of the normals of the faces round that vertex
    that turn less than ``crease_deg`` from this face (so a cylinder, a sphere or a lofted skin shades smooth while a
    box edge or a fillet's tangent line stays where the surface turns). None for a mesh too big to do in memory
    (``max_pairs`` corner-neighbour pairs): the caller shades flat, as before."""
    F = np.asarray(F, dtype=np.int64)
    nf = len(F)
    if nf == 0:
        return np.zeros((0, 3, 3))
    corner_v = F.reshape(-1)                                      # (3F,) the vertex of corner c = 3 f + k
    order = np.argsort(corner_v, kind="stable")
    sv = corner_v[order]                                          # vertices sorted; faces of each in a run
    sf = order // 3
    n_v = int(corner_v.max()) + 1
    starts = np.searchsorted(sv, np.arange(n_v + 1))              # run [starts[v], starts[v + 1]) lists v's faces
    deg = np.diff(starts)                                          # faces round each vertex
    pairs = int(deg[corner_v].sum())                               # every corner against every face at its vertex
    if pairs > max_pairs:
        return None
    cos_c = math.cos(math.radians(crease_deg))
    out = np.empty((3 * nf, 3))
    cmax = max(1, int(8_000_000 // max(1, int(deg.max()))))      # corners per chunk: bounded memory
    for c0 in range(0, 3 * nf, cmax):
        c = np.arange(c0, min(3 * nf, c0 + cmax))
        v = corner_v[c]
        d = deg[v]
        rep = np.repeat(c, d)                                      # (pairs,) the corner of each pair
        g = sf[_ranges(starts[v], d)]                              # (pairs,) the neighbouring face
        f = rep // 3
        ok = (fn[f] * fn[g]).sum(1) >= cos_c                       # same smooth surface: within the crease angle
        acc = np.zeros((len(c), 3))
        np.add.at(acc, (rep - c0)[ok], fn[g[ok]])
        ln = np.linalg.norm(acc, axis=1)
        bad = ln < 1e-9
        acc[bad] = fn[f.reshape(-1)[np.searchsorted(rep, c[bad])]] if bad.any() else acc[bad]
        ln[bad] = 1.0
        out[c] = acc / ln[:, None]
    return out.reshape(nf, 3, 3)


class ColorScene:
    """An assembly's meshes, colours and face normals concatenated once, then rendered as often as needed: other
    cameras, or any subset of the parts (a building step, one storey) without rebuilding a mesh. A subset is drawn
    exactly as color_render would draw those parts on their own."""

    def __init__(self, parts: Sequence[Tuple[str, "trimesh.Trimesh"]], purchased: Sequence[str] = (),
                 colors: Optional[Dict[str, tuple]] = None, alpha: Optional[Dict[str, float]] = None):
        bought = set(purchased)
        self.names: List[str] = []
        verts, faces, cols, alphas, k = [], [], [], [], 0
        cached_normals = False
        self._meshes = []
        for name, m in parts:
            self.names.append(name)
            v = np.asarray(m.vertices, dtype=np.float64)
            f = np.asarray(m.faces, dtype=np.int64)
            verts.append(v)
            faces.append(f)
            self._meshes.append(m)
            cached_normals |= "face_normals" in getattr(m, "_cache", {})
            alphas.append(float((alpha or {}).get(name, 1.0)))
            own = _own_face_rgb(m)
            if own is not None:                      # (a part with its own colours, a board's real model: as itself)
                c = own
            elif colors and name in colors:
                c = colors[name]
            elif name in bought or any(s in name.lower() for s in ("servo", "motor", "bearing", "screw", "nut")):
                c = PURCHASED_RGB
            else:
                c = PALETTE[k % len(PALETTE)]
                k += 1
            c = np.asarray(c, dtype=float)
            cols.append(c if c.ndim == 2 and len(c) == len(f) else np.tile(c, (len(f), 1)))
        self.nv = np.array([len(v) for v in verts], dtype=np.int64)
        self.nf = np.array([len(f) for f in faces], dtype=np.int64)
        self.voff = np.concatenate([[0], np.cumsum(self.nv)]).astype(np.int64)
        self.foff = np.concatenate([[0], np.cumsum(self.nf)]).astype(np.int64)
        self.V = np.concatenate(verts) if verts else np.zeros((0, 3))
        self.F = (np.concatenate([f + o for f, o in zip(faces, self.voff[:-1])]) if faces
                  else np.zeros((0, 3), dtype=np.int64))
        self.fcol = np.concatenate(cols).astype(float) if cols else np.zeros((0, 3))
        self._cid: Dict[tuple, int] = {}                 # colour -> id: outlines fall where the colour changes
        self.fcid = (np.concatenate([self._color_ids(c, len(f)) for c, f in zip(cols, faces)]) if cols
                     else np.zeros(0, dtype=np.int64))
        self.part_alpha = np.array(alphas, dtype=float)
        self.fpid = np.repeat(np.arange(len(self.names), dtype=np.int64), self.nf)
        self._fn = None
        self._cn = None                           # corner normals (smooth shading), on first render
        self._cached_normals = cached_normals

    def _color_ids(self, c, n: int) -> np.ndarray:
        """ids of a part's face colours (an RGB, or one per face), equal ids for equal colours"""
        c = np.asarray(c, dtype=float)
        if c.ndim == 1:
            return np.full(n, self._cid.setdefault(tuple(c.tolist()), len(self._cid)), dtype=np.int64)
        u, inv = np.unique(c, axis=0, return_inverse=True)
        ids = np.array([self._cid.setdefault(tuple(r), len(self._cid)) for r in u.tolist()], dtype=np.int64)
        return ids[np.asarray(inv).reshape(-1)]

    @property
    def face_normals(self) -> np.ndarray:
        """unit face normals, as trimesh computes them for the concatenated mesh"""
        if self._fn is None:
            if self._cached_normals:                 # as trimesh.util.concatenate keeps the parts' own normals
                self._fn = np.concatenate([np.asarray(m.face_normals, dtype=float) for m in self._meshes])
            elif len(self.F):
                self._fn = np.asarray(trimesh.Trimesh(vertices=self.V, faces=self.F, process=False).face_normals)
            else:
                self._fn = np.zeros((0, 3))
        return self._fn

    @property
    def corner_normals(self) -> Optional[np.ndarray]:
        """(F, 3, 3) per-corner normals for smooth shading across a curved surface's facets (corner_normals); None
        when the mesh is too big for it"""
        if self._cn is None:
            try:
                self._cn = corner_normals(self.V, self.F, self.face_normals)
            except Exception:                        # noqa: BLE001 (flat shading is never wrong, only coarser)
                self._cn = None
            if self._cn is None:
                self._cn = False
        return None if self._cn is False else self._cn

    def bounds(self, idx: Sequence[int]) -> np.ndarray:
        """(2, 3) bounds of the parts idx"""
        v = self.V[_ranges(self.voff[np.asarray(idx, dtype=np.int64)], self.nv[np.asarray(idx, dtype=np.int64)])]
        return np.array([v.min(0), v.max(0)])

    def render(self, select: Optional[Sequence[int]] = None, direction: Sequence[float] = (1.0, -1.2, 0.8),
               size: int = 1000, ss: int = 2, frame: Optional[Tuple[Sequence[float], float]] = None,
               crop: bool = True, ao: float = 0.0, highlight: Optional[Sequence[int]] = None, seams: float = 0.0,
               colors: Optional[Dict[int, object]] = None,
               shift: Optional[Dict[int, Sequence[float]]] = None) -> Image.Image:
        """the parts `select` (indices, drawn in that order; all by default) as color_render draws them; `colors`
        and `shift` override a part's colour (an RGB or one per face) or move it (mm), by index"""
        fn_all = self.face_normals
        cn_all = self.corner_normals
        cn = cn_all
        if select is None:
            sel = np.arange(len(self.names), dtype=np.int64)
            V, F, fn, fcol, fcid, fpid = self.V, self.F, fn_all, self.fcol, self.fcid, self.fpid
        else:
            sel = np.asarray(list(select), dtype=np.int64)
            nv, nf = self.nv[sel], self.nf[sel]
            vidx = _ranges(self.voff[sel], nv)
            fidx = _ranges(self.foff[sel], nf)
            newoff = np.cumsum(nv) - nv
            V = self.V[vidx]
            F = self.F[fidx] - np.repeat(self.voff[sel] - newoff, nf)[:, None]
            fn, fcol, fcid, fpid = fn_all[fidx], self.fcol[fidx], self.fcid[fidx], self.fpid[fidx]
            cn = None if cn_all is None else cn_all[fidx]
        if not len(sel):
            raise ValueError("nothing to render")
        pos = None
        if colors or shift:
            pos = {int(p): k for k, p in enumerate(sel.tolist())}
            fstart = np.cumsum(self.nf[sel]) - self.nf[sel]
            vstart = np.cumsum(self.nv[sel]) - self.nv[sel]
        if colors:
            fcol, fcid = fcol.copy(), fcid.copy()
            for i, c in colors.items():
                k = pos.get(int(i))
                if k is None:
                    continue
                c = np.asarray(c, dtype=float)
                a, n = fstart[k], self.nf[sel[k]]
                fcol[a:a + n] = c
                fcid[a:a + n] = self._color_ids(fcol[a:a + n] if c.ndim == 2 else c, n)
        if shift:
            V = V.copy()
            for i, s in shift.items():
                k = pos.get(int(i))
                if k is None:
                    continue
                V[vstart[k]:vstart[k] + self.nv[sel[k]]] += np.asarray(s, dtype=float)
        fal = np.repeat(self.part_alpha[sel], self.nf[sel])
        fh = None
        if highlight:                                   # new parts (an instruction step), by index
            hset = np.zeros(len(self.names), dtype=bool)
            hset[np.asarray(list(highlight), dtype=np.int64)] = True
            fh = hset[fpid]
        return _color_core(V, F, fn, fcol, fcid, fal, fpid, fh, direction, size, ss, frame, crop, ao, seams, cn=cn)


    def visible(self, select: Optional[Sequence[int]] = None, direction: Sequence[float] = (1.0, -1.2, 0.8),
                size: int = 240, shift: Optional[Dict[int, Sequence[float]]] = None,
                alone: Optional[Sequence[int]] = None):
        """{part index: pixels of it seen} for the parts `select` viewed from `direction` (glass hides nothing);
        for asking which side of a model shows a step's new parts. With `alone` (parts, or lists of parts), also
        {k: pixels of alone[k] drawn by itself at the same scale}: its seen pixels over that is how much of it the
        rest of the model leaves in view"""
        sel = np.arange(len(self.names), dtype=np.int64) if select is None else np.asarray(list(select), np.int64)
        if not len(sel):
            return {} if alone is None else ({}, {})
        nv, nf = self.nv[sel], self.nf[sel]
        V = self.V[_ranges(self.voff[sel], nv)]
        F = self.F[_ranges(self.foff[sel], nf)] - np.repeat(self.voff[sel] - (np.cumsum(nv) - nv), nf)[:, None]
        if shift:
            V = V.copy()
            vstart = np.cumsum(nv) - nv
            pos = {int(p): k for k, p in enumerate(sel.tolist())}
            for i, s in shift.items():
                k = pos.get(int(i))
                if k is not None:
                    V[vstart[k]:vstart[k] + nv[k]] += np.asarray(s, dtype=float)
        fpid = np.repeat(sel, nf)
        d = np.asarray(direction, dtype=float)
        R = _look_rotation(tuple(-d / np.linalg.norm(d)), (0, 0, 1))
        px, depth, _ = _project_arrays(V, F, R, size, margin=0.04)
        opaque = np.nonzero(np.repeat(self.part_alpha[sel], nf) >= 0.999)[0]
        raster = _Raster(size, size)
        raster.draw_triangles(px, depth, F[opaque])
        f = raster.face[raster.face >= 0]
        ids, n = np.unique(fpid[opaque[f]], return_counts=True)
        out = {int(i): int(c) for i, c in zip(ids, n)}
        clear = np.nonzero(np.repeat(self.part_alpha[sel], nf) < 0.999)[0]
        if len(clear):
            r2 = _Raster(size, size)
            r2.draw_triangles(px, depth, F[clear])
            m = (r2.face >= 0) & (r2.depth < np.where(np.isfinite(raster.depth), raster.depth, np.inf))
            ids, n = np.unique(fpid[clear[r2.face[m]]], return_counts=True)
            out.update({int(i): int(c) for i, c in zip(ids, n)})
        if alone is None:
            return out
        solo = {}
        for k, g in enumerate(alone):                    # each asked-about part (or group) by itself, same scale
            fs = np.nonzero(np.isin(fpid, np.atleast_1d(np.asarray(g, dtype=np.int64))))[0]
            if not len(fs):
                continue
            r1 = _Raster(size, size)
            r1.draw_triangles(px, depth, F[fs])
            solo[k] = int((r1.face >= 0).sum())
        return out, solo


def _ao_numpy(zz, n_px, ss, px_mm):
    """the occlusion sum in numpy (no numba): (sum, count)"""
    occ = np.zeros_like(zz)
    cnt = 0

    def shifted(dx, dy, rr):
        sh = np.full_like(zz, np.nan)
        ys = slice(max(0, dy * rr), n_px + min(0, dy * rr))
        yd = slice(max(0, -dy * rr), n_px + min(0, -dy * rr))
        xs = slice(max(0, dx * rr), n_px + min(0, dx * rr))
        xd = slice(max(0, -dx * rr), n_px + min(0, -dx * rr))
        sh[yd, xd] = zz[ys, xs]
        return sh
    for r in (3, 7, 14):
        rr = int(r * ss)
        reach = rr * px_mm * 1.5
        for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
            # both neighbours along a line closer than the pixel: a concave corner (zero on any plane, however
            # steeply it is seen, since the two differences cancel)
            d = zz - 0.5 * (shifted(dx, dy, rr) + shifted(-dx, -dy, rr))
            w_ = np.clip(d / (reach + 1e-9), 0, 1) * (d < reach * 3)
            occ += np.nan_to_num(w_)
            cnt += 1
    return occ, cnt


def _project_arrays(v: np.ndarray, faces: np.ndarray, R: np.ndarray, size: int, margin: float,
                    fit_extent: Optional[float] = None, center: Optional[np.ndarray] = None):
    """_project on bare arrays"""
    if center is None:
        ref = np.zeros(len(v), dtype=bool)
        ref[faces.ravel()] = True                       # trimesh's bounds: referenced vertices only
        r = v[ref] if not ref.all() else v
        c = np.array(_col_minmax(r)).mean(0)
    else:
        c = center
    cam = (v - c) @ R.T
    lo = hi = None
    if center is None or fit_extent is None:
        lo, hi = _col_minmax(cam[:, :2])
    if center is None:
        off = (lo + hi) / 2
        cam[:, :2] -= off
        lo, hi = lo - off, hi - off                     # rounding is monotonic: still the extremes, exactly
    if fit_extent is None:
        ext = (hi - lo).max()
    else:
        ext = fit_extent
    ext = ext if ext > 1e-12 else 1.0
    scale = size * (1 - 2 * margin) / ext
    px = np.empty((len(v), 2))
    px[:, 0] = size / 2 + cam[:, 0] * scale
    px[:, 1] = size / 2 - cam[:, 1] * scale
    depth = -cam[:, 2]
    return px, depth, scale


def _pixel_normals(raster: "_Raster", mask: np.ndarray, fi: np.ndarray, px: np.ndarray, F: np.ndarray,
                   cnR: np.ndarray, fnR: np.ndarray) -> np.ndarray:
    """(n, 3) camera-space unit normals of the pixels `mask` (faces fi): the face's corner normals interpolated at
    the pixel centre (smooth shading across a curved surface's facets; flat where the corners agree)"""
    ys, xs = np.nonzero(mask)
    P = px[F[fi]]                                           # (n, 3, 2) the triangle on screen
    gx, gy = xs + 0.5, ys + 0.5
    x0, y0 = P[:, 0, 0], P[:, 0, 1]
    x1, y1 = P[:, 1, 0], P[:, 1, 1]
    x2, y2 = P[:, 2, 0], P[:, 2, 1]
    area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
    small = np.abs(area) < 1e-12
    area = np.where(small, 1.0, area)
    w0 = ((x1 - gx) * (y2 - gy) - (x2 - gx) * (y1 - gy)) / area
    w1 = ((x2 - gx) * (y0 - gy) - (x0 - gx) * (y2 - gy)) / area
    w0, w1 = np.clip(w0, 0, 1), np.clip(w1, 0, 1)
    w2 = np.clip(1.0 - w0 - w1, 0, 1)
    c = cnR[fi]                                             # (n, 3, 3)
    n = c[:, 0] * w0[:, None] + c[:, 1] * w1[:, None] + c[:, 2] * w2[:, None]
    ln = np.linalg.norm(n, axis=1)
    bad = (ln < 1e-9) | small
    n[bad] = fnR[fi[bad]]
    ln[bad] = 1.0
    return n / ln[:, None]


def _color_core(V, F, fnormals, fcol, fcid, fal, pid, fh, direction, size, ss, frame, crop, ao, seams,
                cn=None) -> Image.Image:
    d = np.asarray(direction, dtype=float)
    view = (tuple(-d / np.linalg.norm(d)), (0, 0, 1))
    VIEWS["_color"] = view                                   # (kept for readers; this call uses its own: threads)
    R = _look_rotation(*view)
    n_px = size * ss
    raster = _Raster(n_px, n_px)
    if frame is not None:
        px, depth, _ = _project_arrays(V, F, R, n_px, margin=0.04, fit_extent=float(frame[1]),
                                       center=np.asarray(frame[0], dtype=float))
    else:
        px, depth, _ = _project_arrays(V, F, R, n_px, margin=0.04)
    faces_all = F
    opaque = np.nonzero(fal >= 0.999)[0]
    clear = np.nonzero(fal < 0.999)[0]
    # transparent parts (glass) are drawn in a second pass over the opaque ones, so what is behind a window shows
    raster.draw_triangles(px, depth, faces_all[opaque])
    raster.face[raster.face >= 0] = opaque[raster.face[raster.face >= 0]]
    raster2 = None
    if len(clear):
        raster2 = _Raster(n_px, n_px)
        raster2.draw_triangles(px, depth, faces_all[clear])
        raster2.face[raster2.face >= 0] = clear[raster2.face[raster2.face >= 0]]
    img = np.empty((n_px, n_px, 3))
    img[:] = (246, 247, 250)
    mask = raster.face >= 0
    fi = raster.face[mask]
    fnR = fnormals @ R.T
    cnR = None if cn is None else cn @ R.T                   # corner normals: smooth shading across facets
    nrm = fnR[fi] if cnR is None else _pixel_normals(raster, mask, fi, px, F, cnR, fnR)
    l1 = np.array([0.35, 0.55, 0.75]); l1 /= np.linalg.norm(l1)
    l2 = np.array([-0.6, -0.1, 0.4]); l2 /= np.linalg.norm(l2)
    h = l1 + np.array([0, 0, 1.0]); h /= np.linalg.norm(h)
    lam = 0.32 + 0.62 * np.clip(np.abs(nrm @ l1), 0, 1) + 0.18 * np.clip(nrm @ l2, 0, 1)
    spec = np.clip(nrm @ h, 0, 1) ** 30 * 60
    img[mask] = np.clip(fcol[fi] * lam[:, None] + spec[:, None], 0, 255)
    f, z = raster.face, np.where(np.isfinite(raster.depth), raster.depth, 1e9)
    if ao > 0:
        # screen-space ambient occlusion: a pixel is darkened by the nearby pixels that stand in front of it (in a
        # crevice, under a ledge, at the foot of a wall), ignoring neighbours far in front (no halos round outlines)
        px_mm = (np.ptp(depth) + 1e-9) / n_px if frame is None else float(frame[1]) / n_px
        zz = np.where(mask, z, np.nan)
        k_ao = _ao_kernel()
        if k_ao is not None:
            rrs = [int(r * ss) for r in (3, 7, 14)]
            reaches = [rr * px_mm * 1.5 for rr in rrs]
            occ = k_ao(zz, np.array(rrs, dtype=np.int64), np.array([x + 1e-9 for x in reaches], dtype=np.float64),
                       np.array([x * 3 for x in reaches], dtype=np.float64))
            cnt = 12
        else:
            occ, cnt = _ao_numpy(zz, n_px, ss, px_mm)
        occ = np.clip(occ / cnt * 2.5, 0, 1)
        try:                                                  # soften it: occlusion is a smooth quantity
            from scipy.ndimage import uniform_filter
            occ = uniform_filter(occ, size=int(3 * ss) + 1)
        except Exception:
            pass
        img[mask] *= (1 - ao * occ[mask])[:, None]
    jump = 0.8 * ss * (np.ptp(depth) / n_px + 1e-9) * 3
    edge = np.zeros_like(mask)
    # outlines: a depth step that is not just the slope of one plane (second difference, zero on any plane seen at
    # any angle: no streaks along triangle seams of steep faces), or a change of part (colour) at a face boundary
    d2y = np.abs(z[:-2] - 2 * z[1:-1] + z[2:]) > jump
    d2x = np.abs(z[:, :-2] - 2 * z[:, 1:-1] + z[:, 2:]) > jump
    edge[1:-1] |= d2y & (f[1:-1] != f[2:])
    edge[:, 1:-1] |= d2x & (f[:, 1:-1] != f[:, 2:])
    C = np.full(f.shape, -1, dtype=np.int64)                 # colour ids: background -1
    C[mask] = fcid[fi]
    edge[:-1] |= (f[:-1] != f[1:]) & (C[:-1] != C[1:])
    edge[:, :-1] |= (f[:, :-1] != f[:, 1:]) & (C[:, :-1] != C[:, 1:])
    if seams > 0:                                            # part boundaries within one colour: a groove
        P = np.full(f.shape, -1, dtype=np.int64)
        P[mask] = pid[fi]
        seam = np.zeros_like(mask)
        seam[:-1] |= (P[:-1] != P[1:]) & (P[:-1] >= 0) & (P[1:] >= 0)
        seam[:, :-1] |= (P[:, :-1] != P[:, 1:]) & (P[:, :-1] >= 0) & (P[:, 1:] >= 0)
        img[seam & ~edge] *= 1.0 - seams
    img[edge] *= 0.35
    if raster2 is not None:
        m2 = (raster2.face >= 0) & (raster2.depth < np.where(np.isfinite(raster.depth), raster.depth, np.inf))
        fi2 = raster2.face[m2]
        n2 = fnR[fi2] if cnR is None else _pixel_normals(raster2, m2, fi2, px, F, cnR, fnR)
        lam2 = 0.45 + 0.45 * np.clip(np.abs(n2 @ l1), 0, 1)
        spec2 = np.clip(np.abs(n2 @ h), 0, 1) ** 40 * 120         # glass catches the light
        a2 = fal[fi2][:, None]
        img[m2] = np.clip(img[m2] * (1 - a2) + (fcol[fi2] * lam2[:, None]) * a2 + spec2[:, None], 0, 255)
    if fh is not None:                                       # new parts (an instruction step): an orange outline
        hm = mask & fh[np.where(mask, raster.face, 0)]
        try:
            from scipy.ndimage import binary_dilation
            ring = binary_dilation(hm, iterations=int(2 * ss)) & ~hm
            img[ring] = (255, 140, 0)
        except Exception:
            pass
    im = Image.fromarray(img.astype(np.uint8)).resize((size, size), Image.LANCZOS)
    if crop:
        box = ink_box(im)
    if crop and box is not None:
        (y0, x0), (y1, x1) = box
        pad = max(10, size // 40)
        im = im.crop((max(0, x0 - pad), max(0, y0 - pad), min(size, x1 + pad), min(size, y1 + pad)))
    return im
