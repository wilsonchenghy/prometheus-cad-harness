"""Bodies whose parts flow into each other, made as ONE loft through sections that are smooth unions (Oct 12).

    from sdfloft import Blob, smooth_body
    tub = Blob(yc=0, zc=lambda x: ..., a=..., b=..., n=2.6)            # numbers or functions of x
    pod = Blob(yc=560, zc=..., a=..., b=..., a_low=..., mirror=True)    # a_low: the half width at its bottom (undercut)
    body = smooth_body([tub, pod], xs, k=60)                            # k: the radius-like width of every join

Why: where two lofted bodies meet (an F1 car's sidepod on its tub, a nacelle on a wing) the kernel's fillet will not
build, and a blend between two freeform skins is minutes of work that fails where they meet at a shallow angle (the
F1 groove, the controller's mirrored grip). Many such bodies are, section by section, a few simple closed shapes
merged: this makes the merge in 2D, where it is easy. At each station x every Blob is an implicit 2D field (a
superellipse whose half width may change from its top to its bottom); the fields are combined with a smooth minimum
of width ``k`` (so every join is rounded, its size the same everywhere), the zero contour is traced on a grid,
resampled to the same number of points from the same start (the top of the centre line, counter-clockwise), and the
sections are lofted into one B-spline body. One surface: no seam, no crease (cad_bench.surface_quality will say so).

Limits: a station's union must be one closed outline (two Blobs apart at some x give two loops: the biggest is kept
and a warning logged); detail finer than the grid (``cell``, default 2 mm) is lost; the sections must change smoothly
along x (stations far apart under a sudden change twist the loft). The result is a look, not an offset-able solid
with exact radii.
"""
import math

import numpy as np


def _val(v, x):
    return float(v(x)) if callable(v) else float(v)


class Blob:
    """one closed shape in the y-z plane at each x: a superellipse centred (yc, zc), half width a (at its middle;
    ``a_low`` at its bottom, so a sidepod can be undercut), top / bottom half heights b / b_low, exponent n (2 an
    ellipse, larger squarer). Any number may be a function of x. ``mirror`` adds its twin at -yc. ``x_range``: where
    it exists (it shrinks to nothing over ``fade`` mm at each end it does not reach the body's end); ``fade_yc``:
    where its centre moves to as it shrinks (into the body it joins: a sidepod that grows out of the tub instead of
    appearing beside it as an island and merging, which left a fold)"""

    def __init__(self, yc, zc, a, b, n=2.5, a_low=None, b_low=None, mirror=False, x_range=None, fade=150.0,
                 fade_yc=None):
        self.yc, self.zc, self.a, self.b, self.n, self.fade_yc = yc, zc, a, b, n, fade_yc
        self.a_low, self.b_low, self.mirror, self.x_range, self.fade = a_low, b_low, mirror, x_range, fade

    def field(self, x, Y, Z):
        """an approximate signed distance (mm, negative inside) on the grid, or None where it does not exist"""
        s = 1.0
        if self.x_range is not None:
            lo, hi = self.x_range
            if x < lo or x > hi:
                return None
            s = min(1.0, (x - lo) / self.fade, (hi - x) / self.fade)
            s = math.sqrt(max(s, 0.0) * (2.0 - max(s, 0.0)))          # a quarter ellipse: the end rounds over
            if s < 0.03:
                return None
        yc, zc, n = _val(self.yc, x), _val(self.zc, x), _val(self.n, x)
        if self.fade_yc is not None and s < 1.0:         # it grows out of the body there instead of beside it
            yc = _val(self.fade_yc, x) + (yc - _val(self.fade_yc, x)) * s
        a, b = s * _val(self.a, x), s * _val(self.b, x)
        a_low = s * _val(self.a_low, x) if self.a_low is not None else a
        b_low = s * _val(self.b_low, x) if self.b_low is not None else b
        out = None
        for sy in ((1, -1) if self.mirror else (1,)):
            dz = Z - zc
            up = dz >= 0
            bz = np.where(up, b, b_low)
            t = np.clip(dz / bz, -1.0, 1.0)
            aw = np.where(up, a, a + (a_low - a) * np.abs(t) ** 1.5)  # the half width narrows toward the bottom
            F = (np.abs(Y - sy * yc) / aw) ** n + (np.abs(dz) / bz) ** n
            d = (F ** (1.0 / n) - 1.0) * np.minimum(aw, bz)            # ~ distance near the outline
            out = d if out is None else np.minimum(out, d)
        return out


def smooth_min(fields, k):
    """polynomial smooth minimum: the union, every join rounded over a width ~k"""
    out = fields[0]
    for f in fields[1:]:
        h = np.clip(0.5 + 0.5 * (f - out) / k, 0.0, 1.0)
        out = f * (1 - h) + out * h - k * h * (1 - h)
    return out


def section_points(blobs, x, k, n_pts=96, cell=2.0, box=None, log=None, level=0.0):
    """the outline of the smooth union at x: n_pts points, counter-clockwise seen from +x, starting at the top of
    the centre line (y = 0); None if nothing exists there. ``level`` < 0 traces a contour that far inside (the fields
    are distances near the outline): the inner skin of a shell of that thickness"""
    from skimage import measure
    y0, y1, z0, z1 = box
    ys = np.arange(y0, y1 + cell, cell)
    zs = np.arange(z0, z1 + cell, cell)
    Y, Z = np.meshgrid(ys, zs, indexing="ij")
    fs = [f for f in (b.field(x, Y, Z) for b in blobs) if f is not None]
    if not fs:
        return None
    F = smooth_min(fs, k)
    loops = measure.find_contours(F, level)
    loops = [l for l in loops if len(l) > 8 and np.allclose(l[0], l[-1], atol=1e-6)]
    if not loops:
        return None
    if len(loops) > 1 and log is not None:
        log.append(f"x {x:.0f}: {len(loops)} separate outlines, the largest kept")
    pts = max(loops, key=len)
    P = np.column_stack([y0 + pts[:, 0] * cell, z0 + pts[:, 1] * cell])[:-1]
    area = 0.5 * np.sum(P[:, 0] * np.roll(P[:, 1], -1) - np.roll(P[:, 0], -1) * P[:, 1])
    if area < 0:                                                  # counter-clockwise in (y, z)
        P = P[::-1]
    i0 = int(np.argmax(P[:, 1] - 4.0 * np.abs(P[:, 0])))         # the top, on (or nearest) the centre line
    P = np.roll(P, -i0, axis=0)
    # points spaced evenly between LANDMARKS that move smoothly from one station to the next - the top, the widest
    # point each side, the bottom - not along the whole outline: by arc length alone, a sidepod widening slid every
    # point round the outline, the loft's lines wandered from section to section and the paint showed ripples
    n = len(P)
    i_l = int(np.argmin(P[:, 0]))                                 # counter-clockwise from the top: left (-y) first
    i_b = int(np.argmin(P[:, 1] + 4.0 * np.abs(P[:, 0])))       # the bottom, on (or nearest) the centre line
    i_r = int(np.argmax(P[:, 0]))
    marks = [0, i_l, i_b, i_r, n]
    if marks != sorted(marks):                                    # an outline the landmarks do not order: by arc length
        marks = [0, n]
    closed = np.vstack([P, P[:1]])
    per = n_pts // (len(marks) - 1)
    out = []
    for a, b in zip(marks[:-1], marks[1:]):
        seg_pts = closed[a:b + 1]
        # half by arc length, half by how far across (cumulative |dy|): a point at a given y stays at that y from
        # station to station, so an airbox growing on the centre line does not drag the points beside it along
        st = np.diff(seg_pts, axis=0)
        arc = np.concatenate([[0], np.cumsum(np.linalg.norm(st, axis=1))])
        acr = np.concatenate([[0], np.cumsum(np.abs(st[:, 0]))])
        d = 0.5 * arc / max(arc[-1], 1e-9) + 0.5 * acr / max(acr[-1], 1e-9)
        t = np.linspace(0, 1.0, per, endpoint=False)
        out.append(np.column_stack([np.interp(t, d, seg_pts[:, 0]), np.interp(t, d, seg_pts[:, 1])]))
    return np.vstack(out)


def smooth_body(blobs, xs, k=40.0, n_pts=72, cell=2.0, box=None, log=None, smooth=3, along=2, level=0.0):
    """one lofted solid through the smooth-union sections at the stations xs (sorted), and a log. ``smooth``:
    passes of a [1 2 1] filter round each traced outline (a grid-traced outline steps by a fraction of ``cell``;
    lofted through ~100 raw points those steps showed as ripples in a dark paint's highlights). ``n_pts`` points a
    section: fewer, smoother points loft fairer than many"""
    import build123d as bd
    log = [] if log is None else log
    if box is None:
        box = (-1500.0, 1500.0, -200.0, 1500.0)
    wires, secs = [], []
    for x in sorted(xs):
        p = section_points(blobs, x, k, 4 * n_pts, cell, box, log, level)   # traced dense, smoothed, then thinned
        if p is None:
            continue
        for _ in range(smooth * 4):
            p = 0.25 * np.roll(p, 1, axis=0) + 0.5 * p + 0.25 * np.roll(p, -1, axis=0)
        p = p[::4]
        secs.append((float(x), p))
    # and along the car: each point's path from station to station smoothed too (the loft goes through every
    # section exactly, so the tracing's sub-millimetre noise from one station to the next showed as streaks along x;
    # the end stations stay as they are)
    if len(secs) > 4 and all(len(p_) == len(secs[0][1]) for _, p_ in secs):
        stack = np.array([p_ for _, p_ in secs])
        for _ in range(along):
            inner = 0.25 * stack[:-2] + 0.5 * stack[1:-1] + 0.25 * stack[2:]
            stack = np.concatenate([stack[:1], inner, stack[-1:]])
        secs = [(x_, stack[i]) for i, (x_, _) in enumerate(secs)]
    for x, p in secs:
        wires.append(bd.Wire([bd.Spline(*[(float(x), float(y), float(z)) for y, z in p], periodic=True)]))
    body = bd.Solid.make_loft(wires)
    if body.volume < 0:
        body = bd.Solid(body.wrapped.Reversed())
    log.append(f"{len(wires)} sections lofted; valid {body.is_valid}")
    return body, log
