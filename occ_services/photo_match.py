"""
How well does a built model match a reference picture? (ground-truth-free; used to rank variants for photo input)

    score, direction = photo_match(image, parts)

The object is separated from the picture's background by colour distance to the median border colour (works for
renders, product shots on plain backgrounds, and sketches on white paper). The model is rendered from 14 view
directions (the 8 octant diagonals and the 6 axis views, since the picture's camera is unknown). Each render's
silhouette is compared with the picture's after both are cropped to the object and scaled to the same diagonal.
The best IoU and its direction are returned.

On the tier-12 benchmark (known camera), best-of-N picked this way scores +0.04 to +0.08 over the average candidate
(docs/CAD_RESEARCH.md, tier 12).
"""

from __future__ import annotations

import base64
import io
import math
from typing import Iterable, List, Sequence, Tuple

import numpy as np
from PIL import Image

N = 320
DIRECTIONS: List[Tuple[float, float, float]] = (
    [(sx, sy, sz) for sz in (0.8, -0.8) for sx in (1, -1) for sy in (1.2, -1.2)]
    + [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]
)


def load_image(img) -> Image.Image:
    """PIL image from a PIL image, a path, raw bytes, or a {"data": base64} dict."""
    if isinstance(img, Image.Image):
        return img.convert("RGB")
    if isinstance(img, dict):
        img = base64.b64decode(img["data"])
    if isinstance(img, (bytes, bytearray)):
        return Image.open(io.BytesIO(img)).convert("RGB")
    return Image.open(img).convert("RGB")


def object_mask(img: Image.Image, tol: float = 28.0) -> np.ndarray:
    a = np.asarray(img.convert("RGB"), dtype=float)
    border = np.concatenate([a[0], a[-1], a[:, 0], a[:, -1]])
    bg = np.median(border, axis=0)
    return np.linalg.norm(a - bg, axis=2) > tol


def fit(mask: np.ndarray, n: int = N) -> np.ndarray:
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return np.zeros((n, n), bool)
    crop = mask[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
    h, w = crop.shape
    k = 0.8 * n / math.hypot(h, w)
    im = Image.fromarray(crop.astype(np.uint8) * 255).resize((max(1, int(w * k)), max(1, int(h * k))), Image.BILINEAR)
    a = np.asarray(im) > 127
    out = np.zeros((n, n), bool)
    y0, x0 = (n - a.shape[0]) // 2, (n - a.shape[1]) // 2
    out[y0:y0 + a.shape[0], x0:x0 + a.shape[1]] = a
    return out


def iou(a: np.ndarray, b: np.ndarray) -> float:
    u = np.logical_or(a, b).sum()
    return float(np.logical_and(a, b).sum() / u) if u else 0.0


def photo_match(image, parts: Sequence[Tuple[str, object]], purchased: Iterable[str] = (),
                directions: Sequence[Tuple[float, float, float]] = DIRECTIONS) -> Tuple[float, Tuple[float, float, float]]:
    """parts: [(name, trimesh.Trimesh)]. Returns (best outline IoU, view direction)."""
    from .render_mesh import color_render
    ref = fit(object_mask(load_image(image)))
    best = (0.0, tuple(directions[0]))
    for d in directions:
        img = color_render(list(parts), purchased=tuple(purchased), direction=d, size=500, ss=1)
        s = iou(ref, fit(object_mask(img)))
        if s > best[0]:
            best = (s, tuple(d))
    return best
