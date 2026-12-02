"""
Geometric metrics for comparing a generated CAD mesh against a ground-truth mesh.

Follows the CADPrompt / CADCodeVerify protocol where it's specified, and adds
stricter measures:

  pcd        symmetric point-cloud (Chamfer) distance, mean of the two directed
             mean nearest-neighbour distances, after normalising both meshes to a
             unit bounding box (centred, largest extent = 1). Lower is better.
  hausdorff  symmetric Hausdorff distance on the same normalised samples.
  iogt       Intersection over Ground Truth of the (normalised) axis-aligned
             bounding boxes. Higher is better.
  iou        volumetric IoU of the normalised solids (exact booleans via
             manifold3d, voxel fallback). Much stricter than iogt: it notices
             holes, missing features and wrong proportions.
  iou_abs    volumetric IoU in *absolute* units (only centred, not scaled):
             checks the prompt's stated dimensions were honoured.
  *_rot      the same metric under the best of the 24 axis-aligned rotations.
             Text prompts often under-specify which axis is "up"; these
             variants measure shape correctness independent of that choice.
"""

from __future__ import annotations

import itertools
from typing import Dict, Optional

import numpy as np
import trimesh

try:
    from scipy.spatial import cKDTree
except Exception:  # pragma: no cover
    cKDTree = None

try:
    import manifold3d
except Exception:  # pragma: no cover
    manifold3d = None


N_SAMPLES = 8192


def _rotations24():
    mats = []
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1, -1), repeat=3):
            M = np.zeros((3, 3))
            for i, p in enumerate(perm):
                M[i, p] = signs[i]
            if np.linalg.det(M) > 0:
                mats.append(M)
    return mats


ROT24 = _rotations24()


def normalise(mesh: trimesh.Trimesh, scale: bool = True) -> trimesh.Trimesh:
    m = mesh.copy()
    lo, hi = m.bounds
    m.apply_translation(-(lo + hi) / 2)
    if scale:
        ext = float(np.max(hi - lo))
        if ext > 0:
            m.apply_scale(1.0 / ext)
    return m


def _samples(mesh: trimesh.Trimesh, n: int = N_SAMPLES, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    if len(mesh.faces) == 0:
        return np.zeros((0, 3))
    # area-weighted sampling with a fixed seed for reproducibility
    areas = mesh.area_faces
    p = areas / areas.sum() if areas.sum() > 0 else None
    fi = rng.choice(len(mesh.faces), size=n, p=p)
    tri = mesh.triangles[fi]
    u = rng.random((n, 2))
    flip = u.sum(1) > 1
    u[flip] = 1 - u[flip]
    return tri[:, 0] + u[:, :1] * (tri[:, 1] - tri[:, 0]) + u[:, 1:] * (tri[:, 2] - tri[:, 0])


def chamfer_hausdorff(a_pts: np.ndarray, b_pts: np.ndarray):
    ta, tb = cKDTree(a_pts), cKDTree(b_pts)
    d_ab, _ = tb.query(a_pts)
    d_ba, _ = ta.query(b_pts)
    return float((d_ab.mean() + d_ba.mean()) / 2), float(max(d_ab.max(), d_ba.max()))


def bbox_iogt(gen: trimesh.Trimesh, gt: trimesh.Trimesh) -> float:
    g0, g1 = gen.bounds
    t0, t1 = gt.bounds
    inter = np.clip(np.minimum(g1, t1) - np.maximum(g0, t0), 0, None).prod()
    vol_gt = np.prod(t1 - t0)
    return float(inter / vol_gt) if vol_gt > 0 else 0.0


def _to_manifold(mesh: trimesh.Trimesh):
    m = manifold3d.Manifold(manifold3d.Mesh(
        vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
        tri_verts=np.asarray(mesh.faces, dtype=np.uint32)))
    if m.status() != manifold3d.Error.NoError or m.is_empty():
        raise ValueError(f"not a manifold: {m.status()}")
    return m


def _merge(mesh: trimesh.Trimesh) -> trimesh.Trimesh:
    m = mesh.copy()
    m.merge_vertices(digits_vertex=6)
    m.update_faces(m.nondegenerate_faces())
    return m


def volume_iou(a: trimesh.Trimesh, b: trimesh.Trimesh, voxel_res: int = 64) -> float:
    if manifold3d is not None:
        try:
            ma, mb = _to_manifold(_merge(a)), _to_manifold(_merge(b))
            inter = (ma ^ mb).volume()
            union = (ma + mb).volume()
            return float(inter / union) if union > 0 else 0.0
        except Exception:
            pass
    return _voxel_iou(a, b, voxel_res)


def _voxel_iou(a, b, res):
    lo = np.minimum(a.bounds[0], b.bounds[0])
    hi = np.maximum(a.bounds[1], b.bounds[1])
    pitch = float(np.max(hi - lo)) / res
    axes = [np.arange(lo[i] + pitch / 2, hi[i], pitch) for i in range(3)]
    grid = np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3)
    try:
        ina = a.contains(grid)
        inb = b.contains(grid)
    except Exception:
        return float("nan")
    u = (ina | inb).sum()
    return float((ina & inb).sum() / u) if u else 0.0


def compare(gen: trimesh.Trimesh, gt: trimesh.Trimesh, rotations: bool = True) -> Dict[str, float]:
    """All metrics for one generated mesh vs its ground truth."""
    gen_n, gt_n = normalise(gen), normalise(gt)
    pg, pt = _samples(gen_n, seed=1), _samples(gt_n, seed=2)
    pcd, hd = chamfer_hausdorff(pg, pt)
    out = {
        "pcd": pcd,
        "hausdorff": hd,
        "iogt": bbox_iogt(gen_n, gt_n),
        "iou": volume_iou(gen_n, gt_n),
        "iou_abs": volume_iou(normalise(gen, scale=False), normalise(gt, scale=False)),
    }
    # size fidelity: ratio of sorted bbox extents (1.0 = exact dimensions)
    eg, et = np.sort(gen.extents), np.sort(gt.extents)
    with np.errstate(divide="ignore", invalid="ignore"):
        ratios = np.where(et > 0, eg / et, np.nan)
    out["dim_ratio_err"] = float(np.nanmax(np.abs(np.log(ratios)))) if np.isfinite(ratios).any() else float("nan")
    if rotations:
        best = None
        for R in ROT24:
            T = np.eye(4)
            T[:3, :3] = R
            g = gen.copy()
            g.apply_transform(T)
            g_n = normalise(g)
            iogt = bbox_iogt(g_n, gt_n)
            if best is None or iogt > best[0] + 1e-9:
                best = (iogt, [g])
            elif abs(iogt - best[0]) <= 1e-9:
                best[1].append(g)
        # among orientations with the best bbox fit, pick the best IoU / PCD
        best_iou, best_pcd, best_hd, best_abs = -1.0, np.inf, np.inf, -1.0
        for g in best[1]:
            g_n = normalise(g)
            best_iou = max(best_iou, volume_iou(g_n, gt_n))
            best_abs = max(best_abs, volume_iou(normalise(g, scale=False), normalise(gt, scale=False)))
            c, h = chamfer_hausdorff(_samples(g_n, seed=1), pt)
            if c < best_pcd:
                best_pcd, best_hd = c, h
        out.update({"iogt_rot": best[0], "iou_rot": best_iou, "pcd_rot": best_pcd,
                    "hausdorff_rot": best_hd, "iou_abs_rot": best_abs})
    return out
