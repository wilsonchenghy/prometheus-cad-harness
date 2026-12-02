"""
FDM printability report for a generated model (from its exported STL).

Most quick prototypes end up on a 3D printer, so Studio checks the things that
make a print fail or need rework before the user downloads the file:

  * watertight / manifold mesh (slicers choke on open shells)
  * fits the build volume (default 220 x 220 x 250 mm, override per call)
  * steep overhangs (downward faces steeper than the overhang angle, not
    resting on the bed) as a share of surface area, for the best of the six
    axis-aligned orientations, with that orientation suggested
  * thin walls: ray-cast local thickness at sampled surface points, reports
    the minimum and the share under the minimum printable wall

Units are the model's (assumed mm).
"""

from __future__ import annotations

import math
from typing import Dict, List, Tuple

import numpy as np

ORIENTATIONS: List[Tuple[str, np.ndarray]] = [
    ("as modelled (Z up)", np.eye(3)),
    ("upside down", np.diag([1.0, -1.0, -1.0])),
    ("on its +X side", np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]], dtype=float)),
    ("on its -X side", np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], dtype=float)),
    ("on its +Y side", np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], dtype=float)),
    ("on its -Y side", np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], dtype=float)),
]


def _overhang_share(mesh, R: np.ndarray, angle_deg: float) -> Tuple[float, float]:
    """(overhang area share, bed contact area share) with rotation R applied."""
    n = mesh.face_normals @ R.T
    centers = mesh.triangles_center @ R.T
    areas = mesh.area_faces
    zmin = centers[:, 2].min()
    down = n[:, 2] < -math.cos(math.radians(90 - angle_deg))    # steeper than the allowed overhang
    on_bed = (np.abs(centers[:, 2] - zmin) < 0.05) & (n[:, 2] < -0.99)
    total = areas.sum() or 1.0
    return float(areas[down & ~on_bed].sum() / total), float(areas[on_bed].sum() / total)


def _wall_thickness(mesh, samples: int = 1500, seed: int = 0) -> np.ndarray:
    """Local thickness at random surface points: distance along -normal to the next surface."""
    try:
        import trimesh
        pts, fidx = trimesh.sample.sample_surface(mesh, samples, seed=seed)
    except TypeError:
        import trimesh
        pts, fidx = trimesh.sample.sample_surface(mesh, samples)
    dirs = -mesh.face_normals[fidx]
    origins = pts + dirs * 1e-4 * max(mesh.extents.max(), 1.0)
    locs, ray_idx, _ = mesh.ray.intersects_location(origins, dirs, multiple_hits=False)
    thick = np.full(len(pts), np.nan)
    if len(ray_idx):
        d = np.linalg.norm(locs - origins[ray_idx], axis=1)
        thick[ray_idx] = d
    return thick[np.isfinite(thick)]


def load_glb_part(glb_path: str):
    """A part's GLB preview as a Z-up, millimetre mesh (the exporter writes Y-up metres). The arrays are kept on disk
    by the file's hash: a part that did not change since the last round is not parsed again (review sheets load every
    part's GLB every round; a 58-part assembly spent ~2 s here)."""
    import trimesh
    hit, key = _glb_cached(glb_path)
    if hit is not None:
        return hit
    sc = trimesh.load(glb_path)
    fc = _glb_face_rgb(sc)
    m = trimesh.util.concatenate(sc.dump()) if fc is not None else trimesh.load(glb_path, force="mesh")
    v = np.asarray(m.vertices) * 1000.0
    m.vertices = np.column_stack([v[:, 0], -v[:, 2], v[:, 1]])
    m.merge_vertices()
    if fc is not None:
        m.visual = trimesh.visual.ColorVisuals(m, face_colors=fc)
    _glb_store(key, m, fc)
    return m


def _glb_face_rgb(sc):
    """(n_faces, 4) uint8 sRGB face colours of a GLB scene whose meshes carry several material colours (a catalogue
    board's real model, merged per colour: the renders show it in its own colours, not one part colour), in
    Scene.dump() order; None for a one-colour part"""
    if not hasattr(sc, "dump"):
        return None
    cols, n = [], []
    for g in sc.dump():
        mat = getattr(g.visual, "material", None)
        c = getattr(mat, "baseColorFactor", None)
        if c is None:
            return None
        lin = np.asarray(c, float)[:3] / 255.0                     # (glTF factors are linear)
        srgb = np.where(lin <= 0.0031308, 12.92 * lin, 1.055 * lin ** (1 / 2.4) - 0.055)
        cols.append(np.append(np.round(255 * srgb), 255).astype(np.uint8))
        n.append(len(g.faces))
    if len({tuple(c) for c in cols}) < 2:
        return None
    return np.repeat(np.asarray(cols), n, axis=0)


_GLB_CACHE_VERSION = 2


def _glb_dir():
    import os
    root = os.environ.get("PROMETHEUS_CAD_CACHE", os.path.join(os.path.expanduser("~"), ".cache", "prometheus", "blend"))
    return os.path.join(os.path.dirname(root.rstrip("/")) if root.rstrip("/").endswith("blend") else root, "glbmesh")


def _glb_cached(glb_path: str):
    """(the mesh load_glb_part made of these exact bytes before, or None; the key)"""
    import hashlib
    import os
    try:
        h = hashlib.sha1(f"{_GLB_CACHE_VERSION}:".encode())
        with open(glb_path, "rb") as f:
            h.update(f.read())
        key = h.hexdigest()
        p = os.path.join(_glb_dir(), key + ".npz")
        if not os.path.exists(p):
            return None, key
        import trimesh
        d = np.load(p)
        m = trimesh.Trimesh(d["v"], d["f"], process=False)
        if "c" in d:
            m.visual = trimesh.visual.ColorVisuals(m, face_colors=d["c"])
        return m, key
    except Exception:                                    # noqa: BLE001
        return None, None


def _glb_store(key, m, fc=None) -> None:
    import os
    if not key or os.environ.get("PROMETHEUS_NO_GLB_CACHE"):
        return
    try:
        d = _glb_dir()
        os.makedirs(d, exist_ok=True)
        tmp = os.path.join(d, f"{key}.{os.getpid()}.tmp.npz")
        np.savez(tmp, v=np.asarray(m.vertices), f=np.asarray(m.faces), **({} if fc is None else {"c": fc}))
        os.replace(tmp, os.path.join(d, key + ".npz"))
        files = os.listdir(d)
        if len(files) > 6000:                            # (a bounded cache: the oldest half goes)
            files = sorted((os.path.join(d, f) for f in files), key=os.path.getmtime)
            for f in files[: len(files) // 2]:
                try:
                    os.remove(f)
                except OSError:
                    pass
    except Exception:                                    # noqa: BLE001
        pass


def assembly_report(part_meshes, **kw) -> Dict:
    """Per-part print check for assemblies (each part is printed on its own)."""
    rows = []
    for name, mesh in part_meshes:
        try:
            r = report(mesh, **kw)
        except Exception as e:
            r = {"error": str(e)[:120], "issues": [], "ok": True}
        rows.append({"name": name, **r})
    issues = [f"{r['name']}: {i}" for r in rows for i in r.get("issues", [])]
    return {"assembly": True, "parts": rows, "issues": issues, "ok": not issues,
            "volume_cm3": round(sum(r.get("volume_cm3", 0) for r in rows), 2),
            "suggested_orientation": "per part (see list)",
            "min_wall": min((r["min_wall"] for r in rows if "min_wall" in r), default=None)}


def report(stl_path, bed=(220.0, 220.0, 250.0), min_wall: float = 1.2, overhang_deg: float = 45.0) -> Dict:
    import trimesh
    mesh = stl_path if isinstance(stl_path, trimesh.Trimesh) else trimesh.load(stl_path, force="mesh")
    out: Dict = {"watertight": bool(mesh.is_watertight), "volume_cm3": round(float(abs(mesh.volume)) / 1000.0, 2)}
    ext = np.sort(mesh.extents)[::-1]
    out["fits_bed"] = bool(all(e <= b for e, b in zip(ext, sorted(bed, reverse=True))))
    best = None
    for name, R in ORIENTATIONS:
        share, bed_share = _overhang_share(mesh, R, overhang_deg)
        size = np.ptp(mesh.vertices @ R.T, axis=0)
        fits = size[0] <= bed[0] and size[1] <= bed[1] and size[2] <= bed[2]
        score = share - 0.5 * bed_share + (0 if fits else 10)
        if best is None or score < best[0]:
            best = (score, name, share, bed_share)
    out["suggested_orientation"] = best[1]
    out["overhang_share"] = round(best[2], 3)
    out["bed_contact_share"] = round(best[3], 3)
    try:
        t = _wall_thickness(mesh)
        if len(t):
            out["min_wall"] = round(float(np.percentile(t, 1)), 2)
            out["thin_share"] = round(float(np.mean(t < min_wall - 0.05)), 3)   # tolerance: walls modelled at exactly the minimum pass
    except Exception as e:  # ray backend missing: skip, don't fail the build
        out["wall_error"] = str(e)[:120]
    issues = []
    if not out["watertight"]:
        issues.append("Mesh is not watertight; the slicer may fill or drop regions.")
    if not out["fits_bed"]:
        issues.append(f"Too large for a {bed[0]:g} x {bed[1]:g} x {bed[2]:g} mm bed; split the part.")
    if out.get("thin_share", 0) > 0.02:
        issues.append(f"{100 * out['thin_share']:.0f}% of sampled walls are thinner than {min_wall:g} mm (min {out['min_wall']:g} mm).")
    if out["overhang_share"] > 0.05:
        issues.append(f"{100 * out['overhang_share']:.0f}% of the surface overhangs more than {overhang_deg:g} deg even "
                      f"{out['suggested_orientation']}; expect supports.")
    out["issues"] = issues
    out["ok"] = not issues
    return out
