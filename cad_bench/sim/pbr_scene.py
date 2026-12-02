"""The plaza, path-traced (Mitsuba 3): a Poly Haven HDRI sky with the sun split out as a directional light, textured
concrete paving, instanced trees, and the frame finish (despeckle, filmic tone curve). Part of the sim kit
(cad_bench/sim): a sim's log replayed photoreal builds its scene from these (the rocket's pbr, the humanoid
showcase).

    env, sun = _sky(mi, _asset(f"hdris/{SKY}"))      # (an HDRI by path; None offline)
    tree = _tree(mi)                                  # a shapegroup to instance at TREES
    frame = _filmic(_despeckle(linear_rgb), exposure)

Assets are CC0 from polyhaven.com, fetched once into ~/.cache/prometheus/polyhaven (offline: callers fall back to
Mitsuba's sun and sky and drawn paving, _paving).
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

SUN = (-0.78, -0.47, 0.24)        # towards the sun: golden hour (~14 deg up), behind the camera's usual side
ASSETS = Path.home() / ".cache" / "prometheus" / "polyhaven"     # CC0 assets from polyhaven.com, fetched once
SKY = "qwantani_sunset_puresky_4k.exr"                               # sunset: the sun 6 deg up, long shadows
TREE = "jacaranda_tree"                                              # a 20 m jacaranda (Poly Haven model, 3.8 M faces)
# the trees round the plaza: (x, y, yaw deg, scale); all >= 20 m out, clear of the flight and the chase camera
TREES = [(-30.0, 14.0, 20, 0.62), (-26.0, -18.0, 140, 0.55), (-6.0, 27.0, 75, 0.6), (14.0, 26.0, 200, 0.66),
         (31.0, 9.0, 310, 0.58), (29.0, -16.0, 250, 0.63), (4.0, -27.0, 5, 0.57), (-17.0, -29.0, 95, 0.6),
         (-38.0, -4.0, 170, 0.66), (40.0, -2.0, 30, 0.6), (-14.0, 34.0, 280, 0.64), (20.0, -33.0, 120, 0.62)]
GROUND, GROUND_M = "concrete_pavers_02", 2.0                         # the paving texture and the size it covers (m)

def _asset(rel: str):
    """a Poly Haven file in the cache (downloaded on first use), or None when offline"""
    p = ASSETS / Path(rel).name
    if not p.exists():
        try:
            import urllib.request
            p.parent.mkdir(parents=True, exist_ok=True)
            urllib.request.urlretrieve(f"https://dl.polyhaven.org/file/ph-assets/{rel}", p)
        except Exception:
            return None
    return p


def _tree(mi):
    """the Poly Haven tree as a shapegroup (z up, m, base at the origin): bark, branches and leaves with their own
    textures (diffuse, roughness from the ARM map's green channel, normal map); the meshes are converted to PLY once"""
    import json
    import urllib.request
    d = ASSETS / "models" / TREE
    meta = d / "meshes.json"
    if not meta.exists():
        try:
            d.mkdir(parents=True, exist_ok=True)
            with urllib.request.urlopen(f"https://api.polyhaven.com/files/{TREE}", timeout=60) as r:
                g = json.load(r)["gltf"]["1k"]["gltf"]
            urllib.request.urlretrieve(g["url"], d / "tree.gltf")
            for rel, f in g["include"].items():
                (d / rel).parent.mkdir(parents=True, exist_ok=True)
                urllib.request.urlretrieve(f["url"], d / rel)
            _tree_to_ply(d)
        except Exception as e:
            print(f"pbr_scene: no trees ({e})", file=sys.stderr)
            return None
    group = {"type": "shapegroup"}
    for k, m in enumerate(json.loads(meta.read_text())):
        tex = lambda key, raw: {"type": "bitmap", "filename": str(d / m[key]), "raw": raw}
        bsdf = {"type": "principled", "base_color": tex("diff", False), "roughness": tex("rough", True), "specular": 0.3}
        if m.get("nor"):
            bsdf = {"type": "normalmap", "normalmap": tex("nor", True), "bsdf": bsdf}
        group[f"m{k}"] = {"type": "ply", "filename": str(d / m["ply"]), "bsdf": {"type": "twosided", "bsdf": bsdf}}
    return group


def _tree_to_ply(d: Path):
    """glTF (y up) -> one binary PLY per material (z up, with normals and uv) + a roughness map per material"""
    import json
    import trimesh
    from PIL import Image
    scene = trimesh.load(str(d / "tree.gltf"))
    out = []
    for k, g in enumerate(scene.dump()):
        mat = g.visual.material
        name = str(getattr(mat, "name", f"m{k}"))
        stem = name.replace("jacaranda_tree_", "")
        v = np.asarray(g.vertices, np.float32)
        v = np.column_stack([v[:, 0], -v[:, 2], v[:, 1]])
        nrm = np.asarray(g.vertex_normals, np.float32)
        nrm = np.column_stack([nrm[:, 0], -nrm[:, 2], nrm[:, 1]])
        uv = np.asarray(g.visual.uv, np.float32)
        f = np.asarray(g.faces, np.int32)
        ply = d / f"{stem}.ply"
        with open(ply, "wb") as fh:
            fh.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(v)}\n"
                      + "".join(f"property float {p}\n" for p in ("x", "y", "z", "nx", "ny", "nz", "u", "v"))
                      + f"element face {len(f)}\nproperty list uchar int vertex_indices\nend_header\n").encode())
            fh.write(np.column_stack([v, nrm, uv]).astype("<f4").tobytes())
            rec = np.zeros(len(f), dtype=[("n", "u1"), ("i", "<i4", (3,))])
            rec["n"], rec["i"] = 3, f
            fh.write(rec.tobytes())
        tdir = d / "textures"
        arm = Image.open(next(tdir.glob(f"*{stem}_arm_*"))).convert("RGB")
        arm.getchannel("G").save(tdir / f"{stem}_rough.png")
        out.append({"ply": ply.name, "diff": f"textures/{next(tdir.glob(f'*{stem}_diff_*')).name}",
                    "rough": f"textures/{stem}_rough.png",
                    "nor": f"textures/{next(tdir.glob(f'*{stem}_nor_gl_*')).name}"})
    (d / "meshes.json").write_text(json.dumps(out, indent=1))


def _sky(mi, path: Path):
    """the HDRI, z up, turned so its sun sits towards SUN, as (envmap with the sun disc painted out, directional
    light carrying the sun's irradiance): the path tracer finds a 0.5 deg disc of 70000 x the sky's radiance only
    by luck (grain everywhere); a delta light gives the same light, colour and hard sun shadows without it"""
    b = np.asarray(mi.Bitmap(str(path)), np.float32)[..., :3].copy()
    H, W = b.shape[:2]
    lum = b @ np.array([0.2126, 0.7152, 0.0722], np.float32)
    sun = lum > 60.0 * float(np.median(lum[: H // 2]))
    th = (np.arange(H) + 0.5) / H * np.pi
    dw = (np.sin(th) * (np.pi / H) * (2 * np.pi / W))[:, None]               # each texel's solid angle
    E = (b * (dw * sun)[..., None]).reshape(-1, 3).sum(0)                     # the sun's irradiance (RGB)
    r, c = np.unravel_index(np.argmax(np.where(sun, lum, 0)), lum.shape)
    ring = np.zeros_like(sun)
    rr, cc = np.nonzero(sun)
    ring[max(0, rr.min() - 6):rr.max() + 7, max(0, cc.min() - 6):cc.max() + 7] = True
    ring &= ~sun
    b[sun] = np.median(b[ring], axis=0)                                       # paint the disc out with sky
    out = path.with_name(path.stem + "_nosun.exr")
    if not out.exists():
        mi.Bitmap(b).write(str(out))
    t_, p_ = (r + 0.5) / H * math.pi, (2 * (c + 0.5) / W - 1) * math.pi
    d = np.array([math.sin(t_) * math.sin(p_), math.cos(t_), -math.sin(t_) * math.cos(p_)])   # envmap frame (y up)
    dw_ = np.array([d[0], -d[2], d[1]])                                       # after the x +90 deg turn (z up)
    turn = math.degrees(math.atan2(SUN[1], SUN[0]) - math.atan2(dw_[1], dw_[0]))
    to = mi.ScalarTransform4f().rotate([0, 0, 1], turn) @ mi.ScalarTransform4f().rotate([1, 0, 0], 90)
    a = math.radians(turn)
    sd = np.array([dw_[0] * math.cos(a) - dw_[1] * math.sin(a), dw_[0] * math.sin(a) + dw_[1] * math.cos(a), dw_[2]])
    env = {"type": "envmap", "filename": str(out), "to_world": to}
    light = {"type": "directional", "direction": (-sd).tolist(), "irradiance": {"type": "rgb", "value": E.tolist()}}
    return env, light


def _paving(path: Path, tiles=4, px=1024, seed=3):
    """sandstone paving, ``tiles`` x ``tiles`` slabs with grout and a little per-slab variation"""
    from PIL import Image, ImageFilter
    rng = np.random.default_rng(seed)
    a = np.zeros((px, px, 3))
    s = px // tiles
    base = np.array([0.86, 0.80, 0.70])
    for i in range(tiles):
        for j in range(tiles):
            a[i * s:(i + 1) * s, j * s:(j + 1) * s] = base * rng.uniform(0.96, 1.03) + rng.normal(0, 0.006, 3)
    a += rng.normal(0, 0.03, (px, px, 1)) * base                               # stone grain
    g = max(2, px // 300)
    for k in range(tiles + 1):
        a[max(0, k * s - g // 2):k * s + g // 2 + 1, :] = base * 0.72
        a[:, max(0, k * s - g // 2):k * s + g // 2 + 1] = base * 0.72
    img = Image.fromarray((np.clip(a, 0, 1) * 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(0.7))
    img.save(path)
    return path


def _quat_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _despeckle(img, k=4.0):
    """fireflies (a few paths that found the small, very bright sun through a rough bounce): a pixel more than k
    times the median of its 5 x 5 neighbourhood is scaled down to it"""
    from scipy.ndimage import median_filter
    lum = img @ np.array([0.2126, 0.7152, 0.0722])
    med = median_filter(lum, size=5)
    f = np.minimum(1.0, k * (med + 1e-4) / (lum + 1e-6))
    return img * f[..., None]


def _filmic(x, exposure):
    """ACES-ish tone curve (Narkowicz) on linear RGB, then sRGB"""
    x = np.clip(x * exposure, 0, None)
    y = np.clip((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0, 1)
    return np.where(y <= 0.0031308, 12.92 * y, 1.055 * np.power(y, 1 / 2.4) - 0.055)
