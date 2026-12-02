"""Zebra (highlight-line) views of a styled shape: how a surface designer judges whether a surface is fair.

    python -m cad_bench.zebra prog.py|shape.step out.png [--dir x,y,z] [--size 900] [--stripes 18] [--only a,b]
                                                          [--hide a,b] [--views 3]

Every part is a perfect mirror in a tunnel of horizontal black and white stripes. On a fair surface the stripes run
smooth and evenly spaced and carry straight across tangent joins; a dent or wobble bends them, a crease breaks them
(a kink where two stripes meet at an angle), a curvature jump (a fillet into a flat) makes them change spacing
suddenly. A render with a studio light shows none of that until the part is painted and in the sun.
--views 3 draws front, three-quarter and side together. The program's parts are meshed finely (0.02 mm,
absolute) so the mesh's own facets do not show as stripe noise."""
import math
import os
import runpy
import sys
import tempfile

import numpy as np


def _parts(path, only=(), hide=()):
    import build123d as bd
    if path.lower().endswith((".step", ".stp")):
        return {"shape": bd.import_step(path)}
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "occ_services"))
    ns = runpy.run_path(path)
    parts = ns.get("parts") or {"result": ns["result"]}
    return {n: s for n, s in parts.items() if (not only or n in only) and n not in hide}


def _meshes(parts, tol=0.02):
    from cad_bench.pbr_render import _ply
    d = tempfile.mkdtemp(prefix="zebra_")
    out = []
    for n, s in parts.items():
        p = os.path.join(d, f"{n}.ply")
        try:
            _ply(s, p, tol)
            out.append(p)
        except Exception as e:                                       # noqa: BLE001 - a part that will not mesh
            print(f"zebra: {n} not meshed: {e}", file=sys.stderr)
    return out


def view(plys, direction=(1.0, -0.8, 0.25), size=900, stripes=18, fov=26.0, spp=2):
    """an image (size x size x 3, floats 0..1) of the meshes as mirrors in a striped tunnel, seen from ``direction``"""
    import mitsuba as mi
    mi.set_variant("llvm_ad_rgb" if "llvm_ad_rgb" in mi.variants() else "scalar_rgb")
    import drjit as dr
    shapes = {f"m{i}": {"type": "ply", "filename": p, "face_normals": False} for i, p in enumerate(plys)}
    scene = mi.load_dict({"type": "scene", **shapes})
    bb = scene.bbox()
    c = (np.array(bb.min) + np.array(bb.max)) / 2
    rad = float(np.linalg.norm(np.array(bb.max) - np.array(bb.min))) / 2
    d = np.asarray(direction, float)
    d /= np.linalg.norm(d)
    dist = rad / math.tan(math.radians(fov / 2)) * 1.05
    eye = c + d * dist
    up = np.array([0.0, 0.0, 1.0]) if abs(d[2]) < 0.95 else np.array([0.0, 1.0, 0.0])
    fwd = -d
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    up2 = np.cross(right, fwd)
    img = np.zeros((size, size, 3))
    k = math.tan(math.radians(fov / 2))
    rng = np.random.default_rng(0)
    for s in range(spp):
        jx, jy = (rng.random(2) if s else (0.5, 0.5))
        xs = ((np.arange(size) + jx) / size * 2 - 1) * k
        ys = (1 - (np.arange(size) + jy) / size * 2) * k
        X, Y = np.meshgrid(xs, ys)
        D = fwd[None, None] + X[..., None] * right + Y[..., None] * up2
        D /= np.linalg.norm(D, axis=-1, keepdims=True)
        D = D.reshape(-1, 3)
        ray = mi.Ray3f(mi.Point3f(*[np.full(len(D), v, np.float32) for v in eye]),
                       mi.Vector3f(*[D[:, i].astype(np.float32) for i in range(3)]))
        si = scene.ray_intersect(ray)
        hit = np.array(si.is_valid(), bool)
        n = np.stack([np.array(si.sh_frame.n[i]) for i in range(3)], -1)
        n = np.where((n * D).sum(-1, keepdims=True) > 0, -n, n)            # face the viewer
        r = D - 2 * (D * n).sum(-1, keepdims=True) * n
        el = np.arctan2(r[:, 2], np.hypot(r[:, 0], r[:, 1]))
        stripe = (np.sin(el * stripes) > 0).astype(float)
        shade = 0.12 + 0.88 * stripe
        col = np.where(hit[:, None], shade[:, None] * np.array([1.0, 1.0, 1.0]), np.array([0.78, 0.80, 0.84]))
        img += col.reshape(size, size, 3)
        del si
    return img / spp


def main(argv):
    args = [a for a in argv if not a.startswith("--")]
    opts = dict(a[2:].split("=", 1) if "=" in a else (a[2:], "1") for a in argv if a.startswith("--"))
    src, out = args
    lst = lambda k: [x for x in opts.get(k, "").split(",") if x]
    if src.lower().endswith((".stl", ".obj", ".ply")):        # a mesh reference, drawn as it is (smoothed normals)
        import trimesh
        m = trimesh.load(src, force="mesh")
        if "yup" in opts:                                    # Y up, face toward +Z (the GrabCAD helmet) -> X ahead, Z up
            m.apply_transform(np.array([[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float))
        p = os.path.join(tempfile.mkdtemp(prefix="zebra_"), "ref.ply")
        m.export(p)
        plys = [p]
    else:
        plys = _meshes(_parts(src, lst("only"), lst("hide")))
    size = int(opts.get("size", 900))
    stripes = float(opts.get("stripes", 18))
    from PIL import Image
    if opts.get("views", "1") == "3":
        dirs = [(1, 0, 0.05), (1, -0.8, 0.25), (0.05, -1, 0.15)]
        ims = [view(plys, d, size, stripes) for d in dirs]
        img = np.concatenate(ims, axis=1)
    else:
        d = tuple(float(x) for x in opts.get("dir", "1,-0.8,0.25").split(","))
        img = view(plys, d, size, stripes)
    Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).save(out)
    print(out)


if __name__ == "__main__":
    main(sys.argv[1:])
