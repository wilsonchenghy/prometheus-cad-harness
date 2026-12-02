"""Scenes for a robot sim (MuJoCo), on the MJCF the harness exports: floors, light, sky, painted lines, obstacles (CAD
scene props or plain boxes / cylinders) and body-mounted cameras. Part of the sim kit (cad_bench/sim): any robot's
own sim dresses its exported model with these.

    tree = ET.parse(export_xml); root = tree.getroot()
    dress(root, floor="plaza", floor_z=z0)                       # materials, sky, sun, the floor itself
    add_decals(root, [{"from": (0, 0), "to": (2, 0), "w": 0.08}], z0)
    add_obstacles(root, [{"type": "prop", "prop": "traffic_cone", "pos": (1.5, 0.3)},
                         {"type": "box", "pos": (3, 0), "size": (0.1, 0.6, 0.2)}], z0)
    add_body_cameras(root.find("worldbody/body"), [{"name": "cam", "pos": (0.1, 0, 0.3), "pitch": 5, "fovy": 46}])

Floors: "grid" (a checker), "asphalt", "studio" (near-white, white sky, even light) or "plaza" (sunlit sandstone
paving, a warm low sun). Every surface a camera sees carries texture (the paving's slabs and grain, the props' and
boxes' weathering, offset per copy): a flat colour gives visual odometry nothing, and a pattern repeated exactly
shows a camera the same place twice (false loop closures). Props are CAD programs of the harness (sim.props): a
part listed in CONCAVE collides as a height field of its top (pockets kept), SPRUNG parts are drawn only.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

FLOORS = ("grid", "asphalt", "studio", "plaza")


def paving_png():
    """sandstone paving, 8 x 8 slabs of 0.6 m on 4.8 m: grout, a tone per slab, aggregate speckle and stains - real
    paving's grain, which a camera tracks (a flat colour gives visual odometry nothing); a large tile, since a pattern
    repeating every few metres shows a camera the same place twice (false loop closures). Cached."""
    out = Path.home() / ".cache" / "prometheus" / "textures" / "paving_v3.png"
    if out.exists():
        return out
    import numpy as np
    from PIL import Image, ImageFilter
    rng = np.random.default_rng(7)
    n, ns = 4096, 8                                      # 1.17 mm a pixel, slabs a side
    base = np.array([205, 197, 186], float)
    img = np.empty((n, n, 3), np.float32)
    tile = n // ns
    for i in range(ns):
        for j in range(ns):
            img[i * tile:(i + 1) * tile, j * tile:(j + 1) * tile] = base * rng.uniform(0.9, 1.06) + rng.normal(0, 4, 3)
    blob = rng.normal(0, 1, (n // 16, n // 16))           # soft mottling
    blob = np.asarray(Image.fromarray(((blob - blob.min()) / np.ptp(blob) * 255).astype(np.uint8)).resize(
        (n, n), Image.BICUBIC), float) / 255.0
    img *= (0.9 + 0.18 * blob)[:, :, None]
    grain = rng.normal(0, 1, (n // 3, n // 3))           # aggregate, a few mm across (a camera resolves it)
    grain = np.asarray(Image.fromarray(np.clip(128 + 40 * grain, 0, 255).astype(np.uint8)).resize(
        (n, n), Image.BILINEAR), float) - 128
    img += 0.45 * grain[:, :, None] + rng.normal(0, 6, (n, n, 1))
    dots = rng.random((n, n)) < 0.008
    img[dots] *= rng.uniform(0.45, 0.75, (int(dots.sum()), 1))
    for _ in range(160):                                 # weathering stains
        cx, cy, r = rng.integers(0, n), rng.integers(0, n), int(rng.integers(30, 140))
        x0, x1, y0, y1 = max(0, cx - 3 * r), min(n, cx + 3 * r), max(0, cy - 3 * r), min(n, cy + 3 * r)
        yy, xx = np.ogrid[y0:y1, x0:x1]
        m = np.exp(-(((xx - cx) ** 2 + (yy - cy) ** 2) / (2.0 * r * r)))
        img[y0:y1, x0:x1] *= (1 - 0.12 * m)[:, :, None]
    g = 7                                                # grout, ~8 mm, darker
    for k in range(ns + 1):
        a = min(n - g, max(0, k * tile - g // 2))
        img[a:a + g, :] = img[a:a + g, :] * 0.62
        img[:, a:a + g] = img[:, a:a + g] * 0.62
    out.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(0.6)).save(out)
    return out


def grain_png():
    """weathering for the props, near white (it multiplies a part's own colour): mottling, pores, scuffs and drip
    streaks - a concrete barrier or a planter seen up close has grain a camera tracks. Cached."""
    out = Path.home() / ".cache" / "prometheus" / "textures" / "grain_v4.png"
    if out.exists():
        return out
    import numpy as np
    from PIL import Image, ImageFilter
    rng = np.random.default_rng(11)
    n = 2048                                             # 1 mm a pixel over the 2 m tile (uv_obj's scale)

    def noise(cells, amp):
        z = rng.normal(0, 1, (cells, cells))
        z = np.asarray(Image.fromarray(((z - z.min()) / np.ptp(z) * 255).astype(np.uint8)).resize((n, n), Image.BICUBIC),
                       float) / 255.0 - 0.5
        return amp * z

    v = 0.86 + noise(24, 0.16) + noise(96, 0.10) + noise(n // 3, 0.10) + rng.normal(0, 0.025, (n, n))
    pores = rng.random((n, n)) < 0.006
    v[pores] *= rng.uniform(0.45, 0.75, int(pores.sum()))
    pits = np.ones((n, n))                               # bug holes, 2 - 5 mm: what a camera tracks up close
    for cx, cy, r, dk in zip(rng.integers(0, n, 3600), rng.integers(0, n, 3600), rng.uniform(1.0, 3.5, 3600),
                             rng.uniform(0.55, 0.82, 3600)):
        x0, x1, y0, y1 = max(0, int(cx - r - 1)), min(n, int(cx + r + 2)), max(0, int(cy - r - 1)), min(n, int(cy + r + 2))
        yy, xx = np.ogrid[y0:y1, x0:x1]
        pits[y0:y1, x0:x1] = np.minimum(pits[y0:y1, x0:x1], np.where((xx - cx) ** 2 + (yy - cy) ** 2 <= r * r, dk, 1.0))
    v *= pits
    for _ in range(120):                                 # scuffs and stains
        cx, cy, r = rng.integers(0, n), rng.integers(0, n), int(rng.integers(10, 70))
        x0, x1, y0, y1 = max(0, cx - 3 * r), min(n, cx + 3 * r), max(0, cy - 3 * r), min(n, cy + 3 * r)
        yy, xx = np.ogrid[y0:y1, x0:x1]
        v[y0:y1, x0:x1] *= 1 - rng.uniform(0.06, 0.2) * np.exp(-(((xx - cx) ** 2 + (yy - cy) ** 2) / (2.0 * r * r)))
    for _ in range(100):                                 # drip streaks
        cx, w = rng.integers(0, n), rng.integers(2, 8)
        y0, y1 = sorted(rng.integers(0, n, 2))
        v[y0:y1, cx:cx + w] *= rng.uniform(0.82, 0.93)
    out.parent.mkdir(parents=True, exist_ok=True)
    g = np.clip(255 * v, 0, 255).astype(np.uint8)
    Image.fromarray(np.stack([g] * 3, -1)).filter(ImageFilter.GaussianBlur(0.7)).save(out)
    return out


def uv_offset(i, k):
    """a fixed, distinct texture offset for obstacle i's part k"""
    import numpy as np
    return tuple(np.round(np.random.default_rng(1000 + 37 * i + k).random(2), 3))


def primitive_stl(kind, dims):
    """a box (extents, m) or cylinder (radius, height, m) as an STL centred on the origin, cached"""
    import trimesh
    out = Path.home() / ".cache" / "prometheus" / "primitives" / (kind + "_" + "_".join(f"{v:.4f}" for v in dims) + ".stl")
    if not out.exists():
        out.parent.mkdir(parents=True, exist_ok=True)
        m = trimesh.creation.box(extents=dims) if kind == "box" else trimesh.creation.cylinder(dims[0], dims[1], sections=48)
        m.export(out)
    return out


def uv_obj(stl, scale=2.0, offset=(0.0, 0.0)):
    """the STL as an OBJ with box-projected UVs (each face mapped on the plane its normal faces, `scale` m per
    texture repeat, shifted by `offset` repeats), so a weathering texture lies flat on a STEP part; each copy of a
    prop gets its own offset, or every barrier would wear the same stains. Written once beside the STL."""
    stl = Path(stl)
    out = stl.with_suffix(f".uv{scale:g}_{offset[0]:.3f}_{offset[1]:.3f}.obj")
    if out.exists() and out.stat().st_mtime >= stl.stat().st_mtime:
        return out
    import numpy as np
    import trimesh
    m = trimesh.load(stl, force="mesh")
    v, f = m.vertices, m.faces
    ax = np.argmax(np.abs(m.face_normals), 1)
    keep = np.array([[1, 2], [0, 2], [0, 1]])[ax]                 # the two coordinates in the face's plane
    corners = v[f]                                                 # (F, 3, 3)
    uv = np.take_along_axis(corners, np.repeat(keep[:, None, :], 3, 1), 2) / scale + np.asarray(offset)
    lines = [f"v {a:.6f} {b:.6f} {c:.6f}" for a, b, c in v]
    lines += [f"vt {a:.5f} {b:.5f}" for a, b in uv.reshape(-1, 2)]
    lines += [f"f {a + 1}/{3 * k + 1} {b + 1}/{3 * k + 2} {c + 1}/{3 * k + 3}" for k, (a, b, c) in enumerate(f)]
    out.write_text("\n".join(lines) + "\n")
    return out


def dress(root, floor: str = "grid", floor_z: float = 0.0, friction: float = 0.9):
    """the materials, sky and light of a floor style, and the export's floor geom set to it at height floor_z"""
    vis = root.find("visual")
    ET.SubElement(vis, "quality", shadowsize="8192", offsamples="8")
    if vis.find("headlight") is None:
        ET.SubElement(vis, "headlight", ambient="0.35 0.35 0.35", diffuse="0.5 0.5 0.5", specular="0.1 0.1 0.1")
    asset = root.find("asset") if root.find("asset") is not None else ET.SubElement(root, "asset")
    ET.SubElement(asset, "texture", name="grid", type="2d", builtin="checker", width="512", height="512",
                  rgb1="0.86 0.87 0.89", rgb2="0.78 0.79 0.82")
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="8 8", reflectance="0.05")
    ET.SubElement(asset, "texture", name="asphalt", type="2d", builtin="flat", mark="random", random="0.25",
                  width="1024", height="1024", rgb1="0.27 0.28 0.30", markrgb="0.40 0.40 0.42")
    ET.SubElement(asset, "material", name="asphalt", texture="asphalt", texrepeat="6 6", reflectance="0.03")
    ET.SubElement(asset, "texture", name="studio", type="2d", builtin="checker", width="512", height="512",
                  rgb1="0.95 0.95 0.96", rgb2="0.92 0.92 0.93")
    ET.SubElement(asset, "material", name="studio", texture="studio", texrepeat="10 10", reflectance="0.02")
    ET.SubElement(asset, "texture", name="paving", type="2d", file=str(paving_png()))
    ET.SubElement(asset, "material", name="plaza", texture="paving", texrepeat="0.2083 0.2083", texuniform="true",
                  reflectance="0.0")                  # the texture repeats every 4.8 m (8 x 8 slabs of 0.6 m)
    sky = {"studio": ("1 1 1", "1 1 1"), "plaza": ("0.52 0.68 0.88", "0.93 0.95 0.98")}.get(floor, ("0.75 0.82 0.9", "0.98 0.98 1.0"))
    ET.SubElement(asset, "texture", name="grain", type="2d", file=str(grain_png()))
    ET.SubElement(asset, "material", name="grain", texture="grain", reflectance="0.0")   # on the props' OBJ UVs
    ET.SubElement(asset, "texture", name="sky", type="skybox", builtin="gradient", width="256", height="256",
                  rgb1=sky[0], rgb2=sky[1])
    world = root.find("worldbody")
    fl = world.find("geom[@name='floor']")
    if fl is None:
        fl = ET.SubElement(world, "geom", name="floor", type="plane")
    fl.set("pos", f"0 0 {floor_z:.6f}")
    fl.set("size", "0 0 0.05")
    fl.set("material", floor if floor in FLOORS else "grid")
    fl.attrib.pop("rgba", None)
    fl.set("friction", f"{friction} 0.02 0.01")
    lt = world.find("light")
    if lt is None:
        lt = ET.SubElement(world, "light", name="sun")
    lt.set("pos", "0 0 4")
    lt.set("castshadow", "true")
    if floor == "studio":                        # even light over the whole course: a sun, soft shadows, more ambient
        lt.set("directional", "true")
        lt.set("dir", "0.25 0.35 -1")
        lt.set("diffuse", "0.55 0.55 0.55")
        vis.find("headlight").set("ambient", "0.55 0.55 0.55")
        vis.find("headlight").set("diffuse", "0.35 0.35 0.35")
    if floor == "plaza":                         # a warm low sun with long soft shadows, a cool fill
        lt.set("directional", "true")
        lt.set("dir", "0.45 0.3 -0.85")
        lt.set("diffuse", "0.78 0.72 0.62")
        lt.set("specular", "0.25 0.25 0.22")
        vis.find("headlight").set("ambient", "0.36 0.38 0.42")
        vis.find("headlight").set("diffuse", "0.22 0.22 0.24")
    return root


def add_body_cameras(body, cameras):
    """mount cameras on a body: {"name", "pos" (m, the body's frame), "pitch" (deg, down), "fovy" (deg)}, each looking
    along the body's +x (render them with sim.sensors.StereoRig)"""
    for c in cameras:
        p_ = math.radians(c.get("pitch", 0.0))
        s_, c_ = math.sin(p_), math.cos(p_)            # looking along +x, pitched down: x right (-y), y up
        ET.SubElement(body, "camera", name=c["name"], pos=" ".join(f"{v:.5f}" for v in c["pos"]),
                      xyaxes=f"0 -1 0 {s_:.6f} 0 {c_:.6f}", fovy=f"{c.get('fovy', 58.0):.3f}")


def add_decals(root, decals, floor_z: float = 0.0):
    """painted lines on the floor, visual only: {"from": (x, y), "to": (x, y), "w": m, "rgba"}"""
    world = root.find("worldbody")
    for k, dc in enumerate(decals):
        (ax_, ay_), (bx_, by_) = dc["from"], dc["to"]
        L = math.hypot(bx_ - ax_, by_ - ay_)
        ET.SubElement(world, "geom", name=f"decal_{k}", type="box", contype="0", conaffinity="0", group="2",
                      pos=f"{(ax_ + bx_) / 2} {(ay_ + by_) / 2} {floor_z + 0.0006}",
                      euler=f"0 0 {math.atan2(by_ - ay_, bx_ - ax_)}", size=f"{L / 2} {dc.get('w', 0.08) / 2} 0.0005",
                      rgba=dc.get("rgba", "0.92 0.92 0.88 1"))


def add_obstacles(root, obstacles, floor_z: float = 0.0):
    """obstacles standing on the floor, named obstacle_<i>...: {"type": "prop", "prop": name, "pos": (x, y), "yaw":
    deg} (a CAD prop: its parts' meshes, coloured, colliding), {"type": "box", "pos", "size": half extents (x, y, z)}
    or {"type": "cylinder", "pos", "size": (radius, half height)} (each with an optional "rgba"). A plain box /
    cylinder collides as itself and is drawn as a mesh twin with UVs, weathered like the props."""
    world, asset = root.find("worldbody"), root.find("asset")
    for i, ob in enumerate(obstacles):
        x, y = ob["pos"]
        if ob["type"] == "prop":
            from .props import load_prop
            pr = load_prop(ob["prop"])
            body = ET.SubElement(world, "body", name=f"obstacle_{i}", pos=f"{x} {y} {floor_z}",
                                 euler=f"0 0 {math.radians(ob.get('yaw', 0.0))}")
            hf = {h["mesh"]: h for h in pr.get("hfields", [])}
            for k, (stl, rgba) in enumerate(pr["meshes"]):
                plain = Path(stl).stem.startswith("tag")          # a fiducial stays crisp black and white
                ET.SubElement(asset, "mesh", name=f"prop{i}_{k}", file=stl if plain else str(uv_obj(stl, offset=uv_offset(i, k))))
                solid = "0" if (k in hf or k in pr.get("soft", [])) else "1"   # a concave part: its height field
                ET.SubElement(body, "geom", name=f"obstacle_{i}_{k}", type="mesh", mesh=f"prop{i}_{k}", rgba=rgba,
                              **({} if plain else {"material": "grain"}), contype=solid, conaffinity=solid, group="0")
                if k in hf:
                    h = hf[k]
                    ET.SubElement(asset, "hfield", name=f"prop{i}_{k}_hf", file=h["file"],
                                  size=" ".join(f"{v:.5f}" for v in h["size"]))
                    ET.SubElement(body, "geom", name=f"obstacle_{i}_{k}_hf", type="hfield", hfield=f"prop{i}_{k}_hf",
                                  pos=f"{h['center'][0]:.5f} {h['center'][1]:.5f} {h.get('z0', 0.0):.5f}", rgba="0 0 0 0",
                                  group="3")
            continue
        if ob["type"] == "box":
            sx, sy, sz = ob["size"]
            g = ET.SubElement(world, "geom", name=f"obstacle_{i}", type="box", pos=f"{x} {y} {floor_z + sz}",
                              size=f"{sx} {sy} {sz}", rgba=ob.get("rgba", "0.80 0.45 0.20 1"))
            shape = ("box", (2 * sx, 2 * sy, 2 * sz))
        else:
            r, hz = ob["size"]
            g = ET.SubElement(world, "geom", name=f"obstacle_{i}", type="cylinder", pos=f"{x} {y} {floor_z + hz}",
                              size=f"{r} {hz}", rgba=ob.get("rgba", "0.25 0.50 0.75 1"))
            shape = ("cylinder", (r, 2 * hz))
        ET.SubElement(asset, "mesh", name=f"obstacle_{i}_vis", file=str(uv_obj(primitive_stl(*shape), offset=uv_offset(i, 0))))
        ET.SubElement(world, "geom", name=f"obstacle_{i}_vis", type="mesh", mesh=f"obstacle_{i}_vis", pos=g.get("pos"),
                      rgba=g.get("rgba"), material="grain", contype="0", conaffinity="0", group="0")
        g.set("group", "3")
        g.set("rgba", g.get("rgba").rsplit(" ", 1)[0] + " 0")
