"""A studio-lit (path-traced, the "clean" look) still of a SolidCraft design: the whole assembly, in its own colours.

    python -m cad_bench.sc_studio DESIGN.sc out.png [--view 1,-0.75,0.22] [--size 1400] [--spp 64] [--target x,y,z,dist]

Why: sc_shot gives SolidCraft's shaded viewport; the owner's renders are studio lit (Dec 19, the wheeled bimanual:
"like in the studio lit"). The design is exported once as GLB from its warm server (colours kept), meshes grouped by
colour into PLYs (Z up, mm), and pbr_render draws them - ~10 s a view at 1000 px / 32 spp, ~30 s at 1400 / 64.
The export is cached beside the design's parts (keyed on the .sc's mtime): more views of the same build skip it.
Careful: pbr_render.render() deletes the ``prepared`` tmp folder it is given - never hand it a folder you keep."""
import argparse
import collections
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "occ_services"))
STEEL = (169, 173, 178)                                          # (scdesign.STUDIO["steel"] #a9adb2)


def export(design: Path, params: dict = None) -> Path:
    """``_export`` one process at a time: close-ups rendered in parallel after a build all exported at once and
    deleted each other's file (Dec 22); now the first exports, the rest find its cache"""
    import fcntl
    with open(str(design) + ".studio.lock", "w") as lk:
        fcntl.flock(lk, fcntl.LOCK_EX)
        return _export(design, params)


def _export(design: Path, params: dict = None) -> Path:
    """the design's per-colour PLYs + shapes.json (cached on the design file's mtime and ``params``: a pose for the
    render - the bimanual's lift raised to a person's height, LIFT=425 - the file itself unchanged)"""
    import trimesh
    import scraft
    params = params or {}
    d = Path(str(design) + ".studio" + "".join(f"_{k}{v}" for k, v in sorted(params.items())))
    key = "5:" + str(design.stat().st_mtime_ns) + json.dumps(params, sort_keys=True)   # (4: probes left out, sRGB colours, opacity, bounds)
    if (d / "key.txt").exists() and (d / "key.txt").read_text() == key:
        return d
    d.mkdir(exist_ok=True)
    glb = d / "robot.glb"
    cmd = {"command": "file.export", "params": {"path": str(glb), "format": "glb"}}
    if scraft._daemon_batch(design, params, [cmd]) is None:          # (no warm server: the plain CLI)
        script = d / "export.json"
        script.write_text(json.dumps({"commands": [cmd]}))
        scraft._run(["run", str(script), "--in", str(scraft.warm(design)), "--quiet"])
    s = trimesh.load(glb)
    groups = collections.defaultdict(list)
    for node in s.graph.nodes_geometry:                          # (GLB is Y up in metres)
        if "#probe" in node:                                     # (the checks' hidden probe bodies: the GLB keeps
            continue                                             #  them - 231 on the bimanual, dots in the air)
        T, gname = s.graph[node]
        g = s.geometry[gname]
        lin = np.asarray(g.visual.material.baseColorFactor[:3], float) / 255.0   # (GLB colours are LINEAR: as
        col = tuple(int(round(255 * (12.92 * c if c <= 0.0031308 else 1.055 * c ** (1 / 2.4) - 0.055))) for c in lin)
        col += (int(g.visual.material.baseColorFactor[3]),)     # (alpha: SolidCraft's opacity, 255 opaque)
        #   sRGB they rendered every colour dull and the steel unmatched - back to the design's sRGB)
        v = trimesh.transformations.transform_points(g.vertices, T)
        groups[col].append(trimesh.Trimesh(np.c_[v[:, 0], -v[:, 2], v[:, 1]] * 1000.0, g.faces, process=False))
    parts, lo, hi = {}, np.full(3, 1e9), np.full(3, -1e9)
    for i, (col, ms) in enumerate(groups.items()):
        m = trimesh.util.concatenate(ms)
        p = d / f"c{i}.ply"
        m.export(p)
        lo, hi = np.minimum(lo, m.bounds[0]), np.maximum(hi, m.bounds[1])
        parts[f"c{i}"] = {"file": str(p), "rgb": col, "lo": m.bounds[0].tolist(), "hi": m.bounds[1].tolist()}
    (d / "shapes.json").write_text(json.dumps({"parts": parts, "lo": lo.tolist(), "hi": hi.tolist()}))
    glb.unlink()
    (d / "key.txt").write_text(key)
    return d


def shot(design, out, view=(1.0, -0.75, 0.22), size=1400, spp=64, target=None, glow=0.0, params=None) -> dict:
    """``target`` = ((x, y, z), distance) mm: a close-up aimed there (default: the whole design framed). ``glow`` > 0:
    a warm light behind each see-through body, lighting what is inside it so the glass glows outward (the owner,
    Dec 19: the visor "shouldn't look that black... light inside helmet illuminate out a bit")"""
    from cad_bench import pbr_render as pr
    d = export(Path(design).resolve(), params)
    J = json.loads((d / "shapes.json").read_text())
    def bsdf(k, rgb):
        rgb, a = tuple(rgb[:3]), (rgb[3] if len(rgb) > 3 else 255)
        if a < 255:                                              # (see-through: tinted thin glass, a smoked visor -
            lin = pr._srgb_to_linear(rgb)                        #  what light passes = the clear part + the tint)
            t = [(1 - a / 255) + (a / 255) * c for c in lin]
            return {"type": "thindielectric", "specular_transmittance": {"type": "rgb", "value": t}}
        return pr._material("visor" if sum(rgb) < 40 else k, "steel" if rgb == STEEL else "", rgb)   # (near-black:
    shapes = {f"part_{k}": {"type": "ply", "filename": v["file"], "face_normals": False,  # gloss; steel: metal)
                            "bsdf": bsdf(k, v["rgb"])} for k, v in J["parts"].items()}
    if glow > 0:                                                 # (from the glass's centre 60 mm in toward the
        mid = (np.array(J["lo"]) + np.array(J["hi"])) / 2       #  design's middle: inside the helmet)
        for k, v in J["parts"].items():
            if len(v["rgb"]) > 3 and v["rgb"][3] < 255:
                c = (np.array(v["lo"]) + np.array(v["hi"])) / 2
                dxy = mid[:2] - c[:2]
                c[:2] += 60.0 * dxy / max(np.linalg.norm(dxy), 1e-9)
                shapes[f"glow_{k}"] = {"type": "point", "position": c.tolist(),
                                       "intensity": {"type": "rgb", "value": [glow, 0.93 * glow, 0.82 * glow]}}
    prep = (shapes, np.array(J["lo"]), np.array(J["hi"]), J["lo"][2], Path(tempfile.mkdtemp()))
    return pr.render("", str(Path(out).resolve()), size=size, spp=spp, direction=tuple(view), prepared=prep, look="clean",
                     target=target)


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("design")
    a.add_argument("out")
    a.add_argument("--view", default="1,-0.75,0.22")
    a.add_argument("--size", type=int, default=1400)
    a.add_argument("--spp", type=int, default=64)
    a.add_argument("--target", help="x,y,z,distance (mm): a close-up")
    a.add_argument("--set", action="append", default=[], help="NAME=VALUE: a design parameter for this render")
    a.add_argument("--glow", type=float, default=0.0, help="a light inside each see-through body (W/sr, ~2e4)")
    o = a.parse_args()
    print(shot(o.design, o.out, tuple(float(x) for x in o.view.split(",")), o.size, o.spp,
               (lambda t: (t[:3], t[3]))([float(x) for x in o.target.split(",")]) if o.target else None, o.glow,
               {k: v for k, v in (x.split("=", 1) for x in o.set)})["png"])
