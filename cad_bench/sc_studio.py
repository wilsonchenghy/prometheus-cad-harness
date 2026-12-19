"""A studio-lit (path-traced, the "clean" look) still of a SolidCraft design: the whole assembly, in its own colours.

    python -m cad_bench.sc_studio DESIGN.sc out.png [--view 1,-0.75,0.22] [--size 1400] [--spp 64]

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


def export(design: Path) -> Path:
    """the design's per-colour PLYs + shapes.json (cached on the design file's mtime)"""
    import trimesh
    import scraft
    d = Path(str(design) + ".studio")
    key = str(design.stat().st_mtime_ns)
    if (d / "key.txt").exists() and (d / "key.txt").read_text() == key:
        return d
    d.mkdir(exist_ok=True)
    glb = d / "robot.glb"
    cmd = {"command": "file.export", "params": {"path": str(glb), "format": "glb"}}
    if scraft._daemon_batch(design, {}, [cmd]) is None:          # (no warm server: the plain CLI)
        script = d / "export.json"
        script.write_text(json.dumps({"commands": [cmd]}))
        scraft._run(["run", str(script), "--in", str(scraft.warm(design)), "--quiet"])
    s = trimesh.load(glb)
    groups = collections.defaultdict(list)
    for node in s.graph.nodes_geometry:                          # (GLB is Y up in metres)
        T, gname = s.graph[node]
        g = s.geometry[gname]
        col = tuple(int(x) for x in g.visual.material.baseColorFactor[:3])
        v = trimesh.transformations.transform_points(g.vertices, T)
        groups[col].append(trimesh.Trimesh(np.c_[v[:, 0], -v[:, 2], v[:, 1]] * 1000.0, g.faces, process=False))
    parts, lo, hi = {}, np.full(3, 1e9), np.full(3, -1e9)
    for i, (col, ms) in enumerate(groups.items()):
        m = trimesh.util.concatenate(ms)
        p = d / f"c{i}.ply"
        m.export(p)
        lo, hi = np.minimum(lo, m.bounds[0]), np.maximum(hi, m.bounds[1])
        parts[f"c{i}"] = {"file": str(p), "rgb": col}
    (d / "shapes.json").write_text(json.dumps({"parts": parts, "lo": lo.tolist(), "hi": hi.tolist()}))
    glb.unlink()
    (d / "key.txt").write_text(key)
    return d


def shot(design, out, view=(1.0, -0.75, 0.22), size=1400, spp=64) -> dict:
    from cad_bench import pbr_render as pr
    d = export(Path(design).resolve())
    J = json.loads((d / "shapes.json").read_text())
    shapes = {f"part_{k}": {"type": "ply", "filename": v["file"], "face_normals": False,
                            "bsdf": pr._material("visor" if sum(v["rgb"]) < 40 else k, "", v["rgb"])}   # (near-black: gloss)
              for k, v in J["parts"].items()}
    prep = (shapes, np.array(J["lo"]), np.array(J["hi"]), J["lo"][2], Path(tempfile.mkdtemp()))
    return pr.render("", str(Path(out).resolve()), size=size, spp=spp, direction=tuple(view), prepared=prep, look="clean")


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("design")
    a.add_argument("out")
    a.add_argument("--view", default="1,-0.75,0.22")
    a.add_argument("--size", type=int, default=1400)
    a.add_argument("--spp", type=int, default=64)
    o = a.parse_args()
    print(shot(o.design, o.out, tuple(float(x) for x in o.view.split(",")), o.size, o.spp)["png"])
