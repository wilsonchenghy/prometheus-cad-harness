"""Scene props for a robot sim: each prop is a CAD program of this harness (a cone, a drum, a barrier, a charging dock
...) declaring parts, COLORS, FOOTPRINT (plan extent, mm) and HEIGHT, and optionally CONCAVE (parts collided as a
height field of their top: pockets kept) and SPRUNG (spring-loaded parts, drawn only). load_prop runs it once and
caches one STL per part (metres) with its colour; obstacle dicts (sim.scene.add_obstacles) can then say
{"type": "prop", "prop": "traffic_cone", "pos": (x, y), "yaw": deg}.

A prop is named by its program's path, or by its file name (without .py) in a directory a project registered with
add_scene_dir(path) or listed in $PROMETHEUS_SCENE_DIRS (os.pathsep separated): the props live with the project that
uses them.
"""

from __future__ import annotations

import contextlib
import hashlib
import io
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCENE_DIRS: list = []                # directories holding prop programs (add_scene_dir, $PROMETHEUS_SCENE_DIRS)
CACHE = Path.home() / ".cache" / "prometheus" / "props"
LOADER_V = "hf5-soft-z0"     # bump when the cached outputs change (height fields: 5 mm cells; sprung parts)


def _rgba(hexcol: str, a: float = 1.0) -> str:
    h = hexcol.lstrip("#")
    return " ".join(f"{int(h[i:i + 2], 16) / 255:.3f}" for i in (0, 2, 4)) + f" {a}"


def add_scene_dir(path) -> None:
    """let load_prop find the prop programs in this directory by name"""
    p = Path(path).resolve()
    if p not in SCENE_DIRS:
        SCENE_DIRS.insert(0, p)


def find_prop(name) -> Path:
    """a prop's program: `name` itself when it is a path to one, else <dir>/<name>.py in the registered directories"""
    import os
    p = Path(name)
    if p.suffix == ".py" and p.exists():
        return p.resolve()
    dirs = SCENE_DIRS + [Path(d) for d in os.environ.get("PROMETHEUS_SCENE_DIRS", "").split(os.pathsep) if d]
    for d in dirs:
        if (d / f"{name}.py").exists():
            return (d / f"{name}.py").resolve()
    raise FileNotFoundError(f"prop '{name}': no {name}.py in {[str(d) for d in dirs]} (add_scene_dir or "
                            f"$PROMETHEUS_SCENE_DIRS, or name its program's path)")


def load_prop(name) -> dict:
    """{"meshes": [(stl path, "r g b a")], "footprint": {...} (m), "height": m} for the prop program `name`"""
    src = find_prop(name)
    name = src.stem
    key = hashlib.sha1(src.read_bytes() + LOADER_V.encode()).hexdigest()[:12]
    out = CACHE / f"{name}_{key}"
    meta = out / "meta.json"
    if meta.exists():
        return json.loads(meta.read_text())
    sys.path.insert(0, str(ROOT / "occ_services"))
    from cad_bench.export_mjcf import _mesh
    ns = {"__name__": "program"}
    with contextlib.redirect_stdout(io.StringIO()):
        exec(compile(src.read_text(), str(src), "exec"), ns)
    out.mkdir(parents=True, exist_ok=True)
    colors = ns.get("COLORS") or {}
    concave, sprung = set(ns.get("CONCAVE") or []), set(ns.get("SPRUNG") or [])
    meshes, hfields, soft = [], [], []
    for pn, shape in ns["parts"].items():
        m = _mesh(shape, tol=0.2)
        m.vertices = m.vertices / 1000.0
        f = out / f"{pn}.stl"
        m.export(f)
        meshes.append((str(f), _rgba(colors.get(pn, "#9e9e9e"))))
        if pn in sprung:                                    # spring-loaded parts: drawn, not collided
            soft.append(len(meshes) - 1)
        if pn in concave:
            hfields.append({"mesh": len(meshes) - 1, **_heightfield(m, out / f"{pn}_hfield.bin")})
    fp = dict(ns.get("FOOTPRINT") or {"type": "cylinder", "r": 300.0})
    if fp["type"] == "box":
        fp["half"] = [v / 1000.0 for v in fp["half"]]
    else:
        fp["r"] = fp["r"] / 1000.0
    res = {"meshes": meshes, "hfields": hfields, "soft": soft, "footprint": fp, "height": float(ns.get("HEIGHT", 500.0)) / 1000.0}
    meta.write_text(json.dumps(res))
    return res


def _heightfield(mesh, path: Path, cell: float = 0.005) -> dict:
    """The top surface of a mesh (metres) as a MuJoCo height field: MuJoCo collides a mesh as its convex hull, so a
    part with pockets (a dock plate's foot cups) loses them; its height field keeps them. Writes MuJoCo's binary
    hfield format (int32 nrow, int32 ncol, float32 heights row by row, row 0 at -y) and returns
    {"file", "nrow", "ncol", "size": [rx, ry, span, base], "center": [x, y], "z0": its lowest point}. The cell is coarse on purpose: MuJoCo
    keeps at most 50 contacts per geom pair, and a foot on 2 mm cells touches more prisms than that, so the kept
    subset (in grid order) props it up lopsidedly and it slides sideways."""
    import numpy as np
    v = np.asarray(mesh.vertices, float)
    lo, hi = v.min(0), v.max(0)
    nc = int(math.ceil((hi[0] - lo[0]) / cell)) + 1
    nr = int(math.ceil((hi[1] - lo[1]) / cell)) + 1
    xs = lo[0] + np.arange(nc) * (hi[0] - lo[0]) / (nc - 1)
    ys = lo[1] + np.arange(nr) * (hi[1] - lo[1]) / (nr - 1)
    z = np.zeros((nr, nc))
    for t in np.asarray(mesh.faces):
        a, b, c = v[t]
        n = np.cross(b - a, c - a)
        if n[2] <= 1e-12:                                   # only faces looking up
            continue
        i0, i1 = np.searchsorted(xs, min(a[0], b[0], c[0])), np.searchsorted(xs, max(a[0], b[0], c[0]), "right")
        j0, j1 = np.searchsorted(ys, min(a[1], b[1], c[1])), np.searchsorted(ys, max(a[1], b[1], c[1]), "right")
        if i0 >= i1 or j0 >= j1:
            continue
        X, Y = np.meshgrid(xs[i0:i1], ys[j0:j1])
        d = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        l1 = ((b[1] - c[1]) * (X - c[0]) + (c[0] - b[0]) * (Y - c[1])) / d
        l2 = ((c[1] - a[1]) * (X - c[0]) + (a[0] - c[0]) * (Y - c[1])) / d
        l3 = 1 - l1 - l2
        inside = (l1 >= -1e-9) & (l2 >= -1e-9) & (l3 >= -1e-9)
        zz = np.where(inside, l1 * a[2] + l2 * b[2] + l3 * c[2], 0.0)
        z[j0:j1, i0:i1] = np.maximum(z[j0:j1, i0:i1], zz)
    z0, top = float(z.min()), float(z.max())               # MuJoCo rescales the data to span 0..1 itself: so the
    span = max(top - z0, 1e-6)                             # field sits at z0 and its size is the span
    with open(path, "wb") as fh:
        np.array([nr, nc], np.int32).tofile(fh)
        ((z - z0) / span).astype(np.float32).tofile(fh)
    return {"file": str(path), "nrow": nr, "ncol": nc, "size": [(hi[0] - lo[0]) / 2, (hi[1] - lo[1]) / 2, span, 0.001],
            "center": [(hi[0] + lo[0]) / 2, (hi[1] + lo[1]) / 2], "z0": z0}


def as_planner_obstacle(ob: dict) -> dict:
    """a prop obstacle as the planner's box (with yaw) or cylinder"""
    fp = load_prop(ob["prop"])["footprint"]
    if fp["type"] == "box":
        return {"type": "box", "pos": ob["pos"], "size": (*fp["half"], 0.1), "yaw": ob.get("yaw", 0.0)}
    return {"type": "cylinder", "pos": ob["pos"], "size": (fp["r"], 0.1)}
