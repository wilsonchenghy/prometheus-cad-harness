"""
Animate a program's MOTION parameters as a GIF: the mechanism actually moving, rebuilt at every frame (so linkages,
cranks and pushrods follow their real kinematics), rendered in colour with a fixed camera.

    python -m cad_bench.motion_anim program.py out.gif [--frames 36] [--size 700] [--only a,b,c] [--dir x,y,z]
                                     [--param NAME:lo:hi ...]

With several parameters each one follows its own sine (periods 1, 2, 3... over the loop), so two gimbal axes trace a
Lissajous figure and every combination of the ranges is visited. Parameters default to the program's MOTION ranges.
"""

from __future__ import annotations

import argparse
import contextlib
import io
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))


def _parts_of(code: str) -> dict:
    ns: dict = {"__name__": "motion_anim"}
    with contextlib.redirect_stdout(io.StringIO()):
        exec(compile(code, "<generated_model>", "exec"), ns)
    parts = dict(ns.get("parts") or {})
    return parts, ns


def _mesh(shape):
    import numpy as np
    import trimesh
    for tol, ang in ((0.08, 0.25), (0.03, 0.2), (0.2, 0.5)):
        try:
            v, t = shape.tessellate(tol, ang)
            return trimesh.Trimesh(np.array([(p.X, p.Y, p.Z) for p in v]), np.array(t), process=False)
        except AttributeError:                           # a face OCC will not triangulate at this tolerance
            continue
    from kinematics import _manifold                     # the checks' mesher
    mf = _manifold(shape, tol=0.05)
    if mf is None:
        print(f"motion_anim: a part could not be meshed ({shape.bounding_box().size}); left out of this frame",
              file=sys.stderr)
        return trimesh.Trimesh(np.zeros((0, 3)), np.zeros((0, 3), dtype=int), process=False)
    m = mf.to_mesh()
    return trimesh.Trimesh(np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts), process=False)


def render_motion(code: str, out: str, frames: int = 36, size: int = 700, only=None, direction=(1.0, -1.2, 0.8),
                  params=None) -> dict:
    """The GIF (see module doc). ``params`` = [(name, lo, hi)], default the program's MOTION ranges. Runs the program
    in this process: call it from a sandbox (the Studio runner does) for untrusted code."""
    import numpy as np
    from PIL import Image
    from kinematics import set_param
    from render_mesh import PALETTE, PURCHASED_RGB, color_render, _look_rotation
    parts0, ns = _parts_of(code)
    params = list(params or [])
    if not params:
        ms = ns.get("MOTION") or []
        for m in (ms if isinstance(ms, list) else [ms]):
            params.append((m["param"], float(m["range"][0]), float(m["range"][1])))
    if not params:
        raise ValueError("the program declares no MOTION")
    names = [n for n in parts0 if only is None or n in only]
    bought = set(ns.get("PURCHASED") or [])
    from render_mesh import parse_colors
    scheme = parse_colors(ns.get("COLORS"))
    colors, k = {}, 0
    for n in names:                                   # fixed colours: a part keeps its colour in every frame
        if n in scheme:
            colors[n] = scheme[n]
        elif n in bought or any(v in n.lower() for v in ("servo", "motor", "screw", "nut", "bearing")):
            colors[n] = PURCHASED_RGB
        else:
            colors[n] = PALETTE[k % len(PALETTE)]
            k += 1
    d = np.asarray(direction, dtype=float)
    frame = None
    imgs = []
    for f in range(frames):
        t = 2 * math.pi * f / frames
        src = code
        for i, (n, lo, hi) in enumerate(params):
            src = set_param(src, n, round((lo + hi) / 2 + (hi - lo) / 2 * math.sin((i + 1) * t), 4))
        parts, _ = _parts_of(src)
        meshes = [(n, _mesh(parts[n])) for n in names if n in parts]
        if frame is None:                             # camera from frame 0, with room for the motion
            import trimesh
            allm = trimesh.util.concatenate([m for _, m in meshes])
            R = _look_rotation(tuple(-d / np.linalg.norm(d)), (0, 0, 1))
            cam = (np.asarray(allm.vertices) - allm.bounds.mean(0)) @ R.T
            frame = (allm.bounds.mean(0), float(np.ptp(cam[:, :2], axis=0).max()) * 1.12)
        im = color_render(meshes, purchased=bought, direction=tuple(d), size=size, frame=frame, colors=colors, crop=False)
        imgs.append(im.convert("P", palette=Image.ADAPTIVE, colors=128))
        print(f"frame {f + 1}/{frames}", file=sys.stderr, flush=True)
    imgs[0].save(out, save_all=True, append_images=imgs[1:], duration=90, loop=0, optimize=True)
    return {"gif": out, "frames": frames, "params": [p[0] for p in params]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("program")
    ap.add_argument("out")
    ap.add_argument("--frames", type=int, default=36)
    ap.add_argument("--size", type=int, default=700)
    ap.add_argument("--only")
    ap.add_argument("--dir", default="1,-1.2,0.8")
    ap.add_argument("--param", action="append", default=[])
    a = ap.parse_args(argv)
    params = []
    for p in a.param:
        n, lo, hi = p.split(":")
        params.append((n, float(lo), float(hi)))
    r = render_motion(Path(a.program).read_text(), a.out, a.frames, a.size,
                      set(a.only.split(",")) if a.only else None, tuple(float(x) for x in a.dir.split(",")), params)
    print(r["gif"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
