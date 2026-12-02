"""
A fast preview of a design: the studio render's look (pbr_render: the same materials from MATERIALS / COLORS, the same
softboxes, floor and tone curve) at a preview's size and samples, in a second or two once the parts exist. For the
interactive loop (an edit, a look); the final render stays ``cad_bench.pbr_render`` at full size and samples.

    python -m cad_bench.preview program.py out.png [--size 512] [--spp 16] [--views iso,front] [--look clean]
                                [--set NAME=value ...] [--frame a,b] [--hide a,b] [--ghost a,b] [--repeat 2]

What makes it fast, and what it gives up (nothing is hidden from the final render, which is unchanged):
  - meshing: an absolute deflection of diag / 1500 clamped to 0.05 .. 0.3 mm and 0.25 rad (the final: diag / 6000,
    0.02 .. 0.05 mm, 0.12 rad), a few times fewer triangles; silhouettes and highlights read the same at preview
    size; frame and floor from the meshes' own bounds (no exact B-rep boxes); these meshes are cached under their own
    keys, so a final render never reuses one;
  - samples: 16 per pixel (the final 256-384), cleaned by Intel Open Image Denoise (any GPU it finds, else the CPU)
    at its "balanced" quality; the final keeps OIDN's highest;
  - size: 512 px (the final 1600-2400);
  - meshes kept: a ``Previewer`` keeps every part's mesh between views and between rebuilds of the design (a part
    whose bounds, placement and face count are unchanged is not meshed again), so after an edit only the parts that
    changed are meshed (the interactive loop: python API below).

    from cad_bench.preview import Previewer
    pv = Previewer(size=512, spp=16)
    pv.render(parts, ns, "out.png")              # parts: {name: build123d shape}; ns: the program's namespace
    ...                                          # (MATERIALS, COLORS, PCBS ...); call again after each rebuild
"""
from __future__ import annotations

import argparse
import contextlib
import os
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))
try:                                                      # (build123d imports scikit-learn eagerly: ~0.5-1 s)
    from fastimport import lazy_sklearn                   # (not via occ_services: its __init__ prints)
    lazy_sklearn()
except Exception:                                         # noqa: BLE001
    pass

PREVIEW_MESH_RULE = (1500.0, 0.05, 0.3)              # diag / 1500, clamped to 0.05 .. 0.3 mm
PREVIEW_MESH_ANGLE = 0.25                            # rad (the final: 0.12); same image at 512 px, 25 % fewer seconds
VIEWS = {"iso": (1.0, -1.25, 0.75), "front": (0.0, -1.0, 0.15), "back": (0.0, 1.0, 0.15), "right": (1.0, 0.0, 0.15),
         "left": (-1.0, 0.0, 0.15), "top": (0.05, -0.2, 1.0), "iso_back": (-1.0, 1.25, 0.75)}


def view_dir(v):
    """a VIEWS name or "x,y,z" """
    return VIEWS[v] if isinstance(v, str) and v in VIEWS else tuple(float(x) for x in str(v).split(","))


@contextlib.contextmanager
def _preview_settings():
    """pbr_render's mesh rule and denoise quality for a preview, put back afterwards (the final render is untouched)"""
    from cad_bench import pbr_render as pr
    keep = (pr.MESH_RULE, pr.MESH_ANGLE, pr.DENOISE_QUALITY, pr.BOUNDS_FROM_MESH)
    pr.MESH_RULE, pr.MESH_ANGLE, pr.DENOISE_QUALITY, pr.BOUNDS_FROM_MESH = PREVIEW_MESH_RULE, PREVIEW_MESH_ANGLE, \
        "balanced", True
    try:
        yield pr
    finally:
        pr.MESH_RULE, pr.MESH_ANGLE, pr.DENOISE_QUALITY, pr.BOUNDS_FROM_MESH = keep


class Previewer:
    """keeps the meshes between calls: render() after every rebuild re-meshes only the parts that changed"""

    def __init__(self, size: int = 512, spp: int = 16, look: str = "clean", aspect: float = 1.0, fov: float = 26.0):
        self.size, self.spp, self.look, self.aspect, self.fov = int(size), int(spp), look, float(aspect), float(fov)
        self.cache: dict = {}
        self.timings: dict = {}

    def render(self, parts: dict, ns: dict, out: str, view="iso", hide=(), only=(), ghost=(), frame=(), lit=(),
               white: bool = False) -> dict:
        """one preview image of ``parts`` (the program's {name: shape}) from ``view`` (a VIEWS name or x,y,z)"""
        with _preview_settings() as pr:
            pr.set_variant()
            t0 = time.time()
            tmp = Path(tempfile.mkdtemp(prefix="pv_"))
            prepared = pr.part_shapes(parts, ns, tmp, hide=hide, only=only, ghost=ghost, lit=lit, frame=frame,
                                      mesh_cache=self.cache) + (tmp,)
            t_mesh = time.time() - t0
            t0 = time.time()
            r = pr.render("", out, size=self.size, aspect=self.aspect, spp=self.spp, direction=view_dir(view),
                          fov=self.fov, prepared=prepared, look=self.look, white=white)
            self.timings = {"mesh": round(t_mesh, 2), "render": round(time.time() - t0, 2)}
            return r

    def close(self):
        import shutil
        if self.cache.get("_dir") and not os.environ.get("PBR_MESH_DIR"):
            shutil.rmtree(self.cache["_dir"], ignore_errors=True)
        self.cache.clear()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("program")
    ap.add_argument("out", help="out.png; with several --views, out holds a {view} or one is added before .png")
    ap.add_argument("--size", type=int, default=512)
    ap.add_argument("--spp", type=int, default=16)
    ap.add_argument("--views", default="iso")
    ap.add_argument("--look", default="clean", help="clean (default), hero, or '' for pbr_render's plain studio")
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--hide", default="")
    ap.add_argument("--only", default="")
    ap.add_argument("--ghost", default="")
    ap.add_argument("--frame", default="")
    ap.add_argument("--white", action="store_true")
    ap.add_argument("--repeat", type=int, default=1, help="render the views this many times (timing: the second "
                                                          "pass is what an interactive session sees)")
    a = ap.parse_args(argv)
    from cad_bench import pbr_render as pr
    from kinematics import set_param
    code = Path(a.program).read_text()
    for s in a.set:
        k, v = s.split("=", 1)
        code = set_param(code, k, float(v))
    t0 = time.time()
    parts, ns = pr._parts_of(code)
    t_prog = time.time() - t0
    sp = lambda s: [x for x in s.split(",") if x]
    views = a.views.split(";") if ";" in a.views else a.views.split(",")
    pv = Previewer(a.size, a.spp, a.look)
    rows = []
    try:
        for rep in range(a.repeat):
            for v in views:
                o = a.out if len(views) == 1 else (a.out.replace("{view}", v) if "{view}" in a.out
                                                   else a.out[:-4] + f"_{v}.png")
                t = time.time()
                pv.render(parts, ns, o, v, hide=sp(a.hide), only=sp(a.only), ghost=sp(a.ghost), frame=sp(a.frame),
                          white=a.white)
                rows.append({"view": v, "png": o, "pass": rep + 1, "seconds": round(time.time() - t, 2), **pv.timings})
    finally:
        pv.close()
    import json
    print(json.dumps({"program_s": round(t_prog, 2), "images": rows}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
