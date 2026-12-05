"""
Studio product render of a design program: physically based (Mitsuba 3 path tracing), high resolution.

    python -m cad_bench.pbr_render program.py out.png [--size 2000] [--aspect 1.0] [--spp 256]
                                   [--dir x,y,z] [--fov 26] [--set NAME=value ...] [--lit part,part] [--glow 40]
                                   [--studio 1.0] [--hide a,b] [--frame a,b] [--ghost a,b] [--white]

Each part is tessellated finely (smooth inside a face, sharp across its edges) and given a material from the
program's MATERIALS and COLORS: aluminium and steel as rough metals tinted by their colour, plastics as rough
plastics, rubber and silicone matte, PCBs satin, opal / diffuser parts translucent-white. A large overhead softbox,
a fill and a rim light over a soft cyclorama floor give the shadows; ``--lit`` makes the named parts glow (a lamp's
diffuser, an LED), ``--set`` poses the design (ARM=25), ``--ghost`` draws the named parts as faint see-through shells
(an enclosure, to show the wiring inside) and ``--white`` puts it on a white cyclorama. Needs ``pip install mitsuba`` (a CUDA GPU when present, else the CPU llvm variant; PBR_VARIANT forces one).
The colour renders the checks use stay in render_mesh.py: this is for showing a design, not checking it.
"""
from __future__ import annotations

import argparse
import contextlib
import io
import math
import os
import time
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "occ_services"))
try:                                                      # (build123d imports scikit-learn eagerly: ~0.5-1 s)
    from fastimport import lazy_sklearn                   # (not via occ_services: its __init__ prints)
    lazy_sklearn()
    import fastmove                                       # (Location * shape without a discarded B-rep copy)
    fastmove.install()
except Exception:                                         # noqa: BLE001
    pass


_BUILT: dict = {}
# the deflection a part is meshed at: diag / MESH_RULE[0], clamped to [MESH_RULE[1], MESH_RULE[2]] mm (absolute).
# The final renders' rule; cad_bench.preview sets a coarser one for its quick images.
MESH_RULE = (6000.0, 0.02, 0.05)
MESH_ANGLE = 0.12                                         # rad, the mesher's angular deflection (the final renders')
BOUNDS_FROM_MESH = False                                  # frame / floor from the meshes (a preview), not exact B-rep boxes
_FINAL_MESH = (MESH_RULE, MESH_ANGLE)


def _fp_mesh() -> tuple:
    """what a cached mesh's key adds when it is not meshed the final renders' way (a preview's coarser rule,
    PBR_MESH_TOL): a final render must never pick up a preview's mesh from a shared PBR_MESH_DIR"""
    if (MESH_RULE, MESH_ANGLE) == _FINAL_MESH and not os.environ.get("PBR_MESH_TOL"):
        return ()
    return (("mesh", MESH_RULE, MESH_ANGLE, os.environ.get("PBR_MESH_TOL", "")),)


def _parts_of(code: str):
    """the program's parts; a sequence that holds a pose (an orbit, a pause) re-uses the last build of that code"""
    if code in _BUILT:
        parts, ns = _BUILT[code]
        return dict(parts), ns
    ns: dict = {"__name__": "pbr_render"}
    import batchops                     # (loops of booleans batched: same parts, faster)
    with contextlib.redirect_stdout(io.StringIO()):
        batchops.exec_program(code, ns)
    parts = dict(ns.get("parts") or {})
    _BUILT.clear()                                        # one build kept: a long sequence must not pile them up
    _BUILT[code] = (parts, ns)
    return dict(parts), ns


def _srgb_to_linear(c):
    c = [x / 255.0 for x in c]
    return [x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c]


def _hex(s):
    s = s.lstrip("#")
    if len(s) == 3:
        s = "".join(ch * 2 for ch in s)
    return [int(s[i:i + 2], 16) for i in (0, 2, 4)]


def _material(name: str, mat: str, rgb):
    """a Mitsuba BSDF dict for a part, from its material text and its sRGB colour"""
    m, n = (mat or "").lower(), name.lower()
    lin = _srgb_to_linear(rgb)
    lum = 0.2126 * lin[0] + 0.7152 * lin[1] + 0.0722 * lin[2]
    metal_name = any(k in n for k in ("screw", "bolt", "nut", "pin_", "washer")) and "washer_elbow" not in n
    coated = any(k in m for k in ("powder coat", "painted", "enamel"))   # a painted metal shows its paint
    if not coated and (("alumin" in m and "mcpcb" not in m) or "steel" in m or "stainless" in m or "zinc" in m
                       or metal_name):
        if lum < 0.08:                                    # black-oxide / anodised dark: a satin dark coating
            return {"type": "roughplastic", "distribution": "ggx", "alpha": 0.25,
                    "diffuse_reflectance": {"type": "rgb", "value": lin}}
        return {"type": "roughconductor", "material": "Al" if "alumin" in m else "Cr", "distribution": "ggx",
                "alpha": 0.16 if "alumin" in m else 0.22,
                "specular_reflectance": {"type": "rgb", "value": [min(1.0, 0.25 + 0.85 * v) for v in lin]}}
    if any(k in m for k in ("rubber", "silicone", "tpu")) and "jacket" not in m:
        return {"type": "roughplastic", "distribution": "ggx", "alpha": 0.6,
                "diffuse_reflectance": {"type": "rgb", "value": lin}}
    # a lamp's diffuser by name - but only a light one: a car's diffuser is dark carbon, and its colour says so
    if "opal" in m or ("diffuser" in n and lum > 0.35):
        return {"type": "roughplastic", "distribution": "ggx", "alpha": 0.4, "nonlinear": True,
                "diffuse_reflectance": {"type": "rgb", "value": [0.85, 0.85, 0.83]}}
    if "tinted" in m or "smoked" in m:                   # a tinted clear window: transmits its colour
        return {"type": "roughdielectric", "distribution": "ggx", "alpha": 0.01, "int_ior": 1.58,
                "specular_transmittance": {"type": "rgb", "value": [min(1.0, 2.5 * c) for c in lin]}}
    if "silver" in m and "chrome paint" in m:            # silver paint: a metal tinted by its own grey (a mirror reads white)
        return {"type": "roughconductor", "distribution": "ggx", "alpha": 0.18,
                "specular_reflectance": {"type": "rgb", "value": [0.8 * v for v in lin]}}
    if any(k in m for k in ("mirror", "metallised", "metallized", "chrome paint", "plated")):   # a mirror finish on plastic
        return {"type": "roughconductor", "material": "Au" if "gold" in m else "Al", "distribution": "ggx",
                "alpha": 0.06 if "mirror" in m else 0.2}
    if "metallic" in m:                                  # metallic car paint: tinted flakes under a clear coat
        return {"type": "blendbsdf", "weight": 0.35,
                "bsdf_0": {"type": "roughconductor", "distribution": "ggx", "alpha": 0.3,
                           "specular_reflectance": {"type": "rgb", "value": [min(1.0, 1.6 * v) for v in lin]}},
                "bsdf_1": {"type": "roughplastic", "distribution": "ggx", "alpha": 0.04,
                           "diffuse_reflectance": {"type": "rgb", "value": lin}}}
    if "gloss" in m or "acrylic" in m or "glaze" in m:   # painted / lacquered / acrylic / glazed ceramic: a clear-coat shine
        return {"type": "roughplastic", "distribution": "ggx", "alpha": 0.05,
                "diffuse_reflectance": {"type": "rgb", "value": lin}}
    if "glass" in m:
        return {"type": "roughdielectric", "distribution": "ggx", "alpha": 0.02, "int_ior": 1.52,
                "specular_transmittance": {"type": "rgb", "value": [0.9 + 0.1 * v for v in lin]}}
    if "fr4" in m or "pcb" in n:
        return {"type": "roughplastic", "distribution": "ggx", "alpha": 0.3,
                "diffuse_reflectance": {"type": "rgb", "value": lin}}
    return {"type": "roughplastic", "distribution": "ggx", "alpha": 0.22,           # moulded / printed plastic
            "diffuse_reflectance": {"type": "rgb", "value": lin}}


def _finish(rgb01):
    """a STEP face colour -> a material hint: tinned / silver / gold leads and shields are metal"""
    r, g, b = rgb01
    lum = (r + g + b) / 3
    if max(rgb01) - min(rgb01) < 0.1 and 0.4 < lum < 0.95:
        return "aluminium"
    if r > 0.6 and g > 0.45 and b < 0.45 and r > b + 0.25:        # gold
        return "aluminium"
    return ""


def _pcb_component_groups(board, z0):
    """each component of a pcb.Board as coloured face groups at its place: (shape, rgb 0..255, material hint)"""
    import build123d as bd
    from pathlib import Path as _P
    from vendor_parts import kicad, CACHE
    from step_colors import colored_faces, DEFAULT
    out = []
    t_cu = board.oz * 0.0347
    for ref, c in board.comps.items():
        if c.get("side", "F") == "B":                                   # flipped under the board
            place = bd.Pos(c["at"][0], c["at"][1], z0 - t_cu) * bd.Rot(0, 0, c["rot"]) * bd.Rot(0, 180, 0) * \
                bd.Pos(*c["model_offset"])
        else:
            place = bd.Pos(c["at"][0], c["at"][1], z0 + board.t + t_cu) * bd.Rot(0, 0, c["rot"]) * bd.Pos(*c["model_offset"])
        nylon = any(k in str(c.get("value", "")) for k in ("XT60", "XT30"))
        groups = []
        if c["model"]:
            try:
                kicad(c["model"])
                groups = colored_faces(str(CACHE / "kicad" / _P(c["model"]).name))
            except Exception:
                groups = []
        if not groups and c["body"] is not None:
            groups = [(c["body"], DEFAULT)]
        for shp, rgb in groups:
            if nylon and tuple(rgb) == tuple(round(v, 3) for v in DEFAULT):
                col, mat = (242, 196, 26), ""                      # AMASS yellow nylon
            else:
                col, mat = [int(round(255 * v)) for v in rgb], _finish(rgb)
            out.append((_moved_fast(shp, place), col, mat))      # (placed, not deep-copied: renders only read it)
    return out


def _pcb_silk(board, z0):
    """a board's silkscreen as one white shape, for renders: the footprints' outline strokes and the reference
    designators, upright (the CAD checks never see it: thousands of tiny faces for nothing)"""
    import math as _m
    import build123d as bd
    from pcb import footprint
    z = z0 + board.t + board.oz * 0.0347 + 0.005
    out = []
    for ref, c in board.comps.items():
        if c.get("side", "F") == "B":                                   # top silkscreen only
            continue
        try:
            fp = footprint(c["fp"])
        except Exception:
            continue
        a = _m.radians(c["rot"])
        ca, sa = _m.cos(a), _m.sin(a)
        tr = lambda x, y: (c["at"][0] + ca * x - sa * y, c["at"][1] + sa * x + ca * y)
        for x1, y1, x2, y2, w in fp.get("silk") or []:
            (u1, v1), (u2, v2) = tr(x1, y1), tr(x2, y2)
            L = _m.hypot(u2 - u1, v2 - v1)
            if L < 1e-3:
                continue
            out.append(bd.Pos((u1 + u2) / 2, (v1 + v2) / 2, z) * bd.Rot(0, 0, _m.degrees(_m.atan2(v2 - v1, u2 - u1))) *
                       bd.Box(L + w, max(w, 0.12), 0.02, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
        if fp.get("ref"):
            rx, ry, rr, size = fp["ref"]
            u, v = tr(rx, ry)
            ang = (c["rot"] + rr) % 360
            if 90 < ang <= 270:
                ang -= 180
            try:
                fs = 1.6 if ref.startswith("J") else max(0.8, min(size, 1.4)) * 0.9      # connectors labelled larger
                txt = bd.Text(ref, font_size=fs, align=(bd.Align.CENTER, bd.Align.CENTER))
                out.append(bd.Pos(u, v, z) * bd.Rot(0, 0, ang) * bd.extrude(txt, 0.02))
            except Exception:
                pass
    for txt_, (x_, y_), fs, ang in getattr(board, "silk_text", []):        # the board's own legend (name, rev)
        try:
            out.append(bd.Pos(x_, y_, z) * bd.Rot(0, 0, ang) * bd.extrude(
                bd.Text(txt_, font_size=fs, align=(bd.Align.CENTER, bd.Align.CENTER)), 0.02))
        except Exception:
            pass
    return bd.Compound(children=out) if out else None


def _catalogue_groups(model, shape):
    """a catalogue board's detail model with its "render_solids" colours, else in its STEP colours, or None"""
    from boards import info
    rs = info(model).get("render_solids")
    if not rs:
        kids = [k for k in getattr(shape, "children", ()) if getattr(k, "color", None) is not None]
        if not kids:
            return None
        return [(k, [int(round(255 * v)) for v in tuple(k.color)[:3]], "")
                for k in kids]
    sol = sorted(shape.solids(), key=lambda q: -q.volume)
    out = []
    for i, so in enumerate(sol):
        col, fin = rs.get(i, rs.get("rest", ("#808080", "plastic")))
        out.append((so, _hex(col), "aluminium" if fin == "metal" else ("fr4" if fin == "satin" else "")))
    return out


def set_variant() -> str:
    """Mitsuba on the GPU (cuda_ad_rgb, OptiX) when there is one, else the CPU; PROMETHEUS_MI_VARIANT forces one."""
    import os
    import mitsuba as mi
    want = os.environ.get("PROMETHEUS_MI_VARIANT")
    for v in ([want] if want else []) + ["cuda_ad_rgb", "llvm_ad_rgb", "scalar_rgb"]:
        try:
            if v.startswith("cuda"):
                import drjit as dr
                if not dr.has_backend(dr.JitBackend.CUDA):
                    continue
            mi.set_variant(v)
            return v
        except Exception:
            continue
    raise RuntimeError("no Mitsuba variant available")


def explode_parts(parts: dict, ns: dict, factor: float = 1.0) -> dict:
    """the parts moved apart for an exploded view, in the studio renderer: by the program's own
    EXPLODE = {part: (dx, dy, dz)} (mm, scaled by ``factor``; parts it leaves out stay put) when it declares one,
    else pushed away from the assembly centre, a part nested in a bigger one also leaving along its offset from it
    (render_mesh.exploded_view's rule, on bounding boxes)."""
    import numpy as np
    from build123d import Location
    decl = ns.get("EXPLODE") if isinstance(ns.get("EXPLODE"), dict) else None
    names = list(parts)
    if decl is not None:
        offs = {n: np.asarray(decl.get(n, (0, 0, 0)), float) * factor for n in names}
    else:
        bb = {}
        for n in names:
            b = parts[n].bounding_box()
            bb[n] = (np.array([b.min.X, b.min.Y, b.min.Z]), np.array([b.max.X, b.max.Y, b.max.Z]))
        lo, hi = np.min([b[0] for b in bb.values()], 0), np.max([b[1] for b in bb.values()], 0)
        c = (lo + hi) / 2
        vol = {n: float(np.prod(np.maximum(b[1] - b[0], 1e-6))) for n, b in bb.items()}
        offs = {}
        for n in names:
            pc = (bb[n][0] + bb[n][1]) / 2
            off = 0.8 * factor * (pc - c)
            best, share = None, 0.0
            for k in names:
                if k == n or vol[k] <= vol[n]:
                    continue
                inter = float(np.prod(np.clip(np.minimum(bb[n][1], bb[k][1]) - np.maximum(bb[n][0], bb[k][0]), 0, None)))
                if inter / vol[n] > share:
                    best, share = k, inter / vol[n]
            if best is not None and share > 0.5:
                d = pc - (bb[best][0] + bb[best][1]) / 2
                if np.linalg.norm(d) < 1e-6:
                    d = np.eye(3)[int(np.argmin(bb[best][1] - bb[best][0]))]
                off = off + d / np.linalg.norm(d) * 1.1 * factor * float(np.max(bb[n][1] - bb[n][0]))
            offs[n] = off
    return {n: (_baked_move(parts[n], offs[n]) if np.any(np.abs(offs[n]) > 1e-9) else parts[n]) for n in names}


def _baked_move(shape, off):
    """``shape`` translated by ``off`` with the move baked into its geometry (a copy), not carried as a location:
    a whole suit (230 parts) exploded with moved() ran the renderer out of 14 GB; baked, it renders as usual"""
    import build123d as bd
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.gp import gp_Trsf, gp_Vec
    t = gp_Trsf()
    t.SetTranslation(gp_Vec(*(float(x) for x in off)))
    try:
        return bd.Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape())
    except Exception:
        return shape.moved(bd.Location(tuple(float(x) for x in off)))


def has_oidn():
    try:
        import pyoidn  # noqa: F401
        return True
    except ImportError:
        return False


def denoise(color, albedo, normal):
    """Intel Open Image Denoise (pip install pyoidn) on a linear HDR frame, guided by the albedo and shading-normal
    AOVs: clean images at 8-32 spp (a quarter to a tenth of the samples). Without pyoidn: the frame as rendered."""
    import numpy as np
    try:
        import pyoidn
    except ImportError:
        return color
    arr = [np.ascontiguousarray(x, np.float32) for x in (color, albedo, normal)]
    want = os.environ.get("PBR_OIDN_DEVICE", "").upper()          # (force one: cuda, metal, hip, sycl, cpu)
    kinds = [f"OIDN_DEVICE_TYPE_{want}"] if want else \
        ([_OIDN_KIND[0]] if _OIDN_KIND else list(_OIDN_ORDER))   # (the device that worked last time, first)
    for kind in kinds:
        if not hasattr(pyoidn, kind):
            continue
        out = _oidn_run(pyoidn, kind, arr)
        if out is not None:
            _OIDN_KIND[:] = [kind]
            return out
    if _OIDN_KIND and not want:                                    # (the remembered device stopped working)
        _OIDN_KIND.clear()
        return denoise(color, albedo, normal)
    return color


# OIDN devices tried in order: NVIDIA (CUDA), Apple Silicon (METAL), AMD (HIP), Intel GPUs (SYCL), then the CPU
_OIDN_ORDER = ("OIDN_DEVICE_TYPE_CUDA", "OIDN_DEVICE_TYPE_METAL", "OIDN_DEVICE_TYPE_HIP", "OIDN_DEVICE_TYPE_SYCL",
               "OIDN_DEVICE_TYPE_CPU")
_OIDN_KIND: list = []
_OIDN_DEV: dict = {}
DENOISE_QUALITY = ""                                      # "": OIDN's default (high); cad_bench.preview: balanced                                     # kind -> the committed device, kept


def _oidn_run(pyoidn, kind, arr):
    """one denoise on that OIDN device type, or None when the device is missing or fails. A GPU gets its own
    device buffers (a Metal or HIP device cannot read host memory as CUDA's managed memory can); every result is
    checked, since a device that is not there can still "commit" and denoise to black."""
    import numpy as np
    H, W = arr[0].shape[:2]
    out = np.zeros_like(arr[0])
    dev, f, bufs = _OIDN_DEV.get(kind), None, []
    try:
        if dev is None:                                            # (a device is made once a process: ~0.3 s)
            dev = pyoidn.Device(getattr(pyoidn, kind))
            dev.commit()
            if dev.get_error():
                dev.release()
                return None
        f = pyoidn.Filter(dev, "RT")
        slots = (pyoidn.OIDN_IMAGE_COLOR, pyoidn.OIDN_IMAGE_ALBEDO, pyoidn.OIDN_IMAGE_NORMAL)
        if kind == "OIDN_DEVICE_TYPE_CPU":
            for slot, a in zip(slots, arr):
                f.set_image(slot, a, pyoidn.OIDN_FORMAT_FLOAT3, W, H)
            f.set_image(pyoidn.OIDN_IMAGE_OUTPUT, out, pyoidn.OIDN_FORMAT_FLOAT3, W, H)
        else:
            for slot, a in list(zip(slots, arr)) + [(pyoidn.OIDN_IMAGE_OUTPUT, None)]:
                b = pyoidn.Buffer(dev, out.nbytes)
                bufs.append(b)
                if a is not None:
                    b.write(0, a.nbytes, a)
                f.set_image(slot, b, pyoidn.OIDN_FORMAT_FLOAT3, W, H)
        f.set_bool("hdr", True)
        if DENOISE_QUALITY:
            f.set_quality(getattr(pyoidn, f"OIDN_QUALITY_{DENOISE_QUALITY.upper()}"))
        f.commit()
        f.execute()
        if bufs:
            dev.wait()
            bufs[-1].read(0, out.nbytes, out)
        if dev.get_error() or not np.isfinite(out).all() or (float(np.abs(out).max()) == 0.0 and
                                                              float(np.abs(arr[0]).max()) > 0.0):
            raise RuntimeError("OIDN device failed")
        _OIDN_DEV[kind] = dev
        return out
    except Exception:                                              # noqa: BLE001
        _OIDN_DEV.pop(kind, None)
        try:
            dev is not None and dev.release()
        except Exception:                                          # noqa: BLE001
            pass
        return None
    finally:
        for b in bufs:
            try:
                b.release()
            except Exception:                                      # noqa: BLE001
                pass
        try:
            f is not None and f.release()
        except Exception:                                          # noqa: BLE001
            pass


_PLY_PARALLEL = True                                     # OCCT's threads in a part (False in a forked mesh worker)
_PRE: dict = {}                                          # (id(shape), tol) -> (ply path, verts): meshed ahead
_PRE_SHAPES: list = []
_PRE_BB: dict = {}                                       # id(shape) -> (shape, exact box) found ahead


def _bb_ahead(shape):
    """shape.bounding_box(), or the same box a mesh worker found"""
    hit = _PRE_BB.pop(id(shape), None)
    if hit is not None and hit[0] is shape:
        return _Box(hit[1][:3], hit[1][3:])
    return shape.bounding_box()


def _tol_of(diag: float) -> float:
    div, t_lo, t_hi = MESH_RULE
    tol = max(t_lo, min(t_hi, diag / div))                # (mm, absolute: a coarser one let a 0.8 mm skin sag through)
    if os.environ.get("PBR_MESH_TOL"):                    # (a quick look: coarser meshing, several times faster)
        tol = float(os.environ["PBR_MESH_TOL"])
    return tol


def _pre_one(args):
    """(in a forked worker) one part meshed as part_shapes would mesh it: (tol, ply path, verts) or None"""
    global _PLY_PARALLEL
    i, quick, d, fixed = args
    _PLY_PARALLEL = False                                 # (OCCT's thread pool is not ours after a fork)
    shape = _PRE_SHAPES[i]
    try:
        box = None
        if fixed is not None:                             # (a board component: a fixed deflection)
            tol = fixed
        else:
            bb = shape.bounding_box(optimal=False) if quick else shape.bounding_box()
            tol = _tol_of(max(bb.size.X, bb.size.Y, bb.size.Z))
            if not quick:                                 # (the exact box, before meshing, as part_shapes takes it)
                box = (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z)
        p = os.path.join(d, f"pre_{i}.ply")
        verts = _ply(shape, p, tol=tol)
        return None if verts is None else (tol, p, verts, box)
    except Exception:                                    # noqa: BLE001  (meshed in turn by part_shapes)
        return None


def _mesh_ahead(cands, quick: bool, tmp) -> None:
    """mesh the parts ``cands`` [(name, shape)] in forked worker processes before part_shapes walks them (the OCCT
    mesher holds Python's lock: one process meshes one part at a time). Each worker meshes exactly as _ply does, on one
    thread (OCCT's serial mesher gives the same triangles); part_shapes takes a result only for the same shape at
    the same deflection, and meshes anything else itself. Linux (fork), 8+ parts; PROMETHEUS_MESH_JOBS=1: off."""
    import sys
    jobs = int(os.environ.get("PROMETHEUS_MESH_JOBS", "0") or 0) or (os.cpu_count() or 1)
    import threading
    if jobs < 2 or len(cands) < 8 or not sys.platform.startswith("linux") or threading.active_count() > 1:
        return                                            # (fork only a single-threaded process: see subd.mesh_many)
    import multiprocessing as mp
    _PRE_SHAPES[:] = [c[1] for c in cands]
    try:
        d = tempfile.mkdtemp(prefix="pre_", dir=str(tmp))
        with mp.get_context("fork").Pool(min(jobs, len(cands))) as pool:
            got = pool.map(_pre_one, [(i, quick, d, c[2] if len(c) > 2 else None) for i, c in enumerate(cands)],
                           chunksize=1)
        for (_, s_, *_f), r in zip(cands, got):
            if r is not None:
                _PRE[(id(s_), r[0])] = (r[1], r[2])
                if r[3] is not None:
                    _PRE_BB[id(s_)] = (s_, r[3])
    except Exception:                                    # noqa: BLE001
        pass
    finally:
        _PRE_SHAPES[:] = []


def _ply_ahead(shape, path: str, tol: float):
    """_ply, or the mesh _mesh_ahead made of this shape at this deflection"""
    hit = _PRE.pop((id(shape), tol), None)
    if hit is not None and os.path.exists(hit[0]):
        os.replace(hit[0], path)
        return hit[1]
    return _ply(shape, path, tol=tol)


def _ply(shape, path: str, tol: float):
    import numpy as np
    import trimesh
    # Meshed here with an ABSOLUTE deflection and read straight from the triangulation. build123d's tessellate() is
    # not used first: it meshes with a RELATIVE deflection (a share of each face's size: ~7 mm on a 150 mm face), and
    # when it judges a finer mesh already there not fine enough it meshes again that way. Found Oct 12: a 0.8 mm gold
    # plate on a red shell rendered with the shell showing through where its mesh sagged 1.3 mm below the surface.
    # A shape read back from a cache also keeps the triangulation it was written with: cleared first.
    v, f = [], []
    try:
        from OCP.BRep import BRep_Tool
        from OCP.BRepMesh import BRepMesh_IncrementalMesh
        from OCP.BRepTools import BRepTools
        from OCP.IMeshTools import IMeshTools_Parameters
        from OCP.TopAbs import TopAbs_REVERSED
        from OCP.TopLoc import TopLoc_Location
        BRepTools.Clean_s(shape.wrapped)
        prm = IMeshTools_Parameters()
        prm.Deflection, prm.Angle, prm.InParallel = max(0.02, tol), MESH_ANGLE, _PLY_PARALLEL
        prm.ControlSurfaceDeflection = True
        prm.EnableControlSurfaceDeflectionAllSurfaces = True
        BRepMesh_IncrementalMesh(shape.wrapped, prm)
        n = 0
        for q in shape.faces():
            loc = TopLoc_Location()
            t = BRep_Tool.Triangulation_s(q.wrapped, loc)
            if t is None or not t.NbTriangles():
                # the mesher gave up on this face (a dense spline panel at a fine deflection: the face would be
                # missing and the part's inside show black): mesh it alone, coarser, rather than drop it
                for dfl in (max(0.1, tol * 3), 0.3, 1.0):
                    pm = IMeshTools_Parameters()
                    pm.Deflection, pm.Angle = dfl, 0.3
                    BRepMesh_IncrementalMesh(q.wrapped, pm)
                    t = BRep_Tool.Triangulation_s(q.wrapped, loc)
                    if t is not None and t.NbTriangles():
                        break
                if t is None or not t.NbTriangles():
                    continue
            nn = t.NbNodes()                              # (one call a node, one a triangle: ~4x faster)
            from itertools import chain as _ch
            if loc.IsIdentity():                          # (streamed: no list of tuples held)
                P = np.fromiter(_ch.from_iterable(t.Node(k).Coord() for k in range(1, nn + 1)), float, 3 * nn).reshape(nn, 3)
            else:
                tr = loc.Transformation()
                P = np.fromiter(_ch.from_iterable(t.Node(k).Transformed(tr).Coord() for k in range(1, nn + 1)), float,
                                3 * nn).reshape(nn, 3)
            nt_ = t.NbTriangles()
            T = np.fromiter(_ch.from_iterable(t.Triangle(k).Get() for k in range(1, nt_ + 1)), np.int64,
                            3 * nt_).reshape(nt_, 3) + (n - 1)
            if q.wrapped.Orientation() == TopAbs_REVERSED:
                T = T[:, [0, 2, 1]]
            v.append(P)
            f.append(T)
            n += nn
        if f:
            v, f = np.concatenate(v), np.concatenate(f)
    except Exception:
        v, f = [], []
    if not len(f):                                        # a few bad faces (some CAD exports): mesh face by face
        v, f = [], []
        for fc in shape.faces():
            try:
                fv, ff = fc.tessellate(tol * 3, 0.2)
            except Exception:
                continue
            f += [(i + len(v), j + len(v), k + len(v)) for i, j, k in ff]
            v += [(p.X, p.Y, p.Z) for p in fv]
        if not f:
            return None
    m = trimesh.Trimesh(np.array(v, float), np.array(f), process=False)
    if len(m.faces) == 0:
        return None
    # OCC meshes each face on its own, so vertices are shared within a face only: vertex normals come out smooth
    # across a curved face and sharp across the B-rep edges, as the part is
    m.vertex_normals                                      # computed and stored for the export
    m.export(path)
    return np.asarray(m.vertices)


def _curve_runs(shape):
    """[(centre-line points (n, 3), od), ...] when the part is cables drawn as curves (pcad.cable under CABLE_CURVES:
    a stand-in labelled "curve:<od>" that carries its points, or a compound of them), else []"""
    import numpy as np
    lab = str(getattr(shape, "label", "") or "")
    if lab.startswith("curve:") and getattr(shape, "curve_pts", None):
        pts = np.asarray(shape.curve_pts, float)
        home = _unplaced(shape)                           # moved after it was made: its points move with it
        if home is not None:
            m = np.array(home[1])
            pts = pts @ m[:3, :3].T + m[:3, 3]
        return [(pts, float(lab.split(":")[1]))]
    out = []
    for c in list(getattr(shape, "children", ()) or ()):
        r = _curve_runs(c)
        if not r:
            return []
        out += r
    return out


def _curve_file(runs, path: str):
    """the runs as a Mitsuba linearcurve file ("x y z radius" a line, a blank line between curves); --cable-scale
    (PBR_CABLE_SCALE) draws them that many times thicker (a 0.8 mm tendon in a wide shot is under a pixel)"""
    k = float(os.environ.get("PBR_CABLE_SCALE") or 1.0)
    Path(path).write_text("\n\n".join("\n".join(f"{x:.4f} {y:.4f} {z:.4f} {k * od / 2:.4f}" for x, y, z in pts)
                                      for pts, od in runs) + "\n")
    return True


def _fp_name(fp) -> str:
    import hashlib
    return hashlib.sha1(repr(fp).encode()).hexdigest()[:20]


def _shared_mesh(mesh_cache, fp, placed: bool, wait_s: float = 300.0):
    """with PBR_MESH_DIR set (render.sh: one folder for a whole run), the processes of a run share their meshes: take
    this one if another process made it, wait if one is making it now, else claim it (the caller meshes it)"""
    d = os.environ.get("PBR_MESH_DIR")
    if not d:
        return
    import time
    import numpy as np
    Path(d).mkdir(parents=True, exist_ok=True)
    keep = Path(d) / f"{_fp_name(fp)}.ply"
    if not keep.exists():
        try:
            os.close(os.open(str(keep.with_suffix(".claim")), os.O_CREAT | os.O_EXCL))
            return                                        # ours to mesh
        except FileExistsError:
            t0 = time.time()
            while not keep.exists() and time.time() - t0 < wait_s:
                time.sleep(0.05)
            if not keep.exists():
                return                                    # its maker died: mesh it here
    if placed:
        mesh_cache.setdefault("_verts", {})[fp] = np.load(str(keep.with_suffix(".npy")))
    mesh_cache["_dir"] = d
    mesh_cache[fp] = str(keep)


class _Box:
    """bounds with the .min / .max / .size of a build123d BoundBox"""
    def __init__(self, mn, mx):
        from build123d import Vector
        self.min, self.max = Vector(*map(float, mn)), Vector(*map(float, mx))
        self.size = self.max - self.min


def _bounds(shape, name, mesh_cache):
    """the part's exact bounds; over a pose sequence a part that has not moved keeps the ones it had (the exact box of
    a few hundred parts is seconds a frame), recognised by its quick box"""
    if mesh_cache is None:
        return shape.bounding_box()
    try:
        q = shape.bounding_box(optimal=False)
    except TypeError:
        return shape.bounding_box()
    key = (name, tuple(round(v, 3) for v in (q.min.X, q.min.Y, q.min.Z, q.max.X, q.max.Y, q.max.Z)))
    seen = mesh_cache.setdefault("_bounds", {})
    if key not in seen:
        seen[key] = shape.bounding_box()
    return seen[key]


def _unplaced(shape):
    """(the shape where it was modelled, its placement as a 4x4, that shape's rough bounds), or None when the
    placement is not a rigid move (a mirror, a scale)"""
    import build123d as bd
    try:
        t = shape.wrapped.Location().Transformation()
        if abs(t.ScaleFactor() - 1.0) > 1e-9 or t.IsNegative():
            return None
        m = [[t.Value(r, c) for c in (1, 2, 3, 4)] for r in (1, 2, 3)] + [[0.0, 0.0, 0.0, 1.0]]
        from OCP.TopLoc import TopLoc_Location
        home = bd.Shape.cast(shape.wrapped.Located(TopLoc_Location()))   # (located() would copy the whole B-rep)
        home.label = getattr(shape, "label", "")
        try:
            hb = home.bounding_box(optimal=False)         # only a key: the quick box is enough
        except TypeError:
            hb = home.bounding_box()
        return home, m, tuple(round(v, 3) for v in (hb.min.X, hb.min.Y, hb.min.Z, hb.max.X, hb.max.Y, hb.max.Z))
    except Exception:
        return None


def _moved_fast(shape, loc):
    """``loc * shape`` without build123d's deep copy (minutes for a PCB copper film of 20k faces): the OCC shape moved
    in place of a copy, its label kept"""
    try:
        out = shape.__class__(shape.wrapped.Moved(loc.wrapped))
        out.label = getattr(shape, "label", "")
        return out
    except Exception:
        return loc * shape


def part_shapes(parts, ns, tmp, hide=(), only=(), ghost=(), lit=(), lit_radiance: float = 40.0, frame=(),
                mesh_cache=None):
    """the Mitsuba shape dicts of a program's parts (tessellated into ``tmp``, mm, as modelled), keyed
    part_<name> or part_<name>__<k> (a board's components, a catalogue part's pieces); returns
    (shapes, lo, hi, floor_z): the bounds of what --frame frames, and the lowest point. ``mesh_cache`` (a dict kept
    over a pose sequence) re-meshes only the parts that changed shape: a part that only moved (a finger link, a
    spool turning) keeps the mesh of its shape as modelled and is placed by ``to_world_matrix`` (render() hands it to
    Mitsuba as the shape's to_world)"""
    import numpy as np
    import mitsuba as mi  # noqa: F401  (the variant is set by the caller)
    from render_mesh import parse_colors
    scheme = parse_colors(ns.get("COLORS"))
    mats = {str(k): str(v) for k, v in dict(ns.get("MATERIALS") or {}).items()}
    bought = set(ns.get("PURCHASED") or [])
    tmp = Path(tmp)
    shapes = {}
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    flo, fhi = np.full(3, np.inf), np.full(3, -np.inf)          # what the camera frames (--frame), default all
    floor_z = np.inf
    expanded = {}
    pcbs = ns.get("PCBS") if isinstance(ns.get("PCBS"), dict) else {}
    z_of = {}
    for bname, b in pcbs.items():
        z_of[f"{b.name}_parts"] = b
    for name, shape in parts.items():
        if name in hide or (only and name not in only) or name in ghost:
            continue
        if name in z_of:                                # a designed board's components: their own STEP colours
            b = z_of[name]
            try:
                loc = (ns.get("PCB_LOC") or {}).get(b.name)   # a board placed by a Location (not flat at PCB_Z)
                sub = parts.get(f"{b.name}_pcb")             # the board's underside (bottom-side parts hang below it)
                zb = 0.0 if loc is not None else \
                    float(ns.get("PCB_Z", (sub if sub is not None else shape).bounding_box().min.Z))
                expanded[name] = _pcb_component_groups(b, zb)
                silk = _pcb_silk(b, zb)
                if silk is not None:
                    expanded[name].append((silk, (238, 238, 232), ""))
                if loc is not None:
                    expanded[name] = [(_moved_fast(shp, loc), col, mat) for shp, col, mat in expanded[name]]
            except Exception as e:
                print(f"pbr_render: {name}: per-component colours failed ({e}); one colour", file=sys.stderr)
        lab0 = str(getattr(shape, "label", "") or "")
        if lab0.startswith("board:"):
            try:
                from boards import detail
                det = detail(*(lab0.split(":") + [""])[1:3])
                g = _catalogue_groups(lab0.split(":")[1], det) if det is not None else None
                if g:
                    expanded[name] = [(so.moved(shape.location), col, mat) for so, col, mat in g]
            except Exception:
                pass
        elif name not in expanded:                      # a drawn bought part whose solids carry their own colours
            kids = [k for k in getattr(shape, "children", ()) if getattr(k, "color", None) is not None]   # (a QDD
            if kids:                                    #  actuator: black housing, silver flange), as a board's model
                expanded[name] = [(k.moved(shape.location), [int(round(255 * v)) for v in tuple(k.color)[:3]], "")
                                  for k in kids]
    pose = ns.get("RENDER_POSE")
    pose = None if callable(pose) else pose               # (a function: --numeric's per-frame posing, see _Posed)
    # RENDER_POSE as a Location for everything (a cube on its corner): the
    todo = list(parts.items())                            # program's checks stay in its own frame
    _PRE.clear()
    _PRE_BB.clear()
    if pose is None and not os.environ.get("PBR_MESH_DIR") and not (mesh_cache or {}):
        cands = []                                        # (a first frame: what the loop below will mesh as it is)
        for name, shape in todo:
            if name in hide or (only and name not in only) or name in expanded or shape is None or _curve_runs(shape):
                continue
            if str(getattr(shape, "label", "") or "").startswith("board:"):
                continue
            if mesh_cache is not None:
                loc = getattr(shape, "location", None)
                if loc is not None and any(abs(v) > 1e-9 for v in tuple(loc.position) + tuple(loc.orientation)):
                    continue                              # (meshed where it was modelled: another shape)
            cands.append((name, shape))
        for name, groups in expanded.items():             # a board's components and silk: 0.01 mm, as below
            if not (name in hide or (only and name not in only)):
                cands += [(name, gs, 0.01) for gs, _, _ in groups]
        _mesh_ahead(cands, BOUNDS_FROM_MESH and mesh_cache is not None, tmp)
    if mesh_cache is not None and os.environ.get("PBR_MESH_DIR"):   # each process starts elsewhere in the list: the
        k0 = (os.getpid() % 16) * len(todo) // 16                  # first meshes are shared out, not queued for
        todo = todo[k0:] + todo[:k0]
    for name, shape in todo:
        if name in hide or (only and name not in only):
            continue
        if name in expanded:
            for k, (gs, col, mat) in enumerate(expanded[name]):
                if pose is not None:
                    gs = _moved_fast(gs, pose)
                bb = gs.bounding_box()
                p = tmp / f"{name}__{k}.ply"
                if _ply_ahead(gs, str(p), tol=0.01) is None:
                    continue
                floor_z = min(floor_z, bb.min.Z)
                if not frame or name in frame:
                    lo = np.minimum(lo, [bb.min.X, bb.min.Y, bb.min.Z])
                    hi = np.maximum(hi, [bb.max.X, bb.max.Y, bb.max.Z])
                shapes[f"part_{name}__{k}"] = {"type": "ply", "filename": str(p), "face_normals": False,
                                              "bsdf": _material(name, mat, col)}
            continue
        lab0 = str(getattr(shape, "label", "") or "")
        if lab0.startswith("board:"):                     # a catalogue part: render its real CAD model where there is one
            try:
                from boards import detail
                det = detail(*(lab0.split(":") + [""])[1:3])
                if det is not None:
                    det.label = lab0
                    shape = det.moved(shape.location)
            except Exception:
                pass
        if pose is not None:                              # RENDER_POSE: the whole model shown in another pose
            shape = _moved_fast(shape, pose)
        p = tmp / f"{name}.ply"
        fp = None
        placed = None                                     # the 4x4 that puts a mesh made where the part was modelled
        runs = _curve_runs(shape)                         # cables drawn as curves (--curves)
        if runs:                                          # a few hundred points: written each frame, never meshed
            allp = np.vstack([q for q, _ in runs])
            bb = _Box(allp.min(axis=0), allp.max(axis=0))
        elif mesh_cache is not None:                      # a pose sequence: re-mesh only the parts that changed
            loc = (tuple(shape.location.position), tuple(shape.location.orientation)) if getattr(shape, "location", None) is not None else None
            nf = len(shape.faces())
            home = _unplaced(shape) if loc is not None and any(abs(v) > 1e-9 for v in loc[0] + loc[1]) else None
            if home is not None:                          # it carries a placement: key the mesh on the shape under it
                world, (shape, placed, hb) = shape, home
                fp = (name, "unplaced", hb, nf) + _fp_mesh()
                if fp not in mesh_cache:
                    _shared_mesh(mesh_cache, fp, True)    # (another --jobs worker may have meshed it)
                if fp in mesh_cache:                      # its bounds where it is now: the mesh's own, moved
                    w = mesh_cache["_verts"][fp] @ np.array(placed)[:3, :3].T + np.array(placed)[:3, 3]
                    bb = _Box(w.min(axis=0), w.max(axis=0))
                else:
                    bb = world.bounding_box()
            elif BOUNDS_FROM_MESH:                        # (a preview: the mesh's own bounds, no exact box)
                q = shape.bounding_box(optimal=False)
                fp = (name, "quick", tuple(round(v, 3) for v in (q.min.X, q.min.Y, q.min.Z, q.max.X, q.max.Y, q.max.Z)),
                      repr(loc), nf) + _fp_mesh()
                if fp not in mesh_cache:
                    _shared_mesh(mesh_cache, fp, True)
                if fp in mesh_cache:
                    w = mesh_cache["_verts"][fp]
                    bb = _Box(w.min(axis=0), w.max(axis=0))
                else:
                    bb = q                                # (until it is meshed: then the mesh's bounds)
            else:
                bb = _bounds(shape, name, mesh_cache)
                fp = (name, tuple(round(v, 3) for v in (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z)),
                      repr(loc), nf) + _fp_mesh()
                if fp not in mesh_cache:
                    _shared_mesh(mesh_cache, fp, False)
            if fp in mesh_cache:
                p = Path(mesh_cache[fp])
        else:
            bb = _bb_ahead(shape)
        diag = max(bb.size.X, bb.size.Y, bb.size.Z)
        if fp is None or fp not in mesh_cache:
            if runs:
                p = p.with_suffix(".txt")
                verts = None
                made = _curve_file(runs, str(p))
            else:
                tol = _tol_of(diag)
                verts = _ply_ahead(shape, str(p), tol=tol)
                made = verts is not None
            if not made:
                print(f"pbr_render: '{name}' could not be meshed; left out", file=sys.stderr)
                if fp is not None and os.environ.get("PBR_MESH_DIR"):      # (no process waits for it)
                    Path(os.environ["PBR_MESH_DIR"], f"{_fp_name(fp)}.claim").unlink(missing_ok=True)
                continue
            if fp is not None:
                if "_dir" not in mesh_cache:               # (setdefault would make a directory on every call)
                    mesh_cache["_dir"] = os.environ.get("PBR_MESH_DIR") or tempfile.mkdtemp(prefix="pbr_cache_")
                keep = Path(mesh_cache["_dir"]) / f"{_fp_name(fp)}.ply"
                if BOUNDS_FROM_MESH and placed is None and verts is not None:
                    bb = _Box(verts.min(axis=0), verts.max(axis=0))
                if placed is not None or (BOUNDS_FROM_MESH and verts is not None):
                    mesh_cache.setdefault("_verts", {})[fp] = verts
                    np.save(str(keep.with_suffix(".tmp.npy")), verts)
                    os.replace(keep.with_suffix(".tmp.npy"), keep.with_suffix(".npy"))
                os.replace(p, keep)                        # (last: the .ply being there says the mesh is ready)
                p = keep
                mesh_cache[fp] = str(p)
        floor_z = min(floor_z, bb.min.Z)
        if not frame or name in frame:
            lo = np.minimum(lo, [bb.min.X, bb.min.Y, bb.min.Z])
            hi = np.maximum(hi, [bb.max.X, bb.max.Y, bb.max.Z])
        lab = str(getattr(shape, "label", "") or "")
        cat = None
        if lab.startswith("board:"):                      # a catalogue part: its own colour (blue cell wrap, black holder)
            try:
                from boards import info
                cat = info(lab.split(":")[1]).get("color")
            except Exception:
                cat = None
        rgb = scheme.get(name) or cat or ((150, 152, 156) if name in bought else (200, 200, 205))
        rgb = _hex(rgb) if isinstance(rgb, str) else [int(c) for c in rgb[:3]]
        bsdf = _material(name, mats.get(name, ""), rgb)
        if name in ghost:                                 # a see-through shell: 12 % of its surface, pale
            bsdf = {"type": "mask", "opacity": {"type": "rgb", "value": [0.12] * 3},
                    "material": {"type": "roughplastic", "distribution": "ggx", "alpha": 0.3,
                                 "diffuse_reflectance": {"type": "rgb", "value": [0.75, 0.8, 0.88]}}}
        sh = {"type": "ply", "filename": str(p), "face_normals": False, "bsdf": bsdf}
        if p.suffix == ".txt":
            sh = {"type": "linearcurve", "filename": str(p), "bsdf": bsdf}
        if placed is not None:
            sh["to_world_matrix"] = placed
        if name in lit:
            rad = list(lit_radiance) if isinstance(lit_radiance, (list, tuple)) else \
                [lit_radiance, lit_radiance * 0.93, lit_radiance * 0.82]          # (a single number: warm white)
            sh["emitter"] = {"type": "area", "radiance": {"type": "rgb", "value": rad}}
        shapes[f"part_{name}"] = sh
    _PRE.clear()                                          # (anything meshed ahead and not taken)
    _PRE_BB.clear()
    order = {n: i for i, n in enumerate(parts)}           # (as the program lists its parts, whatever order they were meshed in)
    shapes = dict(sorted(shapes.items(), key=lambda kv: order.get(kv[0][5:].split("__")[0], len(order))))
    return shapes, lo, hi, floor_z


def _prepare(code: str, set_params=None, hide=(), only=(), ghost=(), lit=(), lit_radiance: float = 40.0, frame=(),
             mesh_cache=None, curves: bool = False, explode: float = 0.0):
    """the CPU half of a frame: pose and run the program, mesh its parts. Returns (shapes, lo, hi, floor_z, tmp),
    all plain data (a worker process can hand it to the one that renders)"""
    from kinematics import set_param
    import pcad
    pcad.CABLE_CURVES = bool(curves)                      # cables as centre lines, drawn as curves by the GPU
    for n_, val in (set_params or {}).items():
        code = set_param(code, n_, val)
    t0 = time.time()
    parts, ns = _parts_of(code)
    _tick("program", t0)
    t0 = time.time()
    if explode:
        parts = explode_parts(parts, ns, explode)
    tmp = Path(tempfile.mkdtemp(prefix="pbr_"))
    out = part_shapes(parts, ns, tmp, hide=hide, only=only, ghost=ghost, lit=lit, lit_radiance=lit_radiance,
                      frame=frame, mesh_cache=mesh_cache) + (tmp,)
    _tick("mesh", t0)
    return out


def _tick(what, t0):
    """PBR_TIMES=1: how long each stage took, on stderr"""
    if os.environ.get("PBR_TIMES"):
        print(f"pbr_render: {what} {time.time() - t0:.1f} s", file=sys.stderr, flush=True)


_JOB_CACHE: dict = {}                                     # a --jobs worker's meshes, kept over the poses it builds


def _job_init(tmp_root: str):
    tempfile.tempdir = tmp_root                           # the parent removes it all when the sequence is done


def _job(args):
    code, pose, kw = args
    return _prepare(code, pose, mesh_cache=_JOB_CACHE, **kw)


class _Posed:
    """--numeric: the program is run once, at the first pose rendered; every frame after is that build moved as the
    program's own RENDER_POSE(pose) says ({"moves": {part: 4x4 from where this run built it}, "shapes": {part: its
    shape in the pose, or a list of placed pieces}}), so the CAD kernel only meshes what RENDER_POSE hands back as a
    shape (pieces that are one geometry placed many times share a mesh). The floor stays where the first frame has
    it."""

    def __init__(self, code, pose, opts, cache):
        from kinematics import set_param
        import pcad
        import atexit
        import shutil
        pcad.CABLE_CURVES = bool(opts.get("curves"))
        for n_, val in pose.items():
            code = set_param(code, n_, val)
        self.parts, self.ns = _parts_of(code)
        self.opts = {a: v for a, v in opts.items() if a != "curves"}
        self.cache = cache
        self.shapes = None
        if callable(self.ns.get("RENDER_POSE")):
            keep = tempfile.mkdtemp(prefix="pbr_")           # the first build's files that no cache holds
            atexit.register(shutil.rmtree, keep, ignore_errors=True)
            self.shapes, self.lo, self.hi, self.floor = part_shapes(self.parts, self.ns, keep, mesh_cache=cache,
                                                                   **self.opts)

    def frame(self, pose):
        import numpy as np
        r = self.ns["RENDER_POSE"](pose)
        shapes = {k: dict(v) for k, v in self.shapes.items()}
        for name, m in (r.get("moves") or {}).items():
            for key in [f"part_{name}"] + [k for k in shapes if k.startswith(f"part_{name}__")]:
                sh = shapes.get(key)                     # (a part drawn in pieces: a board's components, a model)
                if sh is not None:
                    sh["to_world_matrix"] = (np.asarray(m, float) @ np.asarray(sh.get("to_world_matrix", np.eye(4)))).tolist()
        tmp = Path(tempfile.mkdtemp(prefix="pbr_"))
        new = r.get("shapes") or {}
        for name, shape in new.items():
            shapes.pop(f"part_{name}", None)
            for i, piece in enumerate(shape if isinstance(shape, (list, tuple)) else [shape]):
                for key, sh in part_shapes({name: piece}, self.ns, tmp, mesh_cache=self.cache, **self.opts)[0].items():
                    shapes[key if not isinstance(shape, (list, tuple)) else f"{key}__piece{i}"] = sh
        return shapes, self.lo, self.hi, self.floor, tmp


def render(code: str, out: str, size: int = 2000, aspect: float = 1.0, spp: int = 256, direction=(1.0, -1.25, 0.75),
           fov: float = 26.0, lit=(), hide=(), set_params=None, lit_radiance: float = 40.0,
           studio: float = 1.0, frame=(), ghost=(), white: bool = False, orbit: int = 0, arc: float = 360.0,
           only=(), dolly: float = 1.0, look_to=None, frames=None, dir_to=None, denoise_: bool = True, box=None,
           target=None, mesh_cache=None, floor_drop: float = 0.0, floor_at=None, prepared=None,
           curves: bool = False, look: str = "", explode: float = 0.0) -> dict:
    """look "hero": a dark glossy floor, little ambient, a big warm key, cool rims both sides outlining the
    silhouette and a top light for the shells' sheen (a product shot; --lit parts read strongly). orbit > 0: that many frames with the camera turned about the vertical axis through ``arc`` degrees (a
    turntable; the lights stay put, as in a studio), written to ``out`` with its %03d filled in; the scene is
    meshed and loaded once. A move rather than a turntable: ``dolly`` scales the camera distance by the last frame
    (0.5 = halfway in), ``look_to`` (x, y, z) slides the aim there, both eased; ``frames`` (k0, k1) renders only those
    frames of the path (two passes of one move, e.g. solid then see-through, for a crossfade)."""
    import numpy as np
    import mitsuba as mi
    # a GPU first (CUDA, when mitsuba finds one), then the CPU; PBR_VARIANT forces one
    for v in ([os.environ["PBR_VARIANT"]] if os.environ.get("PBR_VARIANT") else []) + ["cuda_ad_rgb", "llvm_ad_rgb", "scalar_rgb"]:
        try:
            mi.set_variant(v)
            break
        except Exception:
            continue
    dn = denoise_ and has_oidn()                       # render albedo + normal too, and denoise with them
    path_int = {"type": "path", "max_depth": 10}
    scene = {"type": "scene", "integrator": {"type": "aov", "aovs": "alb:albedo,nn:sh_normal", "img": path_int}
             if dn else path_int}
    if mesh_cache is None and os.environ.get("PBR_MESH_DIR"):   # one still: meshes kept in that folder between runs
        mesh_cache = {}                                   # (keyed by name, bounds, placement, face count)
    if prepared is None:                                  # (a pose sequence with --jobs built it in another process)
        prepared = _prepare(code, set_params, hide=hide, only=only, ghost=ghost, lit=lit, lit_radiance=lit_radiance,
                            frame=frame, mesh_cache=mesh_cache, curves=curves, explode=explode)
    parts_sh, lo, hi, floor_z, tmp = prepared
    for sh in parts_sh.values():
        if "to_world_matrix" in sh:
            sh["to_world"] = mi.ScalarTransform4f(np.array(sh.pop("to_world_matrix"), float))
    scene.update(parts_sh)
    if box is not None:                                   # a fixed frame (a pose sequence: no zoom as parts move)
        lo, hi = np.asarray(box[0], float), np.asarray(box[1], float)
    centre, ext = (lo + hi) / 2, hi - lo
    radius = float(np.linalg.norm(ext)) / 2
    d = np.asarray(direction, float)
    d /= np.linalg.norm(d)
    W, H = int(size), int(round(size / aspect))
    # fit the camera to the bounding box's corners: for each corner, the distance at which it just meets the frame
    right = np.cross(-d, [0, 0, 1])
    right /= np.linalg.norm(right) or 1.0
    up = np.cross(right, -d)
    th = math.tan(math.radians(fov) / 2)                     # fov is across the width
    tv = th / aspect
    corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]) - centre

    def fit(dd):
        rt = np.cross(-dd, [0, 0, 1])
        rt /= np.linalg.norm(rt) or 1.0
        upv = np.cross(rt, -dd)
        return max(max(abs(c @ rt) / th, abs(c @ upv) / tv) + c @ dd for c in corners) * 1.06

    def turned(a_deg):
        c_, s_ = math.cos(math.radians(a_deg)), math.sin(math.radians(a_deg))
        return np.array([c_ * d[0] - s_ * d[1], s_ * d[0] + c_ * d[1], d[2]])
    ease = lambda k: (lambda t: t * t * (3 - 2 * t))(k / max(1, orbit - 1))
    moving = dolly != 1.0 or look_to is not None
    if dir_to is not None:                               # a move between two views (eased), not a turn
        d1 = np.asarray(dir_to, float)
        d1 /= np.linalg.norm(d1)
        dirs = [(lambda v: v / np.linalg.norm(v))(d + (d1 - d) * ease(k)) for k in range(orbit)]
    else:
        dirs = [turned(arc * (ease(k) if moving else k / orbit)) for k in range(orbit)] if orbit else [d]
    dist = max(fit(dd) for dd in dirs)                    # one distance for the whole orbit: a steady zoom
    cam0 = [centre.tolist(), float(dist)]
    if target is not None:                                # a pose-sequence frame: aim and distance given
        centre, dist = np.asarray(target[0], float), float(target[1])
    eye = centre + d * dist
    # the clip range from the scene's own size: Mitsuba's default far clip is 10 000 units (10 m here), and a 5 m
    # car framed whole puts the camera ~12 m out, so everything but the floor was clipped (an empty grey frame)
    reach = float(dist) * max(1.0, float(dolly)) + 4.0 * radius
    scene["sensor"] = {"type": "perspective", "fov": fov, "fov_axis": "x",
                       "near_clip": max(0.01, 1e-4 * reach), "far_clip": reach * 3.0,
                       "to_world": mi.ScalarTransform4f().look_at(origin=eye.tolist(), target=centre.tolist(),
                                                                  up=[0, 0, 1]),
                       "film": {"type": "hdrfilm", "width": W, "height": H,
                                "rfilter": {"type": "box" if dn else "gaussian"},     # (OIDN wants uncorrelated pixels)
                                "pixel_format": "rgb"},
                       "sampler": {"type": "independent", "sample_count": int(spp)}}
    floor_z = float(floor_z) - float(floor_drop)       # a hanging hand: the floor well below the fingertip
    if floor_at is not None:                             # a resumed sequence: the floor where the first run put it
        floor_z = float(floor_at)
    big = max(radius * 12, 50000.0)                      # far enough that its edge never shows as a horizon
    scene["floor"] = {"type": "rectangle",
                      "to_world": mi.ScalarTransform4f().translate([centre[0], centre[1], floor_z]).scale([big, big, 1]),
                      "bsdf": {"type": "roughplastic", "alpha": 0.5,
                               "diffuse_reflectance": {"type": "rgb", "value": [0.9] * 3 if white else [0.62, 0.63, 0.65]}}}
    amb = [0.9, 0.9, 0.9] if white else [0.30, 0.31, 0.33]
    hero = look == "hero"
    if hero:                                             # dark, slightly glossy: the robot reflected in it
        scene["floor"]["bsdf"] = {"type": "roughplastic", "distribution": "ggx", "alpha": 0.14,
                                  "diffuse_reflectance": {"type": "rgb", "value": [0.030, 0.032, 0.036]}}
        amb = [0.035, 0.040, 0.050]
    clean = look == "clean"
    if clean:                                            # a light grey studio: the form read by shading, not glare
        scene["floor"]["bsdf"] = {"type": "roughplastic", "distribution": "ggx", "alpha": 0.3,
                                  "diffuse_reflectance": {"type": "rgb", "value": [0.40, 0.41, 0.43]}}
        amb = [0.12, 0.125, 0.135]
    scene["ambient"] = {"type": "constant", "radiance": {"type": "rgb", "value": [a_ * studio for a_ in amb]}}

    def softbox(pos, power, scale, tint=(1.0, 1.0, 1.0), sy=None):
        to = mi.ScalarTransform4f().look_at(origin=pos.tolist(), target=centre.tolist(), up=[0, 0, 1])
        return {"type": "rectangle", "to_world": to @ mi.ScalarTransform4f().scale([scale, sy or scale, 1]),
                "emitter": {"type": "area", "radiance": {"type": "rgb", "value": [power * studio * t for t in tint]}}}
    side = np.cross(d, [0, 0, 1])
    side = side / (np.linalg.norm(side) or 1.0)
    # all three sit above the top of the frame (the camera looks down), so no softbox shows in the picture
    zc = np.array([0, 0, 1.0])
    scene["key"] = softbox(centre + radius * (1.2 * d - 1.4 * side + 3.6 * zc), 11.0, radius * 1.5)
    scene["fill"] = softbox(centre + dist * d + radius * (1.8 * side + 0.9 * zc), 1.6, radius * 1.8)
    scene["rim"] = softbox(centre + radius * (-2.2 * d + 0.9 * side + 4.2 * zc), 8.0, radius * 1.0)
    if hero:
        warm, cool = (1.0, 0.95, 0.88), (0.72, 0.84, 1.0)
        scene["key"] = softbox(centre + radius * (1.6 * d - 1.6 * side + 3.4 * zc), 17.0, radius * 1.7, warm)
        scene["fill"] = softbox(centre + dist * d + radius * (1.8 * side + 0.9 * zc), 0.6, radius * 1.8, cool)
        scene["rim"] = softbox(centre + radius * (-2.0 * d - 2.0 * side + 3.6 * zc), 32.0, radius * 0.6, cool,
                               radius * 1.6)
        scene["rim2"] = softbox(centre + radius * (-2.0 * d + 2.0 * side + 3.6 * zc), 32.0, radius * 0.6, cool,
                                radius * 1.6)
        scene["top"] = softbox(centre + radius * (0.3 * d + 4.5 * zc), 5.0, radius * 1.2)
    if clean:
        scene["key"] = softbox(centre + radius * (1.4 * d - 1.6 * side + 3.4 * zc), 13.0, radius * 1.6, (1.0, 0.97, 0.93))
        scene["fill"] = softbox(centre + dist * d + radius * (1.8 * side + 0.6 * zc), 1.5, radius * 2.0)
        scene["rim"] = softbox(centre + radius * (-2.0 * d - 2.0 * side + 3.6 * zc), 12.0, radius * 0.7, sy=radius * 1.6)
        scene["rim2"] = softbox(centre + radius * (-2.0 * d + 2.0 * side + 3.6 * zc), 12.0, radius * 0.7, sy=radius * 1.6)
    t0 = time.time()
    loaded = mi.load_dict(scene)
    _tick("load", t0)
    import shutil
    shutil.rmtree(tmp, ignore_errors=True)              # the meshes are loaded: a long sequence must not fill the disk
    outs = []
    for k, dd in enumerate(dirs):
        if frames is not None and not (frames[0] <= k <= frames[1]):
            continue
        sensor = None
        if orbit:
            sd = dict(scene["sensor"])
            e_ = ease(k)
            tgt = centre if look_to is None else centre + (np.asarray(look_to, float) - centre) * e_
            dk = dist * (1 + (dolly - 1) * e_)
            sd["to_world"] = mi.ScalarTransform4f().look_at(origin=(tgt + dd * dk).tolist(), target=tgt.tolist(),
                                                           up=[0, 0, 1])
            sensor = mi.load_dict(sd)
        t0 = time.time()
        img = mi.render(loaded, sensor=sensor, spp=int(spp)) if sensor is not None else mi.render(loaded, spp=int(spp))
        _tick("render", t0)
        if dn:
            t0 = time.time()
            raw = np.asarray(img)
            img = np.ascontiguousarray(denoise(raw[..., :3], raw[..., 3:6], raw[..., 6:9]), np.float32)
            _tick("denoise", t0)
        if look in ("hero", "clean"):                    # a soft shoulder (extended Reinhard): whites keep their shading
            a_ = np.array(img, np.float32)
            c_ = a_[..., :3] * 1.25
            img = np.ascontiguousarray(c_ * (1 + c_ / 2.4 ** 2) / (1 + c_), np.float32)
        bmp = mi.Bitmap(img).convert(mi.Bitmap.PixelFormat.RGB, mi.Struct.Type.UInt8, srgb_gamma=True)
        o = (out % k) if orbit else out
        bmp.write(o)
        outs.append(o)
    return {"png": outs[0] if not orbit else outs, "size": [W, H], "spp": int(spp), "box": [lo.tolist(), hi.tolist()],
            "camera": cam0}


def _camera_at(keys, u):
    import numpy as np
    """the camera on a keyframe path at u in [0, 1]: keys = [{"look": [x, y, z], "dir": [x, y, z], "dist": mm}, ...]
    spaced evenly; eased within each leg"""
    if len(keys) == 1:
        k0 = keys[0]
        return np.asarray(k0["look"], float), np.asarray(k0["dir"], float), float(k0["dist"])
    x = u * (len(keys) - 1)
    i = min(int(x), len(keys) - 2)
    t = x - i
    t = t * t * (3 - 2 * t)
    a, b = keys[i], keys[i + 1]
    lk = np.asarray(a["look"], float) + (np.asarray(b["look"], float) - np.asarray(a["look"], float)) * t
    da = np.asarray(a["dir"], float) / np.linalg.norm(a["dir"])
    db = np.asarray(b["dir"], float) / np.linalg.norm(b["dir"])
    dd = da + (db - da) * t
    return lk, dd / np.linalg.norm(dd), float(a["dist"]) * (float(b["dist"]) / float(a["dist"])) ** t


def render_poses(code: str, out: str, poses, direction=(1.0, -1.25, 0.75), dir_to=None, look_to=None,
                 dolly: float = 1.0, camera=None, start: int = 0, stop=None, jobs: int = 1, numeric: bool = False,
                 **kw) -> list:
    """A mechanism moving: one frame per pose (a dict of program parameters, e.g. {"MCP": 45, "PIP": 30}), the
    program re-run for each, only the parts that moved re-meshed. The frame is fixed by the first pose (``frame``
    parts as usual); the camera can move at the same time (``dir_to`` view direction, ``look_to`` aim, ``dolly``
    distance scale, all eased over the sequence), or follow ``camera`` keyframes. ``out`` holds a %03d.
    ``jobs`` > 1 builds and meshes the poses in that many processes (the CAD kernel is the slow part, and CPU only:
    ~3 GB of memory each); this process renders them in order, so the frames are the same. ``numeric``: a program
    that defines RENDER_POSE is run once and posed by it after that (see _Posed); others render as usual."""
    import numpy as np
    cache: dict = {}
    import atexit
    import shutil
    atexit.register(lambda: cache.get("_dir") and shutil.rmtree(cache["_dir"], ignore_errors=True))
    n = len(poses)
    ease = lambda k: (lambda t: t * t * (3 - 2 * t))(k / max(1, n - 1))
    d0 = np.asarray(direction, float) / np.linalg.norm(direction)
    d1 = np.asarray(dir_to, float) / np.linalg.norm(dir_to) if dir_to is not None else d0
    first = None
    outs = []
    todo = [k for k in range(n) if k >= start and (stop is None or k <= stop)]
    built = {}
    pkw = {a: kw[a] for a in ("hide", "only", "ghost", "lit", "lit_radiance", "frame", "curves") if a in kw}
    posed = None
    if numeric and todo:
        posed = _Posed(code, dict(poses[todo[0]]), pkw, cache)
        if posed.shapes is None:
            print("pbr_render: --numeric needs the program to define RENDER_POSE; rendering as usual", file=sys.stderr)
            posed = None
        elif any(set(poses[k]) != set(poses[todo[0]]) for k in todo):
            raise SystemExit("pbr_render: --numeric needs every pose to set the same parameters")
    if posed is None and jobs > 1 and len({repr(sorted(poses[k].items())) for k in todo}) > 1:   # (a held pose is built once anyway)
        import multiprocessing as mp
        from concurrent.futures import ProcessPoolExecutor
        root = tempfile.mkdtemp(prefix="pbr_jobs_")
        atexit.register(shutil.rmtree, root, ignore_errors=True)
        pool = ProcessPoolExecutor(min(jobs, len(todo)), mp_context=mp.get_context("spawn"), initializer=_job_init,
                                   initargs=(root,))     # (spawn: no CUDA state is copied into a worker)
        atexit.register(pool.shutdown, wait=False, cancel_futures=True)
        built = {k: pool.submit(_job, (code, dict(poses[k]), pkw)) for k in todo}
    for k, pose in enumerate(poses):
        if k < start or (stop is not None and k > stop):  # resume / split a sequence (same camera path)
            continue
        if posed is not None:
            kw["prepared"] = posed.frame(dict(pose))
        elif k in built:
            kw["prepared"] = built.pop(k).result()
        e = ease(k)
        dk = d0 + (d1 - d0) * e
        dk = dk / np.linalg.norm(dk)
        if camera:                                        # a keyframed camera path (the box only sets the floor)
            lk, dk, dist = _camera_at(camera, k / max(1, n - 1))
            r = render(code, out % k, direction=tuple(dk), set_params=dict(pose), mesh_cache=cache,
                       box=first["box"] if first else None, target=(lk.tolist(), dist), **kw)
            first = first or r
            outs.append(r["png"])
            continue
        if first is None:
            first = render(code, out % k, direction=tuple(dk), set_params=dict(pose), mesh_cache=cache, **kw)
            outs.append(first["png"])
            continue
        c0, dist0 = np.asarray(first["camera"][0]), first["camera"][1]
        tgt = c0 if look_to is None else c0 + (np.asarray(look_to, float) - c0) * e
        r = render(code, out % k, direction=tuple(dk), set_params=dict(pose), mesh_cache=cache, box=first["box"],
                   target=(tgt.tolist(), dist0 * (1 + (dolly - 1) * e)), **kw)
        outs.append(r["png"])
    return outs


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("program")
    ap.add_argument("out")
    ap.add_argument("--size", type=int, default=2000)
    ap.add_argument("--aspect", type=float, default=1.0)
    ap.add_argument("--spp", type=int, default=256)
    ap.add_argument("--dir", default="1,-1.25,0.75")
    ap.add_argument("--fov", type=float, default=26.0)
    ap.add_argument("--set", action="append", default=[], help="NAME=value: pose the design")
    ap.add_argument("--lit", default="", help="parts that glow (a lamp's diffuser)")
    ap.add_argument("--hide", default="")
    ap.add_argument("--frame", default="", help="frame the camera on these parts (others still render)")
    ap.add_argument("--studio", type=float, default=1.0, help="studio light level (lower it to show --lit parts' light)")
    ap.add_argument("--glow", type=lambda v: float(v) if "," not in v else [float(c) for c in v.split(",")],
                    default=40.0, help="radiance of the --lit parts (warm white), or r,g,b radiances for a colour")
    ap.add_argument("--ghost", default="", help="parts drawn as faint see-through shells (show what is inside)")
    ap.add_argument("--white", action="store_true", help="a white cyclorama and bright ambient light")
    ap.add_argument("--look", default="", help="hero: a dark glossy floor, warm key, cool rims (a product shot); clean: a light grey studio, soft shading")
    ap.add_argument("--orbit", type=int, default=0, help="a turntable: this many frames (out holds a %%03d)")
    ap.add_argument("--arc", type=float, default=360.0, help="degrees the --orbit turns through")
    ap.add_argument("--only", default="", help="render just these parts (one sub-assembly of a design)")
    ap.add_argument("--dolly", type=float, default=1.0, help="with --orbit: camera distance scale by the last frame")
    ap.add_argument("--look-to", default="", help="with --orbit: x,y,z the aim slides to (mm)")
    ap.add_argument("--frames", default="", help="with --orbit: k0,k1 - render only these frames of the move")
    ap.add_argument("--explode", type=float, default=0.0,
                    help="exploded view: the program's EXPLODE offsets times this (1 = as declared), or automatic")
    ap.add_argument("--no-denoise", action="store_true", help="skip the OIDN denoiser (pyoidn), if installed")
    ap.add_argument("--dir-to", default="", help="with --orbit: x,y,z the view direction moves to (instead of --arc)")
    ap.add_argument("--start", type=int, default=0, help="with --poses: resume at this frame")
    ap.add_argument("--stop", type=int, default=None, help="with --poses: last frame to render (split a sequence)")
    ap.add_argument("--jobs", type=int, default=1, help="with --poses: build the poses in this many processes")
    ap.add_argument("--cable-scale", type=float, default=None, help="with --curves: draw the cables this many times"
                                                                    " thicker (a diagram shot; not their real size)")
    ap.add_argument("--numeric", action="store_true", help="with --poses: run the program once and pose it with its own"
                                                           " RENDER_POSE (no CAD kernel per frame)")
    ap.add_argument("--curves", action="store_true", help="draw pcad.cable() parts (tendons, wires) as curves on the"
                                                          " GPU from their centre lines: no sweep, no mesh")
    ap.add_argument("--floor-z", type=float, default=None, help="put the floor at this z (mm)")
    ap.add_argument("--floor-drop", type=float, default=0.0, help="lower the floor this far (mm) below the lowest part")
    ap.add_argument("--camera", default="", help="with --poses: a JSON keyframe path [{look, dir, dist}, ...]")
    ap.add_argument("--poses", default="", help="a JSON file: a list of {PARAM: value}, one frame each (out holds %%03d);"
                                                " --dir-to / --look-to / --dolly move the camera over the sequence")
    a = ap.parse_args(argv)
    if a.cable_scale:
        os.environ["PBR_CABLE_SCALE"] = str(a.cable_scale)   # (read where the curves are written, workers included)
    sets = {k: float(v) for k, v in (s.split("=", 1) for s in a.set)}
    if a.poses:
        import json as _json
        poses = [dict(sets, **p) for p in _json.loads(Path(a.poses).read_text())]
        outs = render_poses(Path(a.program).read_text(), a.out, poses,
                            direction=tuple(float(x) for x in a.dir.split(",")),
                            dir_to=tuple(float(v) for v in a.dir_to.split(",")) if a.dir_to else None,
                            look_to=tuple(float(v) for v in a.look_to.split(",")) if a.look_to else None,
                            dolly=a.dolly, camera=_json.loads(Path(a.camera).read_text()) if a.camera else None,
                            size=a.size, aspect=a.aspect, spp=a.spp, fov=a.fov,
                            lit=[x for x in a.lit.split(",") if x], hide=[x for x in a.hide.split(",") if x],
                            lit_radiance=a.glow, studio=a.studio, frame=[x for x in a.frame.split(",") if x],
                            ghost=[x for x in a.ghost.split(",") if x], white=a.white,
                            only=[x for x in a.only.split(",") if x], floor_drop=a.floor_drop,
                            start=a.start, stop=a.stop, jobs=a.jobs, numeric=a.numeric, floor_at=a.floor_z,
                            curves=a.curves,
                            denoise_=not a.no_denoise)
        print("\n".join(outs))
        return 0
    r = render(Path(a.program).read_text(), a.out, a.size, a.aspect, a.spp, tuple(float(x) for x in a.dir.split(",")),
               a.fov, [x for x in a.lit.split(",") if x], [x for x in a.hide.split(",") if x], sets, a.glow, a.studio,
               [x for x in a.frame.split(",") if x], [x for x in a.ghost.split(",") if x], a.white, a.orbit, a.arc,
               [x for x in a.only.split(",") if x], a.dolly,
               tuple(float(v) for v in a.look_to.split(",")) if a.look_to else None,
               tuple(int(v) for v in a.frames.split(",")) if a.frames else None,
               tuple(float(v) for v in a.dir_to.split(",")) if a.dir_to else None, not a.no_denoise, curves=a.curves, look=a.look, explode=a.explode)
    print(r["png"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
