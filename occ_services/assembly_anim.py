"""
Assembly animation for any multi-part Prometheus design, from its declared build order.

    python -m occ_services.assembly_anim program.py out.gif|out.mp4 [--dir=1,-1,0.45] [--size=640] [--colors=geom.json]
    (.mp4 through ffmpeg, a GIF when ffmpeg is missing; --colors: a viewer version's geom.json, its part colours)
    from occ_services.assembly_anim import assembly_animation
    assembly_animation(parts, order=ASSEMBLY, purchased=PURCHASED, out="assembly.gif")

The order is the program's ASSEMBLY (first fitted first). A nested list is a sub-assembly built on the bench: its parts
are put together beside the model, then the finished unit flies in. Parts not in the order are there from the start.

Each part (or unit) comes in along the first direction it can slide along into its place without passing through
anything already fitted (a screw along its own axis, head side first), so the animation also shows an assembly
sequence that is physically possible, not just parts appearing. Parts only translate, so every part is projected
once and each frame just shifts it. Frames are z-buffered by a compiled rasterizer (numba) when it is installed,
else drawn back to front with PIL (painter's algorithm: faster to set up, wrong where parts nest).
"""

from __future__ import annotations

import math
import shutil
import subprocess
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from PIL import Image, ImageDraw

BG = (246, 247, 250)
PURCHASED_RGB = (45, 45, 52)
PRINTED = [(232, 120, 40), (240, 240, 242)]
BLUE = (60, 130, 200)


def _mesh(shape, tol: float = 0.3):
    v, f = shape.tessellate(tol, 0.6)
    return np.array([(p.X, p.Y, p.Z) for p in v], dtype=float), np.asarray(f, dtype=np.int64)


def _flatten(order) -> List[str]:
    return [n for e in order for n in (_flatten(e) if isinstance(e, (list, tuple)) else [e])]


def _is_fastener(name: str) -> bool:
    n = name.lower()
    return any(w in n for w in ("screw", "bolt", "nut", "pin_", "insert", "washer", "rivet"))


def _zraster_py():
    """A compiled z-buffer rasterizer (numba) if available, else None (the painter's fallback is used)."""
    try:
        import numba
    except Exception:
        return None

    @numba.njit(cache=True)
    def raster(px, dep, tris, fcol, fpart, W, H, img, zb, pid):
        for i in range(tris.shape[0]):
            a, b, c = tris[i, 0], tris[i, 1], tris[i, 2]
            x0, y0, x1, y1, x2, y2 = px[a, 0], px[a, 1], px[b, 0], px[b, 1], px[c, 0], px[c, 1]
            area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
            if abs(area) < 1e-12:
                continue
            xmin = max(int(min(x0, x1, x2)), 0)
            xmax = min(int(max(x0, x1, x2)) + 1, W - 1)
            ymin = max(int(min(y0, y1, y2)), 0)
            ymax = min(int(max(y0, y1, y2)) + 1, H - 1)
            for y in range(ymin, ymax + 1):
                gy = y + 0.5
                for x in range(xmin, xmax + 1):
                    gx = x + 0.5
                    w0 = ((x1 - gx) * (y2 - gy) - (x2 - gx) * (y1 - gy)) / area
                    w1 = ((x2 - gx) * (y0 - gy) - (x0 - gx) * (y2 - gy)) / area
                    w2 = 1.0 - w0 - w1
                    if w0 < -1e-6 or w1 < -1e-6 or w2 < -1e-6:
                        continue
                    z = w0 * dep[a] + w1 * dep[b] + w2 * dep[c]
                    if z < zb[y, x]:
                        zb[y, x] = z
                        pid[y, x] = fpart[i]
                        img[y, x, 0] = fcol[i, 0]
                        img[y, x, 1] = fcol[i, 1]
                        img[y, x, 2] = fcol[i, 2]
    return raster


_ZR = None


class _Scene:
    def __init__(self, parts: Sequence[Tuple[str, object]], purchased: Sequence[str], direction, size: int, ss: int = 2,
                 colors: Optional[Dict[str, Tuple[int, int, int]]] = None):
        self.names = [n for n, _ in parts]
        self.shapes = dict(parts)
        d = np.asarray(direction, dtype=float)
        f = -d / np.linalg.norm(d)                          # camera looks along f
        up = np.array([0, 0, 1.0])
        r = np.cross(f, up); r /= np.linalg.norm(r)
        u = np.cross(r, f)
        self.R = np.stack([r, u, -f])                        # rows: screen x, screen y, toward camera
        self.size, self.ss = size, ss
        self.W, self.H = size * ss, int(size * 0.75) * ss             # fixed 4:3 frame
        self.center, self.scale = np.zeros(2), 1.0
        bought = set(purchased)
        self.geo: Dict[str, Tuple[np.ndarray, np.ndarray, np.ndarray]] = {}
        k = 0
        for n, s in parts:
            v, t = _mesh(s)
            if len(t) == 0:
                continue
            if colors and n in colors:                   # the program's COLORS scheme wins
                c = tuple(colors[n])
            elif n in bought:
                c = PURCHASED_RGB
            elif "jaw" in n or "ring" in n:
                c = BLUE
            else:
                c = PRINTED[k % 2]
                k += 1
            tri = v[t]
            nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            ln = np.linalg.norm(nrm, axis=1, keepdims=True)
            nrm = nrm / np.where(ln > 0, ln, 1)
            cam_n = nrm @ self.R.T
            l1 = np.array([0.35, 0.55, 0.75]); l1 /= np.linalg.norm(l1)
            l2 = np.array([-0.6, -0.1, 0.4]); l2 /= np.linalg.norm(l2)
            lam = 0.34 + 0.6 * np.clip(np.abs(cam_n @ l1), 0, 1) + 0.16 * np.clip(cam_n @ l2, 0, 1)
            col = np.clip(np.asarray(c, dtype=float)[None, :] * lam[:, None], 0, 255).astype(np.uint8)
            self.geo[n] = (v @ self.R.T, t, col)             # camera-space vertices at the final position

    def bounds(self, offsets_seen: List[Dict[str, np.ndarray]]):
        """Screen-plane box (lo, hi) holding every part at every given keyframe."""
        lo, hi = np.full(2, np.inf), np.full(2, -np.inf)
        for offs in offsets_seen:
            for n, o in offs.items():
                if n not in self.geo:
                    continue
                p = self.geo[n][0][:, :2] + (o @ self.R.T)[:2]
                lo, hi = np.minimum(lo, p.min(0)), np.maximum(hi, p.max(0))
        return lo, hi

    def camera(self, lo, hi, margin: float = 0.08):
        """(centre, scale) that fits the box in the fixed W x H frame."""
        ext = np.maximum(hi - lo, 1e-6)
        return (lo + hi) / 2, min(self.W / ext[0], (self.H - 40 * self.ss) / ext[1]) * (1 - 2 * margin)

    def frame(self, offs: Dict[str, np.ndarray], caption: str = "", active: Sequence[str] = (), cam=None) -> Image.Image:
        if cam is not None:
            self.center, self.scale = cam
        polys, depth, cols = [], [], []
        for n, o in offs.items():
            if n not in self.geo:
                continue
            v, t, col = self.geo[n]
            oc = o @ self.R.T
            p = v + oc
            px = np.empty((len(p), 2))
            px[:, 0] = self.W / 2 + (p[:, 0] - self.center[0]) * self.scale
            px[:, 1] = self.H / 2 + 20 * self.ss - (p[:, 1] - self.center[1]) * self.scale
            tri = px[t]
            polys.append(tri)
            depth.append(p[t][:, :, 2])                   # per vertex (F, 3): the z-buffer interpolates it
            c = col
            if n in active:                                  # the part being fitted: a little brighter
                c = np.clip(col.astype(int) + 28, 0, 255).astype(np.uint8)
            cols.append(c)
        global _ZR
        if _ZR is None:
            _ZR = _zraster_py() or False
        if polys and _ZR:
            P = np.concatenate(polys)                        # (F, 3, 2)
            D = -np.concatenate(depth)                       # (F, 3), smaller = closer
            C = np.concatenate(cols)
            F = len(P)
            pxv = np.ascontiguousarray(P.reshape(-1, 2))
            dv = np.ascontiguousarray(D.reshape(-1))
            tr = np.arange(3 * F, dtype=np.int64).reshape(F, 3)
            fpart = np.concatenate([np.full(len(c), k, dtype=np.int64) for k, c in enumerate(cols)])
            buf = np.empty((self.H, self.W, 3), dtype=np.uint8)
            buf[:] = BG
            zb = np.full((self.H, self.W), np.inf)
            pid = np.full((self.H, self.W), -1, dtype=np.int64)
            _ZR(pxv, dv, tr, np.ascontiguousarray(C), fpart, self.W, self.H, buf, zb, pid)
            # crisp outlines where the part changes across a depth jump
            zz = np.where(np.isfinite(zb), zb, 1e9)
            jump = 2.0 / self.scale * self.ss
            edge = np.zeros(pid.shape, dtype=bool)
            edge[:-1] |= (pid[:-1] != pid[1:]) & (np.abs(zz[:-1] - zz[1:]) > jump)
            edge[:, :-1] |= (pid[:, :-1] != pid[:, 1:]) & (np.abs(zz[:, :-1] - zz[:, 1:]) > jump)
            buf[edge] = (buf[edge] * 0.35).astype(np.uint8)
            img = Image.fromarray(buf)
        else:
            img = Image.new("RGB", (self.W, self.H), BG)
        if polys and not _ZR:
            P = np.concatenate(polys)
            D = np.concatenate(depth).mean(1)
            C = np.concatenate(cols)
            dr = ImageDraw.Draw(img)
            for i in np.argsort(D):                          # far to near (toward camera = larger z)
                q = P[i]
                c = tuple(int(x) for x in C[i])
                dr.polygon([(q[0, 0], q[0, 1]), (q[1, 0], q[1, 1]), (q[2, 0], q[2, 1])], fill=c, outline=c)
        img = img.resize((self.W // self.ss, self.H // self.ss), Image.LANCZOS)
        if caption:
            try:
                try:
                    from .render_mesh import _font
                except ImportError:
                    from render_mesh import _font
                font = _font(max(12, self.size // 36))
            except Exception:
                font = None
            ImageDraw.Draw(img).text((12, 10), caption, fill=(40, 40, 50), font=font)
        return img


def _approach(moving: List[str], placed: List[str], shapes, offs, candidates, dist: float) -> np.ndarray:
    """First candidate direction along which the moving group slides from `dist` away into place without passing
    through a placed part (meshes, 0.5 mm3 tolerance for touching faces)."""
    try:
        try:
            from .kinematics import _manifold
        except ImportError:
            from kinematics import _manifold
    except Exception:
        return candidates[0]
    mv = [(_manifold(shapes[n]), offs[n]) for n in moving]
    st = [(_manifold(shapes[n]), offs[n]) for n in placed]
    mv = [(m, o) for m, o in mv if m is not None]
    st = [(m.translate(tuple(o)), None) for m, o in st if m is not None]
    if not mv or not st:
        return candidates[0]
    for d in candidates:
        ok = True
        for k in range(1, 9):
            s = d * dist * k / 8.0
            for m, o in mv:
                mm = m.translate(tuple(o + s))
                b = mm.bounding_box()
                for sm, _ in st:
                    sb = sm.bounding_box()
                    if any(b[i] > sb[i + 3] or sb[i] > b[i + 3] for i in range(3)):
                        continue
                    if (mm ^ sm).volume() > 0.5:
                        ok = False
                        break
                if not ok:
                    break
            if not ok:
                break
        if ok:
            return d
    return candidates[0]


def _axis_of(shape) -> Optional[np.ndarray]:
    try:
        try:
            from .kinematics import _axes
        except ImportError:
            from kinematics import _axes
        ax = _axes(shape)
        if ax:
            d = np.asarray(ax[0][0], dtype=float)          # _axes gives (direction, foot point)
            return d / np.linalg.norm(d)
    except Exception:
        pass
    return None


def plan(parts: Sequence[Tuple[str, object]], order: Sequence, purchased: Sequence[str] = ()) -> List[Dict]:
    """The animation as a list of steps: {"moves": {name: (start offset, end offset)}, "caption", "active"}."""
    shapes = dict(parts)
    names = [n for n, _ in parts]
    listed = set(_flatten(order))
    offs = {n: np.zeros(3) for n in names if n not in listed}     # always present
    placed_all = list(offs)
    bb = [shapes[n].bounding_box() for n in names]
    size = max(max(b.max.X for b in bb) - min(b.min.X for b in bb), max(b.max.Y for b in bb) - min(b.min.Y for b in bb),
               max(b.max.Z for b in bb) - min(b.min.Z for b in bb))
    axes = [np.array(v, dtype=float) for v in ((0, 0, 1), (0, 0, -1), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0))]
    steps: List[Dict] = []
    total = len(listed)
    count = [0]

    def unit_names(e):
        return _flatten(e) if isinstance(e, (list, tuple)) else [e]

    def build(entries, bench: np.ndarray, level: int, placed: List[str]):
        for e in entries:
            if isinstance(e, (list, tuple)):
                sub = bench + np.array([0.0, 0.0, 0.0]) + _bench_vec(shapes, unit_names(e), level)
                inner: List[str] = []
                build(e, sub, level + 1, inner)
                grp = unit_names(e)
                gb = [shapes[n].bounding_box() for n in grp]
                gsize = max(max(b.max.X for b in gb) - min(b.min.X for b in gb),
                            max(b.max.Y for b in gb) - min(b.min.Y for b in gb),
                            max(b.max.Z for b in gb) - min(b.min.Z for b in gb))
                for n in grp:
                    offs[n] = bench.copy()
                d = _approach(grp, placed, shapes, offs, axes, gsize * 0.8 + 10)
                moves = {n: (sub.copy(), bench + d * (gsize * 0.8 + 10)) for n in grp}
                steps.append({"moves": moves, "caption": f"fit the bench unit ({', '.join(grp[:3])}{' ...' if len(grp) > 3 else ''})",
                              "active": grp, "frames": 10})
                steps.append({"moves": {n: (bench + d * (gsize * 0.8 + 10), bench.copy()) for n in grp},
                              "caption": steps[-1]["caption"], "active": grp, "frames": 8})
                placed += grp
            else:
                n = e
                if n not in shapes:
                    continue
                count[0] += 1
                b = shapes[n].bounding_box()
                psize = max(b.size.X, b.size.Y, b.size.Z)
                dist = psize * 1.2 + 15
                cands = axes
                if _is_fastener(n):
                    ax = _axis_of(shapes[n])
                    if ax is not None:
                        cands = [ax, -ax] + axes
                offs[n] = bench.copy()
                d = _approach([n], placed, shapes, offs, cands, dist) if placed else np.array([0, 0, 1.0])
                where = "on the bench" if level > 0 else ""
                steps.append({"moves": {n: (bench + d * dist, bench.copy())},
                              "caption": f"step {count[0]}/{total}: {n.replace('_', ' ')} {where}".strip(),
                              "active": [n], "frames": 8, "first": not placed})
                placed.append(n)

    build(list(order), np.zeros(3), 0, placed_all)
    return steps


def _bench_vec(shapes, grp: List[str], level: int) -> np.ndarray:
    """Where a sub-assembly is put together: beside the model, clear of it (sideways in X, a bit toward the viewer)."""
    allb = [s.bounding_box() for s in shapes.values()]
    gb = [shapes[n].bounding_box() for n in grp]
    span = max(b.max.X for b in allb) - min(b.min.X for b in allb)
    gspan = max(b.max.X for b in gb) - min(b.min.X for b in gb)
    return np.array([span * 0.5 + gspan + 40.0 * (level + 1), -40.0, 0.0])


def assembly_animation(parts: Sequence[Tuple[str, object]], order: Sequence, purchased: Sequence[str] = (),
                       out: str = "assembly.gif", direction=(1.0, -1.0, 0.45), size: int = 640,
                       fps: int = 12, hold_end: float = 2.0, colors: Optional[Dict] = None) -> Dict:
    steps = plan(parts, order, purchased)
    scene = _Scene(parts, purchased, direction, size, colors=colors)
    listed = set(_flatten(order))
    names = [n for n, _ in parts]
    # follow camera: each step is framed on what is visible during it (its start and end poses); the camera eases
    # from the previous step's framing over the step's first frames, and pulls back to the whole model at the end
    offs = {n: np.zeros(3) for n in names if n not in listed}
    cams = []
    for st in steps:
        a_ = dict(offs)
        a_.update({n: ab[0] for n, ab in st["moves"].items()})
        b_ = dict(offs)
        b_.update({n: ab[1] for n, ab in st["moves"].items()})
        cams.append(scene.camera(*scene.bounds([a_, b_])))
        offs = b_
    final_cam = scene.camera(*scene.bounds([offs]))
    frames = []
    offs = {n: np.zeros(3) for n in names if n not in listed}
    prev = cams[0] if cams else final_cam

    def mix(c0, c1, e):
        return (c0[0] + (c1[0] - c0[0]) * e, math.exp(math.log(c0[1]) + (math.log(c1[1]) - math.log(c0[1])) * e))
    for st, cam in zip(steps, cams):
        for n, (a0, b0) in st["moves"].items():                  # the part appears at its start pose ...
            offs[n] = a0
        change = abs(math.log(cam[1] / prev[1])) + float(np.linalg.norm(cam[0] - prev[0])) * cam[1] / scene.W
        if change > 0.05:                                         # ... the camera settles on it first ...
            for k in range(1, 4):
                c = mix(prev, cam, 0.5 - 0.5 * math.cos(math.pi * k / 3))
                frames.append(scene.frame(offs, st["caption"], st["active"], cam=c))
        nf = int(st.get("frames", 8))
        for k in range(nf + 1):                                   # ... then it moves in, ease in and out
            e = 0.5 - 0.5 * math.cos(math.pi * k / nf)
            for n, (a0, b0) in st["moves"].items():
                offs[n] = a0 + (b0 - a0) * e
            if k % 2 == 0 or k == nf:
                frames.append(scene.frame(offs, st["caption"], st["active"], cam=cam))
        prev = cam
    for k in range(1, 7):                                       # pull back to the whole model
        frames.append(scene.frame(offs, "assembled", (), cam=mix(prev, final_cam, 0.5 - 0.5 * math.cos(math.pi * k / 6))))
    final = frames[-1]
    frames += [final] * int(hold_end * fps)
    if str(out).endswith(".mp4") and shutil.which("ffmpeg"):
        w, h = frames[0].size
        p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}",
                              "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
                              "-movflags", "+faststart", str(out)], stdin=subprocess.PIPE)
        for fr in frames:
            p.stdin.write(fr.convert("RGB").tobytes())
        p.stdin.close()
        if p.wait() != 0:
            raise RuntimeError("ffmpeg could not write the video")
        return {"video": out, "frames": len(frames), "steps": len(steps), "size": frames[0].size}
    if str(out).endswith(".mp4"):                               # (no ffmpeg: a GIF beside it)
        out = str(out)[:-4] + ".gif"
    dur = int(1000 / fps)
    frames[0].save(out, save_all=True, append_images=frames[1:], duration=dur, loop=0, optimize=False)
    return {"gif": out, "video": out, "frames": len(frames), "steps": len(steps), "size": frames[0].size}


if __name__ == "__main__":
    import runpy
    import sys
    import time
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    opts = dict(a[2:].split("=", 1) for a in sys.argv[1:] if a.startswith("--"))
    import json
    import os
    src = os.environ.get("STUDIO_PROGRAM_FILE") or args[0]    # (a viewer's copy: sibling imports from the source)
    sys.path.insert(0, str(Path(src).resolve().parent))
    g = runpy.run_path(args[0], init_globals={"__file__": src})
    try:
        from boards import apply_catalogue                    # catalogue parts (battery, ESC) count as bought
        apply_catalogue(g, list(g["parts"].items()))
    except Exception:
        pass
    cols = None
    if opts.get("colors"):                                    # the viewer's own colours, so the video matches it
        hx = lambda c: tuple(int(c.lstrip("#")[i:i + 2], 16) for i in (0, 2, 4))
        cols = {r["name"]: hx(r["color"]) for r in json.loads(Path(opts["colors"]).read_text()).get("parts", [])
                if isinstance(r.get("color"), str) and r["color"].startswith("#")}
    elif g.get("COLORS"):
        from render_mesh import parse_colors
        cols = parse_colors(g["COLORS"])
    t0 = time.time()
    info = assembly_animation(list(g["parts"].items()), g.get("ASSEMBLY") or list(g["parts"]),
                              g.get("PURCHASED") or [], args[1],
                              direction=tuple(float(x) for x in opts.get("dir", "1,-1,0.45").split(",")),
                              size=int(opts.get("size", 640)), colors=cols)
    print(info, round(time.time() - t0, 1), "s")
