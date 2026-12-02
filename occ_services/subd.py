"""Subdivision surfaces for hard-surface forms (armour, helmets, shells): a coarse cage of quads, smoothed by
Catmull-Clark, with creased edges where the form has a crisp fold. The way a surface designer sculpts armour: a few
dozen cage points place the big shapes, crease weights (0 smooth .. 1-3 sharp for that many levels, then smooth)
make the ridges, and the limit surface is fair everywhere else.

    cage = Cage(V, F, creases={(i, j): 2.0})       # V (n, 3) mm, F quads (lists of 4 vertex ids, outward ccw)
    V2, F2, parent = cage.subdivide(3)            # the refined mesh; parent[k]: the cage face each face came from
    r = cage.radial(C, levels=3)                  # r(d): the surface's distance from C along unit directions d
    img = cage.preview(direction=(1, -0.8, 0.3))  # a shaded image in seconds (numpy, 0..1)

``radial`` feeds iron_mk/plates.Body(C, base=r): the plates (outlines, steps, reveals, planes) then sit on the cage's
surface instead of a station loft. Rays use Mitsuba (llvm): a 0.5 deg map of a whole limb in a second or two.
"""
import math

import numpy as np


class Cage:
    def __init__(self, V, F, creases=None):
        self.V = np.asarray(V, float)
        self.F = [list(f) for f in F]
        self.creases = {tuple(sorted(e)): float(s) for e, s in (creases or {}).items()}

    def __repr__(self):
        """stable across runs (a build cache keys on what a build reads: the default repr holds an address)"""
        import hashlib
        h = hashlib.sha1(np.round(self.V, 4).tobytes() + repr(self.F).encode() +
                         repr(sorted(self.creases.items())).encode()).hexdigest()[:16]
        return f"Cage({len(self.V)} pts, {len(self.F)} faces, {h})"

    # ------------------------------------------------------------------ Catmull-Clark with creases
    @staticmethod
    def _step(V, F, creases, parent):
        nV = len(V)
        edges, edge_faces = {}, {}
        for fi, f in enumerate(F):
            for k in range(len(f)):
                e = tuple(sorted((f[k], f[(k + 1) % len(f)])))
                if e not in edges:
                    edges[e] = len(edges)
                    edge_faces[e] = []
                edge_faces[e].append(fi)
        fp = np.array([V[f].mean(0) for f in F])
        # edge points
        ep = np.zeros((len(edges), 3))
        sharp = {}
        for e, ei in edges.items():
            a, b = V[e[0]], V[e[1]]
            s = creases.get(e, 0.0)
            fs = edge_faces[e]
            if len(fs) < 2:
                s = 10.0                                         # (a boundary is a crease)
            sharp[e] = s
            mid = (a + b) / 2
            smooth = (a + b + fp[fs[0]] + fp[fs[1]]) / 4 if len(fs) == 2 else mid
            w = min(max(s, 0.0), 1.0)
            ep[ei] = w * mid + (1 - w) * smooth
        # vertex points
        v_faces = [[] for _ in range(nV)]
        v_edges = [[] for _ in range(nV)]
        for fi, f in enumerate(F):
            for v in f:
                v_faces[v].append(fi)
        for e in edges:
            v_edges[e[0]].append(e)
            v_edges[e[1]].append(e)
        vp = np.zeros_like(V)
        for v in range(nV):
            es = v_edges[v]
            if not es:
                vp[v] = V[v]
                continue
            sh = [e for e in es if sharp[e] > 0]
            n = len(v_faces[v])
            Q = fp[v_faces[v]].mean(0) if n else V[v]
            R = np.mean([(V[e[0]] + V[e[1]]) / 2 for e in es], axis=0)
            smooth = (Q + 2 * R + (n - 3) * V[v]) / n if n >= 3 else V[v]
            if len(sh) < 2:
                vp[v] = smooth
            elif len(sh) == 2:
                o = [e[0] if e[1] == v else e[1] for e in sh]
                crease = (6 * V[v] + V[o[0]] + V[o[1]]) / 8
                w = min(1.0, float(np.mean([min(sharp[e], 1.0) for e in sh])))
                vp[v] = w * crease + (1 - w) * smooth
            else:
                vp[v] = V[v]                                     # (a corner: three or more creases meet)
        # new mesh: vertices = vertex points, edge points, face points
        V2 = np.vstack([vp, ep, fp])
        eoff, foff = nV, nV + len(edges)
        F2, P2 = [], []
        for fi, f in enumerate(F):
            n = len(f)
            for k in range(n):
                v = f[k]
                e_next = edges[tuple(sorted((f[k], f[(k + 1) % n])))]
                e_prev = edges[tuple(sorted((f[(k - 1) % n], f[k])))]
                F2.append([v, eoff + e_next, foff + fi, eoff + e_prev])
                P2.append(parent[fi])
        cr2 = {}
        for e, s in creases.items():
            if s <= 0 or e not in edges:
                continue
            ei = edges[e]
            s2 = s - 1.0
            if s2 > 0:
                cr2[tuple(sorted((e[0], eoff + ei)))] = s2
                cr2[tuple(sorted((e[1], eoff + ei)))] = s2
        return V2, F2, cr2, P2

    def subdivide(self, levels=3):
        """(V, F quads, parent cage face of each face)"""
        V, F, cr, P = self.V, self.F, dict(self.creases), list(range(len(self.F)))
        for _ in range(levels):
            V, F, cr, P = self._step(V, F, cr, P)
        return V, F, np.asarray(P)

    @staticmethod
    def triangles(F):
        T = []
        for f in F:
            for k in range(1, len(f) - 1):
                T.append([f[0], f[k], f[k + 1]])
        return np.asarray(T)

    def mesh(self, levels=3):
        import trimesh
        V, F, P = self.subdivide(levels)
        T = self.triangles(F)
        return trimesh.Trimesh(V, T, process=False), np.repeat(P, [len(f) - 2 for f in F])

    # ------------------------------------------------------------------ rays (Mitsuba)
    def _scene(self, levels):
        import os
        import tempfile
        import mitsuba as mi
        mi.set_variant("llvm_ad_rgb" if "llvm_ad_rgb" in mi.variants() else "scalar_rgb")
        m, _ = self.mesh(levels)
        d = tempfile.mkdtemp(prefix="subd_")
        p = os.path.join(d, "cage.ply")
        m.export(p)
        scene = mi.load_dict({"type": "scene", "m": {"type": "ply", "filename": p, "face_normals": False}})
        import shutil
        shutil.rmtree(d, ignore_errors=True)
        return mi, scene

    def cast(self, O, D, levels=3):
        """distance along each ray (O + t D) to the surface (inf where it misses)"""
        mi, scene = self._scene(levels)
        O, D = np.asarray(O, np.float32), np.asarray(D, np.float32)
        ray = mi.Ray3f(mi.Point3f(*[O[:, i] for i in range(3)]), mi.Vector3f(*[D[:, i] for i in range(3)]))
        si = scene.ray_intersect(ray)
        t = np.array(si.t, float)
        return np.where(np.array(si.is_valid(), bool), t, np.inf)

    def radial(self, C, levels=3, step=0.5, az=(-180.0, 180.0), el=(-89.0, 89.0)):
        """r(d): the surface's distance from C along unit directions d, from a map of rays every ``step`` degrees
        (interpolated; where a ray misses, the nearest hit)"""
        from scipy.interpolate import RegularGridInterpolator
        from scipy.ndimage import distance_transform_edt
        C = np.asarray(C, float)
        azs = np.arange(az[0], az[1] + step / 2, step)
        els = np.arange(el[0], el[1] + step / 2, step)
        A, E = np.meshgrid(np.radians(azs), np.radians(els), indexing="ij")
        D = np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1).reshape(-1, 3)
        t = self.cast(np.tile(C, (len(D), 1)), D, levels).reshape(A.shape)
        ok = np.isfinite(t)
        if not ok.all():
            _, (ii, jj) = distance_transform_edt(~ok, return_indices=True)
            t = np.where(ok, t, t[ii, jj])
        f = RegularGridInterpolator((azs, els), t, bounds_error=False, fill_value=None)

        def r(d):
            d = np.asarray(d, float)
            a = np.degrees(np.arctan2(d[..., 1], d[..., 0]))
            e = np.degrees(np.arcsin(np.clip(d[..., 2], -1, 1)))
            return f(np.stack([np.ravel(a), np.ravel(e)], -1)).reshape(np.shape(a))
        return r

    # ------------------------------------------------------------------ a quick look
    def preview(self, direction=(1.0, -0.8, 0.3), size=500, levels=3, fov=30.0, show_cage=True):
        """a shaded image (size x size x 3, 0..1) of the limit surface from ``direction``, the cage's edges drawn over
        it (creased edges red). Seconds, not minutes"""
        m, _ = self.mesh(levels)
        edges = []
        if show_cage:
            seen = set()
            for f in self.F:
                for a_, b_ in zip(f, f[1:] + f[:1]):
                    e = tuple(sorted((a_, b_)))
                    if e not in seen:
                        seen.add(e)
                        edges.append((self.V[list(e)], (220, 40, 40) if self.creases.get(e, 0) > 0 else (40, 40, 40)))
        return look([(m, (0.72, 0.16, 0.16))], direction, size, fov, edges)


_MESHES = {}


def _trimesh(shape, tol=0.3):
    """a preview mesh (0.3 mm, 0.2 rad), smooth-shaded (vertex normals, split where faces meet at more than 25 deg so
    folds and plate edges stay crisp), kept per shape so several views mesh each part once. (At 1 mm / 0.5 rad with
    flat normals a curved suit came out boxy.)"""
    import trimesh
    if isinstance(shape, trimesh.Trimesh):
        return shape
    k = (id(shape), tol)
    if k in _MESHES and _MESHES[k][0] is shape:
        return _MESHES[k][1]
    v = None
    try:
        from occ_services.fastmesh import tessellate as _tess  # (build123d's triangles, read ~4x faster)
    except ImportError:                                        # (run from inside occ_services)
        from fastmesh import tessellate as _tess
    for tl, ang in ((tol, 0.2), (tol * 3, 0.5), (2.0, 1.0)):     # (a face the mesher cannot do at one setting)
        try:
            v, t = _tess(shape, tl, ang)
            break
        except Exception:                                      # noqa: BLE001
            v = None
            continue
    if v is None:
        # (face by face, a face no mesher will do left out: one sliver of the lapped helmet temple dropped the whole
        #  part from every look, Oct 16)
        vs, ts, n0 = [], [], 0
        for fc in shape.faces():
            try:
                v_, t_ = _tess(fc, tol, 0.2)                   # (the face's own tessellate(), as arrays)
            except Exception:                                  # noqa: BLE001
                continue
            if len(t_):
                vs.append(np.asarray(v_, float))
                ts.append(np.asarray(t_) + n0)
                n0 += len(v_)
        v, t = (np.concatenate(vs), np.concatenate(ts)) if ts else (None, [])
    if v is None or not len(t):
        return None
    v = np.asarray(v, float) if isinstance(v, np.ndarray) else np.array([(q.X, q.Y, q.Z) for q in v])
    m = trimesh.Trimesh(v, np.asarray(t), process=True)
    try:
        m = m.smooth_shaded if hasattr(m, "smooth_shaded") else m
    except Exception:                                          # noqa: BLE001
        pass
    _MESHES[k] = (shape, m)
    return m


_FORK_SHAPES: list = []


def _mesh_one(i):
    """(in a forked worker) _trimesh of the i-th shape, as arrays"""
    import sys
    try:                                                 # (imported as _trimesh imports it, then switched to one
        import occ_services.fastmesh                     #  thread: OCCT's thread pool is not ours after a fork)
    except ImportError:
        import fastmesh  # noqa: F401
    for name in ("fastmesh", "occ_services.fastmesh"):
        mod = sys.modules.get(name)
        if mod is not None:
            mod.PARALLEL = False
    m = _trimesh(_FORK_SHAPES[i])
    if m is None:
        return None
    return (np.asarray(m.vertices), np.asarray(m.faces), np.asarray(m.vertex_normals))


def mesh_many(shapes, jobs: int = 0):
    """_trimesh of every shape, the meshing shared out over forked worker processes when there are enough parts: the
    OCCT mesher holds Python's lock, so threads cannot do this. Same meshes as one at a time (OCCT's serial and
    parallel meshers give the same triangles). Linux only (fork); elsewhere, or with PROMETHEUS_MESH_JOBS=1, in
    turn."""
    import os
    import sys
    import trimesh
    jobs = jobs or int(os.environ.get("PROMETHEUS_MESH_JOBS", "0") or 0) or (os.cpu_count() or 1)
    todo = [i for i, s in enumerate(shapes) if s is not None and not isinstance(s, trimesh.Trimesh) and
            not ((id(s), 0.3) in _MESHES and _MESHES[(id(s), 0.3)][0] is s)]
    import threading
    if jobs > 1 and len(todo) >= 8 and sys.platform.startswith("linux") and threading.active_count() == 1:
        # (fork only a single-threaded process: a lock another thread holds would never be released in the child)
        import multiprocessing as mp
        _FORK_SHAPES[:] = list(shapes)
        try:
            with mp.get_context("fork").Pool(min(jobs, len(todo))) as pool:
                got = pool.map(_mesh_one, todo, chunksize=1)
            for i, r in zip(todo, got):
                m = None
                if r is not None:
                    m = trimesh.Trimesh(r[0], r[1], vertex_normals=r[2], process=False)
                _MESHES[(id(shapes[i]), 0.3)] = (shapes[i], m)
        except Exception:                                # noqa: BLE001  (in turn, below)
            pass
        finally:
            _FORK_SHAPES[:] = []
    return [_trimesh(s) if s is not None else None for s in shapes]


def look(items, direction=(1.0, -0.8, 0.3), size=500, fov=30.0, edges=(), target=None, radius=None):
    """a quick shaded image (numpy, 0..1) of meshes or build123d shapes: ``items`` [(shape or trimesh, rgb 0..1)].
    Ray-cast with Mitsuba, lit from the camera's upper left, a sharp highlight; misses light grey. A look at a part or
    a few in a second or two (the PBR render takes minutes): use it for every shape change, render at the end.
    ``edges`` [(2x3 points, rgb 0..255)] drawn over it; ``target`` / ``radius`` frame a detail. Several views of the
    same items (a look sheet) mesh and load them once: the scene is kept for the last items seen (LookScene)."""
    items = [(it, col) for it, col in items if it is not None]
    key = tuple((id(it), tuple(np.asarray(col, float).ravel().tolist())) for it, col in items)
    sc = _LOOK_SCENE.get("scene")
    if sc is None or _LOOK_SCENE.get("key") != key or any(a is not b for a, b in zip(_LOOK_SCENE["items"], items)):
        sc = LookScene(items)
        _LOOK_SCENE.update(scene=sc, key=key, items=[it for it, _ in items])
    return sc.render(direction=direction, size=size, fov=fov, edges=edges, target=target, radius=radius)


_LOOK_SCENE: dict = {}          # the last LookScene look() built, with the items it was built from (kept alive)


class LookScene:
    """the items of a look meshed once and loaded into Mitsuba once (one mesh in memory, no files), then cast from
    any number of views; ``render`` gives what look() gives. (A five-view look sheet re-meshed, re-wrote and
    re-loaded every part per view, and matched every hit against every part.)"""

    def __init__(self, items):
        items = [(it, col) for it, col in items if it is not None]
        meshes = list(zip(mesh_many([it for it, _ in items]), [col for _, col in items]))
        if any(m is None for m, _ in meshes):
            print(f"look: {sum(m is None for m, _ in meshes)} part(s) could not be meshed, left out")
        meshes = [(m, col) for m, col in meshes if m is not None and len(m.faces)]
        import mitsuba as mi                             # (after the meshing: no LLVM threads when it forks)
        mi.set_variant("llvm_ad_rgb" if "llvm_ad_rgb" in mi.variants() else "scalar_rgb")
        self.mi = mi
        self.empty = not meshes
        if self.empty:
            return
        V, F, N, part = [], [], [], []
        off = 0
        lo, hi = [], []
        for i, (m, col) in enumerate(meshes):
            v = np.asarray(m.vertices, np.float64)
            V.append(v)
            F.append(np.asarray(m.faces, np.int64) + off)
            N.append(np.asarray(m.vertex_normals, np.float64))      # (the smooth normals: Mitsuba interpolates them)
            part.append(np.full(len(m.faces), i, np.int64))
            off += len(v)
            lo.append(m.bounds[0])
            hi.append(m.bounds[1])
        V, F, N = np.concatenate(V), np.concatenate(F), np.concatenate(N)
        self.face_part = np.concatenate(part)
        self.cols = np.array([np.asarray(c, float) for _, c in meshes] + [(0.85, 0.86, 0.88)])
        self.lo, self.hi = np.min(lo, 0), np.max(hi, 0)
        mesh = mi.Mesh("look", len(V), len(F), has_vertex_normals=True)
        prm = mi.traverse(mesh)
        prm["vertex_positions"] = mi.Float(V.astype(np.float32).ravel())
        prm["faces"] = mi.UInt32(F.astype(np.uint32).ravel())
        prm["vertex_normals"] = mi.Float(N.astype(np.float32).ravel())
        prm.update()
        self.scene = mi.load_dict({"type": "scene", "m": mesh})

    def render(self, direction=(1.0, -0.8, 0.3), size=500, fov=30.0, edges=(), target=None, radius=None):
        mi = self.mi
        bg = np.array([0.85, 0.86, 0.88])
        if self.empty:
            return np.tile(bg, (size, size, 1))
        lo, hi = self.lo, self.hi
        c = np.asarray(target, float) if target is not None else (lo + hi) / 2
        rad = radius or float(np.linalg.norm(hi - lo)) / 2
        d = np.asarray(direction, float)
        d /= np.linalg.norm(d)
        k = math.tan(math.radians(fov / 2))
        eye = c + d * rad / k * 1.05
        fwd = -d
        up = np.array([0.0, 0.0, 1.0]) if abs(d[2]) < 0.95 else np.array([0.0, 1.0, 0.0])
        right = np.cross(fwd, up)
        right /= np.linalg.norm(right)
        up2 = np.cross(right, fwd)
        if target is None and radius is None:
            # fit the box, not its sphere: the nearest eye from which every corner is inside the view (6 % margin):
            # a flat frame or a long arm filled ~30 % of the image framed by the sphere
            corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]) - c
            km = k / 1.06
            dist = max(float(np.max(np.abs(corners @ right) / km + corners @ d)),
                       float(np.max(np.abs(corners @ up2) / km + corners @ d)))
            dist = max(dist, float(np.max(corners @ d)) + 1e-3 * rad + 1.0)   # the eye stays outside the box
            eye = c + d * min(dist, rad / k * 1.05)
        xs = ((np.arange(size) + 0.5) / size * 2 - 1) * k
        X, Y = np.meshgrid(xs, -xs)
        D = (fwd[None, None] + X[..., None] * right + Y[..., None] * up2).reshape(-1, 3)
        D /= np.linalg.norm(D, axis=1, keepdims=True)
        ray = mi.Ray3f(mi.Point3f(*[np.full(len(D), v, np.float32) for v in eye]),
                       mi.Vector3f(*[D[:, i].astype(np.float32) for i in range(3)]))
        si = self.scene.ray_intersect(ray)
        hit = np.array(si.is_valid(), bool)
        n = np.stack([np.array(si.sh_frame.n[i]) for i in range(3)], -1)        # (shading normal: smooth)
        n = np.where((n * D).sum(-1, keepdims=True) > 0, -n, n)
        prim = np.array(si.prim_index, np.int64)
        ids = np.where(hit, self.face_part[np.clip(prim, 0, len(self.face_part) - 1)], len(self.cols) - 1)
        base = self.cols[ids]
        L = -fwd * 0.6 + up2 * 0.6 - right * 0.5
        L /= np.linalg.norm(L)
        shade = 0.25 + 0.75 * np.clip((n * L).sum(-1), 0, 1)
        spec = np.clip((n * (L - D)).sum(-1) / np.linalg.norm(L - D, axis=-1), 0, 1) ** 40
        col = np.where(hit[:, None], shade[:, None] * base + spec[:, None] * 0.5, bg)
        img = np.clip(col.reshape(size, size, 3), 0, 1)
        if edges:
            from PIL import Image, ImageDraw
            im = Image.fromarray((img * 255).astype(np.uint8))
            dr = ImageDraw.Draw(im)
            for P, rgb in edges:
                q = np.asarray(P, float) - eye
                z = q @ fwd
                uv = np.c_[(q @ right) / z / k, (q @ up2) / z / k]
                dr.line([((u + 1) / 2 * size, (1 - v) / 2 * size) for u, v in uv], fill=rgb, width=1)
            img = np.asarray(im) / 255.0
        return img


def loft_cage(rings, closed_top=False, closed_bottom=False):
    """a cage lofted through rings of points (each a (k, 3) array, the same k, in order round the limb): quads between
    consecutive rings, vertex ids ring by ring (ring i, point j: i * k + j); faces outward when the points run
    counter-clockwise seen from above and the rings go downward"""
    rings = [np.asarray(r, float) for r in rings]
    k = len(rings[0])
    V = np.vstack(rings)
    F = []
    for i in range(len(rings) - 1):
        for j in range(k):
            a, b = i * k + j, i * k + (j + 1) % k
            c, d = (i + 1) * k + (j + 1) % k, (i + 1) * k + j
            F.append([a, d, c, b])
    return V, F


def ring(cx, cy, z, radii, thetas=None):
    """a ring of cage points at height z round (cx, cy): one radius (mm) per angle (deg, 0 ahead +x, 90 toward +y)"""
    n = len(radii)
    th = np.radians(np.linspace(0, 360, n, endpoint=False) if thetas is None else np.asarray(thetas, float))
    r = np.asarray(radii, float)
    return np.c_[cx + r * np.cos(th), cy + r * np.sin(th), np.full(n, z)]
