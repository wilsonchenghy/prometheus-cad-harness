"""Do posed parts run through each other? A fast test on their meshes, the rays cast on the GPU (Mitsuba / OptiX).

    from cad_bench.mesh_collide import Collider
    c = Collider(parts)                      # meshes each part once, where it was modelled
    c.hits({name: 4x4, ...})                 # -> {(a, b): depth_mm}: pairs that interfere with the parts placed so

Two triangle meshes interfere when a vertex of one is inside the other or an edge of one crosses a face of the
other; both are ray casts (a point is inside a closed mesh when the first face its ray meets is seen from behind;
an edge is a ray as long as itself). A few thousand rays a pair, a pose in a fraction of a second, where the kernel's exact
intersection of two imported solids takes seconds to minutes.

It is a filter, not the verdict: the meshes stand within their tolerance (0.2 mm by default) of the real surfaces, so parts
that touch or press by less than that may read either way. Depth is how far the deepest vertex of one part sits
under the other's surface (the nearest face along the six axis directions); 0.05 mm when only edges cross.
"""
from __future__ import annotations

import os
import tempfile
from pathlib import Path

import numpy as np

_MI = None
_AXES = np.array([[0, 0, 1.0], [0, 0, -1.0], [1.0, 0, 0], [-1.0, 0, 0], [0, 1.0, 0], [0, -1.0, 0]])


def _mitsuba():
    global _MI
    if _MI is None:
        import mitsuba as mi
        for v in ([os.environ["PBR_VARIANT"]] if os.environ.get("PBR_VARIANT") else []) + ["cuda_ad_rgb", "llvm_ad_rgb",
                                                                                          "scalar_rgb"]:
            try:
                mi.set_variant(v)
                break
            except Exception:
                continue
        _MI = mi
    return _MI


class Collider:
    def __init__(self, parts, tol: float = 0.2, names=None):
        """``parts``: {name: shape}, as a program builds them (their placements now are where "identity" leaves
        them: hits() takes each part's 4x4 from here). ``names``: only these."""
        import trimesh
        from cad_bench.pbr_render import _ply, _unplaced
        mi = _mitsuba()
        self.mesh, self.scene, self.base = {}, {}, {}
        with tempfile.TemporaryDirectory() as d:
            for name, shape in parts.items():
                if names is not None and name not in names:
                    continue
                home = _unplaced(shape)
                solid, m = (home[0], np.array(home[1])) if home else (shape, np.eye(4))
                f = str(Path(d) / "m.ply")
                if not len(shape.faces()) or _ply(solid, f, tol) is None:
                    continue
                t = trimesh.load(f, process=False)
                v, tri = np.asarray(t.vertices, float), np.asarray(t.faces)
                e = np.unique(np.sort(np.vstack([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]]), axis=1), axis=0)
                self.mesh[name] = (v, e)
                self.base[name] = m                           # home -> where the program built it
                self.scene[name] = mi.load_dict({"type": "scene", "m": {"type": "ply", "filename": f,
                                                                       "face_normals": True}})

    def _cast(self, name, o, d, maxt):
        """rays in ``name``'s home frame: (hit, t, seen from behind)"""
        mi = _mitsuba()
        import drjit as dr
        ray = mi.Ray3f(mi.Point3f(*(mi.Float(np.ascontiguousarray(o[:, i], np.float32)) for i in range(3))),
                       mi.Vector3f(*(mi.Float(np.ascontiguousarray(d[:, i], np.float32)) for i in range(3))))
        ray.maxt = mi.Float(np.ascontiguousarray(maxt, np.float32))
        si = self.scene[name].ray_intersect(ray)
        hit = np.asarray(si.is_valid()).astype(bool)
        return hit, np.asarray(si.t), np.asarray(dr.dot(si.n, ray.d)) > 0

    def hits(self, moves=None, pairs=None, min_depth: float = 0.0):
        """{(a, b): depth mm} with each part moved by ``moves[name]`` (4x4, from where it was built; absent: as
        built). ``pairs(a, b)`` says which pairs to test (default: all whose boxes meet)."""
        moves = moves or {}
        world = {n: np.asarray(moves.get(n, np.eye(4)), float) @ self.base[n] for n in self.mesh}
        pts = {n: self.mesh[n][0] @ world[n][:3, :3].T + world[n][:3, 3] for n in self.mesh}
        box = {n: (p.min(axis=0), p.max(axis=0)) for n, p in pts.items()}
        ends = {}                                         # each part's edges in the world, once a pose (when asked for)

        def edges(n):
            if n not in ends:
                a, b = pts[n][self.mesh[n][1][:, 0]], pts[n][self.mesh[n][1][:, 1]]
                ends[n] = (a, b, np.minimum(a, b), np.maximum(a, b))
            return ends[n]
        names = sorted(self.mesh)
        deep = {}
        for y in names:                                   # every part that may reach into y, in one batch of rays
            xs = [x for x in names if x != y and not ((box[x][0] > box[y][1]).any() or (box[y][0] > box[x][1]).any())
                  and (pairs is None or pairs(*sorted((x, y))))]
            if not xs:
                continue
            inv = np.linalg.inv(world[y])
            home = lambda p: p @ inv[:3, :3].T + inv[:3, 3]            # into y's own frame
            vs, own, es = [], [], {}
            for i, x in enumerate(xs):                    # only what is in y's box (in the world, before any transform)
                m = ((pts[x] >= box[y][0]) & (pts[x] <= box[y][1])).all(axis=1)
                vs.append(home(pts[x][m]))
                own.append(np.full(int(m.sum()), i))
            v, own = np.vstack(vs), np.concatenate(own)
            found = set()
            if len(v):                                    # vertices inside y (seen from behind along most of the six
                n = len(v)                                # axes: one grazing ray does not decide), and how deep
                hit, t, back = self._cast(y, np.tile(v, (6, 1)), np.repeat(_AXES, n, axis=0), np.full(6 * n, 1e9))
                inside = (hit & back).reshape(6, n).sum(axis=0) >= 5
                dmin = np.where(hit, t, np.inf).reshape(6, n).min(axis=0)
                for i in np.unique(own[inside]):
                    k = tuple(sorted((xs[i], y)))
                    deep[k] = max(deep.get(k, 0.0), float(dmin[inside & (own == i)].max()))
                    found.add(i)
            for i, x in enumerate(xs):                    # the rest: does an edge of theirs cross a face of y?
                if i not in found:
                    a, b, emin, emax = edges(x)
                    m = (emax >= box[y][0]).all(axis=1) & (emin <= box[y][1]).all(axis=1)
                    if m.any():
                        es[i] = (home(a[m]), home(b[m]))
            rest = list(es)
            if rest:
                p0, p1 = np.vstack([es[i][0] for i in rest]), np.vstack([es[i][1] for i in rest])
                eo = np.concatenate([np.full(len(es[i][0]), i) for i in rest])
                ln = np.linalg.norm(p1 - p0, axis=1)
                ok = ln > 1e-9
                hit = self._cast(y, p0[ok], (p1[ok] - p0[ok]) / ln[ok][:, None], ln[ok])[0]
                for i in np.unique(eo[ok][hit]):
                    k = tuple(sorted((xs[i], y)))
                    deep[k] = max(deep.get(k, 0.0), 0.05)
        return {k: v for k, v in deep.items() if v > min_depth}
