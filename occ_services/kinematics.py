"""
Joint sweep check for assemblies with moving parts.

A program may declare

    JOINTS = [
        {"part": "lid", "about": "pin", "range": [0, 110]},             # hinge: axis shared with the pin
        {"part": "forearm", "about": "elbow_pin", "range": [-60, 60], "carry": []},
        {"part": "arm", "axis": [[0, 0, 40], [1, 0, 0]], "range": [-30, 30]},   # explicit axis
    ]

and the runner rotates each moving part (plus anything in ``carry``) through
the range and reports the first angle where it collides with a part that
does not move with it. The pivot axis is found as the cylinder axis shared by
the moving part and its ``about`` part (the pin bore), unless given.
"""

from __future__ import annotations

import math
import time
from typing import Dict, List, Optional, Tuple

import numpy as np


def _axes(shape) -> List[Tuple[np.ndarray, np.ndarray]]:
    from build123d import GeomType
    out = []
    for f in shape.faces():
        if f.geom_type != GeomType.CYLINDER:
            continue
        try:
            ax = f.axis_of_rotation
            d = np.array([ax.direction.X, ax.direction.Y, ax.direction.Z], dtype=float)
            d /= np.linalg.norm(d)
            p = np.array([ax.position.X, ax.position.Y, ax.position.Z], dtype=float)
            q = p - d * float(p @ d)              # foot point: canonical per line
            out.append((d, q))
        except Exception:
            continue
    return out


def shared_axis(a, b, tol: float = 0.2) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    for u, q in _axes(a):
        for v, r in _axes(b):
            if abs(abs(float(u @ v)) - 1) < 1e-3 and np.linalg.norm(q - r) < tol:
                return u, q
    return None


def _overlap(a, b) -> float:
    ba, bb = a.bounding_box(), b.bounding_box()
    if (ba.max.X < bb.min.X or bb.max.X < ba.min.X or ba.max.Y < bb.min.Y or bb.max.Y < ba.min.Y
            or ba.max.Z < bb.min.Z or bb.max.Z < ba.min.Z):
        return 0.0
    try:
        common = a & b
        return float(sum(s.volume for s in common.solids())) if common is not None else 0.0
    except Exception:
        return 0.0


_MESH_CACHE: Dict[tuple, object] = {}
_MESH_CACHE_MAX = 1024


def _manifold(shape, tol: float = 0.05):
    """Tessellated manifold3d solid for fast booleans (None if the mesh is not manifold). Cached by a geometry
    fingerprint: tessellation is most of the cost of the sweep, access, interference and MOTION checks, which mesh
    the same parts again and again (MOTION re-runs the program, but only the moving parts change). Manifolds are
    immutable, so sharing them is safe."""
    try:
        from pcad import geom_key
        k = (geom_key(shape), tol)
    except Exception:
        return _manifold_uncached(shape, tol)
    if k in _MESH_CACHE:
        return _MESH_CACHE[k]
    mf = _placed(shape, tol)
    if mf is _MISS:
        mf = _manifold_disk(shape, tol)
    if len(_MESH_CACHE) >= _MESH_CACHE_MAX:
        _MESH_CACHE.pop(next(iter(_MESH_CACHE)))
    _MESH_CACHE[k] = mf
    return mf


MEMO_ON = [False]            # occ_runner's boolean memo answers while this is set (a program running)
MEMO_STATS = {"hits": 0, "misses": 0}       # booleans the memo answered / had to run

_MISS = object()
MESH_STATS = {"placed_hits": 0, "placed_misses": 0}


def _placed(shape, tol: float):
    """A part that is a placed copy of a solid already meshed (a leg rotated to the next MOTION pose: the program
    re-runs, its booleans come back from the memo, only the placement differs) reuses that mesh, moved. MOTION was
    two-thirds of the dog's round, and a third of that was meshing the same leg links again in every pose (Nov 11
    profile). Returns _MISS when the shape has no placement or the placement is not a rigid, unmirrored move."""
    try:
        from OCP.TopLoc import TopLoc_Location
        from pcad import geom_key
        w = shape.wrapped if hasattr(shape, "wrapped") else shape
        loc = w.Location()
        if loc.IsIdentity():
            return _MISS
        t = loc.Transformation()
        m = np.array([[t.Value(i, j) for j in range(1, 5)] for i in range(1, 4)], dtype=float)
        if abs(t.ScaleFactor() - 1.0) > 1e-9 or np.linalg.det(m[:, :3]) < 0.999999:
            return _MISS
        import build123d as bd
        bare = bd.Shape.cast(w.Located(TopLoc_Location()))
        k0 = (geom_key(bare), tol)
        if k0 in _MESH_CACHE:
            MESH_STATS["placed_hits"] += 1
            base = _MESH_CACHE[k0]
        else:
            MESH_STATS["placed_misses"] += 1
            base = _manifold_disk(bare, tol)
            _MESH_CACHE[k0] = base
        return None if base is None else base.transform(m)
    except Exception:
        return _MISS


def _manifold_disk(shape, tol: float):
    """_manifold_uncached through the incremental disk cache (occ_services/incr_cache.py): a part meshed by an
    earlier build (or design) with the same geometry comes back as the same mesh, read in milliseconds"""
    try:
        try:
            import incr_cache as ic
        except ImportError:
            from occ_services import incr_cache as ic
        if not ic.enabled():
            raise ImportError
        k = ic.mesh_key(shape, tol)
    except Exception:
        return _manifold_uncached(shape, tol)
    if k is not None:
        hit, mf = ic.get_manifold(k)
        if hit:
            return mf
    import time as _t
    t0 = _t.perf_counter()
    mf = _manifold_uncached(shape, tol)
    if k is not None:
        ic.put_manifold(k, mf, _t.perf_counter() - t0)
    return mf


def _manifold_uncached(shape, tol: float = 0.05):
    try:
        import manifold3d
        import trimesh
        try:                                              # (build123d's triangles as arrays, ~4x faster to read)
            from fastmesh import tessellate as _tess
        except ImportError:
            from .fastmesh import tessellate as _tess
        v, t = _tess(shape, tol, 0.3)
        m = trimesh.Trimesh(v, t, process=True)
        m.merge_vertices(digits_vertex=6)
        keep = m.copy() if m.is_watertight else None
        m.update_faces(m.nondegenerate_faces())
        if keep is not None and not m.is_watertight:      # (Oct 15: dropping the degenerate slivers of a leg liner
            m = keep                                      #  opened it into 10 pieces: manifold3d refused it, and the
        #                                                    part fell to hours of exact checks)
        try:                                              # build123d's tessellate() drops faces on some lofted skins
            want = float(shape.volume)                    # (a helmet crown's mesh came out 15 % small, so a foam pad
        except Exception:                                 # fitted 0.25 mm inside it read as 3 cm3 of overlap): mesh it
            want = 0.0                                    # again face by face (reference.match.mesh) and stitch it
        mk = lambda mm: manifold3d.Manifold(manifold3d.Mesh(vert_properties=np.asarray(mm.vertices, dtype=np.float32),
                                                            tri_verts=np.asarray(mm.faces, dtype=np.uint32)))
        ok = lambda mf_: mf_.status() == manifold3d.Error.NoError and not mf_.is_empty()
        # a mesh short of the B-rep's volume by more than its chords can explain is a dropped face (a lofted
        # skin): meshed again face by face. A chordal mesh is short by up to its deflection over the whole skin
        # (area x tol), which on a thin round part is most of it: a 1.4 mm spring wire's torus turns were 1.5 %
        # short at 0.05 mm, failed the 0.3 % rule, and came back from the remesh as 2.4 million triangles and
        # 2 GB in every pose (the desk lamp, Dec 5)
        try:
            skin = float(shape.area) * tol
        except Exception:
            skin = 0.0
        if want > 0 and abs(abs(m.volume) - want) > 0.003 * want + skin:
            r = _remesh(shape, tol)
            if r is not None:
                mf = mk(r)
                if ok(mf):
                    return mf
            # (Oct 15: the face-by-face remesh of a leg liner was not manifold, and the part was dropped from every
            #  mesh check - its exact fallback then took hours. The first mesh, watertight but 2.5 % short, is kept)
        mf = mk(m)
        if ok(mf):
            return mf
        return _per_solid(shape, tol, mk, ok)
    except Exception:                                 # (the whole shape would not mesh: solid by solid)
        try:
            import manifold3d
            mk = lambda mm: manifold3d.Manifold(manifold3d.Mesh(
                vert_properties=np.asarray(mm.vertices, dtype=np.float32), tri_verts=np.asarray(mm.faces, dtype=np.uint32)))
            ok = lambda mf_: mf_.status() == manifold3d.Error.NoError and not mf_.is_empty()
            return _per_solid(shape, tol, mk, ok)
        except Exception:
            return None


ENVELOPES: set = set()        # shapes whose collision mesh is only an envelope (a hull of a solid OCCT cannot mesh)


def _envelope_file():
    import os
    from pathlib import Path
    d = Path(os.environ.get("PROMETHEUS_CACHE", str(Path.home() / ".cache" / "prometheus")))
    d.mkdir(parents=True, exist_ok=True)
    return d / "mesh_envelopes.txt"                 # (beside the mesh cache: a cached hull is still a hull)


def _load_envelopes():
    if not ENVELOPES:
        try:
            ENVELOPES.update(x for x in _envelope_file().read_text().split() if x)
        except OSError:
            pass


def _mark_envelope(shape):
    try:
        from OCP.TopLoc import TopLoc_Location
        import build123d as bd
        from pcad import geom_key
        w = shape.wrapped if hasattr(shape, "wrapped") else shape
        k = str(geom_key(bd.Shape.cast(w.Located(TopLoc_Location()))))
        _load_envelopes()
        if k not in ENVELOPES:
            ENVELOPES.add(k)
            with open(_envelope_file(), "a") as f:
                f.write(k + "\n")
    except Exception:
        pass


def is_envelope(shape) -> bool:
    """is this part's collision mesh only an envelope (its overlaps want the exact B-rep)?"""
    _load_envelopes()
    if not ENVELOPES or shape is None:
        return False
    try:
        from OCP.TopLoc import TopLoc_Location
        import build123d as bd
        from pcad import geom_key
        w = shape.wrapped if hasattr(shape, "wrapped") else shape
        return str(geom_key(bd.Shape.cast(w.Located(TopLoc_Location())))) in ENVELOPES
    except Exception:
        return False


def _flat_face(f, step: float = 0.5):
    """a planar face's triangles from its outline (its wires sampled, triangulated in its plane): for the faces OCCT
    refuses to mesh (two on Damiao's J4340). None if it is not flat or the outline will not make a polygon."""
    try:
        import trimesh
        from shapely.geometry import Polygon
        if f.geom_type.name != "PLANE":
            return None
        o = f.center()
        n = f.normal_at(o)
        u = (n.cross((1, 0, 0)) if abs(n.X) < 0.9 else n.cross((0, 1, 0))).normalized()
        w = n.cross(u)

        def ring(wire):
            pts = []
            for e in wire.order_edges():
                k = max(2, int(e.length / step))
                pts += [e.position_at(i / k) for i in range(k)]
            return [((p - o).dot(u), (p - o).dot(w)) for p in pts]
        poly = Polygon(ring(f.outer_wire()), [ring(h) for h in f.inner_wires()]).buffer(0)
        if poly.is_empty or poly.geom_type != "Polygon":
            return None
        v2, tri = trimesh.creation.triangulate_polygon(poly)
        v3 = [(o.X + a * u.X + b * w.X, o.Y + a * u.Y + b * w.Y, o.Z + a * u.Z + b * w.Z) for a, b in v2]
        return v3, [tuple(int(i) for i in t_) for t_ in tri]
    except Exception:
        return None


def _per_solid(shape, tol, mk, ok):
    """the last resort before exact geometry (hours a sweep): each solid meshed alone, a closed one kept as it is,
    one that will not close replaced by its convex hull, the lot joined. A maker's model is a compound of many
    solids and one bad one (Damiao's J4310: two rings OCCT calls invalid) sent all seven motors of an arm to exact
    geometry - its motion check 383 s (Dec 9). A hull is a little proud of the bad solid: safe for clearances."""
    try:
        import manifold3d
        import trimesh
        try:
            from fastmesh import tessellate as _tess
        except ImportError:
            from .fastmesh import tessellate as _tess
        solids = shape.solids()
        if len(solids) < 1:
            return None
        parts = []
        for so in solids:
            mf = None
            try:
                v, t = _tess(so, tol, 0.3)
            except Exception:                         # (faces fastmesh cannot read: each face on its own)
                vs, ts, n0 = [], [], 0
                for f in so.faces():
                    try:
                        vv, tt = f.tessellate(tol, 0.3)
                    except Exception:
                        got = _flat_face(f)           # (a flat face OCCT will not mesh: from its outline)
                        if got is None:
                            continue
                        vs += got[0]
                        ts += [(a_ + n0, b_ + n0, c_ + n0) for a_, b_, c_ in got[1]]
                        n0 += len(got[0])
                        continue
                    vs += [(p_.X, p_.Y, p_.Z) for p_ in vv]
                    ts += [(a_ + n0, b_ + n0, c_ + n0) for a_, b_, c_ in tt]
                    n0 += len(vv)
                v, t = vs, ts
            if len(t):                                # (manifold3d's own merge closes the seams OCCT leaves between
                try:                                  #  faces - a vendor model's solids stay themselves, bores and
                    mesh = manifold3d.Mesh(vert_properties=np.asarray(v, dtype=np.float32),   # tapped holes kept)
                                           tri_verts=np.asarray(t, dtype=np.uint32))
                    mesh.merge()
                    mf = manifold3d.Manifold(mesh)
                    if not ok(mf):                    # (faces OCCT could not triangulate leave holes: filled)
                        tm = trimesh.Trimesh(v, t, process=True)
                        tm.merge_vertices(digits_vertex=4)
                        trimesh.repair.fill_holes(tm)
                        mesh = manifold3d.Mesh(vert_properties=np.asarray(tm.vertices, dtype=np.float32),
                                               tri_verts=np.asarray(tm.faces, dtype=np.uint32))
                        mesh.merge()
                        mf = manifold3d.Manifold(mesh)
                except Exception:
                    mf = None
            if (mf is None or not ok(mf)) and len(v) >= 4:   # (the last resort: its convex hull - proud, but safe
                mf = mk(trimesh.PointCloud(v).convex_hull)   #  for clearances; its overlaps rechecked exactly)
                _mark_envelope(shape)
            if mf is not None and ok(mf):
                parts.append(mf)
        if not parts:
            return None
        out = manifold3d.Manifold.batch_boolean(parts, manifold3d.OpType.Add) if len(parts) > 1 else parts[0]
        return out if ok(out) else None
    except Exception:
        return None


def _remesh(shape, tol: float):
    """the shape meshed by OpenCASCADE directly, every face checked (cad_bench.reference.match.mesh), its faces'
    seams stitched; None unless it comes out closed with the B-rep's volume"""
    try:
        import os
        import sys
        here = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
        if here not in sys.path:
            sys.path.insert(0, here)
        from cad_bench.reference.match import mesh as _ref_mesh
        m = _ref_mesh(shape, max(tol, 0.02), 0.1)
        m.merge_vertices(digits_vertex=4)
        m.update_faces(m.nondegenerate_faces())
        m.remove_unreferenced_vertices()
        want = float(shape.volume)
        if m.is_watertight and abs(abs(m.volume) - want) <= 0.003 * want:
            if m.volume < 0:
                m.invert()
            return m
    except Exception:
        pass
    return None


def mesh_defect(shape, tol: float = 0.05) -> Optional[Dict]:
    """Where a part's tessellation is not closed: the open (boundary) edges' centre, extent and count, and the B-rep
    faces they belong to (type and centre), so 'does not tessellate to a closed mesh' can say where."""
    try:
        import trimesh
        try:                                              # (build123d's triangles as arrays, ~4x faster to read)
            from fastmesh import tessellate as _tess
        except ImportError:
            from .fastmesh import tessellate as _tess
        v, t = _tess(shape, tol, 0.3)
        m = trimesh.Trimesh(v, t, process=True)
        m.merge_vertices(digits_vertex=6)
        edges = m.edges_sorted
        uniq, counts = np.unique(edges, axis=0, return_counts=True)
        bad = uniq[counts != 2]
        if len(bad) == 0:
            return None
        pts = m.vertices[bad.ravel()]
        c = pts.mean(0)
        faces = []
        for f in shape.faces():
            try:
                if f.distance_to(__import__("build123d").Vector(*[float(x) for x in c])) < 2.0:
                    fc = f.center()
                    faces.append(f"{f.geom_type.name.lower()} face at ({fc.X:.1f}, {fc.Y:.1f}, {fc.Z:.1f})")
            except Exception:
                continue
        return {"open_edges": int(len(bad)), "at": [round(float(x), 1) for x in c],
                "extent": [round(float(x), 1) for x in np.ptp(pts, axis=0)], "faces": faces[:3]}
    except Exception:
        return None


def _rot_matrix(p: np.ndarray, d: np.ndarray, deg: float) -> np.ndarray:
    """3x4 affine matrix rotating by deg about the line through p with direction d."""
    d = d / np.linalg.norm(d)
    a = np.radians(deg)
    K = np.array([[0, -d[2], d[1]], [d[2], 0, -d[0]], [-d[1], d[0], 0]])
    R = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
    return np.hstack([R, (p - R @ p)[:, None]])


def _box_overlap(a, b, pad: float = 0.0) -> bool:
    (a0, a1), (b0, b1) = a, b
    return bool(np.all(a0 - pad <= b1) and np.all(b0 - pad <= a1))


def mesh_interference(parts: List[Tuple[str, object]], min_fraction: float = 0.0,
                      focus: Optional[set] = None, skip: Optional[set] = None,
                      unchecked: Optional[list] = None) -> List[Dict]:
    """Pairwise overlap volumes via manifold3d (fast, tessellation-accurate); for large assemblies. With ``focus``,
    only pairs with at least one focus part (a MOTION pose re-checks only the parts that moved); ``skip``: pairs
    (frozensets of two names) not to check (parts moving together: checked once, closed)."""
    mf = {n: _manifold(s) for n, s in parts}
    shapes = dict(parts)
    out = []
    names = [n for n, _ in parts]
    boxes = {n: (np.array(m.bounding_box()[:3]), np.array(m.bounding_box()[3:])) for n, m in mf.items() if m is not None}
    vols = {n: m.volume() for n, m in mf.items() if m is not None}
    # a part that will not mesh into a closed manifold (a spring's coil, a seam left open) is checked against its
    # neighbours with the exact B-rep instead (Oct 15: skipped silently, a torsion spring 210 mm3 into the wearer's
    # head never showed in the helmet's swing check)
    for n in names:
        if mf[n] is None:
            try:
                bb = shapes[n].bounding_box()
                boxes[n] = (np.array([bb.min.X, bb.min.Y, bb.min.Z]), np.array([bb.max.X, bb.max.Y, bb.max.Z]))
                vols[n] = float(shapes[n].volume)
            except Exception as e:                           # noqa: BLE001
                if unchecked is not None:                    # never silent: the part was in no pair
                    unchecked.append(f"{n!r} could not be measured ({type(e).__name__}: {e})"[:160])
                continue
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, b = names[i], names[j]
            if focus is not None and a not in focus and b not in focus:
                continue
            if skip and frozenset((a, b)) in skip:
                continue
            if a not in boxes or b not in boxes or not _box_overlap(boxes[a], boxes[b]):
                continue
            if mf[a] is None or mf[b] is None:
                try:
                    v = exact_common_volume(shapes[a], shapes[b])
                except Exception as e:                       # noqa: BLE001
                    if unchecked is not None:
                        unchecked.append(f"{a!r} / {b!r}: exact overlap failed ({type(e).__name__}: {e})"[:160])
                    continue
                if v > 1e-3:
                    f = v / (min(vols[a], vols[b]) or 1.0)
                    if f > min_fraction:
                        r = {"a": a, "b": b, "volume": float(v), "fraction": float(f), "thickness": 1.0, "exact": True}
                        # (a cross-check: the common and the cut must add up to the part. On a mirrored liner the
                        #  fuzzy common read 40 cm3 where the right side's twin read none: flagged, not believed)
                        try:
                            cut = shapes[a].cut(shapes[b])
                            vc = float(cut.volume) if cut is not None else 0.0
                            if abs(vols[a] - vc - v) > max(5.0, 0.05 * v):
                                r["unreliable"] = True
                        except Exception:                    # noqa: BLE001
                            r["unreliable"] = True
                        out.append(r)
                continue
            v, common, rk = None, None, (rel_key(shapes[a], shapes[b]) if not _NO_PAIR_CACHE else None)
            at_c = None                                    # where they overlap (a message named only the parts:
            if rk is not None and rk in _PAIR_OVERLAP:     # two cables crossing had to be found by hand)
                v, area_c = _PAIR_OVERLAP[rk][:2]          # (the same relative placement: the same overlap)
                if v > 1e-3:                               # (the cache keeps volume and area, not where: measure
                    bb = (mf[a] ^ mf[b]).bounding_box()    #  the place again for a pair that does overlap)
                    at_c = [round((bb[k] + bb[k + 3]) / 2, 1) for k in range(3)]
            else:
                common = mf[a] ^ mf[b]
                v = common.volume()
                area_c = common.surface_area() if v > 1e-3 else 0.0
                if v > 1e-3:
                    bb = common.bounding_box()
                    at_c = [round((bb[k] + bb[k + 3]) / 2, 1) for k in range(3)]
                if rk is not None:
                    if len(_PAIR_OVERLAP) > 50000:
                        _PAIR_OVERLAP.clear()
                    _PAIR_OVERLAP[rk] = (v, area_c)
            if v > 1e-3:
                f = v / (min(vols[a], vols[b]) or 1.0)
                if f > min_fraction:
                    # its mean thickness: an overlap only a chord's sag thick (two curved faces that touch, an
                    # overmould on its shell) is tessellation until the exact B-rep says otherwise (confirm_exact)
                    area = area_c
                    out.append({"a": a, "b": b, "volume": float(v), "fraction": float(f),
                                "thickness": float(2.0 * v / area) if area > 0 else 0.0,
                                **({"at": at_c} if at_c else {})})
    return out


THIN_LAYER_MM = 0.3          # a mesh overlap thinner than this on average is rechecked exactly, however large


MOTION_ABS_MM3 = 0.5         # an exact overlap above this in a MOTION pose is a collision, whatever the part sizes


def exact_common_volume(a, b, fuzzy: float = 0.01) -> float:
    """(through the incremental cache: the same two shapes' overlap from an earlier build is read back)"""
    try:
        try:
            import incr_cache as ic
        except ImportError:
            from occ_services import incr_cache as ic
    except Exception:
        return _exact_common_volume(a, b, fuzzy)
    return ic.memo_value("common_vol", lambda: _exact_common_volume(a, b, fuzzy), (a, b), float(fuzzy))


def _exact_common_volume(a, b, fuzzy: float = 0.01) -> float:
    """the exact B-rep overlap volume of two shapes, with a fuzzy tolerance (mm): parts cut flush to each other (a
    knuckle's leaf cut by the liner it is glued under) share faces, and once both are turned by a MOTION pose the plain
    boolean read 160-256 mm3 of overlap between them on some poses and 0 on others"""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    # solid by solid: a placed catalogue board (Pos(...) * board(...): a Compound carrying its own Location) came back
    # from one Common of the whole compounds as an empty result, no error, so its pins through the PCB read 0 mm3
    # while the same parts read from SolidCraft read 302 (the desk lamp's encoder, Dec 5)
    sa = a.solids() if hasattr(a, "solids") else [a]
    sb = b.solids() if hasattr(b, "solids") else [b]
    total = 0.0
    for x in sa or [a]:
        bx = x.bounding_box()
        for y in sb or [b]:
            by = y.bounding_box()
            if any(tuple(bx.min)[k] > tuple(by.max)[k] + fuzzy or tuple(by.min)[k] > tuple(bx.max)[k] + fuzzy
                   for k in range(3)):
                continue
            op = BRepAlgoAPI_Common()
            op.SetFuzzyValue(fuzzy)
            res = x._bool_op((x,), (y,), op)             # (build123d's own argument lists; it runs the op)
            if res is None:
                continue
            g = GProp_GProps()
            BRepGProp.VolumeProperties_s(res.wrapped, g)
            total += max(0.0, float(g.Mass()))
    return total


def soldered_leads_ok(found, shapes, joins):
    """a through-hole part's leads pass through the board they are soldered into: a catalogue part mounted by its pins
    ("mount": "pins": an encoder, a USB receptacle's pegs, a header) overlapping a part it is JOINed to as soldered /
    welded is that, up to the volume of its catalogue "pins" blocks (the leads, drawn as one lumped block). More than
    that is a real overlap and stays."""
    try:
        try:
            import boards as _b
        except ImportError:
            from occ_services import boards as _b
    except Exception:                                    # noqa: BLE001
        return found
    soldered = {frozenset((str(j[0]), str(j[1]))) for j in joins if isinstance(j, (list, tuple)) and len(j) > 2
                and any(w in str(j[2]).lower() for w in ("solder", "weld"))}
    if not soldered:
        return found

    def leads(name):
        lab = str(getattr(shapes.get(name), "label", "") or "")
        if not lab.startswith("board:"):
            return 0.0
        c = _b.CATALOG.get(lab.split(":")[1]) or {}
        if c.get("mount") != "pins":
            return 0.0
        return sum(abs((hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2])) for n, lo, hi in c.get("blocks") or []
                   if str(n).startswith(("pins", "pegs", "shield pegs", "terminals")))
    out = []
    for r in found:
        if frozenset((r.get("a"), r.get("b"))) in soldered:
            lv = max(leads(r.get("a")), leads(r.get("b")))
            if lv > 0 and float(r.get("volume", 0.0)) <= 1.05 * lv:
                continue
        out.append(r)
    return out


def confirm_exact(found: List[Dict], shapes: Dict[str, object], below: float = 25.0, frac: float = 0.02,
                  budget_s: float = 15.0, joined=None, clock=None, exact_for=None) -> List[Dict]:
    """Mesh overlaps that are small (under ``below`` mm3, or under ``frac`` of the smaller part) can be tessellation:
    a disc in a pocket with a 0.2 mm gap, a spigot 0.2 mm inside a spline-surfaced shell (chords of a curved surface
    cut the gap). Recheck those pairs with the exact B-rep intersection; drop the ones it finds empty, give the rest
    their exact volume. A large overlap is real at any tessellation, except between parts declared joined (JOINS:
    ``joined``, a set of frozenset name pairs): a glued leaf cut flush to a curved liner reads ~0.5 mm deep over its
    whole face on the mesh (784 mm3, 7 % of a hinge knuckle) and is exactly 0. Joined pairs are rechecked first,
    whatever their size. ``clock``: the clock the budget is on (this process's CPU by default; a MOTION pose passes its own,
    so a pose's result does not depend on how busy the machine is)."""
    clock = clock or time.process_time
    t0 = clock()
    joined = joined or set()
    is_j = lambda r: frozenset((r["a"], r["b"])) in joined
    out = []
    def threaded(r):                                   # (a screw in the part it threads into: threads are not
        a, b = r["a"], r["b"]                          #  modelled, so its engagement overlaps; up to half the
        sc = a if _is_fastener(a) else (b if _is_fastener(b) else None)   # screw's volume is that, not a clash -
        if sc is None or (_is_fastener(a) and _is_fastener(b)):           # one through a part with no clearance
            return False                                                   # hole overlaps far more; Dec 9: 110 of
        try:                                                               # the YAM arm's 115 were threads)
            return r["volume"] <= 0.5 * float(shapes[sc].volume)
        except Exception:
            return False
    found = [r for r in found if not threaded(r)]
    exact_for = exact_for or set()                     # (bought parts: a maker's file may only mesh as an envelope -
    env = lambda r: (r["a"] in exact_for or r["b"] in exact_for or is_envelope(shapes.get(r["a"]))   # its
                     or is_envelope(shapes.get(r["b"])))                                             #  overlaps rechecked exactly)
    for r in sorted(found, key=lambda r: not (is_j(r) or env(r))):
        thin = r.get("thickness", 1e9) < THIN_LAYER_MM
        j = is_j(r) or env(r)                          # (an envelope's overlap is rechecked exactly, as a joined pair)
        want = r["volume"] < below or r.get("fraction", 1.0) < frac or thin or j
        if want and clock() - t0 >= budget_s * (3 if (thin or j) else 1):
            # (out of time: say so; a mesh estimate of flush or close parts is often a false overlap)
            out.append({**r, "unconfirmed": True})
            continue
        if want:
            try:
                vol = exact_common_volume(shapes[r["a"]], shapes[r["b"]])
                if vol <= 1e-6:
                    continue
                r = {**r, "volume": vol, "fraction": r.get("fraction", 0.0) * vol / r["volume"], "exact": True}
            except Exception:
                pass
        out.append(r)
    return out


def _resolve_axis(j: Dict, by_name: Dict, names: List[str]):
    """(point, unit direction) of a revolute joint: explicit "axis", else the cylinder axis shared with "about"."""
    if j.get("axis"):
        (px, py, pz), (dx, dy, dz) = j["axis"]
        d = np.array([dx, dy, dz], dtype=float)
        return np.array([px, py, pz], dtype=float), d / np.linalg.norm(d)
    piv = by_name.get(j.get("about"))
    if piv is None:
        raise ValueError(f"pivot part {j.get('about')!r} not found (or pass 'axis')")
    for n in names:
        found = shared_axis(by_name[n], piv)
        if found:
            return found[1], found[0]
    raise ValueError(f"no cylinder axis shared by {names[0]!r} and {j.get('about')!r} (give the bore/pin a common axis or pass 'axis')")


def _motion_matrix(kind: str, p, d, amount: float) -> np.ndarray:
    if kind == "slide":
        return np.hstack([np.eye(3), (np.asarray(d, dtype=float) * amount)[:, None]])
    return _rot_matrix(p, d, amount)


def _apply_brep(shape, M: np.ndarray):
    """Rigid 3x4 transform of a B-rep (fallback when a part does not mesh). A gp_Trsf set from the rotation and
    translation; transform_shape(Matrix) goes through gp_GTrsf, which rejects float-noise 'non-orthogonal' input."""
    from build123d import Location
    from OCP.gp import gp_Trsf
    from OCP.TopLoc import TopLoc_Location
    t = gp_Trsf()
    t.SetValues(*[float(x) for x in np.asarray(M, dtype=float).ravel()])
    return shape.moved(Location(TopLoc_Location(t)))


def sweep_joints(parts: List[Tuple[str, object]], joints, budget_s: float = 40.0,
                 tol_fraction: float = 0.003, focus: Optional[set] = None, fine: bool = True) -> List[Dict]:
    """Sweep each declared joint through its range and report the first collision.

    Joint keys: "part" (name or list) + "carry" (parts moving rigidly with it); "type": "revolute"
    (default; "axis" [[x,y,z],[dx,dy,dz]] or "about": pivot part) or "slide" ("direction": [dx,dy,dz],
    range in mm); "coupled": [{"part": name|[names], "slide": [dx,dy,dz]} | {"part": ..., "rotate": k,
    "axis": [...]}] for parts driven in proportion (per degree or per mm), e.g. racks on a pinion.
    Collisions are checked between moving and static parts and between parts that move differently
    (only those involving a ``focus`` part when given: the feature audit asks about one plugged part).
    """
    t0 = time.process_time()
    by_name = {n: s for n, s in parts}
    report = []
    mfs: Dict[str, object] = {}

    def mf(n):
        if n not in mfs:
            mfs[n] = _manifold(by_name[n], tol=0.01 if n in fine else 0.05)
        return mfs[n]

    fine = set()
    for j in joints or []:
        for c in j.get("coupled") or []:
            cp = c.get("part")
            fine |= set([cp] if isinstance(cp, str) else (cp or []))
            fine |= set([j.get("part")] if isinstance(j.get("part"), str) else (j.get("part") or []))

    for j in joints or []:
        label = str(j.get("part"))
        if time.process_time() - t0 > budget_s:
            report.append({"joint": label, "error": "time budget exhausted (STUDIO_MOTION_BUDGET_S, CPU seconds of the sweep): the poses from here on are unchecked: raise it or use fewer steps"})
            break
        names = j.get("part")
        names = [names] if isinstance(names, str) else list(names or [])
        kind = j.get("type", "revolute")
        groups = []   # (set of part names, function amount -> 3x4 matrix)
        try:
            if kind == "slide":
                d = np.asarray(j.get("direction", [1, 0, 0]), dtype=float)
                d = d / np.linalg.norm(d)
                p = np.zeros(3)
            else:
                p, d = _resolve_axis(j, by_name, names)
            groups.append((set(names) | set(j.get("carry") or []), (lambda u, p=p, d=d: _motion_matrix(kind, p, d, u))))
            for c in j.get("coupled") or []:
                cn = c.get("part")
                cn = set([cn] if isinstance(cn, str) else (cn or [])) | set(c.get("carry") or [])
                if "slide" in c:
                    v = np.asarray(c["slide"], dtype=float)
                    groups.append((cn, (lambda u, v=v: np.hstack([np.eye(3), (v * u)[:, None]]))))
                else:
                    cp_, cd_ = _resolve_axis(c, by_name, sorted(cn))
                    k = float(c.get("rotate", 1.0))
                    groups.append((cn, (lambda u, cp_=cp_, cd_=cd_, k=k: _rot_matrix(cp_, cd_, k * u))))
        except ValueError as e:
            report.append({"joint": names[0] if names else label, "error": str(e)})
            continue
        moving_all = set().union(*[g[0] for g in groups])
        missing = sorted(n for n in moving_all if n not in by_name)
        if missing or not names:
            report.append({"joint": label, "error": f"unknown part name(s) {missing}; use keys of `parts`"})
            continue
        static = [n for n, _ in parts if n not in moving_all]
        a0, a1 = [float(x) for x in j.get("range", [0, 90])]
        # sample outward from the modelled pose (0) in steps of at most 10 deg / 5 mm, so the first hit found is
        # the one nearest the rest pose and small ranges between samples cannot hide a collision
        max_step = 5.0 if kind == "slide" else 10.0
        coarse_step = max_step
        if kind != "slide":
            # adaptive: no moving point travels more than 2.5 mm between samples (a 10 deg step on a 100 mm arm moves
            # its tip 17 mm, enough to jump a thin collision); the reach is bounded by the moving parts' boxes
            try:
                reach = 0.0
                for n in groups[0][0]:
                    if n not in by_name:
                        continue
                    m_ = mf(n)                     # the cached mesh's box: an exact B-rep box costs ~20 ms a part
                    if m_ is not None:
                        b6 = m_.bounding_box()
                        lo_, hi_ = b6[:3], b6[3:]
                    else:
                        bb = by_name[n].bounding_box(optimal=False)
                        lo_, hi_ = (bb.min.X, bb.min.Y, bb.min.Z), (bb.max.X, bb.max.Y, bb.max.Z)
                    for cx in (lo_[0], hi_[0]):
                        for cy in (lo_[1], hi_[1]):
                            for cz in (lo_[2], hi_[2]):
                                v = np.array([cx, cy, cz]) - p
                                reach = max(reach, float(np.linalg.norm(v - np.dot(v, d) * d)))
                if reach > 1.0:
                    max_step = min(max_step, max(1.0, math.degrees(2.5 / reach)))
            except Exception:
                pass
        def ordered(n_steps):
            grid = [a0 + (a1 - a0) * k / n_steps for k in range(n_steps + 1)]
            return sorted([a for a in grid if a > 1e-9]) + sorted([a for a in grid if a < -1e-9], reverse=True)
        n_min = 6 if not j.get("coupled") else 10
        steps = int(j.get("steps", max(n_min, math.ceil(abs(a1 - a0) / coarse_step))))
        amounts = ordered(min(steps, 48)) or [a1]          # coarse pass over the whole range first (always completes)
        fine_steps = int(j.get("steps", max(n_min, math.ceil(abs(a1 - a0) / max_step))))
        seen = {round(a, 6) for a in amounts}
        fine_s = [a for a in ordered(min(fine_steps, 120)) if round(a, 6) not in seen] if fine and fine_steps > steps else []
        use_mesh = all(mf(n) is not None for n, _ in parts)
        vols = {n: (mf(n).volume() if use_mesh else float(sum(x.volume for x in by_name[n].solids()))) or 1.0 for n, _ in parts}

        _rest_box = {}

        def _box_of(n, M=None):
            """the part's mesh box at rest, or the box of its 8 corners moved by M: a superset of the moved mesh's box
            without transforming every vertex (bounding_box() on a transformed manifold forces the whole transform:
            most of a sweep's time; research session, 2.0-2.3x, the same first hits)"""
            if n not in _rest_box:
                b6 = mf(n).bounding_box()
                _rest_box[n] = (np.array(b6[:3], dtype=float), np.array(b6[3:], dtype=float))
            lo, hi = _rest_box[n]
            if M is None:
                return lo, hi
            C = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
            C = C @ M[:, :3].T + M[:, 3]
            return C.min(axis=0), C.max(axis=0)

        def collide(u):
            placed = {}
            gid = {}
            mats = {}
            for gi, (gnames, fn) in enumerate(groups):
                M = fn(u)
                for n in gnames:
                    mats[n] = M
                    placed[n] = None if use_mesh else _apply_brep(by_name[n], M)    # meshes: moved only when needed
                    gid[n] = gi
            moved_mesh = {}

            def mesh_at(n):
                if n not in moved_mesh:
                    moved_mesh[n] = mf(n).transform(mats[n])
                return moved_mesh[n]
            others = [(sn, mf(sn) if use_mesh else by_name[sn]) for sn in static]
            for n in placed:
                shp = placed[n]
                cands = others + [(m, placed[m]) for m in placed if gid[m] != gid[n] and m > n]
                for sn, ss in cands:
                    if focus is not None and n not in focus and sn not in focus:
                        continue                     # only collisions involving the focus parts are wanted
                    if use_mesh:
                        if not _box_overlap(_box_of(n, mats[n]), _box_of(sn, mats.get(sn))):
                            continue
                        v = (mesh_at(n) ^ (mesh_at(sn) if sn in mats else ss)).volume()
                    else:
                        v = _overlap(shp, ss)
                    if v > tol_fraction * min(vols[n], vols[sn]):
                        return {"angle": round(u, 2), "part": n, "with": sn, "volume": round(v, 2)}
            return None

        hit = None
        clear = []
        t_joint = time.process_time()
        per_joint = budget_s / max(1, len(joints))
        fine_partial = False
        n_coarse = len(amounts)
        sides = {}                                     # (both directions swept: a hit on one no longer hid the other's,
        for i_u, u in enumerate(amounts + fine_s):     #  a round each to find, Dec 8)
            if i_u >= n_coarse and time.process_time() - t_joint > per_joint:
                fine_partial = True                    # the coarse pass is complete; the fine samples ran out of time
                break
            if (u > 0) in sides:
                continue
            hit = collide(u)
            if hit:
                # bisect back toward the rest pose for the largest clear value on this side
                good = 0.0 if a0 <= 0 <= a1 else None
                prev = [a for a in clear if (a > 0) == (u > 0) and abs(a) < abs(u)]
                good = max(prev, key=abs) if prev else good
                if good is not None:
                    bad = u
                    for _ in range(5):
                        mid = (good + bad) / 2
                        if collide(mid):
                            bad = mid
                        else:
                            good = mid
                    hit["clear_to"] = round(good, 1)
                sides[u > 0] = hit
                continue
            clear.append(u)
            if time.process_time() - t0 > budget_s:
                break
        found = list(sides.values())
        hit = found[0] if found else None
        entry = {"joint": names[0], "type": kind, "range": [a0, a1], "ok": hit is None, "moving": sorted(set(groups[0][0])),
                 "samples": len(clear) + len(found)}
        if len(found) > 1:
            entry["also"] = found[1]                   # (the other direction's first hit)
        if hit is None and use_mesh and focus is None and time.process_time() - t0 < budget_s:
            mc = _min_clearance(groups, static, mf, amounts, deadline=min(t0 + budget_s, time.process_time() + CLEARANCE_BUDGET_S))
            if mc:
                entry["min_clearance"] = mc
        if fine_partial and hit is None:
            entry["fine_partial"] = True
        if kind == "slide":
            entry["direction"] = [round(float(x), 6) for x in d]
        else:
            entry["axis"] = [[round(float(x), 4) for x in p], [round(float(x), 6) for x in d]]
        if j.get("coupled"):
            cs = []
            for c, g in zip(j.get("coupled"), groups[1:]):
                spec = {"moving": sorted(g[0])}
                if "slide" in c:
                    spec["slide"] = [float(x) for x in c["slide"]]
                else:
                    cp_, cd_ = _resolve_axis(c, by_name, sorted(g[0]))
                    spec["axis"] = [[round(float(x), 4) for x in cp_], [round(float(x), 6) for x in cd_]]
                    spec["rotate"] = float(c.get("rotate", 1.0))
                cs.append(spec)
            entry["coupled"] = cs
        if hit:
            entry.update(hit)
        report.append(entry)
    return report


CLEARANCE_BUDGET_S = 6.0
CLEARANCE_SEARCH = 2.0       # mm: gaps wider than this are not reported
CONTACT_GAP = 0.6            # mm: pairs this close at the modelled pose are a fit (pin in bore, running face), not a pass


def _min_clearance(groups, static, mf, amounts, deadline: float) -> Optional[Dict]:
    """The closest a moving part passes another part over a joint's sweep (the coarse samples): {"mm", "at", "part",
    "with"} (+ "stop": the contact at a range end, the joint's end stop), only for pairs that are clear at the modelled pose (fits and running faces are designed contact) and pass
    within CLEARANCE_SEARCH mm. A sweep can be collision-free and still pass 0.1 mm from a wall: that rubs once printed."""
    gid = {n: gi for gi, (gnames, _) in enumerate(groups) for n in gnames}
    pairs = []
    for n in gid:
        for sn in list(static) + [m for m in gid if gid[m] != gid[n] and m > n]:
            a, b = mf(n), mf(sn)
            if a is None or b is None:
                continue
            ba, bb = a.bounding_box(), b.bounding_box()
            if any(ba[k] > bb[k + 3] + 60 or bb[k] > ba[k + 3] + 60 for k in range(3)):
                continue                                # far apart: a sweep this size cannot bring them close
            if a.min_gap(b, CONTACT_GAP) < CONTACT_GAP:
                continue                                # in contact at rest: a fit, not a pass
            pairs.append((n, sn))
    best, stop = None, None
    ends = (min(amounts), max(amounts)) if amounts else ()
    for u in amounts:
        if time.process_time() > deadline:
            break
        placed = {}
        for gnames, fn in groups:
            M = fn(u)
            for n in gnames:
                placed[n] = mf(n).transform(M)
        for n, sn in pairs:
            a = placed[n]
            b = placed.get(sn, mf(sn))
            ba, bb = a.bounding_box(), b.bounding_box()
            if any(ba[k] > bb[k + 3] + CLEARANCE_SEARCH or bb[k] > ba[k + 3] + CLEARANCE_SEARCH for k in range(3)):
                continue
            g = a.min_gap(b, CLEARANCE_SEARCH)
            if g >= CLEARANCE_SEARCH:
                continue
            row = {"mm": round(float(g), 2), "at": round(float(u), 1), "part": n, "with": sn}
            if any(abs(u - e) < 1e-9 for e in ends) and g < CONTACT_GAP:
                if stop is None or g < stop["mm"]:     # touching at the end of the range: the designed stop
                    stop = row
            elif best is None or g < best["mm"]:
                best = row
    if stop is not None:
        best = {**(best or {}), "stop": stop}
    return best


def floating_parts(parts: List[Tuple[str, object]], touch: float = 0.5, budget_s: float = 25.0) -> Optional[List[str]]:
    """Parts not connected (through a chain of contacts <= touch mm) to the largest group. 0.5 mm covers
    normal printed running/insertion clearances (0.3-0.5 mm).
    None if the time budget ran out before the graph was complete."""
    t0 = time.process_time()
    names = [n for n, _ in parts]
    boxes = {}
    for n, s in parts:
        b = s.bounding_box(optimal=False)                   # culling only: the fast (slightly loose) box will do
        boxes[n] = (np.array([b.min.X, b.min.Y, b.min.Z]), np.array([b.max.X, b.max.Y, b.max.Z]))
    parent = {n: n for n in names}

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    by = dict(parts)
    for i in range(len(names)):
        for k in range(i + 1, len(names)):
            a, b = names[i], names[k]
            if find(a) == find(b) or not _box_overlap(boxes[a], boxes[b], pad=touch):
                continue
            if time.process_time() - t0 > budget_s:
                return None
            try:
                # meshed gap (cached meshes, 0.05 mm tessellation) is ~50x faster than the exact B-rep distance
                ma, mb = _manifold(by[a]), _manifold(by[b])
                if ma is not None and mb is not None:
                    near = ma.min_gap(mb, touch + 0.2) <= touch + 0.05
                else:
                    near = by[a].distance_to(by[b]) <= touch
                if near:
                    parent[find(a)] = find(b)
            except Exception:
                continue
    comps: Dict[str, List[str]] = {}
    for n in names:
        comps.setdefault(find(n), []).append(n)
    main = max(comps.values(), key=len)
    return sorted(n for c in comps.values() if c is not main for n in c)


_SCREW_WORDS = ("screw", "bolt", "shcs", "bhcs", "fhcs")
_THIN_OK = ("wire", "cable", "lead", "label", "sticker", "film", "tape", "silk", "belt", "spring", "shim", "foil",
            "decal", "membrane", "gasket", "mesh", "fabric", "strap", "tie", "lens", "window", "glass")


def _screw_seat(sol, others) -> str:
    """what is wrong with how one screw sits, or "": its head half-buried in a part's edge (the rim round the head part
    solid, part air: a counterbore broken out through the side - the Microduck's yaw link, Dec 9), its head bearing
    on nothing, or bearing on the very part its thread is in (it clamps nothing to it). The head: the screw's widest
    cylindrical face; its axis points from the head to the tip."""
    import math as _m
    from build123d import Vector
    cyl = [f for f in sol.faces() if f.geom_type.name == "CYLINDER"]
    if len(cyl) < 2:
        return ""
    rad = lambda f: f.radius if hasattr(f, "radius") else 0.0
    try:
        head = max(cyl, key=rad)
        shank = min(cyl, key=rad)
        rh, rs = rad(head), rad(shank)
        ax = Vector(*head.axis_of_rotation.direction) if hasattr(head, "axis_of_rotation") else None
    except Exception:
        return ""
    if ax is None or rh <= rs + 0.2:
        return ""
    hc, sc = head.center(), shank.center()
    if (sc - hc).dot(ax) < 0:
        ax = -ax
    pos = Vector(*head.axis_of_rotation.position)    # (the head's centre on its axis: a cylindrical face's own
    o = pos + ax * (hc - pos).dot(ax)                #  centre() lies on its surface)
    hb = head.bounding_box()
    hl = max(abs((Vector(hb.max.X, hb.max.Y, hb.max.Z) - Vector(hb.min.X, hb.min.Y, hb.min.Z)).dot(ax)), 0.5)
    hl = min(hl, 2 * rh)
    u = ax.cross(Vector(1, 0, 0) if abs(ax.X) < 0.9 else Vector(0, 1, 0)).normalized()
    v = ax.cross(u)
    ring = lambda r, t: [o + ax * t + (u * _m.cos(k * _m.pi / 4) + v * _m.sin(k * _m.pi / 4)) * r for k in range(8)]
    inside = lambda pt: next((m for m, ob in others if _inside(ob, pt)), None)
    rim = [inside(p) for p in ring(rh + 0.6, 0.0)]
    n_in = sum(1 for m in rim if m)
    if 2 <= n_in <= 6:
        return "its head is half-buried in the edge of '" + next(m for m in rim if m) + "' (its seat breaks out " \
               "through the side): move the screw or the edge so the head sits on a face or fully in a counterbore"
    under = [inside(p) for p in ring((rh + rs) / 2, hl / 2 + 0.3)]
    clamped = max(set(m for m in under if m), key=lambda m: under.count(m), default=None)
    tip = max((f for f in cyl if rad(f) <= rs + 1e-6), key=lambda f: (f.center() - hc).dot(ax))
    tb = tip.bounding_box()
    far = max(((Vector(x, y, z) - hc).dot(ax) for x in (tb.min.X, tb.max.X) for y in (tb.min.Y, tb.max.Y)
               for z in (tb.min.Z, tb.max.Z)))
    held = inside(o + ax * (far - 0.8) + u * (rs * 0.98))
    if clamped is None:
        return "its head bears on nothing (no part under it)"
    if held is not None and clamped == held:
        return f"its head bears on '{clamped}', the part its thread is in: it clamps nothing to it"
    return ""


def join_claims(parts, joins, touch: float = 0.5) -> List[Dict]:
    """JOINS that name a fastener the model does not have: "screws" / "bolts" / "M3 x 8" with no screw part touching
    both parts, or a snap / clip / tab / latch with no part so named touching both (a claim is only true when it is
    modelled; Dec 9: the Microduck's bill claimed snap tabs that were never drawn, and touched the lid held by
    nothing)."""
    import re
    shapes = dict(parts)
    boxes = {}

    def box(n):
        if n not in boxes:
            b = shapes[n].bounding_box(optimal=False)
            boxes[n] = (np.array([b.min.X, b.min.Y, b.min.Z]), np.array([b.max.X, b.max.Y, b.max.Z]))
        return boxes[n]

    def touches(f, n):
        if not _box_overlap(box(f), box(n), pad=touch):
            return False
        try:
            mf, mn = _manifold(shapes[f]), _manifold(shapes[n])
            return mf is None or mn is None or mf.min_gap(mn, touch + 0.2) <= touch + 0.05
        except Exception:
            return True
    out = []
    for j in joins or []:
        if not isinstance(j, (list, tuple)) or len(j) < 3:
            continue
        a, b, how = str(j[0]), str(j[1]), str(j[2]).lower()
        if a not in shapes or b not in shapes:
            continue
        stated = bool(re.search(r"not model+ed|not drawn|not shown", how))   # ("M3 screws (not modelled)": a gap
        how = re.sub(r"\([^)]*\)", " ", how)         #  said is still a gap - Dec 9, the owner: "the screw point is
        #   ignored"; every YAM and OpenArm join said so and passed. Asides in brackets are not the claim otherwise)
        if re.search(r"tape|glue|bond|\bca\b|adhesive|epoxy|weld|solder|press[- ]fit|friction", how):
            continue                                  # (held by the material itself: nothing more to model)
        if re.search(r"\b(screw|bolt)|\bm\d(\.\d)?\b|\bm\d+\s*x", how):
            kind, words = "screws", _SCREW_WORDS
        elif re.search(r"snap|clip|\btab|latch|detent", how):
            kind, words = "a snap fit", ("tab", "clip", "latch", "snap", "detent")
        else:
            continue
        if not any(any(w in n.lower() for w in words) and touches(n, a) and touches(n, b) for n in shapes):
            out.append({"a": a, "b": b, "how": str(j[2]), "kind": kind, "stated": stated})
    return out


def _inside(shape, pt) -> bool:
    try:
        return bool(shape.is_inside(pt, 0.05))
    except Exception:
        return False


def loose_and_thin(parts: List[Tuple[str, object]], skip: Sequence[str] = (), touch: float = 0.5, min_t: float = 0.6,
                   budget_s: float = 15.0) -> Tuple[List[Dict], List[Dict]]:
    """(screws that clamp nothing, paper-thin parts). A screw clamps when it touches two things: the part under its
    head and the one its thread holds in (or a nut / insert); one standing on a post with nothing under its head
    touches one. A designed part (at most 3 solids, not in ``skip``, not a wire / belt / label...) whose solid is
    thinner on average than ``min_t`` mm (2 x volume / area) and over 8 mm across is a sheet, not a part: an open
    hood drawn as a skin. Each list stops when the budget runs out."""
    t0 = time.process_time()
    skip = set(skip)
    boxes = {}
    for n, s in parts:
        b = s.bounding_box(optimal=False)
        boxes[n] = (np.array([b.min.X, b.min.Y, b.min.Z]), np.array([b.max.X, b.max.Y, b.max.Z]))
    loose, thin = [], []
    for n, s in parts:
        low = n.lower()
        if not any(w in low for w in _SCREW_WORDS) or time.process_time() - t0 > budget_s:
            continue
        sols = list(s.solids())
        for i, sol in enumerate(sols):
            b = sol.bounding_box(optimal=False)
            box = (np.array([b.min.X, b.min.Y, b.min.Z]), np.array([b.max.X, b.max.Y, b.max.Z]))
            ms = _manifold(sol)
            hits = 0
            others = [(m, o) for m, o in parts if m != n and _box_overlap(box, boxes[m], pad=touch)]
            others += [(n, o) for k, o in enumerate(sols) if k != i]
            if ms is None:
                continue                            # (no mesh: unknown, not loose; exact distances can take minutes)
            for m, o in others:
                if time.process_time() - t0 > budget_s:
                    hits = 2                        # (out of time: not judged)
                    break
                try:
                    mo = _manifold(o)
                    near = mo is None or ms.min_gap(mo, touch + 0.2) <= touch + 0.05
                except Exception:
                    near = True
                if near:
                    hits += 1
                    if hits >= 2:
                        break
            if hits < 2:
                c = sol.center()
                loose.append({"part": n, "solid": i, "at": [round(c.X, 1), round(c.Y, 1), round(c.Z, 1)],
                              "touches": hits})
                continue
            why = _screw_seat(sol, [(m, o) for m, o in others if m != n and not any(w in m.lower()
                                                                                    for w in _SCREW_WORDS)])
            if why:
                c = sol.center()
                loose.append({"part": n, "solid": i, "at": [round(c.X, 1), round(c.Y, 1), round(c.Z, 1)],
                              "touches": hits, "why": why})
    for n, s in parts:
        low = n.lower()
        if n in skip or any(w in low for w in _THIN_OK) or time.process_time() - t0 > budget_s:
            continue
        sols = list(s.solids())
        if not sols or len(sols) > 3:
            continue
        for sol in sols:
            try:
                v, a = abs(sol.volume), sol.area
                b = sol.bounding_box(optimal=False)
            except Exception:
                continue
            if a <= 0 or max(b.size.X, b.size.Y, b.size.Z) < 8:
                continue
            if 2 * v / a < min_t:
                thin.append({"part": n, "thickness": round(2 * v / a, 2)})
                break
    return loose, thin


_NUM = r"-?\d+(?:\.\d*)?(?:[eE]-?\d+)?"


def set_param(code: str, name: str, value: float) -> str:
    """Replace a top-level `NAME = <number>` literal (first occurrence)."""
    import re
    pat = re.compile(rf"^({re.escape(name)}\s*=\s*){_NUM}", re.M)
    if not pat.search(code):
        raise ValueError(f"MOTION parameter {name!r} is not a top-level numeric literal")
    return pat.sub(lambda m: f"{m.group(1)}{value!r}", code, count=1)


MOTION_SECONDS: Dict[str, float] = {}      # CPU seconds per phase of the MOTION poses (all workers), for the summary


def _tick(phase: str, t: float, clock) -> float:
    now = clock()
    MOTION_SECONDS[phase] = MOTION_SECONDS.get(phase, 0.0) + now - t
    return now


def _pose_entry(code: str, motion: Dict, v: float, exec_fn, values, tol_fraction, base, pe_fn, gear_pairs,
                snap_pairs, pose_fn, joins, clock) -> Tuple[Dict, float, Optional[float]]:
    """One MOTION pose: (its entry, the CPU seconds it took, the CPU seconds spent before the near-miss gap or None
    when no gap was measured). The caller decides from the sweep's budget whether the gap is kept (see _assemble)."""
    name = motion.get("param")
    c0 = clock()
    t = c0
    try:                                   # the modelled pose is already built: reuse it
        parts = base[1] if base and abs(float(base[0]) - v) < 1e-9 else exec_fn(set_param(code, name, v))
    except Exception as e:
        return {"param": name, "value": round(v, 4), "ok": False, "error": f"{type(e).__name__}: {str(e)[:160]}"}, \
            clock() - c0, None
    t = _tick("program", t, clock)
    moved = None                           # parts whose geometry differs from the modelled pose
    if base and parts is not base[1]:
        try:
            from pcad import geom_key
            bk = {n: geom_key(s_) for n, s_ in base[1]}
            moved = {n for n, s_ in parts if bk.get(n) != geom_key(s_)}
        except Exception:
            moved = None
    # pairs of unmoved parts overlap exactly as in the modelled pose, which the main interference check covers
    # a pose's collisions: overlaps big against the parts (tol_fraction), or confirmed on the exact B-rep and more
    # than MOTION_ABS_MM3 (a 20 mm3 lip through a lid is a collision however large the lid; the fraction alone
    # passed it). Declared SNAP_PAIRS deflect by design: their overlap is reported, not a collision.
    snaps = {frozenset(p_) for p_ in (snap_pairs or [])}
    _unch = []
    cand = [r for r in mesh_interference(parts, focus=moved, unchecked=_unch) if r["volume"] > MOTION_ABS_MM3 or r["fraction"] > tol_fraction]
    t = _tick("interference", t, clock)
    if cand:
        cand = confirm_exact(cand, dict(parts), budget_s=60.0, joined={frozenset((str(j_[0]), str(j_[1]))) for j_ in (joins or [])
                                                        if len(j_) >= 2}, clock=clock)
        cand = soldered_leads_ok(cand, dict(parts), joins or [])
        t = _tick("confirm_exact", t, clock)
    snap_hits = [r for r in cand if frozenset((r["a"], r["b"])) in snaps]
    inter = [r for r in cand if frozenset((r["a"], r["b"])) not in snaps and
             (r["fraction"] > tol_fraction or (r.get("exact") and r["volume"] > MOTION_ABS_MM3))]
    entry = {"param": name, "value": round(v, 4), "ok": not inter}
    if _unch:
        entry["unchecked"] = ["interference: " + u for u in _unch]
    if snap_hits:
        entry["snap"] = [{"a": r["a"], "b": r["b"], "volume": round(r["volume"], 2)} for r in snap_hits]
    if pe_fn is not None:
        try:
            pe = pe_fn(parts)
            if isinstance(pe, tuple):                  # (gravity, springs[, outputs])
                entry["pe_J"] = round(float(pe[0]), 5)
                if pe[1] is not None:
                    entry["spring_J"] = round(float(pe[1]), 5)
                if len(pe) > 2 and isinstance(pe[2], dict) and pe[2]:
                    entry["outputs"] = {str(k): round(float(x), 5) for k, x in pe[2].items()}
            else:
                entry["pe_J"] = round(float(pe), 5)
        except Exception as e:                  # no energy: the holding-torque check of this pose did not run
            entry.setdefault("unchecked", []).append(f"gravity / spring energy ({type(e).__name__}: {e})"[:160])
        t = _tick("energy", t, clock)
    if pose_fn is not None:                     # extra per-pose measurements (stability of a standing robot)
        try:
            entry.update(pose_fn(parts) or {})
        except Exception as e:
            entry.setdefault("unchecked", []).append(f"per-pose stability / attachment ({type(e).__name__}: {e})"[:160])
        if motion.get("support") is False:
            entry["support_skip"] = True        # this motion lifts a foot on purpose: stability not asked
        t = _tick("support_integrity", t, clock)
    if gear_pairs:
        try:
            gm = gear_mesh(parts, gear_pairs)
            if gm:
                entry["gears"] = gm
        except Exception as e:
            entry.setdefault("unchecked", []).append(f"gear mesh ({type(e).__name__}: {e})"[:160])
        t = _tick("gears", t, clock)
    pre_gap = None
    if not inter and base and moved:
        pre_gap = clock() - c0
        try:
            g = _pose_gap(parts, base[1], moved, deadline=clock() + 3.0, clock=clock)
            if g:
                end = abs(v - values[0]) < 1e-9 or abs(v - values[-1]) < 1e-9
                entry["min_gap" if not (end and g["mm"] < CONTACT_GAP) else "stop"] = g
        except Exception as e:
            entry.setdefault("unchecked", []).append(f"near-miss gap ({type(e).__name__}: {e})"[:160])
        t = _tick("gap", t, clock)
    if inter:
        w = max(inter, key=lambda r: r["fraction"])
        entry.update({"a": w["a"], "b": w["b"], "volume": round(w["volume"], 2)})
    return entry, clock() - c0, pre_gap


def _gap_keys(entry: Dict) -> None:
    for k in ("min_gap", "stop"):
        entry.pop(k, None)
    if entry.get("unchecked"):
        entry["unchecked"] = [u for u in entry["unchecked"] if not u.startswith("near-miss gap")]
        if not entry["unchecked"]:
            entry.pop("unchecked")


_EXHAUSTED = ("time budget exhausted (STUDIO_MOTION_BUDGET_S, CPU seconds of the sweep): the poses from here on are "
              "unchecked: raise it or use fewer steps")


def _pose_values(motion: Dict) -> List[float]:
    a0, a1 = [float(x) for x in motion.get("range", [0, 1])]
    steps = int(motion.get("steps", 4))
    return [a0 + (a1 - a0) * k / steps for k in range(steps + 1)]


def motion_jobs(n_tasks: int = 1 << 30) -> int:
    """How many processes the MOTION poses run on: the cores this process may use (its affinity mask, not the
    machine's count: a container or taskset sees its own share), capped by STUDIO_MOTION_JOBS and by the poses."""
    import os
    try:
        cores = len(os.sched_getaffinity(0))
    except Exception:
        cores = os.cpu_count() or 1
    want = os.getenv("STUDIO_MOTION_JOBS", "").strip()
    n = int(want) if want.lstrip("-").isdigit() and int(want) > 0 else cores
    return max(1, min(n, cores if not want else n, n_tasks))


def sweep_motion(code: str, motion: Dict, exec_fn, tol_fraction: float = 0.003, budget_s: float = 90.0,
                 base: Optional[Tuple[float, List]] = None, pe_fn=None,
                 gear_pairs: Optional[List] = None, snap_pairs: Optional[List] = None, pose_fn=None,
                 joins: Optional[List] = None, jobs: int = 1, side=None) -> List[Dict]:
    """Closed-chain mechanisms (scissor lifts, linkages, folding stands): re-run the program with the driving
    parameter at several values and check every pose for interference (and that it still builds).
    ``exec_fn(code) -> [(name, shape)]``; ``base`` = (the parameter's modelled value, its parts) skips one re-run.
    ``pe_fn(parts) -> J``: the gravitational potential energy of a pose, stored as "pe_J" (see motion_load).
    ``jobs`` > 1 runs the poses in forked processes (see sweep_motions)."""
    return sweep_motions(code, [motion], exec_fn, tol_fraction=tol_fraction, budget_s=budget_s, bases=[base],
                         pe_fn=pe_fn, gear_pairs=gear_pairs, snap_pairs=snap_pairs, pose_fn=pose_fn, joins=joins,
                         jobs=jobs, side=side)


def sweep_motions(code: str, motions: List[Dict], exec_fn, tol_fraction: float = 0.003, budget_s: float = 90.0,
                  bases: Optional[List] = None, pe_fn=None, gear_pairs: Optional[List] = None,
                  snap_pairs: Optional[List] = None, pose_fn=None, joins: Optional[List] = None, jobs: int = 1,
                  side=None, warm=None) -> List[Dict]:
    """Every pose of every MOTION entry, in order (each entry's poses, then the next entry's), each entry with its own
    ``budget_s`` of CPU seconds. With ``jobs`` > 1 the poses run in forked children, ``jobs`` at a time: each child
    inherits the built model, the mesh cache and the boolean memo, re-runs the program at its pose and sends back the
    pose's entry. The entries, their order and the budget's cut are the same as one process would give: the budget
    is the sum of the poses' CPU seconds in pose order (a pose starts if the poses before it used less than the
    budget), whichever process ran them. ``side`` = (take, put): take() in the child after a pose returns what the
    pose left behind for the caller (picklable), put(x) in the parent receives it, in pose order.
    The fork needs OpenCascade's thread pool unstarted in this process (``fork_safe``): otherwise, or with
    jobs = 1, or a single pose to run, the poses run here one after another."""
    bases = list(bases) if bases is not None else [None] * len(motions)
    tasks = []                                    # (motion index, value) in pose order
    for mi, m in enumerate(motions):
        for v in _pose_values(m):
            tasks.append((mi, v))
    kw = dict(tol_fraction=tol_fraction, pe_fn=pe_fn, gear_pairs=gear_pairs, snap_pairs=snap_pairs, pose_fn=pose_fn,
              joins=joins)
    to_run = [k for k, (mi, v) in enumerate(tasks)
              if not (bases[mi] and abs(float(bases[mi][0]) - v) < 1e-9)]
    if jobs > 1 and len(to_run) > 1 and fork_safe():
        if warm is not None:                      # what every child would redo, done once here (warm_for_fork)
            try:
                warm()
            except Exception:
                pass
        import gc
        gc.collect()                              # what is alive now stays alive: out of the collector's sight, so the
        gc.freeze()                               # children's collections do not touch (and copy) the shared heap
        got = _run_forked(code, motions, tasks, exec_fn, bases, kw, budget_s, jobs, side)
    else:
        got = None
    if got is None:
        return _run_here(code, motions, tasks, exec_fn, bases, kw, budget_s, side)
    return got


def warm_for_fork(parts, centres: bool = False) -> None:
    """Before forking the MOTION poses: finish here, once, what each child would otherwise redo for the parts that
    do not move. manifold3d applies a transform lazily, on the first query (a placed copy's first min_gap took 12 ms,
    later ones 5), so every cached mesh is evaluated now; with ``centres`` each part's centre of mass too (the support
    check). Measured on the dog: the children's near-miss gap and fastening checks took 2x the CPU of the same poses
    in one process before this (Nov 16)."""
    for mf in list(_MESH_CACHE.values()):
        if mf is not None:
            try:
                mf.num_vert()
            except Exception:
                pass
    for _n, sh in parts:
        try:
            mf = _manifold(sh)
            if mf is not None:
                mf.num_vert()
                if centres:
                    _mesh_centre(mf)
        except Exception:
            pass


class Forked:
    """fork_call's handle: result() waits for the child and returns what fn() returned, or ``fallback()`` (run here)
    when the child failed, could not send it, or there was no fork. The child's CPU comes off this process's CPU limit
    (the build's), as the MOTION poses' does."""

    def __init__(self, pid=None, fd=None, fallback=None, value=None, done=False):
        self._pid, self._fd, self._fallback, self._value, self._done = pid, fd, fallback, value, done

    def result(self):
        if self._done:
            return self._value
        import os
        import pickle
        import resource
        buf = bytearray()
        while True:
            chunk = os.read(self._fd, 1 << 20)
            if not chunk:
                break
            buf.extend(chunk)
        os.close(self._fd)
        _, status, ru = os.wait4(self._pid, 0)
        try:
            soft, hard = resource.getrlimit(resource.RLIMIT_CPU)
            if soft > 0:
                resource.setrlimit(resource.RLIMIT_CPU, (max(1, int(soft - ru.ru_utime - ru.ru_stime)), hard))
        except Exception:
            pass
        try:
            got = pickle.loads(bytes(buf)) if buf else None
        except Exception:
            got = None
        self._done = True
        self._value = got[1] if got and got[0] == "ok" else self._fallback()
        return self._value


def _die_with_parent() -> None:
    try:                                          # PR_SET_PDEATHSIG = 1: SIGKILL when the build process ends
        import ctypes
        import signal
        ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, int(signal.SIGKILL), 0, 0, 0)
    except Exception:
        pass


def fork_call(fn, fallback=None) -> Forked:
    """Run fn() in a forked child (a copy of this process now) and return a handle; result() gives its (picklable)
    return value. Without a safe fork (OCC's thread pool started: make_fork_safe) fn runs here, now."""
    import os
    import pickle
    import warnings
    fallback = fallback or fn
    if not fork_safe():
        return Forked(value=fn(), done=True)
    import resource
    try:                                          # the child may use what the build has left of its CPU limit
        soft, hard = resource.getrlimit(resource.RLIMIT_CPU)
        ru = resource.getrusage(resource.RUSAGE_SELF)
        left = soft - (ru.ru_utime + ru.ru_stime) if soft > 0 else None
    except Exception:
        left, hard = None, -1
    r, w = os.pipe()
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", DeprecationWarning)
        pid = os.fork()
    if pid == 0:
        code_ = 0
        try:
            os.close(r)
            _die_with_parent()
            if left is not None:
                lim = max(1, int(left))
                resource.setrlimit(resource.RLIMIT_CPU, (lim, lim + 2 if hard < 0 else min(hard, lim + 2)))
            import gc
            gc.disable()
            try:
                payload = pickle.dumps(("ok", fn()))
            except BaseException as e:            # noqa: BLE001
                payload = pickle.dumps(("error", f"{type(e).__name__}: {e}"[:300]))
                code_ = 1
            view = memoryview(payload)
            while view:
                view = view[os.write(w, view):]
            os.close(w)
        finally:
            os._exit(code_)
    os.close(w)
    return Forked(pid=pid, fd=r, fallback=fallback)


def _run_here(code, motions, tasks, exec_fn, bases, kw, budget_s, side):
    # the budget is CPU time, not the clock: four builds sharing the machine made the dog's sweep "exhaust" its 90 s
    # at ABAD = 20 on a model that is clean alone (Nov 9). The process's, all threads: manifold3d's helper threads do
    # half the near-miss gap's work in one process (process 29 s, main thread 14 s on the dog), and a forked pose has
    # no helpers, so this is the clock on which a pose costs the same either way (Nov 16). RLIMIT_CPU still bounds it.
    clock = time.process_time
    out, cum, stop = [], {}, set()
    for mi, v in tasks:
        m = motions[mi]
        if mi in stop:
            continue
        if cum.get(mi, 0.0) > budget_s:
            out.append({"param": m.get("param"), "value": round(v, 4), "error": _EXHAUSTED})
            stop.add(mi)
            continue
        entry, cpu, pre_gap = _pose_entry(code, m, v, exec_fn, _pose_values(m), kw["tol_fraction"], bases[mi],
                                          kw["pe_fn"], kw["gear_pairs"], kw["snap_pairs"], kw["pose_fn"], kw["joins"],
                                          clock)
        if pre_gap is not None and cum.get(mi, 0.0) + pre_gap >= budget_s:
            _gap_keys(entry)
        if side is not None:
            side[1](side[0]())
        cum[mi] = cum.get(mi, 0.0) + cpu
        out.append(entry)
    return out


_POOL_STATE = {"safe": None}


def make_fork_safe() -> bool:
    """Create OpenCascade's default thread pool with no worker threads, before anything uses it. Its threads do not
    survive a fork (a boolean in the child waits on them for ever: measured, Nov 16), so a process that will fork
    MOTION poses calls this first. OCC's own parallel booleans and meshing bought 0-7 % of a build's program phase
    on 4 cores (the dog 13.6 -> 13.3 s, the cycloidal drive 19.2 -> 20.5 s), process-level poses ~jobs x."""
    import os
    import sys
    if sys.platform == "darwin":                  # the Objective-C runtime aborts a forked child that touches it
        os.environ.setdefault("OBJC_DISABLE_INITIALIZE_FORK_SAFETY", "YES")
    try:
        from OCP.OSD import OSD_ThreadPool
        pool = OSD_ThreadPool.DefaultPool_s(1)
        _POOL_STATE["safe"] = pool.NbThreads() <= 1
    except Exception:
        _POOL_STATE["safe"] = False
    return bool(_POOL_STATE["safe"])


class occ_threads:
    """OpenCascade's parallel booleans and meshing for a stretch of work, in a process made fork safe
    (make_fork_safe): the pool's threads are started on entry and stopped (joined) on exit, so the process can fork
    again after it (a forked child of it never sees a pool thread). Inside, fork_safe() is False. Elsewhere (a pool
    nobody made safe starts its threads by itself) it does nothing. Measured Nov 25 in a forked viewer job: the astronaut torso's biggest fuse
    37.8 s on one thread, 10.5 s on 8 (the same CPU time). ``PROMETHEUS_OCC_THREADS=1`` turns it off."""

    def __enter__(self):
        import os
        self.on = False
        n = int(os.environ.get("PROMETHEUS_OCC_THREADS", "0") or 0) or cores()
        if n <= 1 or not _POOL_STATE["safe"]:
            return self
        try:
            from OCP.OSD import OSD_ThreadPool
            self.pool = OSD_ThreadPool.DefaultPool_s()
            if self.pool.NbThreads() > 1:
                return self
            _POOL_STATE["safe"] = False
            self.pool.Init(n)
            self.on = True
        except Exception:
            _POOL_STATE["safe"] = True
        return self

    def __exit__(self, *exc):
        if self.on:
            self.pool.Init(1)                     # (joins the threads: fork safe again)
            _POOL_STATE["safe"] = self.pool.NbThreads() <= 1
        return False


def cores() -> int:
    """the cores this process may use (its affinity mask: a container or taskset sees its own share)"""
    import os
    try:
        return len(os.sched_getaffinity(0))
    except Exception:
        return os.cpu_count() or 1


def fork_safe() -> bool:
    import os
    if not hasattr(os, "fork"):
        return False
    if _POOL_STATE["safe"] is None:
        return False                              # nobody arranged it: OCC's pool may already have threads
    import sys
    if sys.platform == "darwin" and "manifold3d" in sys.modules:
        return False                              # macOS: manifold3d's TBB pool sits on libdispatch, and a forked child
                                                  # that touches it is killed (SIGTRAP, "crashed on child side of fork":
                                                  # every MOTION pose of the phone stand, Nov 17); it has no thread knob
    return bool(_POOL_STATE["safe"])


def _mem_room() -> bool:
    """room for one more forked pose: the memory free to this container (cgroup limit, else MemAvailable) above half
    this process's resident size (what a pose's re-run and meshes add, roughly) and 1 GB. Each pose then waits for a
    running one rather than run the machine out of memory (a big robot's runner is 3-4 GB resident)."""
    import os
    try:
        rss = 0
        if os.path.exists("/proc/self/status"):
            with open("/proc/self/status") as f:
                for ln in f:
                    if ln.startswith("VmRSS:"):
                        rss = int(ln.split()[1]) * 1024
        free = None
        try:
            with open("/sys/fs/cgroup/memory.max") as f:
                lim = f.read().strip()
            if lim != "max":
                with open("/sys/fs/cgroup/memory.current") as f:
                    free = int(lim) - int(f.read().strip())
        except Exception:
            free = None
        if free is None and os.path.exists("/proc/meminfo"):
            with open("/proc/meminfo") as f:
                for ln in f:
                    if ln.startswith("MemAvailable:"):
                        free = int(ln.split()[1]) * 1024
        if free is None or not rss:                # no /proc (macOS): psutil, if it is there
            try:
                import psutil
                free = psutil.virtual_memory().available if free is None else free
                rss = rss or psutil.Process().memory_info().rss
            except Exception:
                pass
        return free is None or free > max(1 << 30, rss // 2)
    except Exception:
        return True


def _run_forked(code, motions, tasks, exec_fn, bases, kw, budget_s, jobs, side):
    """The poses in ``jobs`` forked workers (a fork of the built process costs milliseconds: its pages are shared
    until written), each taking the next pose when it is free. Results are put back in pose order and cut by the
    budget exactly as _run_here would."""
    import os
    import pickle
    import resource
    import selectors
    import signal
    import warnings
    clock = time.process_time                     # a child's whole CPU, as _run_here's
    n = len(tasks)
    res: Dict[int, tuple] = {}                    # task index -> (entry, cpu, pre_gap, side payload)
    sel = selectors.DefaultSelector()
    nxt = 0
    try:
        soft, hard = resource.getrlimit(resource.RLIMIT_CPU)
    except Exception:
        soft, hard = -1, -1
    done_upto = {}                                # motion -> CPU of its poses finished in order so far

    def cut(mi: int) -> bool:                     # has this motion's in-order CPU passed the budget?
        tot = 0.0
        for k, (mj, v) in enumerate(tasks):
            if mj != mi:
                continue
            if tot > budget_s:
                return True
            if k in res:
                tot += res[k][1]
            elif bases[mi] and abs(float(bases[mi][0]) - v) < 1e-9:
                continue
            else:
                return False
        return False

    def run_pose(k: int) -> bytes:                # one pose in a worker: its pickled result
        try:
            for key in list(MOTION_SECONDS):
                MOTION_SECONDS[key] = 0.0
            stats0 = dict(MESH_STATS)
            mi, v = tasks[k]
            m = motions[mi]
            entry, cpu, pre_gap = _pose_entry(code, m, v, exec_fn, _pose_values(m), kw["tol_fraction"], bases[mi],
                                              kw["pe_fn"], kw["gear_pairs"], kw["snap_pairs"], kw["pose_fn"],
                                              kw["joins"], clock)
            extra = None
            if side is not None:
                extra = side[0]()
                try:
                    pickle.dumps(extra)
                except Exception:
                    extra = ("__unpicklable__",)
            return pickle.dumps((entry, cpu, pre_gap, extra, dict(MOTION_SECONDS),
                                 {k_: MESH_STATS[k_] - stats0.get(k_, 0) for k_ in MESH_STATS}))
        except BaseException as e:                # noqa: BLE001
            return pickle.dumps(("__error__", f"{type(e).__name__}: {str(e)[:160]}"))

    def worker_main(cmd_r: int, res_w: int, left_s) -> None:
        """a pose worker: poses by index from the parent, one at a time, until told to stop. It lives for the sweep,
        so what a pose leaves in this process's caches (the modelled pose's contacts, a link's volume) serves its
        later poses, as in one process (Nov 16: one fork per pose recomputed them every pose)"""
        signal.signal(signal.SIGINT, signal.SIG_DFL)
        _die_with_parent()
        import gc
        gc.disable()                              # the inherited heap stays out of the collector's walk; the young
        if left_s is not None:                    # objects of each pose are collected after it (gc.collect(1))
            left = max(1, int(left_s))            # the build's CPU limit, less what the build had used at the fork
            resource.setrlimit(resource.RLIMIT_CPU, (left, left + 2 if hard < 0 else min(hard, left + 2)))
        while True:
            b4 = b""
            while len(b4) < 4:
                ch = os.read(cmd_r, 4 - len(b4))
                if not ch:
                    return
                b4 += ch
            k = int.from_bytes(b4, "little", signed=True)
            if k < 0:
                return
            payload = run_pose(k)
            view = memoryview(len(payload).to_bytes(8, "little") + payload)
            while view:
                view = view[os.write(res_w, view):]
            gc.collect(1)

    workers: Dict[int, dict] = {}                 # pid -> {cmd, res, buf, task}

    def spawn() -> Optional[int]:
        left_s = None
        if soft > 0:
            r_ = resource.getrusage(resource.RUSAGE_SELF)
            left_s = soft - kids_cpu[0] - (r_.ru_utime + r_.ru_stime) - sum(proc_cpu(p_) for p_ in workers)
        try:
            cr, cw = os.pipe()
            rr, rw = os.pipe()
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", DeprecationWarning)
                pid = os.fork()
        except OSError:                           # no fork to be had (process or memory limit)
            return None
        if pid == 0:                              # the worker
            code_ = 0
            try:
                os.close(cw)
                os.close(rr)
                for w_ in workers.values():       # (the other workers' pipes are not this one's)
                    for fd in (w_["cmd"], w_["res"]):
                        try:
                            os.close(fd)
                        except Exception:
                            pass
                worker_main(cr, rw, left_s)
            except BaseException:                 # noqa: BLE001
                code_ = 1
            finally:
                os._exit(code_)
        os.close(cr)
        os.close(rw)
        workers[pid] = {"cmd": cw, "res": rr, "buf": bytearray(), "task": None}
        sel.register(rr, selectors.EVENT_READ, pid)
        return pid

    def run_here(k: int) -> None:                 # (no worker to be had: this pose in this process)
        mi, v = tasks[k]
        m = motions[mi]
        entry, cpu, pre_gap = _pose_entry(code, m, v, exec_fn, _pose_values(m), kw["tol_fraction"], bases[mi],
                                          kw["pe_fn"], kw["gear_pairs"], kw["snap_pairs"], kw["pose_fn"],
                                          kw["joins"], time.process_time)
        res[k] = (entry, cpu, pre_gap, side[0]() if side is not None else None)

    def dispatch(pid: int, k: int) -> bool:
        try:
            os.write(workers[pid]["cmd"], int(k).to_bytes(4, "little", signed=True))
            workers[pid]["task"] = k
            return True
        except OSError:
            return False

    # the build's CPU limit (RLIMIT_CPU, STUDIO_BUILD_TIMEOUT) is on the whole build's CPU, workers included: a
    # reaped worker's CPU comes off this process's own limit, and the live ones are watched against what is left
    tck = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100
    kids_cpu = [0.0]

    def proc_cpu(pid: int) -> float:
        try:
            with open(f"/proc/{pid}/stat") as f:
                fl = f.read().rsplit(")", 1)[1].split()
            return (int(fl[11]) + int(fl[12])) / tck
        except Exception:
            pass
        try:                                      # no /proc (macOS): psutil, if it is there
            import psutil
            t = psutil.Process(pid).cpu_times()
            return float(t.user + t.system)
        except Exception:
            return 0.0

    def over_limit() -> bool:
        if soft <= 0:
            return False
        r_ = resource.getrusage(resource.RUSAGE_SELF)
        return r_.ru_utime + r_.ru_stime + kids_cpu[0] + sum(proc_cpu(p_) for p_ in workers) >= soft

    def reap(pid: int):
        w_ = workers.pop(pid)
        try:
            sel.unregister(w_["res"])
        except Exception:
            pass
        for fd in (w_["cmd"], w_["res"]):
            try:
                os.close(fd)
            except Exception:
                pass
        _, status, ru_ = os.wait4(pid, 0)
        kids_cpu[0] += ru_.ru_utime + ru_.ru_stime
        if soft > 0:
            try:
                resource.setrlimit(resource.RLIMIT_CPU, (max(1, int(soft - kids_cpu[0])), hard))
            except Exception:
                pass
        return w_, status

    def take(k: int, got) -> None:
        mi, v = tasks[k]
        name = motions[mi].get("param")
        if got[0] == "__error__":
            res[k] = ({"param": name, "value": round(v, 4), "ok": False, "error": got[1]}, 0.0, None, None)
            return
        entry, cpu, pre_gap, extra, secs, stats = got
        for key, x in secs.items():
            MOTION_SECONDS[key] = MOTION_SECONDS.get(key, 0.0) + x
        for key, x in stats.items():
            MESH_STATS[key] = MESH_STATS.get(key, 0) + x
        res[k] = (entry, cpu, pre_gap, extra)

    def kill(pid: int) -> None:
        try:
            os.kill(pid, signal.SIGKILL)
        except Exception:
            pass

    try:
        while True:
            while nxt < n and (bases[tasks[nxt][0]] and abs(float(bases[tasks[nxt][0]][0]) - tasks[nxt][1]) < 1e-9
                               or cut(tasks[nxt][0])):
                nxt += 1                          # the modelled pose (done below) / a motion out of budget
            idle = [p_ for p_, w_ in workers.items() if w_["task"] is None]
            if nxt >= n:                          # nothing left to hand out: idle workers stop
                for p_ in idle:
                    try:
                        os.write(workers[p_]["cmd"], (-1).to_bytes(4, "little", signed=True))
                    except OSError:
                        pass
                    workers[p_]["task"] = -1
                if not workers:
                    break
            else:
                if idle:
                    if not dispatch(idle[0], nxt):
                        kill(idle[0])
                        continue
                    nxt += 1
                    continue
                if len(workers) < jobs and (not workers or _mem_room()):
                    if spawn() is None:
                        if not workers:
                            run_here(nxt)
                            nxt += 1
                    continue
            if over_limit():                      # the whole build is out of CPU: end as one process would
                for p_ in list(workers):
                    kill(p_)
                os.kill(os.getpid(), signal.SIGXCPU)
            for key, _ in sel.select(timeout=0.5):
                pid = key.data
                w_ = workers.get(pid)
                if w_ is None:
                    continue
                chunk = os.read(w_["res"], 1 << 20)
                if not chunk:                     # the worker is gone: a crash in its pose, or told to stop
                    k = w_["task"]
                    _, status = reap(pid)
                    if k is not None and k >= 0 and k not in res:
                        mi, v = tasks[k]
                        why = (f"the CAD kernel crashed in this pose (signal {os.WTERMSIG(status)}; one process "
                               f"would have ended the whole build)" if os.WIFSIGNALED(status) else
                               f"this pose's worker process exited with code {os.WEXITSTATUS(status)}")
                        res[k] = ({"param": motions[mi].get("param"), "value": round(v, 4), "ok": False,
                                   "error": why}, 0.0, None, None)
                    continue
                w_["buf"].extend(chunk)
                buf = w_["buf"]
                while len(buf) >= 8 and len(buf) >= 8 + int.from_bytes(buf[:8], "little"):
                    ln = int.from_bytes(buf[:8], "little")
                    try:
                        got = pickle.loads(bytes(buf[8:8 + ln]))
                    except Exception:
                        got = ("__error__", "this pose's result could not be read back from its worker")
                    del buf[:8 + ln]
                    if w_["task"] is not None and w_["task"] >= 0:
                        take(w_["task"], got)
                    w_["task"] = None
            for pid, w_ in list(workers.items()):   # a motion now out of budget: stop its later poses
                if w_["task"] is not None and w_["task"] >= 0 and cut(tasks[w_["task"]][0]):
                    kill(pid)
                    w_["task"] = -1
    except BaseException:
        for pid in list(workers):
            kill(pid)
            try:
                os.waitpid(pid, 0)
            except Exception:
                pass
        raise
    finally:
        sel.close()
    # in pose order: the modelled poses here (they cost nothing), the cut where one process would have made it
    clock_here = time.process_time
    out, cum, stop = [], {}, set()
    for k, (mi, v) in enumerate(tasks):
        m = motions[mi]
        if mi in stop:
            continue
        if cum.get(mi, 0.0) > budget_s:
            out.append({"param": m.get("param"), "value": round(v, 4), "error": _EXHAUSTED})
            stop.add(mi)
            continue
        if k in res:
            entry, cpu, pre_gap, extra = res[k]
        elif bases[mi] and abs(float(bases[mi][0]) - v) < 1e-9:
            entry, cpu, pre_gap = _pose_entry(code, m, v, exec_fn, _pose_values(m), kw["tol_fraction"], bases[mi],
                                              kw["pe_fn"], kw["gear_pairs"], kw["snap_pairs"], kw["pose_fn"],
                                              kw["joins"], clock_here)
            extra = side[0]() if side is not None else None
        else:                                     # (killed past the budget: unreachable unless the cut moved)
            out.append({"param": m.get("param"), "value": round(v, 4), "error": _EXHAUSTED})
            stop.add(mi)
            continue
        if pre_gap is not None and cum.get(mi, 0.0) + pre_gap >= budget_s:
            _gap_keys(entry)
        if side is not None and extra is not None:
            if extra == ("__unpicklable__",):
                entry.setdefault("unchecked", []).append("this pose's tendon routes could not be sent back from "
                                                         "its worker process")
            else:
                side[1](extra)
        cum[mi] = cum.get(mi, 0.0) + cpu
        out.append(entry)
    return out


GEAR_TOL = 0.005             # mm: tessellation of gear teeth for the mesh check (flank gaps are ~0.05-0.2 mm)
GEAR_JAM_MM3 = 0.02          # overlap above this between two meshing gears: they will not turn


_CENTRES: Dict[int, tuple] = {}


def _mesh_centre(mf) -> np.ndarray:
    """a manifold's centre of mass (trimesh's), once per mesh object: the support check asked it of every part in
    every pose, and all but the moved ones are the same cached meshes (7 s of the dog's sequential sweep, Nov 16)"""
    hit = _CENTRES.get(id(mf))
    if hit is not None and hit[0] is mf:
        return hit[1]
    import trimesh
    m = mf.to_mesh()
    tm = trimesh.Trimesh(np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts), process=False)
    c = np.asarray(tm.center_mass, float)
    if len(_CENTRES) > 4096:
        _CENTRES.clear()
    _CENTRES[id(mf)] = (mf, c)                 # (the mesh is held: its id is not reused while it is here)
    return c


def support_margin(parts, masses_g: Dict[str, float], feet: Sequence[str], contact_mm: float = 1.0) -> Optional[Dict]:
    """Static stability of a standing robot in one pose: the whole-part-set centre of gravity (masses_g per part, at
    each part's centroid) projected on the ground (gravity -Z), and its distance to the edge of the support polygon:
    the convex hull of the declared feet's points within contact_mm of the lowest foot point. Positive = inside."""
    from shapely.geometry import MultiPoint, Point
    cur = dict(parts)
    tot, mom = 0.0, np.zeros(3)
    for n, sh in cur.items():
        g = masses_g.get(n)
        mf = _manifold(sh) if g else None
        if not g or mf is None:
            continue
        tot += g
        mom += g * _mesh_centre(mf)
    if tot <= 0:
        return None
    cg = mom / tot
    pts = []
    for f in feet:
        mf = _manifold(cur[f]) if f in cur else None
        if mf is not None:
            pts.append(np.asarray(mf.to_mesh().vert_properties)[:, :3])
    if not pts:
        return None
    P = np.vstack(pts)
    z0 = P[:, 2].min()
    patch = P[P[:, 2] <= z0 + contact_mm][:, :2]
    hull = MultiPoint([tuple(p) for p in patch]).convex_hull
    c = Point(cg[0], cg[1])
    d = hull.exterior.distance(c) if hull.geom_type == "Polygon" else -c.distance(hull)
    inside = hull.geom_type == "Polygon" and hull.contains(c)
    return {"margin_mm": round(float(d if inside else -abs(d)), 1), "cg": [round(float(x), 1) for x in cg],
            "support_area_mm2": round(float(hull.area), 0)}


def _clip_to(shape, other, margin: float):
    """``shape`` cut down to the box round ``other`` grown by ``margin`` (None when it already fits in it, or the cut
    fails): a gear's partner is often a whole jaw, carrier or rack bar, and only its teeth can meet the gear."""
    try:
        import build123d as bd
        bb, bo = shape.bounding_box(), other.bounding_box()
        lo = np.array([bo.min.X, bo.min.Y, bo.min.Z]) - margin
        hi = np.array([bo.max.X, bo.max.Y, bo.max.Z]) + margin
        if (np.array([bb.min.X, bb.min.Y, bb.min.Z]) >= lo).all() and (np.array([bb.max.X, bb.max.Y, bb.max.Z]) <= hi).all():
            return None
        box = bd.Pos(*((lo + hi) / 2)) * bd.Box(*(hi - lo))
        cut = shape & box
        return cut if cut.solids() else None
    except Exception:
        return None


def _gear_manifold(shape, other):
    """``shape`` finely tessellated where it can meet ``other``: clipped to a box 2 mm round the other part (the
    teeth that mesh, not the whole jaw or carrier the gear is part of, whose fillets and far features are what
    fails to close at GEAR_TOL, and most of the cost), at GEAR_TOL, then the whole part, each also at a coarser
    tolerance (still well under the flank gaps) before giving up. The overlap and the closest gap are the same:
    both lie inside the other part's box. (Dec 5: a gripper jaw with its rack printed on came out non-manifold at
    5 um from a cove 40 mm away from the pinion, and the pair was reported as not meshing.)"""
    m = _manifold(shape, tol=GEAR_TOL)                 # the whole part first, as it always was: its mesh is cached
    if m is not None:                                  # and reused at every pose (a moved part is placed, not meshed
        return m                                       # again), where a clipped piece is a new boolean at every pose
    clipped = _clip_to(shape, other, 2.0)              # (the SolidCraft cycloidal: motion 19 s -> 105 s when every
    for s in ([clipped] if clipped is not None else []) + [shape]:     # pair was clipped first, and a disc clipped
        for tol in (GEAR_TOL, 2 * GEAR_TOL, 4 * GEAR_TOL):             # round an output pin read as overlapping it
            if s is shape and tol == GEAR_TOL:                         # by 26 mm3 at INPUT_ANGLE = 50)
                continue
            m = _manifold(s, tol=tol)
            if m is not None:
                return m
    return None


def gear_mesh(parts, pairs) -> List[Dict]:
    """Meshing gears in one pose: for each declared pair (GEAR_PAIRS = [("sun", "planet_1"), ...]) the overlap of
    finely tessellated teeth (any real overlap means they jam: printed gears cannot squeeze past each other) and the
    smallest flank gap (the backlash actually modelled). The general interference checks tolerate small overlaps
    between parts that do not move against each other; a gear jam inside the backlash band is exactly such a small
    overlap, so gears are checked on their own."""
    cur = dict(parts)
    out = []
    for p in pairs:
        a, b = (p[0], p[1]) if isinstance(p, (list, tuple)) else (p.get("a"), p.get("b"))
        if a not in cur or b not in cur:
            out.append({"a": a, "b": b, "error": "unknown part"})
            continue
        ma, mb = _gear_manifold(cur[a], cur[b]), _gear_manifold(cur[b], cur[a])
        if ma is None or mb is None:
            out.append({"a": a, "b": b, "error": "does not mesh (non-manifold)"})
            continue
        ov = (ma ^ mb).volume()
        gap = 0.0 if ov > 1e-6 else ma.min_gap(mb, 1.0)
        out.append({"a": a, "b": b, "overlap": round(float(ov), 4), "gap": round(float(gap), 3)})
    return out


_REL: Dict[tuple, list] = {}


def rel_key(a, b):
    """A key for the pair's geometry relative to itself: (a's bare TShape, b's bare TShape, b's placement seen from
    a's, rounded to 1e-9). Equal keys, equal relative geometry: a link and its screws turned together to another pose
    keep theirs, so a gap or a contact between them is the same (to the last bits of the moved vertices). None when a
    shape cannot be keyed (a mirror, a scale)."""
    try:
        from OCP.TopLoc import TopLoc_Location
        wa = a.wrapped if hasattr(a, "wrapped") else a
        wb = b.wrapped if hasattr(b, "wrapped") else b
        ta, tb = wa.Location().Transformation(), wb.Location().Transformation()
        for t in (ta, tb):
            if abs(t.ScaleFactor() - 1.0) > 1e-12 or t.IsNegative():
                return None
        rel = ta.Inverted().Multiplied(tb)
        m = tuple(round(rel.Value(i, j), 9) for i in range(1, 4) for j in range(1, 5))
        ids = []
        for w in (wa, wb):
            bare = w.Located(TopLoc_Location())
            h = hash(bare)
            lst = _REL.setdefault(h, [])
            for i_, b_ in enumerate(lst):
                if b_.IsSame(bare):
                    ids.append((h, i_))
                    break
            else:
                lst.append(bare)                  # (held: the TShape is not freed and reused)
                ids.append((h, len(lst) - 1))
        return (ids[0], ids[1], m)
    except Exception:
        return None


_PAIR_GAP: Dict[tuple, tuple] = {}
_PAIR_OVERLAP: Dict[tuple, tuple] = {}         # rel_key -> (volume, surface area) of the pair's mesh overlap
_NO_PAIR_CACHE = bool(__import__("os").environ.get("PROMETHEUS_NO_PAIR_CACHE"))


def pair_gap(sa, sb, ma, mb, reach: float) -> float:
    """ma.min_gap(mb, reach) (ma, mb: the meshes of shapes sa, sb), once per relative placement of the pair: min_gap
    answers min(gap, reach), so a gap found with a longer reach answers any shorter one"""
    k = rel_key(sa, sb) if not _NO_PAIR_CACHE else None
    if k is not None:
        hit = _PAIR_GAP.get(k)
        if hit is not None:
            g, r = hit
            if g < r:
                return g if g < reach else reach
            if r >= reach:
                return reach
    g = ma.min_gap(mb, reach)
    if k is not None:
        old = _PAIR_GAP.get(k)
        if old is None or reach > old[1]:
            if len(_PAIR_GAP) > 50000:
                _PAIR_GAP.clear()
            _PAIR_GAP[k] = (g, reach)
    return g


_REST_CONTACT: Dict[tuple, tuple] = {}


def _rest_contact(ra, rb) -> bool:
    """ra.min_gap(rb, CONTACT_GAP) < CONTACT_GAP for two meshes of the modelled pose: once per pair (every pose asked it
    again: 10.5 of the dog's 144 pose CPU-s, research profile), and not at all when their boxes are CONTACT_GAP or more
    apart (min_gap then returns its search length: the same answer)."""
    k = (id(ra), id(rb))
    hit = _REST_CONTACT.get(k)
    if hit is not None and hit[0] is ra and hit[1] is rb:
        return hit[2]
    b1, b2 = ra.bounding_box(), rb.bounding_box()
    if any(b1[i] - b2[i + 3] >= CONTACT_GAP or b2[i] - b1[i + 3] >= CONTACT_GAP for i in range(3)):
        res = False
    else:
        res = ra.min_gap(rb, CONTACT_GAP) < CONTACT_GAP
    if len(_REST_CONTACT) > 20000:
        _REST_CONTACT.clear()
    _REST_CONTACT[k] = (ra, rb, res)               # (the meshes are held: their ids are not reused while here)
    return res


def _pose_gap(parts, base_parts, moved, deadline: float, clock=None) -> Optional[Dict]:
    """Closest pass, in one MOTION pose, between a moved part and another part that is clear of it (>= CONTACT_GAP)
    in the modelled pose: {"mm", "a", "b"} when under CLEARANCE_SEARCH."""
    cur = dict(parts)
    rest = dict(base_parts)
    best = None
    for a in sorted(moved):
        ma = _manifold(cur[a])
        if ma is None:
            continue
        ba = ma.bounding_box()
        for b in cur:
            if b == a or (b in moved and b < a) or (clock or time.process_time)() > deadline:
                continue
            mb = _manifold(cur[b])
            if mb is None:
                continue
            bb = mb.bounding_box()
            if any(ba[k] > bb[k + 3] + CLEARANCE_SEARCH or bb[k] > ba[k + 3] + CLEARANCE_SEARCH for k in range(3)):
                continue
            if best is not None and max(ba[k] - bb[k + 3] for k in range(3)) >= best["mm"]:
                continue                               # (the boxes alone are farther apart than the best pass)
            if best is not None and max(bb[k] - ba[k + 3] for k in range(3)) >= best["mm"]:
                continue
            # (searching only as far as the best pass so far: the gap is the same when it is shorter, and a pair no
            #  closer than that is skipped either way; most pairs end early. The dog: 1.3 s a pose before, Nov 16)
            reach = CLEARANCE_SEARCH if best is None else min(CLEARANCE_SEARCH, best["mm"])
            if reach <= 0:
                continue
            g = pair_gap(cur[a], cur[b], ma, mb, reach)
            if g >= CLEARANCE_SEARCH or (best is not None and g >= best["mm"]):
                continue
            ra, rb = _manifold(rest.get(a)) if a in rest else None, _manifold(rest.get(b)) if b in rest else None
            if ra is not None and rb is not None and _rest_contact(ra, rb):
                continue                               # a fit or running contact in the modelled pose
            best = {"mm": round(float(g), 2), "a": a, "b": b}
    return best


def motion_load(entries: List[Dict], units: Optional[Dict[str, str]] = None,
                drive: Optional[Dict[str, float]] = None, out_units: Optional[Dict[str, str]] = None) -> List[Dict]:
    """Generalised gravity load of each MOTION parameter by virtual work: between two poses, the load is the change
    in potential energy over the change in the parameter. With OUTPUTS (e.g. a gripper's finger gap, mm) per pose,
    each row also gets the output's rate (mm per rad of the parameter) and, with ``drive`` = {param: N m} (the
    actuator's torque), the force the output delivers: F = T / (dx/dtheta). That is the torque (N m, parameter in degrees) or force
    (N, parameter in mm) a spring, friction or a motor on that parameter must supply to hold the mechanism against
    gravity; positive means gravity pulls the parameter down. It holds for any linkage (parallelograms, scissors),
    where a rigid rotation about one axis does not."""
    import math
    units = units or {}
    out = []
    by: Dict[str, list] = {}
    for e in entries:
        if isinstance(e, dict) and "pe_J" in e and e.get("param") not in (None, "?"):
            by.setdefault(e["param"], []).append(e)
    for prm, es in by.items():
        es = sorted(es, key=lambda e: e["value"])
        unit = units.get(prm, "deg")
        scale = 180.0 / math.pi if unit == "deg" else (1000.0 if unit == "mm" else 1.0)
        springs = all("spring_J" in e for e in es)
        rows = []
        for a, b in zip(es, es[1:]):
            dv = b["value"] - a["value"]
            if abs(dv) < 1e-12:
                continue
            row = {"between": [a["value"], b["value"]], "load": round((b["pe_J"] - a["pe_J"]) / dv * scale, 4)}
            if springs:                                # springs store energy as the parameter rises: they lift
                row["spring"] = round(-(b["spring_J"] - a["spring_J"]) / dv * scale, 4)
                row["net"] = round(row["load"] - row["spring"], 4)
            outs = {}
            for k in (a.get("outputs") or {}):
                if k in (b.get("outputs") or {}):
                    tq = (drive or {}).get(prm)
                    if (out_units or {}).get(k) == "deg" and unit == "deg":
                        ratio = (b["outputs"][k] - a["outputs"][k]) / dv     # output deg per input deg
                        o = {"ratio": round(ratio, 5)}
                        if tq is not None and abs(ratio) > 1e-12:
                            o["torque_Nm"] = round(float(tq) / abs(ratio), 4)   # ideal: T_out = T_in / ratio
                        outs[k] = o
                        continue
                    rate = (b["outputs"][k] - a["outputs"][k]) / dv * (180.0 / math.pi if unit == "deg" else 1.0)
                    o = {"rate": round(rate, 4)}       # output mm per rad (deg params) or per param unit
                    if tq is not None and abs(rate) > 1e-9:
                        # virtual work: T dtheta = F dx -> F = T / (dx/dtheta) (x in m); a sliding drive: F_in / rate
                        o["force_N"] = round(float(tq) / (abs(rate) / 1000.0) if unit == "deg" else float(tq) / abs(rate), 2)
                    outs[k] = o
            if outs:
                row["outputs"] = outs
            rows.append(row)
        if rows:
            worst = max(rows, key=lambda r: abs(r["load"]))
            item = {"param": prm, "unit": "N m" if unit == "deg" else ("N" if unit == "mm" else f"J/{unit}"),
                    "max": round(abs(worst["load"]), 4), "at": worst["between"], "loads": rows}
            if springs:
                wn = max(rows, key=lambda r: abs(r["net"]))
                item.update({"max_net": round(abs(wn["net"]), 4), "net_at": wn["between"]})
            out.append(item)
    return out


def actuator_check(entries: List[Dict], actuators: Dict[str, Dict]) -> List[Dict]:
    """Size each MOTION parameter's actuator from the rebuilt poses. ACTUATORS = {param: {"output": name in OUTPUTS
    (the actuator's own angle or stroke in that pose), "model", "stall_Nm" (or "stall_N"), "speed_dps" (or "speed_mms"),
    "travel": [lo, hi] (the actuator's usable range, its own units), "load_Nm" (or "load_N": the worst load on the
    parameter, e.g. a gimbal's torque about its axis), "rate_dps" (or "rate_mms": the parameter speed required),
    "efficiency" (default 0.8), "safety" (default 2)}}. The drive ratio r = d(actuator)/d(parameter) comes from the
    poses (virtual work): the actuator must supply load / r / efficiency and run at rate * r."""
    out = []
    for prm, a in (actuators or {}).items():
        es = sorted((e for e in entries if isinstance(e, dict) and e.get("param") == prm and a.get("output") in
                     (e.get("outputs") or {})), key=lambda e: e["value"])
        if len(es) < 2:
            out.append({"param": prm, "error": f"no poses with OUTPUTS[{a.get('output')!r}] for {prm}: add the actuator's "
                                               f"angle/stroke to OUTPUTS so its drive ratio can be measured"})
            continue
        xs = [e["outputs"][a["output"]] for e in es]
        rs = [(xs[i + 1] - xs[i]) / (es[i + 1]["value"] - es[i]["value"]) for i in range(len(es) - 1)
              if abs(es[i + 1]["value"] - es[i]["value"]) > 1e-12]
        r_min = min(abs(r) for r in rs) if rs else 0.0
        r_max = max(abs(r) for r in rs) if rs else 0.0
        eff, sf = float(a.get("efficiency", 0.8)), float(a.get("safety", 2.0))
        rot = "stall_Nm" in a
        load = float(a.get("load_Nm" if rot else "load_N", 0.0))
        stall = float(a.get("stall_Nm" if rot else "stall_N", 0.0))
        need = load / max(r_min, 1e-9) / eff             # the worst (smallest) ratio needs the most actuator force
        row = {"param": prm, "model": a.get("model", "?"), "ratio": [round(r_min, 4), round(r_max, 4)],
               "need": round(need, 4), "stall": stall, "unit": "N m" if rot else "N",
               "margin": round(stall / need, 2) if need > 0 else None,
               "travel_used": [round(min(xs), 2), round(max(xs), 2)]}
        rate = a.get("rate_dps" if rot else "rate_mms")
        spd = a.get("speed_dps" if rot else "speed_mms")
        if rate is not None and spd is not None:
            row["speed_need"] = round(float(rate) * r_max, 1)   # the steepest ratio needs the most actuator speed
            row["speed"] = float(spd)
        if a.get("travel"):
            row["travel"] = [float(t) for t in a["travel"]]
        problems = []
        if need * sf > stall:
            problems.append(f"needs {need:.3g} {row['unit']} (load {load:g} through a drive ratio down to {r_min:.3g}, "
                            f"efficiency {eff:g}) but the {row['model']} gives {stall:g}: that is a {stall / need if need else 0:.2f}x "
                            f"margin, under the {sf:g}x asked")
        if "speed_need" in row and row["speed_need"] > row["speed"]:
            problems.append(f"must turn at {row['speed_need']:g} per s to move {prm} at {float(rate):g} per s (ratio up to "
                            f"{r_max:.3g}) but the {row['model']} does {row['speed']:g}")
        if "travel" in row and (row["travel_used"][0] < row["travel"][0] - 1e-6 or row["travel_used"][1] > row["travel"][1] + 1e-6):
            problems.append(f"travels {row['travel_used'][0]:g}..{row['travel_used'][1]:g} but the {row['model']} only "
                            f"reaches {row['travel'][0]:g}..{row['travel'][1]:g}")
        # cross-coupling: another MOTION parameter must not move this actuator's output (a servo on the fixed frame
        # driving a lever that rides another axis); a deliberately coupled drive (differential) says "coupled": True
        span = max(abs(max(xs) - min(xs)), 1e-9)
        cross = {}
        for e in entries:
            q = e.get("param") if isinstance(e, dict) else None
            if q in (None, prm, "?") or a.get("output") not in (e.get("outputs") or {}):
                continue
            cross.setdefault(q, []).append(e["outputs"][a["output"]])
        for q, vs in cross.items():
            d = max(vs) - min(vs)
            if d > 1e-6 and r_min > 0:                    # always recorded, in the output's own units: the drift of
                row.setdefault("coupling_drift", {})[q] = round(d / r_min, 4)   # prm with this actuator held still
            if d > max(0.02 * span, 1e-3) and not a.get("coupled"):
                row.setdefault("coupling", {})[q] = round(d, 3)
                problems.append(f"moves when {q} moves: {a['output']} changes by {d:.3g} over {q}'s range (vs "
                                f"{span:.3g} over {prm}'s own), so holding this actuator still lets {prm} drift as {q} "
                                f"moves. Carry the actuator on the stage that {q} moves (nest the axes), or mark the "
                                f"drive \"coupled\": True if the controller mixes them")
        if problems:
            row["problems"] = problems
        out.append(row)
    return out


def spring_energy(springs) -> Optional[float]:
    """Energy (J) stored in SPRINGS = [{"between": [p, q] (mm, world, this pose), "k": N/mm, "L0": mm free length,
    "F0": N initial tension (extension springs), "type": "extension" | "compression", "count": n}]. A spring that
    pulls through a cable over a saddle or pulley gives "path": [p, s1, ..., q] instead: its length is the polyline's
    (the spring + cable's free length is L0), so the moment follows the cable's real line of action."""
    if not springs:
        return None
    e = 0.0
    for sp in springs:
        if sp.get("path"):                            # a spring on a cable over a saddle / pulley: the path's length
            pts = [np.asarray(x, float) for x in sp["path"]]
            L = float(sum(np.linalg.norm(b - a) for a, b in zip(pts, pts[1:])))
        else:
            p, q = (np.asarray(x, float) for x in sp["between"])
            L = float(np.linalg.norm(q - p))
        L0, k = float(sp["L0"]), float(sp["k"])
        n = float(sp.get("count", 1))
        if sp.get("type", "extension") == "compression":
            x = max(0.0, L0 - L)
            e += n * 0.5 * k * x * x
        else:
            x = max(0.0, L - L0)
            e += n * (float(sp.get("F0", 0.0)) * x + 0.5 * k * x * x)
    return e / 1000.0


_HOLE_CACHE: Dict[tuple, list] = {}


def _screw_holes(shape, d_min: float = 1.5, d_max: float = 4.3):
    """Cached by geometry fingerprint: the access check and the feature audit ask for the same part's holes often."""
    try:
        from pcad import geom_key
        k = (geom_key(shape), d_min, d_max)
    except Exception:
        return _screw_holes_uncached(shape, d_min, d_max)
    if k not in _HOLE_CACHE:
        if len(_HOLE_CACHE) > 2048:
            _HOLE_CACHE.clear()
        _HOLE_CACHE[k] = _screw_holes_uncached(shape, d_min, d_max)
    return _HOLE_CACHE[k]


# diameters that take a screw a driver must reach: M2-M3 (tap, clearance, insert), M4 tap/clearance, M5 clearance,
# 1/4-20 clearance. Ø5.9-6.4 is left out: that is the size of driver access bores and dowel/bearing seats themselves.
ACCESS_BANDS = ((1.5, 4.8), (5.2, 5.8), (6.45, 6.9))


def _access_holes(shape):
    """Holes whose screws need a driver path (ACCESS_BANDS)."""
    return [h for h in _screw_holes(shape, ACCESS_BANDS[0][0], ACCESS_BANDS[-1][1])
            if any(lo <= h[2] <= hi for lo, hi in ACCESS_BANDS)]


def _screw_holes_uncached(shape, d_min: float = 1.5, d_max: float = 4.3):
    """Screw-sized holes of a solid: [(centre of the hole's end faces..., axis dir, diameter, z-extent)].
    A hole is a concave cylindrical face (the surface normal points toward the axis) whose faces around the same
    axis close at least 300 degrees; a concave corner round (a quarter cylinder) is not a hole."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_Cylinder
    out = []
    lines: dict = {}
    span: dict = {}                           # angular span of concave faces per (axis line, diameter)
    for f in shape.faces():
        try:
            a = BRepAdaptor_Surface(f.wrapped)
            if a.GetType() != GeomAbs_Cylinder:
                continue
            cyl = a.Cylinder()
            dia = 2 * cyl.Radius()
            if not (d_min <= dia <= d_max):
                continue
            ax = cyl.Axis()
            o = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
            d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()])
            foot = o - d * (o @ d)            # the axis line's point closest to the origin
            k = (round(dia, 2), tuple(np.round(foot, 1)), tuple(np.round(np.abs(d), 3)))
            span[k] = span.get(k, 0.0) + abs(a.LastUParameter() - a.FirstUParameter())
        except Exception:
            continue
    for f in shape.faces():
        try:
            a = BRepAdaptor_Surface(f.wrapped)
            if a.GetType() != GeomAbs_Cylinder:
                continue
            cyl = a.Cylinder()
            dia = 2 * cyl.Radius()
            if not (d_min <= dia <= d_max):
                continue
            ax = cyl.Axis()
            o = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
            d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()])
            c = f.center()
            pc = np.array([c.X, c.Y, c.Z])
            n = f.normal_at(c)
            radial = (pc - o) - d * ((pc - o) @ d)
            if np.linalg.norm(radial) < 1e-9 or np.dot([n.X, n.Y, n.Z], radial) > 0:
                continue                      # outward normal away from the axis: a pin/boss, not a hole
            # extent of the face along the axis
            vs = np.array([(v.X, v.Y, v.Z) for v in f.vertices()]) if f.vertices() else pc[None]
            bb = f.bounding_box()
            corners = np.array([[bb.min.X, bb.min.Y, bb.min.Z], [bb.max.X, bb.max.Y, bb.max.Z]])
            ts = np.concatenate([(vs - o) @ d, (corners - o) @ d])
            t0, t1 = ts.min(), ts.max()
            base = o + d * ((pc - o) @ d)
            base = base - d * ((base - o) @ d)       # point on axis at t = 0
            foot = o - d * (o @ d)
            if span.get((round(dia, 2), tuple(np.round(foot, 1)), tuple(np.round(np.abs(d), 3))), 7.0) < math.radians(300):
                continue                      # an open concave arc (corner round), not a closed hole
            # one line per hole axis: canonical direction and foot point, face extent as an interval on it
            dc = d if (d[np.argmax(np.abs(d))] > 0) else -d
            ta, tb = sorted(((o + d * t0 - foot) @ dc, (o + d * t1 - foot) @ dc))
            line = (round(dia, 2), tuple(np.round(foot, 1)), tuple(np.round(dc, 3)))
            lines.setdefault(line, (foot, dc, dia, []))[3].append((ta, tb))
        except Exception:
            continue
    # a bore made of several faces (split by the walls and pockets it passes) is one hole; separate holes on one
    # axis (a fork's two arms) stay separate: faces are joined only where their extents touch
    for foot, dc, dia, ivs in lines.values():
        ivs.sort()
        cur = list(ivs[0])
        for a, b in ivs[1:]:
            if a <= cur[1] + 0.3:
                cur[1] = max(cur[1], b)
            else:
                out.append((foot, dc, dia, cur[0], cur[1]))
                cur = [a, b]
        out.append((foot, dc, dia, cur[0], cur[1]))
    return out


_FASTENER_WORDS = ("screw", "bolt", "nut", "washer", "pin", "insert", "standoff", "dowel", "rivet", "shaft")


def _is_fastener(name: str) -> bool:
    n = name.lower()
    return any(w in n for w in _FASTENER_WORDS)


_MATE_CACHE: Dict[tuple, list] = {}


def screw_access(parts: List[Tuple[str, object]], skip: Sequence[str] = (), reach: float = 30.0,
                 budget_s: float = 25.0, max_holes: int = 400, joints: Optional[List[Dict]] = None,
                 order: Optional[Sequence[str]] = None, only: Optional[set] = None) -> List[Dict]:
    """For every screw-sized hole (ACCESS_BANDS: M2-M5 and 1/4-20, taps, clearances, inserts) in a printed part: is there a straight, clear line of sight of
    ``reach`` mm out of at least one end (for a driver or hex key)? Parts that move relative to the holed part
    (different groups of a swept joint) do not block: they can be moved out of the way during assembly.
    With an assembly ``order`` (part names, first fitted first), a hole in the k-th part is checked with only the
    parts fitted up to then (parts not in the list count as always present). An entry may be a list of names: a
    sub-assembly built on the bench (its holes see only its own earlier parts), then fitted as one unit. Returns the blocked holes."""
    import manifold3d
    t0 = time.process_time()
    mfs = {n: _manifold(s) for n, s in parts}
    if any(m is None for m in mfs.values()):
        return []
    groups = []
    for j in joints or []:
        gs = [set(j.get("moving") or [])] + [set(c.get("moving") or []) for c in (j.get("coupled") or [])]
        groups.append((gs, j))

    def movers(a, b):
        """The joints that move a and b relative to each other."""
        out = []
        for gs, j in groups:
            ga = next((i for i, g in enumerate(gs) if a in g), -1)
            gb = next((i for i, g in enumerate(gs) if b in g), -1)
            if ga != gb:
                out.append((j, gb == 0))
        return out

    def movable(a, b):
        return bool(movers(a, b))

    def stays_on(a, b, m, near):
        """Does part b (moving relative to a) cover the probe `near` in every pose of the joints between them? A
        horn turning about its own axis under a fork arm does; a part that slides or swings off the hole end does
        not. Joints without an axis (or not revolute) are assumed to move it clear."""
        for j, b_moves in movers(a, b):
            if j.get("type", "revolute") != "revolute" or not j.get("axis") or j.get("coupled"):
                return False
            (p, d), (r0, r1) = j["axis"], j.get("range") or (0, 0)
            for u in np.linspace(float(r0), float(r1), 9):
                M = _rot_matrix(np.asarray(p, float), np.asarray(d, float), u if b_moves else -u)
                if (near ^ m.transform(M)).volume() < 0.05:
                    return False
        return True

    axes = []
    for gs, j in groups:
        if j.get("axis") and j.get("type", "revolute") == "revolute":
            p_, d_ = (np.asarray(v, float) for v in j["axis"])
            axes.append((p_, d_ / np.linalg.norm(d_)))

    def pin_bore(o, d):
        """Is this bore coaxial with a revolute JOINT axis (a hinge pin, not a screw)?"""
        return any(abs(abs(float(np.dot(d, ad))) - 1) < 1e-3 and np.linalg.norm((o - ap) - np.dot(o - ap, ad) * ad) < 0.3
                   for ap, ad in axes)

    boxes = {n: m.bounding_box() for n, m in mfs.items()}
    shapes = dict(parts)
    # order entries are part names, or lists: a sub-assembly built on the bench and then fitted as one unit. Lists
    # nest (a jaw + finger pair built first, then fitted into the gripper unit). A hole in a part is checked with only
    # the earlier entries of the (innermost) list it belongs to present, whole sub-units included.
    path: Dict[str, Tuple[int, ...]] = {}

    def _walk(entries, prefix):
        for i, e in enumerate(entries):
            if isinstance(e, (list, tuple)):
                _walk(e, prefix + (i,))
            else:
                path[e] = prefix + (i,)
    _walk(list(order or []), ())

    def present(other, hname):
        """Is `other` already fitted when `hname`'s screws are driven?"""
        if not order or hname not in path:
            return True
        pre = path[hname][:-1]
        if other not in path:
            return not pre                    # parts outside the order are always there, but not on the bench
        po = path[other]
        return po[:len(pre)] == pre and po[len(pre)] <= path[hname][len(pre)]
    def orient(d):
        z = np.array([0, 0, 1.0])
        v = np.cross(z, d); sn = np.linalg.norm(v); cs = z @ d
        if sn < 1e-9:
            return np.eye(3) if cs > 0 else np.diag([1, -1, -1.0])
        K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]]) / sn
        ang = np.arctan2(sn, cs)
        return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K

    def mates_of(name, o, d, dia, a0, a1):
        """Parts this hole's screw fastens: touching either hole end with a coaxial hole of their own. Pure geometry,
        so cached by fingerprints (the feature audit re-runs this check once per plugged feature)."""
        cands = []
        ends = []
        for t_end, sign in ((a1, 1.0), (a0, -1.0)):
            start = o + d * (t_end + sign * 0.4)
            lo, hi = np.minimum(start, start + sign * d * 1.5) - dia, np.maximum(start, start + sign * d * 1.5) + dia
            ends.append((start, sign))
            for other in mfs:
                if other == name or _is_fastener(other) or other in cands:
                    continue
                ob = boxes[other]
                if not any(lo[k] > ob[k + 3] or ob[k] > hi[k] for k in range(3)):
                    cands.append(other)
        if not cands:
            return []
        try:
            from pcad import geom_key
            key = (geom_key(shapes[name]), tuple(np.round(o, 3)), tuple(np.round(d, 4)), round(dia, 3), round(a0, 3),
                   round(a1, 3), tuple(sorted((c, geom_key(shapes[c])) for c in cands)))
        except Exception:
            key = None
        if key is not None and key in _MATE_CACHE:
            return _MATE_CACHE[key]
        mates = []
        for start, sign in ends:
            near = manifold3d.Manifold.cylinder(1.5, dia * 0.42, dia * 0.42, 12).transform(
                np.hstack([orient(sign * d), start[:, None]]))
            for other in cands:
                if other in mates or (near ^ mfs[other]).volume() < 0.02:
                    continue
                sh = shapes.get(other)
                coax = sh is not None and any(abs(abs(float(np.dot(d2, d))) - 1) < 1e-3 and
                                              np.linalg.norm((o2 - o) - np.dot(o2 - o, d) * d) < 0.3
                                              for o2, d2, _, _, _ in _access_holes(sh))
                if coax:                           # what the screw threads into has its own hole there (a servo case
                    mates.append(other)            # boss, an insert); a tube wall or a plain block is not fastened
        if key is not None:
            if len(_MATE_CACHE) > 4096:
                _MATE_CACHE.clear()
            _MATE_CACHE[key] = mates
        return mates

    def driven_with(name, o, d, dia, a0, a1):
        """The part whose fitting drives this hole's screw: a screw in part A that fastens part B (B touching the
        hole's end) goes in when B is fitted, if B comes later in the order."""
        if not order or name not in path:
            return name
        ref = name
        for other in mates_of(name, o, d, dia, a0, a1):
            if other in path and path[other] > path[ref]:
                ref = other
        return ref

    def shaft_bore(name, o, d, dia, a0, a1):
        """Does something other than a screw run through this bore (an axle, a shock shaft, a dowel)? Then it is a
        shaft or bearing bore of a screw's size, not a screw hole: no driver goes into it (the RC basher's 5.2 mm
        stub axle bore and 3.2 mm shock shaft bore were flagged, Nov 20)."""
        ln = a1 - a0 - 0.2                      # inside the bore only (past its ends it would meet the next plate on
        if ln <= 0.05:                          # a real screw joint); a thin lip's bore too (a 1 mm one was missed)
            return False
        core = manifold3d.Manifold.cylinder(ln, dia * 0.3, dia * 0.3, 12).transform(
            np.hstack([orient(d), (o + d * (a0 + 0.1))[:, None]]))
        cb = core.bounding_box()
        hit = False
        for other, m in mfs.items():
            ob = boxes[other]
            if other == name or any(cb[k] > ob[k + 3] or ob[k] > cb[k + 3] for k in range(3)):
                continue
            if (core ^ m).volume() < 0.05:
                continue
            if any(w in other.lower() for w in ("screw", "bolt", "insert", "rivet")):
                return False                    # a screw (or the insert it threads into) is in it: a screw hole
            hit = True
        return hit

    blocked = []
    count = 0
    for name, shp in parts:
        if name in skip or (only is not None and name not in only):
            continue
        for o, d, dia, a0, a1 in _access_holes(shp):
            if pin_bore(o, d):
                continue                        # a hinge-pin bore on a JOINT axis, not a screw hole
            if shaft_bore(name, o, d, dia, a0, a1):
                continue                        # an axle or shaft runs through it
            count += 1
            if count > max_holes or time.process_time() - t0 > budget_s:
                return blocked
            when = driven_with(name, o, d, dia, a0, a1)
            # the screw is no wider than the narrowest coaxial hole it passes: an M4 insert hole (Ø5.6) under a Ø4.5
            # clearance hole in the part it fastens takes an M4 screw and an M4 driver, not a Ø5.6 one
            sdia = dia
            for other in mates_of(name, o, d, dia, a0, a1):
                for o2, d2, dia2, _, _ in _access_holes(shapes[other]):
                    if abs(abs(float(np.dot(d2, d))) - 1) < 1e-3 and np.linalg.norm((o2 - o) - np.dot(o2 - o, d) * d) < 0.3:
                        sdia = min(sdia, dia2)
            clear_end = False
            by = []
            for t_end, sign in ((a1, 1.0), (a0, -1.0)):
                start = o + d * (t_end + sign * 0.4)
                probe = manifold3d.Manifold.cylinder(reach, sdia * 0.42, sdia * 0.42, 16)
                # orient the probe (built along +Z from 0) along sign*d from `start`
                z = np.array([0, 0, 1.0]); w = sign * d
                v = np.cross(z, w); sn = np.linalg.norm(v); cs = z @ w
                if sn < 1e-9:
                    R = np.eye(3) if cs > 0 else np.diag([1, -1, -1.0])
                else:
                    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]]) / sn
                    ang = np.arctan2(sn, cs)
                    R = np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K
                M = np.hstack([R, start[:, None]])
                p = probe.transform(M)
                pb = p.bounding_box()
                # the first 2 mm out of the hole: a part there is what the screw fastens (a servo horn under a
                # fork arm). It blocks that end even when it moves relative to the holed part: turning the joint
                # does not take the horn away from the arm bolted to it
                near = manifold3d.Manifold.cylinder(2.0, sdia * 0.42, sdia * 0.42, 16).transform(M)
                hit = False
                blocker = None
                for other, m in mfs.items():
                    ob = boxes[other]
                    if any(pb[k] > ob[k + 3] or ob[k] > pb[k + 3] for k in range(3)):
                        continue
                    if other != name and _is_fastener(other):
                        continue
                    if other != name and movable(name, other):
                        if present(other, name) and (near ^ m).volume() >= 0.05 and stays_on(name, other, m, near):
                            hit, blocker = True, other
                            break
                        continue
                    if other != name and other != when and not present(other, when):
                        continue            # fitted later, or not on the bench: not there when this screw goes in
                    if (p ^ m).volume() >= 0.05:
                        hit, blocker = True, other
                        break
                if not hit:
                    clear_end = True
                    break
                by.append(blocker)                     # what stops this end (the message named none: a part left out of
                                                       # ASSEMBLY, so always present, had to be guessed)
            if not clear_end:
                mid = o + d * (a0 + a1) / 2
                blocked.append({"part": name, "at": [round(float(x), 1) for x in mid], "d": round(float(dia), 2),
                                "axis": [round(float(x), 3) for x in d], "by": by})
    return blocked


def one_sided_joints(meshes: dict, joints, near: float = 45.0, span: float = 90.0) -> list:
    """Joints whose moving link holds the axis from one side only: around each joint's axis (within ``near`` of it,
    ``span`` along it), the parts that do not turn with it occupy an axial stretch; the moving link and what it carries
    should have material beyond both ends of that stretch (a clevis: a motor's flange one side, a bearing the other).
    ``meshes``: {part: trimesh}; ``joints``: the program's JOINTS. Returns [{"joint", "side"}]. Dec 9: the YAM copy's
    J2 had a yoke and its J3 hung off a flange - the owner caught it."""
    out = []
    for j in joints or []:
        try:
            (o, a), moving = j["axis"], {j["part"], *j.get("carry", [])}
            o, a = np.asarray(o, float), np.asarray(a, float) / np.linalg.norm(a)
        except Exception:
            continue
        mv, st = [], []
        for n, m in meshes.items():
            if m is None or not len(getattr(m, "vertices", [])):
                continue
            v = np.asarray(m.vertices)
            t = (v - o) @ a
            r = np.linalg.norm((v - o) - np.outer(t, a), axis=1)
            k = (r < near) & (np.abs(t) < span)
            if not k.any():
                continue
            (mv if n in moving else st).append(t[k])
        if not mv or not st:
            continue
        tm, ts = np.concatenate(mv), np.concatenate(st)
        mlo, mhi = tm.min(), tm.max()                            # (extremes: a far plate is few vertices
        slo, shi = ts.min(), ts.max()                            #  beside a motor's many)
        moving_clevis = mlo < slo - 0.3 and mhi > shi + 0.3     # (the turning link straddles what it turns about)
        fixed_clevis = slo < mlo - 0.3 and shi > mhi + 0.3      # (or a yoke on the fixed side straddles it: J2;
        #   a stub shaft ends 0.5 inside its bearing plate)
        if not (moving_clevis or fixed_clevis):
            out.append({"joint": j.get("name", j["part"]), "side": "only beyond one end of what it turns about"})
    return out
