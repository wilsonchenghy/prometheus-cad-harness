"""
Incremental rebuilds: a disk cache of what a build computes from geometry, keyed by the geometry itself, so the next
build (an edit to one part, the next round of a design, a MOTION pose, another design that shares a bought part)
recomputes only what changed.

What is cached (each keyed by a content fingerprint of the input shapes, ``strong_key``, plus the arguments):
  - "bool":  build123d booleans (fuse / cut / intersect) and fillets / chamfers on solids (occ_runner._memo_booleans:
             the in-process memo, with this as its second tier). Exact: the result is stored as a binary BREP
             (BinTools: bit-exact doubles), read back as the same geometry.
  - "mesh":  the manifold3d meshes the checks use (kinematics._manifold: mass, interference, MOTION, access, ...).
             Exact: the same float32 vertices and triangles rebuild the same Manifold.
Only results that took longer than MIN_S to compute are written (a cheap box minus a hole is quicker to redo than to
read). Writes are atomic (tmp + rename): concurrent builds share the cache safely.

The key also carries a salt: the OCP / build123d / manifold3d versions and CACHE_VERSION (bump it when what a cached
function computes changes), so a library upgrade never reads an old result.

    PROMETHEUS_INCR=0               off (every build computes everything, as before)
    PROMETHEUS_INCR_DIR=path        where (default ~/.cache/prometheus/incr)
    PROMETHEUS_INCR_MAX_GB=4        pruned to this size, least recently used first
    python -m occ_services.incr_cache stats|clear
"""
from __future__ import annotations

import hashlib
import json
import os
import time
from pathlib import Path
from typing import Optional

CACHE_VERSION = 9                                              # (9: shapes stored without triangulation)
MIN_S = float(os.environ.get("PROMETHEUS_INCR_MIN_S", "0.008"))   # (a read is ~2 ms)
STATS = {"bool_hits": 0, "bool_puts": 0, "mesh_hits": 0, "mesh_puts": 0, "saved_s": 0.0, "key_s": 0.0}


def enabled() -> bool:
    return os.environ.get("PROMETHEUS_INCR", "1") != "0"


def root() -> Path:
    return Path(os.environ.get("PROMETHEUS_INCR_DIR", str(Path.home() / ".cache" / "prometheus" / "incr")))


_SALT = None


def _salt() -> str:
    global _SALT
    if _SALT is None:
        parts = [str(CACHE_VERSION)]
        for m in ("OCP", "build123d", "manifold3d", "trimesh"):
            try:
                from importlib.metadata import version
                parts.append(f"{m}={version({'OCP': 'cadquery-ocp-novtk'}.get(m, m))}")
            except Exception:                                  # noqa: BLE001
                parts.append(f"{m}=?")
        _SALT = "|".join(parts)
    return _SALT


# ---------------------------------------------------------------------------------------------------------------------
# content fingerprint
# ---------------------------------------------------------------------------------------------------------------------

_LOCAL: dict = {}                                              # TShape -> fingerprint in its own frame (LRU)


class _Held:
    """a shape's fingerprint kept on its build123d wrapper (shape._prom_lk), with the TShape it is of. build123d
    deep-copies and pickles every attribute of a shape it moves or sends: a copy shares this (and fails the TShape
    check, so it is recomputed), a pickle drops it."""
    __slots__ = ("ts", "lk")

    def __init__(self, ts, lk):
        self.ts, self.lk = ts, lk

    def __deepcopy__(self, memo):
        return self

    def __copy__(self):
        return self

    def __reduce__(self):
        return (type(None), ())


def _held(shape, ts):
    h = getattr(shape, "_prom_lk", None)
    return h.lk if isinstance(h, _Held) and h.ts == ts else None


def strong_key(shape) -> str:
    """A fingerprint of a shape for a cache that outlives the process: _local_key of the shape in its own frame (its
    geometry, exact), computed once per TShape however often it is placed, then its placement (the exact transform)
    and orientation. Built again the same way, a shape gets the same key in another process. (pcad.geom_key, which
    keys the in-process memo without the cache, takes one point a face, rounded.)"""
    import struct
    from OCP.TopLoc import TopLoc_Location
    w = shape.wrapped if hasattr(shape, "wrapped") else shape
    ts = w.TShape()
    held = _held(shape, ts) if shape is not w else None   # kept on the wrapper: lives as long as the shape
    lk = held if held is not None else _LOCAL.get(ts)
    if lk is not None:
        if ts in _LOCAL:
            _LOCAL[ts] = _LOCAL.pop(ts)                        # most recently used last
    else:
        from OCP.TopAbs import TopAbs_FORWARD
        lk = _local_key(w.Located(TopLoc_Location()).Oriented(TopAbs_FORWARD))
        if len(_LOCAL) >= 256:                                 # (it holds the TShapes alive: small, or a build
            for k_ in list(_LOCAL)[:64]:                       #  keeps every intermediate shape - 250 MB on the
                del _LOCAL[k_]                                 #  cycloidal drive, past its 4 GB cap)
        _LOCAL[ts] = lk
    if shape is not w and held is None:
        try:
            shape._prom_lk = _Held(ts, lk)
        except Exception:                                      # noqa: BLE001
            pass
    loc = w.Location()
    if loc.IsIdentity():
        place = "I"
    else:
        t = loc.Transformation()
        place = hashlib.sha1(struct.pack("12d", *(t.Value(i, j) for i in (1, 2, 3) for j in (1, 2, 3, 4)))).hexdigest()[:20]
    return f"{lk}@{place}{int(w.Orientation())}"


def keep_keys_on_copy() -> None:
    """copy.deepcopy of a build123d shape makes new TShapes with the same geometry (the same fingerprint): the copy
    inherits its original's key instead of being walked again (pcad's builders and programs deep-copy a lot)"""
    try:
        from build123d.topology import shape_core
    except Exception:                                          # noqa: BLE001
        return
    Shape = shape_core.Shape
    if getattr(Shape, "_prometheus_copy_keys", False):
        return
    orig = Shape.__deepcopy__

    def deepcopy(self, memo):
        res = orig(self, memo)
        try:
            ts = self.wrapped.TShape()
            lk = _held(self, ts) or _LOCAL.get(ts)
            if lk is not None and getattr(res, "wrapped", None) is not None:
                res._prom_lk = _Held(res.wrapped.TShape(), lk)
        except Exception:                                      # noqa: BLE001
            pass
        return res
    Shape.__deepcopy__ = deepcopy
    Shape._prometheus_copy_keys = True


def keep_compounds_whole() -> None:
    """build123d's ``Compound(children=[...])`` takes each child out of the Compound it was in, and that Compound
    rebuilds its shape without it. Under the statement cache a pose's program gets the modelled pose's child objects
    back and builds its Compound from them: the modelled pose's part shrank (the robot dog's 4-header ``hdr_bus`` to
    one header, Nov 27: 9 false 0 mm near misses with every bus plug, the real closest passes hidden; found because
    its SolidCraft port, whose parts are loaded fresh, did not report them). A child that is already in a Compound
    is now given as a shallow copy (the same geometry, label, colour and placement), so no Compound loses a part."""
    try:
        from build123d import Compound
    except Exception:                                          # noqa: BLE001
        return
    if getattr(Compound, "_prometheus_whole", False):
        return
    import copy as _copy
    orig = Compound.__init__

    def init(self, *a, children=None, **kw):
        if children:
            kept = []
            for c in children:
                if getattr(c, "parent", None) is not None:
                    # (not copy.copy: build123d's __copy__ deep-copies the child WITH its parent, so every child of
                    #  a board's model copied the whole model: the Pi 5's ~2700 solids, minutes and gigabytes. Its
                    #  own subtree only, the geometry shared as __copy__ shares it)
                    c2 = _copy.deepcopy(c, {id(c.parent): None})
                    if c.wrapped is not None and c2.wrapped is not None:
                        c2.wrapped.TShape(c.wrapped.TShape())
                    try:
                        c2.parent = None
                    except Exception:                          # noqa: BLE001
                        pass
                    kept.append(c2)
                else:
                    kept.append(c)
            children = kept
        orig(self, *a, children=children, **kw)
    init.__doc__ = orig.__doc__
    Compound.__init__ = init
    Compound._prometheus_whole = True


def _local_key(w) -> str:
    """the fingerprint of a shape in its own frame: every vertex, and per face its surface type, orientation, five
    points over its parameter range and its u / v directions at the middle, per edge its curve type and middle point -
    to 1e-7 mm, each list sorted so the order sub-shapes are stored in does not matter. Read
    from the geometry alone: meshing a shape, checking it or copying its topology leaves it unchanged (OCC's own
    binary form changes when a shape is meshed: an edge flag)."""
    import numpy as np
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
    from OCP.gp import gp_Pnt, gp_Vec
    from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE, TopAbs_VERTEX
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    t0 = time.perf_counter()
    h = hashlib.sha1(f"{int(w.ShapeType())}|".encode())
    pts = []
    ex = TopExp_Explorer(w, TopAbs_VERTEX)
    while ex.More():
        p = BRep_Tool.Pnt_s(TopoDS.Vertex(ex.Current()))
        pts.append((p.X(), p.Y(), p.Z()))
        ex.Next()
    fs = []
    fx = TopExp_Explorer(w, TopAbs_FACE)
    P, du, dv = gp_Pnt(), gp_Vec(), gp_Vec()
    while fx.More():
        f = TopoDS.Face(fx.Current())
        try:
            ad = BRepAdaptor_Surface(f)
            u0, u1, v0, v1 = ad.FirstUParameter(), ad.LastUParameter(), ad.FirstVParameter(), ad.LastVParameter()
            row = [float(int(ad.GetType())), float(int(f.Orientation()))]
            for su, sv in ((0.5, 0.5), (0.25, 0.25), (0.75, 0.25), (0.25, 0.75), (0.75, 0.75)):
                q = ad.Value(u0 + su * (u1 - u0), v0 + sv * (v1 - v0))
                row += [q.X(), q.Y(), q.Z()]
            ad.D1((u0 + u1) / 2, (v0 + v1) / 2, P, du, dv)
            for d in (du, dv):                                 # (directions, to 1e-9: a BRep round trip moves the
                n = d.Magnitude()                              #  derivatives in the 33rd digit)
                row += [round(d.X() / n, 9), round(d.Y() / n, 9), round(d.Z() / n, 9)] if n > 1e-12 else [0.0] * 3
        except Exception:                                      # noqa: BLE001
            row = [-1.0] * 23
        fs.append(row)
        fx.Next()
    es = []
    exx = TopExp_Explorer(w, TopAbs_EDGE)
    while exx.More():
        try:
            c = BRepAdaptor_Curve(TopoDS.Edge(exx.Current()))
            q = c.Value((c.FirstParameter() + c.LastParameter()) / 2)
            es.append((float(int(c.GetType())), q.X(), q.Y(), q.Z()))
        except Exception:                                      # noqa: BLE001
            es.append((-1.0, 0.0, 0.0, 0.0))
        exx.Next()
    for arr, ncol in ((pts, 3), (fs, 23), (es, 4)):
        # to 1e-7 mm (a BRep round trip moves some spline points by one ulp; designed numbers - 16.7875 - sit on
        # the boundaries of coarse roundings, not of this one); + 0.0: -0.0 hashes unlike 0.0
        x = np.round(np.asarray(arr, dtype=float).reshape(-1, ncol), 7) + 0.0
        x = x[np.lexsort(x.T[::-1])] if len(x) else x
        h.update(np.ascontiguousarray(x).tobytes())
    k = f"{len(pts)}v{len(fs)}f{h.hexdigest()}"
    STATS["key_s"] += time.perf_counter() - t0
    return k


# the harness code each kind of cached result comes from: an edit to it starts that kind afresh (a booleans' result
# depends on OpenCascade alone, in the salt)
NS_SOURCES = {"mesh": ("kinematics.py",), "common_vol": ("kinematics.py",), "part": ("occ_runner.py", "form_check.py"),
              "look_mesh": ("subd.py",), "unify": ("pcad.py", "form_check.py"), "viewglb": ("occ_runner.py",),
              "bought": ("pcad.py",)}
_SRC_HASH: dict = {}


def _source_hash(ns: str) -> str:
    h = _SRC_HASH.get(ns)
    if h is None:
        here = Path(__file__).resolve().parent
        d = hashlib.sha1()
        for fn in NS_SOURCES.get(ns, ()):
            try:
                d.update((here / fn).read_bytes())
            except OSError:
                d.update(fn.encode())
        h = _SRC_HASH[ns] = d.hexdigest()[:16]
    return h


def digest(*parts) -> str:
    """the cache key of a result: the salt, the code that computes this kind of result (NS_SOURCES), the parts"""
    return hashlib.sha1(repr((_salt(), _source_hash(str(parts[0])) if parts else "") + parts).encode()).hexdigest()


# ---------------------------------------------------------------------------------------------------------------------
# storage
# ---------------------------------------------------------------------------------------------------------------------

def _path(ns: str, k: str, ext: str) -> Path:
    return root() / ns / k[:2] / f"{k}{ext}"


def _touch(p: Path) -> None:
    try:
        os.utime(p, None)                                      # least recently USED goes first when pruning
    except OSError:
        pass


def _put_file(p: Path, write) -> None:
    try:
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_name(f"{p.name}.{os.getpid()}.tmp")
        write(str(tmp))
        os.replace(tmp, p)
        _maybe_prune()
    except Exception:                                          # noqa: BLE001 - a cache that cannot write is just cold
        try:
            os.unlink(tmp)
        except Exception:                                      # noqa: BLE001
            pass


def get_shape(ns: str, k: str, with_class: bool = False):
    """the TopoDS_Shape stored under k (and the build123d class name it was, with_class), or None"""
    p = _path(ns, k, ".bin")
    if not p.exists():
        return None
    try:
        from OCP.BinTools import BinTools
        from OCP.TopoDS import TopoDS_Shape
        s = TopoDS_Shape()
        BinTools.Read_s(s, str(p))
        if s.IsNull():
            return None
        _touch(p)
        kf = p.with_suffix(".key")                             # its own fingerprint, saved with it: no walk
        if kf.exists():
            try:
                _LOCAL[s.TShape()] = kf.read_text().strip()
            except Exception:                                  # noqa: BLE001
                pass
        if with_class:
            c = p.with_suffix(".cls")
            return s, (c.read_text().strip() if c.exists() else None)
        return s
    except Exception:                                          # noqa: BLE001
        return None


def put_shape(ns: str, k: str, topods, cls: Optional[str] = None) -> None:
    from OCP.BinTools import BinTools
    p = _path(ns, k, ".bin")
    if cls:
        _put_file(p.with_suffix(".cls"), lambda fn: Path(fn).write_text(cls))
    try:                                                       # (the result is keyed when it is used next anyway)
        from OCP.TopAbs import TopAbs_FORWARD
        if topods.Location().IsIdentity() and topods.Orientation() == TopAbs_FORWARD:
            lk = strong_key(topods).split("@")[0]
            _put_file(p.with_suffix(".key"), lambda fn: Path(fn).write_text(lk))
    except Exception:                                          # noqa: BLE001
        pass
    # without its triangulation (BinTools writes it by default): OCC keeps the mesh a face was last given and later
    # meshing reuses it, so a stored one (a check's coarse mesh) replayed into another build changed its meshes
    from OCP.BinTools import BinTools_FormatVersion
    _put_file(p, lambda fn: BinTools.Write_s(topods, fn, False, False, BinTools_FormatVersion.BinTools_FormatVersion_CURRENT))


def get_arrays(ns: str, k: str) -> Optional[dict]:
    p = _path(ns, k, ".npz")
    if not p.exists():
        return None
    try:
        import numpy as np
        with np.load(str(p), allow_pickle=False) as z:
            out = {n: z[n] for n in z.files}
        _touch(p)
        return out
    except Exception:                                          # noqa: BLE001
        return None


def put_arrays(ns: str, k: str, **arrays) -> None:
    import numpy as np

    def w(fn):
        with open(fn, "wb") as f:
            np.savez(f, **arrays)
    _put_file(_path(ns, k, ".npz"), w)


_LAST_PRUNE = [0.0]


def _maybe_prune(every_s: float = 300.0) -> None:
    if os.environ.get("STUDIO_WARM_WORKER"):                   # the warm server prunes when it is idle instead
        return
    now = time.time()
    if now - _LAST_PRUNE[0] < every_s:
        return
    _LAST_PRUNE[0] = now
    marker = root() / ".pruned"
    try:
        if marker.exists() and now - marker.stat().st_mtime < every_s:
            return
        marker.parent.mkdir(parents=True, exist_ok=True)
        marker.touch()
    except OSError:
        return
    prune()


LIVE = ("daemons", "designs", "journals", "warm", "live")   # (a running build's state: never pruned)


def prune(max_gb: Optional[float] = None) -> int:
    """The whole harness cache (every folder beside this one: check results, part exports, SolidCraft bodies, route
    memos ...) held to one budget, least recently used first: PROMETHEUS_INCR_MAX_GB, else 10 % of the disk's free
    space (2-20 GB). Only this folder had a cap; the rest grew without one (Dec 8: 2.5 GB on a 95 %-full disk). The
    live build state (LIVE) is left alone."""
    import shutil
    base = root().parent
    if max_gb is None:
        if os.environ.get("PROMETHEUS_INCR_MAX_GB"):
            max_gb = float(os.environ["PROMETHEUS_INCR_MAX_GB"])
        else:
            try:
                max_gb = max(2.0, min(20.0, shutil.disk_usage(str(base)).free / 2 ** 30 * 0.10))
            except OSError:
                max_gb = 4.0
    cap = max_gb * 1024 ** 3
    files = []
    for p in base.rglob("*"):
        try:
            rel = p.relative_to(base).parts
        except ValueError:
            continue
        if not rel or any(r in LIVE for r in rel[:2]) or not p.is_file():
            continue
        try:
            st = p.stat()
            files.append((st.st_atime if st.st_atime > st.st_mtime else st.st_mtime, st.st_size, p))
        except OSError:
            pass
    total = sum(sz for _, sz, _ in files)
    n = 0
    for _, sz, p in sorted(files):
        if total <= cap:
            break
        try:
            p.unlink()
            total -= sz
            n += 1
        except OSError:
            pass
    return n


def get_json(ns: str, k: str):
    p = _path(ns, k, ".json")
    try:
        v = json.loads(p.read_text())
        _touch(p)
        return v
    except Exception:                                          # noqa: BLE001
        return None


def put_json(ns: str, k: str, value) -> None:
    _put_file(_path(ns, k, ".json"), lambda fn: Path(fn).write_text(json.dumps(value)))


def memo_value(ns: str, fn, shapes, *args, min_s: float = None):
    """fn() through the cache: a JSON-able value computed from ``shapes`` (their strong keys) and ``args``"""
    if not enabled():
        return fn()
    try:
        k = digest(ns, tuple(strong_key(s) for s in shapes), args)
    except Exception:                                          # noqa: BLE001
        return fn()
    hit = get_json(ns, k)
    if hit is not None and "v" in hit:
        STATS["value_hits"] = STATS.get("value_hits", 0) + 1
        STATS["saved_s"] += float(hit.get("s", 0.0))
        return hit["v"]
    t = time.perf_counter()
    v = fn()
    dt = time.perf_counter() - t
    if dt >= (MIN_S if min_s is None else min_s):
        put_json(ns, k, {"v": v, "s": dt})
    return v


_SAME = "same"


def memo_shape(ns: str, fn, shape, *args):
    """fn() -> a shape, through the cache, for a pure function of ``shape`` (its fingerprint) and ``args``. A result
    that is ``shape`` itself (nothing to change) is remembered as such; the result keeps its build123d class."""
    if not enabled():
        return fn()
    try:
        k = digest(ns, strong_key(shape), args)
    except Exception:                                          # noqa: BLE001
        return fn()
    if get_json(ns, k) == _SAME:
        STATS["shape_hits"] = STATS.get("shape_hits", 0) + 1
        return shape
    got = get_shape(ns, k, with_class=True)
    if got is not None:
        import build123d
        w, cls = got
        cls = getattr(build123d, cls or "", None)
        if isinstance(cls, type) and issubclass(cls, build123d.Shape):
            STATS["shape_hits"] = STATS.get("shape_hits", 0) + 1
            if issubclass(cls, build123d.Compound) and cls is not build123d.Compound:
                r = cls(w)
                if type(r) is cls:
                    return r
            return cls.cast(w)
    t = time.perf_counter()
    out = fn()
    if time.perf_counter() - t >= MIN_S:
        if out is shape:
            put_json(ns, k, _SAME)
        elif getattr(out, "wrapped", None) is not None:
            put_shape(ns, k, out.wrapped, type(out).__name__)
    return out


# ---------------------------------------------------------------------------------------------------------------------
# manifold meshes (kinematics._manifold)
# ---------------------------------------------------------------------------------------------------------------------

def mesh_key(shape, tol: float) -> Optional[str]:
    try:
        return digest("mesh", strong_key(shape), float(tol))
    except Exception:                                          # noqa: BLE001
        return None


_NONE = "none"


def get_manifold(k: str):
    """(True, Manifold or None) on a hit (None: the shape is known not to mesh), (False, None) on a miss"""
    z = get_arrays("mesh", k)
    if z is None:
        return False, None
    try:
        if "none" in z:
            STATS["mesh_hits"] += 1
            return True, None
        import manifold3d
        import numpy as np
        mf = manifold3d.Manifold(manifold3d.Mesh(vert_properties=np.array(z["v"], dtype=np.float32),
                                                 tri_verts=np.array(z["t"], dtype=np.uint32)))
        if mf.status() != manifold3d.Error.NoError:
            return False, None
        STATS["mesh_hits"] += 1
        if "s" in z:
            STATS["saved_s"] += float(z["s"])
        return True, mf
    except Exception:                                          # noqa: BLE001
        return False, None


def put_manifold(k: str, mf, seconds: float) -> None:
    # every mesh is kept, however quick: a part whose exports came from the cache was never tessellated in this
    # process, and meshing it afresh could differ in the last bit from the mesh it got after its GLB export
    import numpy as np
    try:
        if mf is None:
            put_arrays("mesh", k, none=np.zeros(1), s=np.array(seconds))
        else:
            mm = mf.to_mesh()
            put_arrays("mesh", k, v=np.asarray(mm.vert_properties, dtype=np.float32),
                       t=np.asarray(mm.tri_verts, dtype=np.uint32), s=np.array(seconds))
        STATS["mesh_puts"] += 1
    except Exception:                                          # noqa: BLE001
        pass


def stats() -> dict:
    n, size = 0, 0
    for p in root().rglob("*"):
        if p.is_file():
            n += 1
            size += p.stat().st_size
    return {"dir": str(root()), "files": n, "mb": round(size / 1e6, 1)}


if __name__ == "__main__":
    import shutil
    import sys
    if sys.argv[1:2] == ["clear"]:
        shutil.rmtree(root(), ignore_errors=True)
        print("cleared", root())
    else:
        print(json.dumps(stats(), indent=1))
