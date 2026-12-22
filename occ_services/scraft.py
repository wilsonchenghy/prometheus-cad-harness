"""SolidCraft as a geometry backend for the harness.

SolidCraft (https://solidcraft.io, MIT / Apache-2.0) is a parametric CAD app with an editable feature timeline, a
desktop / browser UI, a headless CLI and an MCP server. This module lets a harness program take its ``parts`` from a
SolidCraft design, so every check (MOTION, interference, STRUCTURE, STANCE, drawings, renders, URDF / MJCF ...) runs on
geometry a person can open and edit in SolidCraft, with its history:

    import scraft
    NOTCH = 0                                    # a MOTION parameter, as in any program
    parts = scraft.parts("phone_stand.sc", NOTCH=NOTCH)

``parts(design, **params)`` sets each named SolidCraft parameter (``--param NAME=EXPR``, the file is not touched),
exports every body as STEP and loads it, one build123d shape per body, keyed by the body's name. Results are cached
by the design's bytes, the parameters and the CLI's version, so MOTION re-runs of an unchanged pose cost nothing.

``Session`` is a client of ``solidcraft-cli mcp`` (headless, or ``connect=True`` to drive the app a person has open):
the agent's side of co-design. ``design.build`` (``scdesign.py``) writes designs through it.

The CLI is found as ``$SOLIDCRAFT_CLI``, then ``solidcraft-cli`` on PATH, then a source build under
``~/tangency-labs/solidcraft`` or ``/home/user/tangency-labs/solidcraft``.
"""

from __future__ import annotations

import contextlib
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Optional

CACHE = Path(os.environ.get("SCRAFT_CACHE", Path.home() / ".cache" / "prometheus" / "scraft"))
_SOURCE_BUILDS = [Path.home() / "tangency-labs" / "solidcraft", Path("/home/user/tangency-labs/solidcraft")]


class SolidCraftError(RuntimeError):
    pass


def cli() -> str:
    """The solidcraft-cli executable, or raise with how to get one."""
    env = os.environ.get("SOLIDCRAFT_CLI")
    if env and Path(env).exists():
        return env
    found = shutil.which("solidcraft-cli")
    if found:
        return found
    for root in _SOURCE_BUILDS:
        for kind in ("release", "debug"):
            p = root / "target" / kind / "solidcraft-cli"
            if p.exists():
                return str(p)
    raise SolidCraftError("solidcraft-cli not found: install SolidCraft (https://solidcraft.io/download), or build it "
                          "(cargo build --release -p solidcraft-cli) and set SOLIDCRAFT_CLI")


_VERSION: dict = {}


def version() -> str:
    exe = cli()
    if exe not in _VERSION:
        out = subprocess.run([exe, "--version"], capture_output=True, text=True, timeout=60)
        st = os.stat(exe)
        _VERSION[exe] = (out.stdout.strip() or out.stderr.strip()) + f" {st.st_size}:{int(st.st_mtime)}"
    return _VERSION[exe]


def _run(args: list, timeout: float = 600, cwd: Optional[str] = None) -> subprocess.CompletedProcess:
    p = subprocess.run([cli(), *args], capture_output=True, text=True, timeout=timeout, cwd=cwd)
    if p.returncode != 0:
        raise SolidCraftError(f"solidcraft-cli {' '.join(map(str, args[:3]))} failed ({p.returncode}):\n"
                              f"{p.stderr.strip()[-3000:] or p.stdout.strip()[-3000:]}")
    return p


def _expr(v: Any) -> str:
    """A Python value as a SolidCraft expression: a bare number is given in the parameter's own unit."""
    if isinstance(v, bool):
        return "1" if v else "0"
    if isinstance(v, (int, float)):
        return repr(float(v)) if isinstance(v, float) else str(v)
    return str(v)


def _key(design: Path, params: dict, extra: str = "") -> str:
    h = hashlib.sha256()
    h.update(design.read_bytes())
    h.update(json.dumps({k: _expr(v) for k, v in sorted(params.items())}).encode())
    h.update(version().encode())
    h.update(extra.encode())
    h.update(b"scraft-cache-4")                  # bump when what a cache entry holds changes (2: volumes.json;
                                                 #  4: an unsound body is loaded from its mesh, not kept as read)
    return h.hexdigest()[:24]


WARM = os.environ.get("SCRAFT_WARM", "1") != "0"
WARM_AFTER_S = float(os.environ.get("SCRAFT_WARM_AFTER_S", "2"))


def _warm_file(design: Path) -> Optional[Path]:
    """where the warm copy of this design (these bytes, this CLI) lives, or None for a design that has none"""
    if not WARM or design.suffix != ".sc" or not design.is_file():
        return None
    try:
        if design.is_relative_to(CACHE / "warm"):      # (already one)
            return None
    except (AttributeError, ValueError):
        pass
    h = hashlib.sha256()
    with open(design, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return CACHE / "warm" / f"{h.hexdigest()[:20]}-{hashlib.sha1(version().encode()).hexdigest()[:8]}.sc"


def warm(design) -> Path:
    """The design to open: a warm copy of it where one exists. A .sc carries SolidCraft's computed geometry; written
    by another SolidCraft version that cache is stale and every open recomputes the whole design (the gallery's
    robot dog: 24 s, in every process that opens it: the viewer's worker, each MOTION pose's worker, the drawings,
    the agent's own edit). The first slow open saves the design again through the CLI in use (its cache fresh:
    0.4 s to open) under the cache, keyed by the design's bytes and the CLI, and every later open takes that copy.
    The document is the same (a save changes nothing but the cache): its bodies export byte for byte alike."""
    design = Path(design).resolve()
    w = _warm_file(design)
    return w if w is not None and w.exists() else design


def evaluate(design, **params) -> dict:
    """``solidcraft-cli eval``: the design's bodies measured (volume, area, centre of mass, bounding box ...), with
    the parameters set. A command script (.json) is run first."""
    design = Path(design).resolve()
    with tempfile.TemporaryDirectory(prefix="scraft_") as td:
        args = ["eval", str(warm(design)), "--json-out", f"{td}/m.json", "--quiet"]
        if params:
            Path(td, "p.json").write_text(json.dumps({k: _expr(v) for k, v in params.items()}))
            args += ["--params-file", f"{td}/p.json"]
        _run(args)
        return json.loads(Path(td, "m.json").read_text())


def body_names(measured: dict) -> list:
    bodies = measured.get("bodies") if isinstance(measured, dict) else None
    if isinstance(bodies, list):
        return [b.get("name") for b in bodies if isinstance(b, dict) and b.get("name")]
    if isinstance(bodies, dict):
        return list(bodies)
    raise SolidCraftError(f"no bodies in the measurement: {str(measured)[:300]}")


def export_bodies(design, out_dir, params: Optional[dict] = None, names: Optional[list] = None) -> dict:
    """Every body of ``design`` (with ``params`` set) as its own STEP file in ``out_dir``: {body name: path}."""
    design, out_dir = Path(design).resolve(), Path(out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    params = params or {}
    measured = evaluate(design, **params)
    if names is None:
        names = body_names(measured)
    vols = {b.get("name"): b.get("volume_mm3") for b in measured.get("bodies") or [] if isinstance(b, dict)}
    files, cmds = {}, []
    for i, n in enumerate(names):
        f = out_dir / f"{i:03d}.step"
        files[n] = f
        cmds.append({"command": "file.export", "params": {"path": str(f), "format": "step", "bodies": [n]}})
    script = out_dir / "export.json"
    script.write_text(json.dumps({"commands": cmds}))
    args = ["run", str(script), "--in", str(warm(design)), "--quiet"]
    if params:
        pf = out_dir / "params.json"
        pf.write_text(json.dumps({k: _expr(v) for k, v in params.items()}))
        args += ["--params-file", str(pf)]
    if design.suffix == ".json":                   # a command script: run it, then export from what it built
        build = out_dir / "built.sc"
        _run(["run", str(design), "--save", str(build), "--quiet"] + (args[4:] if params else []))
        args[3] = str(build)
        if params:
            args = args[:5]
    _run(args)
    (out_dir / "volumes.json").write_text(json.dumps({n: vols.get(n) for n in names}))
    (out_dir / "bodies.json").write_text(json.dumps({n: f.name for n, f in files.items()}))
    return files


MESH_CHORD = float(os.environ.get("SCRAFT_MESH_CHORD", "0.01"))   # mm: the fallback mesh's chord (see _check_body)
WARNINGS: list = []                                # bodies the bridge had to load another way (see parts())


def _mesh_solid(stl_path):
    """a closed STL as a B-rep solid: one planar face per triangle on shared vertices and edges (no sewing pass:
    80k triangles in seconds, not minutes)"""
    import numpy as np
    import trimesh
    from build123d import Solid
    from OCP.BRep import BRep_Builder
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex, BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire, \
        BRepBuilderAPI_MakeFace
    from OCP.TopoDS import TopoDS, TopoDS_Shell, TopoDS_Solid
    from OCP.gp import gp_Pnt
    m = trimesh.load(str(stl_path), force="mesh")
    m.merge_vertices()
    m.update_faces(m.nondegenerate_faces())
    V = np.asarray(m.vertices, dtype=float)
    verts = [BRepBuilderAPI_MakeVertex(gp_Pnt(*v)).Vertex() for v in V]
    edges: dict = {}

    def edge(i, j):
        k = (i, j) if i < j else (j, i)
        e = edges.get(k)
        if e is None:
            e = edges[k] = BRepBuilderAPI_MakeEdge(verts[k[0]], verts[k[1]]).Edge()
        return e if i < j else TopoDS.Edge(e.Reversed())
    bld = BRep_Builder()
    shell = TopoDS_Shell()
    bld.MakeShell(shell)
    for a, b_, c in np.asarray(m.faces):
        w = BRepBuilderAPI_MakeWire(edge(a, b_), edge(b_, c), edge(c, a))
        if w.IsDone():
            bld.Add(shell, BRepBuilderAPI_MakeFace(w.Wire(), True).Face())
    shell.Closed(True)
    sol = TopoDS_Solid()
    bld.MakeSolid(sol)
    bld.Add(sol, shell)
    out = Solid(sol)
    if out.volume < 0:
        out = Solid(TopoDS.Solid(sol.Reversed()))
    return out


_VOLS: dict = {}


def _volumes(design, params) -> dict:
    """{body: volume mm3} of the design at ``params``, measured once (through the open session when there is one)"""
    design = Path(design)
    k = (str(design), design.stat().st_mtime_ns, json.dumps(params, sort_keys=True, default=str), os.getpid())
    if k not in _VOLS:
        e = _SESS.get(str(design))
        got = _daemon_batch(design, params, [{"command": "inspect_design", "params": {"measure": True, "sketches": False}}]) \
            if DAEMON else None
        if got is not None:
            rows = (got[-1] if isinstance(got[-1], dict) else {}).get("bodies") or []
            _VOLS[k] = {b.get("name"): b.get("volume_mm3") for b in rows}
        elif SESSION and e is not None and e["pid"] == os.getpid():     # (_session_export left it at these params)
            rows = e["s"].call("inspect_design", measure=True, sketches=False).get("bodies") or []
            _VOLS[k] = {b.get("name"): b.get("volume_mm3") for b in rows}
        else:
            _VOLS[k] = {b.get("name"): b.get("volume_mm3") for b in evaluate(design, **params).get("bodies") or []}
    return _VOLS[k]


def _check_body(design, params, d: Path, name: str, shape, want):
    """``shape`` as loaded from SolidCraft's STEP against SolidCraft's own volume for the body. OCCT can read a STEP
    shape back unsoundly (pcad's ball bearing, balls trimmed into the races: invalid and 1.6-10 % too big, from
    OCCT's own STEP as from SolidCraft's, while SolidCraft reads and measures it right): then the body is loaded
    from SolidCraft's own tessellation instead (a faceted solid, its volume within the
    chord of the true one), and the swap is recorded in ``WARNINGS``. A body neither way agrees on raises."""
    try:
        sound = shape.is_valid
    except Exception:
        sound = False
    if not sound:                                  # a posed body's STEP (its coordinates moved, B-splines and all)
        try:                                       # can read back a hair out of tolerance: OCCT's ShapeFix mends it
            from OCP.ShapeFix import ShapeFix_Shape     # (the desk arm's posed forearm, Dec 5: "B-Rep invalid" while
            from build123d import Shape                 #  the same body at the zero pose read clean); kept only when
            sf = ShapeFix_Shape(shape.wrapped)          #  sound and the same volume (cast: it may hand back a
            sf.Perform()                                #  compound, which Solid() wrapped into an invalid shape - the
            fixed = Shape.cast(sf.Shape())              #  Microduck's head, Dec 8)
            if fixed.is_valid and abs(fixed.volume - shape.volume) <= 1e-6 * max(1.0, abs(shape.volume)):
                shape, sound = fixed, True
        except Exception:
            pass
    if not want:
        if sound:
            return shape
        try:                                       # (session exports carry no volumes: all bodies measured once)
            want = _volumes(design, params).get(name)
        except SolidCraftError:
            want = None
        if not want:
            return shape
    got = shape.volume
    sound = _sound(shape)
    if abs(got - want) <= 1e-4 * max(1.0, abs(want)) and sound:
        return shape
    stl = d / (Path(name.replace("/", "_")).name + ".fallback.stl")
    e = _SESS.get(str(Path(design)))
    if not stl.exists() and DAEMON:
        _daemon_batch(design, params, [{"command": "file.export", "params": {
            "path": str(stl), "format": "stl", "bodies": [name], "chord": MESH_CHORD}}])
    if not stl.exists() and SESSION and e is not None and e["pid"] == os.getpid():   # the open session: no new
        e["s"].batch([{"command": "file.export", "params": {                       # process, no recompute (10 s
            "path": str(stl), "format": "stl", "bodies": [name], "chord": MESH_CHORD}}])    # a body before)
    if not stl.exists():
        script = d / "fallback.json"
        script.write_text(json.dumps({"commands": [{"command": "file.export", "params": {
            "path": str(stl), "format": "stl", "bodies": [name], "chord": MESH_CHORD}}]}))
        args = ["run", str(script), "--in", str(warm(design)), "--quiet"]
        if params:
            pf = d / "params.json"
            pf.write_text(json.dumps({k: _expr(v) for k, v in params.items()}))
            args += ["--params-file", str(pf)]
        _run(args)
    mesh = _mesh_solid(stl)
    if abs(mesh.volume - want) <= 5e-2 * max(1.0, abs(want)):     # (the chords cut inside curved faces: a small,
                                                                    # finely curved body loses a few %; one such
                                                                    # body stopped a whole quadruped's build at 1.03 %)
        WARNINGS.append({"body": name, "design": str(design), "step_volume": round(got, 3),
                         "solidcraft_volume": round(want, 3), "loaded": "mesh", "mesh_volume": round(mesh.volume, 3),
                         **({} if sound else {"why": "OCCT reads SolidCraft's STEP of it as an invalid solid"})})
        return mesh
    if not sound:                                  # the right volume, unsound, and no mesh either: the build's
        return shape                               # validity checks say so (never silently a wrong body)
    raise SolidCraftError(f"{design.name}: body {name!r} reads {got:.3f} mm3 from SolidCraft's STEP and "
                          f"{mesh.volume:.3f} from its mesh; SolidCraft measures {want:.3f}")


def _sound(shape) -> bool:
    try:
        return bool(shape.is_valid)
    except Exception:
        return False


UNIFY = os.environ.get("SCRAFT_UNIFY", "1") != "0"


def _unify(solid):
    """SolidCraft shows a body by its *logical* faces (one per surface), while its STEP export writes the kernel's
    faces, which a boolean can leave split along a line on one plane or cylinder. Merge those back (OCCT's
    ShapeUpgrade_UnifySameDomain: same surface, same geometry), so the harness sees the faces SolidCraft shows (and
    its "seams" check does not count split faces that are not on the model)."""
    from build123d import Solid
    try:
        from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
        u = ShapeUpgrade_UnifySameDomain(solid.wrapped, True, True, True)
        u.Build()
        out = Solid(u.Shape())
        if out.is_valid and abs(out.volume - solid.volume) <= 1e-6 * max(1.0, abs(solid.volume)):
            return out
    except Exception:
        pass
    return solid


def _load_step(path, unify: Optional[bool] = None):
    from build123d import import_step, Compound, Solid
    unify = UNIFY if unify is None else unify
    shape = import_step(str(path))
    solids = shape.solids() if hasattr(shape, "solids") else [shape]
    solids = [_unify(Solid(s.wrapped)) if unify else Solid(s.wrapped) for s in solids]
    if len(solids) == 1:
        return solids[0]
    return Compound(children=solids) if solids else shape


def _unify_shape(shape):
    from build123d import Compound, Solid
    solids = shape.solids() if hasattr(shape, "solids") else [shape]
    solids = [_unify(Solid(x.wrapped)) if UNIFY else Solid(x.wrapped) for x in solids]
    return solids[0] if len(solids) == 1 else (Compound(children=solids) if solids else shape)


def _vertices(shape):
    """the points a rigid move is read from, in the shape's own order: every vertex, every edge's middle (a
    revolved disc's vertices all lie on its seam, one line, which leaves its turn about that line open: the glass
    bottle's liner was placed 3 mm off by a turn its vertices could not see)"""
    import numpy as np
    from OCP.BRep import BRep_Tool
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.TopAbs import TopAbs_EDGE, TopAbs_VERTEX
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    out = []
    ex = TopExp_Explorer(shape.wrapped, TopAbs_VERTEX)
    while ex.More():
        q = BRep_Tool.Pnt_s(TopoDS.Vertex(ex.Current()))
        out.append((q.X(), q.Y(), q.Z()))
        ex.Next()
    ex = TopExp_Explorer(shape.wrapped, TopAbs_EDGE)
    while ex.More():
        e = TopoDS.Edge(ex.Current())
        if not BRep_Tool.Degenerated_s(e):
            c = BRepAdaptor_Curve(e)
            q = c.Value(0.5 * (c.FirstParameter() + c.LastParameter()))
            out.append((q.X(), q.Y(), q.Z()))
        ex.Next()
    from OCP.BRepAdaptor import BRepAdaptor_Surface          # and every face's middle (a surface that bulges
    from OCP.TopAbs import TopAbs_FACE                       #  between edges that stay put)
    ex = TopExp_Explorer(shape.wrapped, TopAbs_FACE)
    while ex.More():
        f = BRepAdaptor_Surface(TopoDS.Face(ex.Current()))
        q = f.Value(0.5 * (f.FirstUParameter() + f.LastUParameter()), 0.5 * (f.FirstVParameter() + f.LastVParameter()))
        out.append((q.X(), q.Y(), q.Z()))
        ex.Next()
    return np.array(out, dtype=float)


def _rigid(A, B, tol: float = 1e-7):
    """the rigid move (R, t), B = R A + t, of two vertex lists in the same order, or None (not one: a body whose
    shape changed, or a mirror)"""
    import numpy as np
    if A.shape != B.shape or len(A) < 3:
        return None
    ca, cb = A.mean(0), B.mean(0)
    size = max(1.0, float(np.ptp(A, axis=0).max()))
    if np.linalg.svd(A - ca, compute_uv=False)[-1] < 1e-6 * size:      # flat or on a line: the move is not pinned
        return None
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    if float(np.abs((A - ca) @ R.T + cb - B).max()) > tol * size or np.linalg.det(R) < 0.5:
        return None
    return R, cb - R @ ca


def _detached(shape):
    """a copy of the reference shape on no assembly: the program puts the parts it gets into its result Compound,
    and build123d's moved() deep-copies a shape with its parent - the whole assembly, once per moved body (the robot
    dog's poses: 1 GB and 10 s more each, then out of memory in MOTION's workers)"""
    #   Not copy.copy: build123d's __copy__ is a deepcopy, of the parent too (and of the geometry, by
    #   BRepBuilderAPI_Copy), so it was the very trap: on the monocopter, the drill and the 5-inch quad every pose
    #   worker copied the assembly once per part, past 4 GB (Nov 28). A part with no children of its own is copied
    #   field by field here, off its parent, onto a new handle on the same geometry (the same TShape: the mesh and
    #   check caches hit, and placing the copy leaves the original); one with children (a board's pads) is deep
    #   copied with its parent left out, then put back on the same geometry.
    import copy
    try:
        from build123d.topology.shape_core import downcast
    except ImportError:
        from build123d.topology import downcast
    w = getattr(shape, "wrapped", None)
    kids = list(getattr(shape, "children", ()) or ())
    if not kids and hasattr(shape, "__dict__"):
        c = shape.__class__.__new__(shape.__class__)
        for k, v in shape.__dict__.items():
            if k in ("_NodeMixin__parent", "_NodeMixin__children"):
                continue
            c.__dict__[k] = copy.copy(v) if isinstance(v, (dict, list)) else v
    else:
        memo = {}
        par = getattr(shape, "parent", None)
        if par is not None:
            memo[id(par)] = None
        c = copy.deepcopy(shape, memo)
    if w is not None:
        c.wrapped = downcast(w.Located(w.Location()))
    try:
        c.parent = None
    except Exception:
        pass
    return c


def _rigid_location(R, t):
    """a build123d Location that is exactly a rigid move (OCC's rotation form, from a quaternion, plus a translation):
    gp_Trsf.SetValues with a fitted matrix (orthonormal to ~1e-15) leaves a general transform with a scale, and the
    robot dog's MOTION poses then crashed or ran out of memory meshing such shapes"""
    import numpy as np
    from build123d import Location
    from OCP.gp import gp_Mat, gp_Quaternion, gp_Trsf, gp_Vec
    U, _, Vt = np.linalg.svd(R)                        # the nearest exact rotation
    Q = U @ Vt
    q = gp_Quaternion(gp_Mat(*[float(Q[i, j]) for i in range(3) for j in range(3)]))
    T = gp_Trsf()
    T.SetRotation(q)
    T.SetTranslationPart(gp_Vec(float(t[0]), float(t[1]), float(t[2])))
    return Location(T)


_REF: dict = {}                                    # (design, mtime, body) -> (vertices, the checked shape): a pose


def _load_body(design: Path, params: dict, d: Path, name: str, f: str, want):
    """one exported body as a harness shape. SolidCraft writes a moved body with its coordinates moved (no
    placement), so every MOTION pose's export was a new shape to the harness: meshed, keyed and checked again (the
    glass bottle's cap: its thread re-meshed at each of 6 poses). When the export is the reference pose's body
    rigidly moved (the same vertices in the same order, to 1e-7 of its size), the reference shape - merged and
    checked once - comes back placed by that move: the build123d way (Pos * Rot * part), so the harness's mesh and
    check caches hit as for a build123d program."""
    k = (str(design), design.stat().st_mtime_ns, name)
    ref = _REF.get(k) if RIGID else None
    data = (d / f).read_bytes()
    i = data.find(b"DATA;")                            # (the header carries the time it was written)
    h = hashlib.sha1(data[i:] if i >= 0 else data).hexdigest()
    if ref is not None and ref[2] == h:                # the very same body: not even read
        STATS["same"] += 1
        return _detached(ref[1])
    same = _BY_HASH.get(h)                             # the same body of another version of the design (a build
    if same is not None:                               # that changed one part leaves the rest byte for byte)
        STATS["same"] += 1
        _REF[k] = (same[0], same[1], h)
        return _detached(same[1])
    brep, vfile = _body_files(h)                       # merged and checked by an earlier process: read back
    if ref is None and brep.exists() and vfile.exists():      # (BREP: 0.02 s for the phone stand's 26 bodies,
        import numpy as np                                     #  against 0.85 s to parse STEP and merge again)
        from build123d import import_brep
        try:
            shape, V = import_brep(str(brep)), np.load(vfile)
            STATS["brep"] += 1
            _REF[k] = (V, _detached(shape), h)
            _BY_HASH[h] = (V, _REF[k][1])
            return shape
        except Exception:
            pass
    raw = _load_step(d / f, unify=False)
    V = _vertices(raw)
    if ref is not None and ref[0].shape == V.shape and \
            float(abs(ref[0] - V).max()) <= 1e-9 * max(1.0, float(abs(V).max())):
        STATS["same"] += 1
        return _detached(ref[1])
    if ref is not None:
        m = _rigid(ref[0], V)
        if m is not None:
            R, t = m
            import numpy as np
            if np.allclose(R, np.eye(3), atol=1e-12) and np.allclose(t, 0.0, atol=1e-9):
                return _detached(ref[1])
            STATS["rigid"] += 1
            return _detached(ref[1]).moved(_rigid_location(R, t))
    shape = _check_body(design, params, d, name, _unify_shape(raw), want)
    STATS["loaded"] += 1
    try:                                               # for the next process (atomic: MOTION's workers race)
        import numpy as np
        from build123d import export_brep, import_brep
        tmp = brep.with_name(f".{brep.name}.{os.getpid()}")
        export_brep(shape, str(tmp))
        if not import_brep(str(tmp)).is_valid:       # a sound body can read back from BREP a hair out of tolerance
            from OCP.ShapeFix import ShapeFix_Shape   # (the Microduck's head, Dec 8: valid here, "invalid" in every
            from build123d import Shape               #  later round): the copy kept is the mended one
            sf = ShapeFix_Shape(import_brep(str(tmp)).wrapped)
            sf.Perform()
            export_brep(Shape.cast(sf.Shape()), str(tmp))
        np.save(str(tmp) + ".npy", V)
        os.replace(str(tmp) + ".npy", vfile)
        os.replace(tmp, brep)
    except Exception:
        pass
    if len(_REF) > 4000:
        _REF.clear()
        _BY_HASH.clear()
    _REF[k] = (V, _detached(shape), h)
    _BY_HASH[h] = (V, _REF[k][1])
    return shape


_BY_HASH: dict = {}                                # STEP content hash -> (vertices, the checked shape), this process
BODIES = CACHE / "bodies"                          # the same across processes and designs, by content


def _body_files(h: str):
    """where a body of this content is kept once merged and checked: <cache>/bodies/<hash>.brep (+ .pts.npy), one
    copy for every version of every design it appears in"""
    d = _mk(BODIES)                                   # ("v3": bodies whose kept copy reads back sound, Dec 8)
    return d / f"{h}.v3.brep", d / f"{h}.v3.pts.npy"


STATS = {"rigid": 0, "loaded": 0, "same": 0, "brep": 0, "warmed": 0, "hash": 0}
RIGID = os.environ.get("SCRAFT_RIGID", "1") != "0"


_LOCK = threading.RLock()                          # (re-entrant: daemon() is reached from under parts()'s lock)
LOADED: dict = {}                                  # every design parts() read in this process (the viewer watches them)


def parts(design, prefix: str = "", only: Optional[list] = None, rename: Optional[dict] = None, **params) -> dict:
    """A harness ``parts`` dict from a SolidCraft design: {body name: build123d shape}, world placed, in mm.

    ``params``: SolidCraft parameters to set (their names as in the design). ``rename``: {body name: part name}.
    ``only``: the bodies to take (default all). Cached under ``$SCRAFT_CACHE`` by content."""
    design = Path(design)
    if not design.is_absolute():
        design = Path.cwd() / design
    design = design.resolve()
    LOADED[str(design)] = None
    try:                                           # its content is an input of the program (reactive re-runs)
        import reactive
        reactive.watch_file(design)
    except Exception:
        pass
    key = _key(design, params)
    d = CACHE / key
    with _LOCK:
        try:                                       # an export of no bodies is a server that held another document
            if (d / "bodies.json").exists() and not json.loads((d / "bodies.json").read_text()):   # (Dec 8): again
                shutil.rmtree(d, ignore_errors=True)
        except (OSError, ValueError):
            shutil.rmtree(d, ignore_errors=True)
        if not (d / "bodies.json").exists():
            tmp = Path(tempfile.mkdtemp(prefix=key + "_", dir=str(_mk(CACHE))))
            done = False
            if DAEMON:                             # the design's warm server (shared by every process: nothing
                try:                               # is opened or recomputed; one batch sets the pose and exports)
                    done = _daemon_export(design, tmp, params)
                except SolidCraftError as e:
                    if "no parameter" in str(e):
                        raise
                    done = False
                try:                               # (nothing from it: the file itself, in a fresh session)
                    if done and not json.loads((tmp / "bodies.json").read_text()):
                        done = False
                except (OSError, ValueError):
                    done = False
            if not done and SESSION:
                try:
                    _session_export(design, tmp, params)
                except SolidCraftError:            # (the CLI path: a fresh process, the same answer)
                    _SESS.pop(str(design), None)
                    export_bodies(design, tmp, params)
            elif not done:
                export_bodies(design, tmp, params)
            try:
                tmp.rename(d)
            except OSError:                        # another process got there first, or a stale folder without
                if (d / "bodies.json").exists():   # bodies.json (an interrupted export: every later load failed)
                    shutil.rmtree(tmp, ignore_errors=True)
                else:
                    shutil.rmtree(d, ignore_errors=True)
                    tmp.rename(d)
        names = json.loads((d / "bodies.json").read_text())
    rename = rename or {}
    out, groups = {}, {}
    vols = json.loads((d / "volumes.json").read_text()) if (d / "volumes.json").exists() else {}
    probes = {n.split("#", 1)[0]: f for n, f in names.items() if n.endswith("#probe")}
    exact, src_id = {}, {}
    for base, f in probes.items():                     # a bought part: the exact stored shape, placed by its probe
        if only is not None and base not in only:
            continue
        M = probe_transform(_load_step(d / f, unify=False))
        L0 = (part_meta(design).get(base) or {}).get("location")
        src_id[base] = f"{f}:{_data_hash(d / f)}:{L0}"   # (what its placement check is keyed by, with its export)
        src = stored_shape(design, base) if M is not None else None
        if src is not None and sidecar_file(design, f"{base}.brep") is None:
            # read back from the Import's STEP inside the design, with no BREP kept beside it (a fresh clone: the
            # sidecar is a cache, not committed): trusted only when OCCT read it soundly. A pcad ball bearing comes
            # back invalid (its balls trimmed into the races) and a few % too big: then the body is loaded as
            # SolidCraft exports it, checked against SolidCraft's own volume and its tessellation when need be
            # (_check_body), as every other body is (Dec 5: an invalid bearing stopped a pan-tilt head's checks)
            want = sum(v for n, v in vols.items() if (n == base or n.startswith(base + "#")) and v)
            inst = bool((part_meta(design).get(base) or {}).get("instance_of"))
            try:                                       # (a placed maker's model: SolidCraft read it, the volumes agree
                sound = (src.is_valid or inst) and (not want or abs(src.volume - want) <= (1e-3 if inst else 1e-4)
                                                    * max(1.0, want))   # - Damiao's J4310 has two solids OCCT
            except Exception:                          #  calls invalid, and its re-export was 291 MB; Dec 9)
                sound = False
            if not sound:
                WARNINGS.append({"body": base, "design": str(design), "probe": "its STEP reads back unsound: "
                                 "SolidCraft's export used"})
                src = None
        if src is not None:
            L0 = (part_meta(design).get(base) or {}).get("location")
            inst = (part_meta(design).get(base) or {}).get("instance_of")
            if not L0 and inst:                        # (a placed copy: its own-frame record is its part file's -
                srcf = Path(design).resolve().parent / inst[0]   # without it the maker's motors sat 10-20 mm off)
                L0 = (part_meta(srcf).get(inst[1]) or {}).get("location") if srcf.exists() else None
            if not L0:
                exact[base] = _place(src, M)
            else:                                      # its own-frame shape: the stored (exact) shape taken back
                exact[base] = _place_own(_unplaced(src, L0), M, L0)   # through its placement, in memory (a saved
                #   own-frame BREP derived on an earlier run came back mis-placed: the drone's camera / battery read
                #   as moved after board() on the released SolidCraft)
    verified = _verified(design)
    for n, f in names.items():
        if n.endswith("#probe"):
            continue
        base = n.split("#", 1)[0] if "#" in n else n          # "brg_rear#0", "#1" ...: one multi-solid part
        if only is not None and base not in only:
            continue
        if base in exact:
            if base not in verified:                       # (checked once per version of the design: later poses
                groups.setdefault(base, []).append(("export", d / f))     # trust the probe, the export unread)
            continue
        groups.setdefault(base, []).append(_load_body(design, params, d, n, f, vols.get(n)))
    newly = []
    vkeys = {}
    for base, ex in exact.items():                     # trust it only where it sits where SolidCraft has the body
        if base in verified:
            groups[base] = [ex]
            continue
        exports = [p for k, p in groups.get(base, []) if k == "export"]
        vkeys[base] = hashlib.sha1((src_id.get(base, "") + "|" + "|".join(_data_hash(p) for p in exports))
                                   .encode()).hexdigest()
        if (CACHE / "verified" / vkeys[base]).exists():   # (the same probe, shape and export as in a version already
            groups[base] = [ex]                           #  checked: a save that left this part alone, 34 STEP
            newly.append(base)                            #  reads and boxes on the robot dog every save)
            continue
        loaded = [_load_step(p, unify=False) for k, p in groups.get(base, []) if k == "export"]
        from build123d import Compound as _C
        there = loaded[0] if len(loaded) == 1 else _C(children=[s for x in loaded for s in x.solids()]) if loaded else None
        if there is not None and not there.solids():  # SolidCraft's body exports as nothing (the drill's battery
            WARNINGS.append({"body": base, "design": str(design), "probe": "SolidCraft's export of it is empty: "
                             "the exact shape used, placed by its probe"})   # cable, Nov 28): nothing to place by
            there = None                              #   but the probe, which still moves with it
        if there is None or _bbox_close(ex, there, max(1e-2, 5e-3 * _diag(ex))):   # (relative: OCC's box of a
            #   swept B-spline is loose, and not the same for the same surface written twice: 0.31 mm on the 5-inch
            #   quad's 40 mm battery lead; a body moved apart from its probe by hand is moved by more)
            groups[base] = [ex]
            if there is not None:
                newly.append(base)
        else:
            WARNINGS.append({"body": base, "design": str(design), "probe": "moved apart from its part: SolidCraft's "
                             "export used"})
            groups[base] = [_check_body(design, params, d, base, there, None)]
    if newly:
        _verified(design, add=newly)
        for base in newly:
            if base in vkeys:
                try:
                    (_mk(CACHE / "verified") / vkeys[base]).touch()
                except OSError:
                    pass
    from build123d import Compound
    meta = part_meta(design)
    for base, shapes in groups.items():
        shp = shapes[0] if len(shapes) == 1 else \
            Compound(children=[s for sh in shapes for s in (sh.solids() if hasattr(sh, "solids") else [sh])])
        m = meta.get(base) or {}
        if m.get("label"):
            if str(m["label"]).startswith("board:") and not isinstance(shp, Compound):
                from build123d import Location as _Loc   # (a board is a Compound in the harness, as boards.board makes
                loc = shp.location                       #  it: wrapped with its placement kept as the Location)
                shp = Compound(children=[shp.located(_Loc())]).moved(loc)
            shp.label = m["label"]
        if m.get("color"):
            try:
                from build123d import Color
                shp.color = Color(*m["color"])
            except Exception:
                pass
        kcol = m.get("solid_colors") or []
        if kcol and not str(m.get("label", "")).startswith("board:") and len(shp.solids()) == len(kcol):
            try:                                         # each solid in its own colour again (the look, the renders)
                from build123d import Color, Solid
                kids = []
                for so, c in zip(shp.solids(), kcol):
                    so = Solid(so.wrapped)
                    if c:
                        so.color = Color(*_rgb(c))
                    kids.append(so)
                lab = getattr(shp, "label", None)
                shp = Compound(children=kids)
                if lab:
                    shp.label = lab
            except Exception:
                pass
        out[prefix + rename.get(base, base)] = shp
    return out


def paint(design, colors: Optional[dict] = None, bought=(), session=None, extra=None) -> int:
    """Give every body of a design the colour the harness's viewer shows it in, saved into the design (so it opens
    coloured in SolidCraft): the program's COLORS ({part: (r, g, b)}), a bought part's own colour (scdesign.shape's
    meta), bought parts dark, the rest the renderer's palette in turn. Bodies "name#k" take name's colour; probes are
    left alone. Returns the number of bodies painted. ``session``: paint through it (the person's open window,
    show_live) instead of a headless one, and save it to its own file."""
    from render_mesh import PALETTE, PURCHASED_RGB
    colors, meta, bought = dict(colors or {}), part_meta(design), set(bought)
    hexc = lambda c: "#%02x%02x%02x" % tuple(int(round(float(v) * (255 if max(c) <= 1 else 1))) for v in tuple(c)[:3])
    with (contextlib.nullcontext(session) if session is not None else Session(design=str(design))) as s:
        if extra:                                     # the program's own parts (cables, plugs): into the copy too, so
            have = {b["name"].split("#")[0] for b in s.call("inspect_design")["bodies"]}   # it opens as the build
            for name, path in extra:                  # the checks saw (Dec 8: the wiring was only in model.step)
                if name not in have and os.path.exists(path):
                    try:
                        got = s.batch([{"command": "file.insert_step", "params": {
                            "path": str(Path(path).resolve()), "flatten": True, "name": name, "link": False}}],
                                    verbose=True)                  # (embedded: no "Linked files" prompt)
                    except SolidCraftError as e:          # (its STEP reader refuses some swept cables: the rest
                        print(f"{name}: not imported: {str(e)[:300]}", file=sys.stderr)   #  still go in)
                        continue
                    new = (got.get("results") or [{}])[0].get("created_bodies") or []
                    s.batch([{"command": "body.rename", "params": {"body": b, "name": name if len(new) == 1
                                                                    else f"{name}#{k}"}} for k, b in enumerate(new)])
        by_colour: dict = {}
        k = 0
        for b in s.call("inspect_design")["bodies"]:
            name = b["name"]
            if name.endswith("#probe"):
                continue
            part = name.split("#")[0]
            kcol = (meta.get(part) or {}).get("solid_colors") or []
            k_ = int(name.split("#")[1]) if "#" in name and name.split("#")[1].isdigit() else 0
            if part in colors:
                c = colors[part]
            elif k_ < len(kcol) and kcol[k_]:           # a bought part's own colour for this solid (its body #k)
                c = _rgb(kcol[k_])
            elif (meta.get(part) or {}).get("color"):
                c = meta[part]["color"]
            elif part in bought or any(w in part.lower() for w in ("servo", "motor", "bearing", "screw", "nut")):
                c = PURCHASED_RGB
            else:
                c, k = PALETTE[k % len(PALETTE)], k + 1
            by_colour.setdefault(hexc(c), []).append(name)
        for col, bodies in by_colour.items():
            s.call("call_command", id="appearance.assign", params={"bodies": bodies, "color": col})
        if session is not None:
            s.call("call_command", id="file.save", params={})
        else:
            s.save(str(design))
    return sum(len(v) for v in by_colour.values())


def live_key(design, colors: Optional[dict] = None) -> str:
    """the design's file and the colours it is shown in: what the open tab last showed (occ_runner, from_script)"""
    return hashlib.sha1(Path(design).read_bytes()
                        + json.dumps(sorted((colors or {}).items())).encode()).hexdigest()


def live_colors_file(design) -> Path:
    """the colours a round last painted the design's open tab in (the cache, not beside the design: no repo noise)"""
    return _mk(CACHE / "live") / (daemon_key(Path(design).resolve()) + ".json")


def show_built(design) -> bool:
    """right after a build wrote ``design``: shown in the person's SolidCraft tab if it is open there, in the colours
    the last round painted it (kept beside the design), before the program and the checks run: the geometry on
    screen in the build's time. The round's own paint then finds it current."""
    if live_design() != os.path.realpath(design):
        return False
    try:
        got = json.loads(live_colors_file(design).read_text())
        cols = {k: tuple(v) for k, v in (got.get("colors") or {}).items()}
        bought = got.get("bought") or ()
    except (OSError, ValueError, AttributeError):
        cols, bought = {}, ()
    if not show_live(design, cols, bought):
        return False
    live_colors_file(design).with_suffix(".key").write_text(live_key(design, cols))
    return True


def live_design(port: int = int(os.environ.get("SOLIDCRAFT_PORT", 7878))) -> Optional[str]:
    """The file of the design the person's SolidCraft window shows (the app open with its control port), else None."""
    if not _port_open(port):
        return None
    try:
        with Session(connect=f"127.0.0.1:{port}", timeout=20) as s:
            p = s.call("inspect_design").get("path")
        return os.path.realpath(p) if p else None
    except Exception:
        return None


def show_live(design, colors: Optional[dict] = None, bought=(), port: int = int(os.environ.get("SOLIDCRAFT_PORT", 7878))) -> bool:
    """If the person's SolidCraft window shows ``design``: read it again from disk (a rebuild wrote it) and paint it
    there, in their own tab, saved; no copy to open. False if the window shows something else (or has unsaved
    edits of theirs, which a reload would lose)."""
    if live_design(port) != os.path.realpath(design):
        return False
    with Session(connect=f"127.0.0.1:{port}") as s:
        if s.call("inspect_design").get("dirty"):
            return False
        s.call("call_command", id="file.revert_saved", params={})
        paint(design, colors, bought, session=s)
    return True


BOUGHT_WORDS = ("servo", "motor", "stepper", "nema", "screw", "bolt", "nut", "washer", "bearing", "insert", "shcs",
                "bhcs", "sg90", "sts3215", "mgn", "esp32", "arduino", "rpi", "lipo", "battery")
MADE_WORDS = ("retainer", "strap", "holder", "mount", "bracket", "housing", "seat", "cap", "cover", "plate", "boss",
              "clamp", "cradle", "case", "frame", "pocket", "spacer", "guard", "pad", "tray", "deck", "bay",
              "slot", "clip")                                                     # a part made for a bought one


def off_library(design) -> dict:
    """{body: why} for bought-looking bodies (a servo, a screw, a bearing...) that did not come from the harness's
    parts library (prometheus-* generators, or the harness's own imports): drawn as boxes / cylinders in SolidCraft, or
    imported from elsewhere. In SolidCraft + Prometheus mode the bought parts are the harness's, by code."""
    import re as _re
    ok, out = set(), {}
    for f in document(design).get("features") or []:
        if not isinstance(f, dict):
            continue
        src = str(f.get("file") or "")
        if src.endswith(".sc"):                                  # a linked design: its own bodies, checked in it
            sub = next((p for p in (Path(src), Path(design).parent / src, sidecar(design) / "linked" / src)
                        if p.is_file()), None)
            if sub is not None and Path(sub).resolve() != Path(design).resolve():
                out.update(off_library(sub))
                ok.update(n.split("#")[0] for n in f.get("body_names") or [])
                continue
        mine = f.get("type") == "import" and src.startswith(("prometheus-", "scd"))
        if f.get("type") == "move" and f.get("copy"):           # a copy of a library body is a library body
            mine = all(str(b).split("#")[0] in ok for b in (f.get("bodies") or []))   # (scdesign.shape's twins)
        for n in f.get("body_names") or []:
            if mine:
                ok.add(n.split("#")[0])
                continue
            ws = _re.split(r"[^a-z0-9]+", n.lower())
            if any(w.startswith(BOUGHT_WORDS) for w in ws) and not any(w.startswith(MADE_WORDS) for w in ws):
                out[n] = f"imported from {src}" if src else f"drawn with a '{f.get('type')}' feature"
    return {n: w for n, w in out.items() if n not in ok}


def _rgb(h: str):
    """'#rrggbb' -> (r, g, b) 0..1"""
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4))


def build_notes(design) -> list:
    """what scdesign did not get out of SolidCraft as asked when it wrote the design (<design>.parts/notes.json): an
    edge_break that left edges sharp ({"body", "asked", "edges", "applied", "left_sharp"}), a boolean fallback, a part
    SolidCraft could not import. The build reads the edge-break rows into its fillet_report (the "rounding" check), as
    pcad.edge_break's fallbacks are read for a build123d program."""
    f = sidecar_file(design, "notes.json")         # (beside the design, else inside it: a clone)
    try:
        out = json.loads(f.read_text()) if f is not None and f.exists() else []
    except Exception:
        return []
    return out if isinstance(out, list) else []


def fillet_rows(design) -> list:
    """build_notes(design)'s edge-break fallbacks as fillet_report rows (pcad.FILLET_LOG's shape, note "edge_break":
    measured by the looks check, never a blocking rounding failure, as for pcad.edge_break)"""
    rows = []
    for n in build_notes(design):
        if not isinstance(n, dict) or "left_sharp" not in n:
            continue
        edges, applied = int(n.get("edges") or 0), int(n.get("applied") or 0)
        rows.append({"asked": n.get("asked"), "got": n.get("asked") if applied else 0.0, "edges": edges, "applied": applied,
                     "done_frac": round(applied / edges, 3) if edges else 0.0,
                     "note": f"edge_break (SolidCraft body {n.get('body')!r}: {int(n.get('left_sharp') or 0)} edge(s) left sharp)",
                     "part": n.get("body")})
    return rows


def part_meta(design) -> dict:
    """{part: {"label", "color"}} of the parts scdesign.shape() inserted (<design>.parts/meta.json)"""
    f = sidecar_file(design, "meta.json")
    try:
        return json.loads(f.read_text()) if f is not None else {}
    except Exception:
        return {}


# ---- exact bought parts: the shape stored in the design, placed by its probe ---------------------------------------

PROBE = [(0.0, 0.0, 0.0), (0.6, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.5)]   # mm; every edge a different length


def probe_solid():
    """the tetrahedron ``scdesign.shape`` puts beside a bought part (``name#probe``): its four vertices, told apart by
    their edge lengths, give the rigid move the part has had since it was inserted"""
    from build123d import Solid, Shell, Face, Wire, Vector
    P = [Vector(*p) for p in PROBE]
    faces = [Face(Wire.make_polygon([P[a], P[b], P[c]], close=True)) for a, b, c in ((0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3))]
    return Solid(Shell(faces))


def _vertex_signature(V):
    import numpy as np
    D = np.linalg.norm(V[:, None, :] - V[None, :, :], axis=2)
    return [tuple(np.round(np.sort(D[i]), 4)) for i in range(len(V))]


def probe_transform(shape):
    """the 4 x 4 rigid transform taking PROBE to the probe body ``shape`` (None if it is not a clean probe)"""
    import numpy as np
    V = np.array([tuple(v) for v in shape.vertices()], dtype=float)
    P = np.array(PROBE, dtype=float)
    if len(V) != 4:
        return None
    sp, sv = _vertex_signature(P), _vertex_signature(V)
    try:
        order = [sv.index(sig) for sig in sp]            # each reference vertex's match, by its distances
    except ValueError:
        return None
    Q = V[order]
    cp, cq = P.mean(0), Q.mean(0)
    U, _, Wt = np.linalg.svd((P - cp).T @ (Q - cq))
    dgn = np.diag([1.0, 1.0, np.sign(np.linalg.det(Wt.T @ U.T))])
    R = Wt.T @ dgn @ U.T
    t = cq - R @ cp
    if np.abs(P @ R.T + t - Q).max() > 1e-4:
        return None
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


_BLOBS: dict = {}


def sidecar(design) -> Path:
    """the folder beside a design for the bought parts OCCT cannot read back from STEP: <design>.parts/<name>.brep"""
    p = Path(design)
    return p.with_name(p.name + ".parts")


IN_DESIGN = "prometheus/parts"                     # the same files inside the .sc (scdesign.save): the design is whole


def sidecar_file(design, name: str) -> Optional[Path]:
    """<design>.parts/<name> when it is there, else that file taken out of the design's own archive (the sidecar is
    a cache: a fresh clone has the .sc alone, and scdesign.save writes the exact parts and meta.json into it too),
    else None"""
    import zipfile
    design = Path(design)
    f = sidecar(design) / name
    if f.exists():
        return f
    try:
        if not zipfile.is_zipfile(design):
            return None
        with zipfile.ZipFile(design) as z:
            entry = f"{IN_DESIGN}/{name}"
            if entry not in z.namelist():
                return None
            data = z.read(entry)
    except Exception:                              # noqa: BLE001
        return None
    try:
        f.parent.mkdir(parents=True, exist_ok=True)
        tmp = f.with_name(f".{f.name}.{os.getpid()}")
        tmp.write_bytes(data)
        os.replace(tmp, f)
        return f
    except OSError:                                # (a read-only checkout: the bytes are still worth a temp file)
        t = Path(tempfile.mkdtemp(prefix="scraft_side_")) / name
        t.write_bytes(data)
        return t


def _blob_shape(data: bytes):
    """a bought part's STEP (as kept inside the .sc) as a shape, read once per content: kept as BREP under the cache
    (parsing the robot dog's 34 STEPs took 5.4 s in every new process: each round's worker, each MOTION pose's)"""
    from build123d import export_brep, import_brep, import_step
    f = _mk(CACHE / "stored") / (hashlib.sha256(data).hexdigest()[:24] + ".brep")
    if f.exists():
        try:
            return import_brep(str(f))
        except Exception:
            pass
    with tempfile.NamedTemporaryFile(suffix=".step", delete=False) as t:
        t.write(data)
    try:
        shape = import_step(t.name)
    finally:
        os.unlink(t.name)
    try:                                               # atomic: parallel workers race
        tmp = f.with_suffix(f".tmp{os.getpid()}.brep")
        export_brep(shape, str(tmp))
        os.replace(tmp, f)
    except Exception:
        pass
    return shape


def carry_exact(design, shapes: dict) -> list:
    """write ``shapes`` ({bought part: its exact build123d shape, as inserted}) into ``design`` (IN_DESIGN, as
    scdesign.save does for a new design), for a design saved before the design carried them: the parts whose Import
    STEP OCCT reads back unsound (pcad's ball bearings), so a clone checks them exact and fast. Each must sit where the
    design inserted it (bounding box within 0.05 mm) and measure as SolidCraft measures it. Returns the entries."""
    import zipfile
    from build123d import export_brep
    design = Path(design).resolve()
    vols = _volumes(design, {})
    with zipfile.ZipFile(design) as z:
        have = set(z.namelist())
    out = []
    for name, shp in shapes.items():
        entry = f"{IN_DESIGN}/{name}.brep"
        if entry in have:
            continue
        st = stored_shape(design, name)
        if st is not None and not _bbox_close(shp, st, 0.05):
            raise SolidCraftError(f"{name}: the shape given is not where the design inserted it")
        want = vols.get(name)
        if want and abs(shp.volume - want) > 1e-3 * want:
            raise SolidCraftError(f"{name}: {shp.volume:.3f} mm3, SolidCraft measures {want:.3f}")
        tmp = Path(tempfile.mkdtemp(prefix="scraft_carry_")) / f"{name}.brep"
        export_brep(_detached(shp), str(tmp))
        with zipfile.ZipFile(design, "a", compression=zipfile.ZIP_DEFLATED) as z:
            z.write(str(tmp), entry)
        out.append(entry)
    _BLOBS.clear()
    return out


def stored_shape(design: Path, name: str):
    """the exact shape a bought part was inserted as: <design>.parts/<name>.brep when scdesign kept one (a shape
    OCCT cannot read back from STEP), else its Import feature's STEP, kept inside the .sc"""
    import zipfile
    key = (str(design), design.stat().st_mtime_ns, name)
    if key in _BLOBS:
        return _BLOBS[key]
    shape = None
    brep = sidecar_file(design, f"{name}.brep")
    if brep is not None:
        from build123d import import_brep
        shape = import_brep(str(brep))
    elif zipfile.is_zipfile(design):
        with zipfile.ZipFile(design) as z:
            doc = json.loads(z.read("document.json"))
            f = next((f for f in doc.get("features") or [] if f.get("type") == "import" and f.get("name") == name
                      and f.get("step_blob")), None)
            if f is not None:
                blob = z.read(f["step_blob"])
                shape = _blob_shape(blob) if blob.strip() else None   # (an assembly keeps its placed parts'
                #   imports as empty blobs: their shapes are in the part files; Dec 9)
                try:
                    if shape is not None and not shape.solids():
                        shape = None
                except Exception:                      # noqa: BLE001
                    shape = None
    if shape is None:                                  # a copy of another inserted part (scdesign.shape's twins: a
        src = (part_meta(design).get(name) or {}).get("copy_of")   # SolidCraft copy, no Import feature of its own)
        if src and src != name:
            shape = stored_shape(design, src)
    if shape is None:                                  # a placed copy of a linked part (scdesign.place): that part's
        inst = (part_meta(design).get(name) or {}).get("instance_of")   # own stored shape, in its own frame
        src = Path(design).resolve().parent / inst[0] if inst else None
        if src is not None and src.exists():
            shape = stored_shape(src, inst[1])
    if shape is None:                                  # inserted in one of its linked designs (scdesign.place)
        for sub in sorted((sidecar(design) / "linked").glob("*.sc")):
            shape = stored_shape(sub, name)
            if shape is not None:
                break
    _BLOBS[key] = shape
    return shape


def _unplaced(shape, L0):
    """``shape`` (a part as inserted, its placement L0 applied) brought back to its own frame, the geometry rewritten
    and its Location the identity: what <name>.own.brep holds"""
    import numpy as np
    from build123d import Compound, Solid
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.gp import gp_Trsf
    A = np.eye(4)
    A[:3, :] = np.array(L0, dtype=float)
    Ai = np.linalg.inv(A)
    t = gp_Trsf()
    t.SetValues(*[float(Ai[i][j]) for i in range(3) for j in range(4)])
    out = BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape()
    return Compound(children=[Solid(x.wrapped) for x in Compound(out).solids()])   # (a Compound at the identity,
    #  its solids baked: what a board's own.brep reads back as)


def _place(shape, M):
    from build123d import Location, Compound, Solid
    from OCP.gp import gp_Trsf
    tr = gp_Trsf()
    tr.SetValues(*[float(M[i][j]) for i in range(3) for j in range(4)])
    moved = shape.moved(Location(tr))
    sol = moved.solids() if hasattr(moved, "solids") else [moved]
    return Solid(sol[0].wrapped) if len(sol) == 1 else Compound(children=[Solid(x.wrapped) for x in sol])


def _derive_own(src, L0, own_brep) -> None:
    """``src`` (the part as inserted: its placement L0 baked into the geometry) moved back by L0's inverse, baked,
    written as <design>.parts/<name>.own.brep: what scdesign.shape kept beside the design, rebuilt when the sidecar
    is missing (a fresh clone commits meta.json only), so a placed board keeps its Location for the board checks"""
    try:
        import numpy as np
        from build123d import Compound, Solid, export_brep
        from OCP.gp import gp_Trsf
        from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
        A = np.eye(4)
        A[:3, :] = np.array(L0, dtype=float)
        t = gp_Trsf()
        t.SetValues(*[float(A[i][j]) for i in range(3) for j in range(4)])
        from OCP.TopAbs import TopAbs_SOLID
        from OCP.TopExp import TopExp_Explorer
        from OCP.TopLoc import TopLoc_Location
        from OCP.TopoDS import TopoDS
        inv, sol = t.Inverted(), []
        ex = TopExp_Explorer(src.wrapped, TopAbs_SOLID)
        while ex.More():                       # solid by solid: its own location (STEP keeps a placed part's solid
            sub = ex.Current()                 # located) baked into the geometry with L0 taken out, so the own-frame
            T = inv.Multiplied(sub.Location().Transformation())   # shape carries no location: one left on it was
            w = BRepBuilderAPI_Transform(sub.Located(TopLoc_Location()), T, True).Shape()   # composed into the
            sol.append(Solid(TopoDS.Solid(w)))  # placement again (the robot dog's battery: at twice its position, so
            ex.Next()                          # its board check read it as moved after board())
        if not sol:
            raise ValueError("no solid in the stored shape")
        own = sol[0] if len(sol) == 1 else Compound(children=sol)
        own_brep.parent.mkdir(parents=True, exist_ok=True)
        tmp = own_brep.with_name(f".{own_brep.name}.{os.getpid()}")
        export_brep(own, str(tmp))
        os.replace(tmp, own_brep)
    except Exception as e:                             # noqa: BLE001  (the placed shape is still used, unlocated)
        WARNINGS.append({"body": own_brep.name, "probe": f"own-frame shape not derived: {e}"})


def _place_own(own_brep, M, L0):
    """a part inserted with a placement L0 (``Pos(...) * board(...)``): its own-frame shape (kept beside the design)
    with the whole move (the probe's M after L0) as its Location, the way build123d holds a placed part (the board
    checks rebuild the board at shape.location and compare); the geometry is not rewritten"""
    import numpy as np
    from build123d import Location, import_brep
    from OCP.gp import gp_Trsf
    A = np.eye(4)
    A[:3, :] = np.array(L0, dtype=float)
    total = np.asarray(M, dtype=float) @ A
    t = gp_Trsf()
    t.SetValues(*[float(total[i][j]) for i in range(3) for j in range(4)])
    own = import_brep(str(own_brep)) if isinstance(own_brep, (str, Path)) else own_brep
    return own.moved(Location(t))


def _diag(a) -> float:
    try:
        return float(a.bounding_box().diagonal)
    except Exception:
        return 0.0


def _bbox_close(a, b, tol=1e-3) -> bool:
    ba, bb = a.bounding_box(), b.bounding_box()
    return max(abs(x - y) for x, y in zip((ba.min.X, ba.min.Y, ba.min.Z, ba.max.X, ba.max.Y, ba.max.Z),
                                          (bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z))) <= tol


def _data_hash(path) -> str:
    """a STEP file's content without its header (which carries the time it was written)"""
    data = Path(path).read_bytes()
    i = data.find(b"DATA;")
    return hashlib.sha1(data[i:] if i >= 0 else data).hexdigest()


def _verified(design: Path, add: Optional[list] = None) -> set:
    """bought parts whose probe placement was checked against SolidCraft's own export for this version of the
    design (its bytes): later poses place them by the probe without reading the export (one file per version)"""
    h = hashlib.sha256(design.read_bytes()).hexdigest()[:16]
    f = _mk(CACHE) / f"verified_{h}.json"
    have = set(json.loads(f.read_text())) if f.exists() else set()
    if add:
        have |= set(add)
        tmp = f.with_suffix(f".tmp{os.getpid()}")
        tmp.write_text(json.dumps(sorted(have)))
        tmp.replace(f)
    return have


SESSION = os.environ.get("SCRAFT_SESSION", "1") != "0"
_SESS: dict = {}


def _session(design: Path) -> dict:
    """the long-lived headless session on ``design`` for this process: opened once, reopened when the file changes,
    never shared across a fork (MOTION's workers open their own). {s, defaults, current, pid, mtime}."""
    st = design.stat()
    e = _SESS.get(str(design))
    if e is None or e["pid"] != os.getpid() or e["mtime"] != st.st_mtime_ns:
        if e is not None and e["pid"] == os.getpid():
            try:
                e["s"].close()
            except Exception:
                pass
        sess = Session(design=design)
        rows = sess.execute("parameters.list").get("parameters") or []
        defaults = {r["name"]: r.get("expression") for r in rows if r.get("source") == "user"}
        e = _SESS[str(design)] = {"pid": os.getpid(), "mtime": st.st_mtime_ns, "s": sess, "defaults": defaults,
                                  "current": dict(defaults)}
    return e


def _session_set(e: dict, design: Path, params: dict) -> None:
    """``params`` set on the session's design; parameters a previous call set and this one does not go back to the
    file's expressions"""
    want = dict(e["defaults"])
    unknown = [k for k in params if k not in want]
    if unknown:
        raise SolidCraftError(f"{design.name}: no parameter {unknown} in the design")
    want.update({k: _expr(v) for k, v in params.items()})
    changed = {}
    for k, v in want.items():
        if e["current"].get(k) != v:
            got = e["s"].call("set_parameter", name=k, value=v)
            if isinstance(got, dict) and got.get("errors"):
                raise SolidCraftError(f"{design.name}: {k} = {v}: {got['errors']}")
            e["current"][k] = v
            changed[k] = v
    for c in _link_sets(design, changed):
        e["s"].execute(c["command"], **c["params"])


def _session_export(design: Path, out_dir: Path, params: dict) -> None:
    """export_bodies through one long-lived MCP session per design and process: the design is opened once, a pose
    only sets its parameters and exports (0.4 s for the actuator's 123 bodies, against ~12 s for two CLI runs that
    reopen and recompute it). No volumes.json here: a body OCCT reads as invalid is measured on its own
    (_check_body)."""
    e = _session(design)
    _session_set(e, design, params)
    sess = e["s"]
    info = sess.call("inspect_design", measure=False, sketches=False)
    names = [b["name"] for b in (info.get("bodies") or []) if b.get("visible", True) or str(b["name"]).endswith("#probe")]   # (probes are hidden in the design, read here)
    files, cmds = {}, []
    for i, n in enumerate(names):
        f = out_dir / f"{i:03d}.step"
        files[n] = f
        cmds.append({"command": "file.export", "params": {"path": str(f), "format": "step", "bodies": [n]}})
    sess.batch(cmds)
    (out_dir / "bodies.json").write_text(json.dumps({n: f.name for n, f in files.items()}))


_NAMES: dict = {}                                  # (design, mtime) -> its visible body names, from the server


def _daemon_batch(design, params: dict, cmds: list) -> Optional[list]:
    """``cmds`` run on the design's warm server with ``params`` set, as one batch under the server's lock (a MOTION
    pose's worker and the viewer's round share the server: nothing interleaves). The design is opened there if it
    is not the file as it is now (saved by a build, or by the person in the app); parameters the last caller set and
    this one does not go back to the file's. Returns the steps' results, None without a server."""
    design = Path(design).resolve()
    s = daemon(design)
    if s is None:
        return None
    key = daemon_key(design)
    with _daemon_lock(key):
        st = _daemon_state(key)
        try:
            mt = design.stat().st_mtime_ns
        except OSError:
            mt = None
        same = st.get("design") == str(design) and st.get("mtime_ns") == mt
        if same:                                     # (the state says it holds this file: a build that saved it there
            try:                                     #  may have moved its document on after the save - undone to a
                cur = s.call("inspect_design", measure=False, sketches=False)   # checkpoint: then the file again)
                same = Path(str(cur.get("path") or "")).resolve() == Path(design).resolve()   # (not "dirty": a
                #   pose's parameters, set here, make it so)
            except SolidCraftError:
                same = False
        if not same:
            s.call("open", path=str(design))
            st = _daemon_state(key, design=str(design), mtime_ns=mt, params={})
        defaults = st.get("defaults")
        if not isinstance(defaults, dict) or st.get("defaults_mtime") != mt:
            rows = s.execute("parameters.list").get("parameters") or []     # (every one: a bare .sc opened as a
            defaults = {r["name"]: r.get("expression") for r in rows if r.get("name")}   # program passes its
            st = _daemon_state(key, defaults=defaults, defaults_mtime=mt)               # features' dimensions too)
        unknown = [k for k in params if k not in defaults]
        if unknown:                                  # the state may say this server holds the file when its document
            s.call("open", path=str(design))         # is another (a build's, after its save): open it and read again
            rows = s.execute("parameters.list").get("parameters") or []   # before calling the parameter missing
            defaults = {r["name"]: r.get("expression") for r in rows if r.get("name")}
            st = _daemon_state(key, design=str(design), mtime_ns=mt, params={}, defaults=defaults, defaults_mtime=mt)
            unknown = [k for k in params if k not in defaults]
        if unknown:
            raise SolidCraftError(f"{design.name}: no parameter {unknown} in the design")
        want = dict(defaults)
        want.update({k: _expr(v) for k, v in params.items()})
        have = dict(defaults)
        have.update(st.get("params") or {})
        sets = [{"command": "parameters.change", "params": {"name": k, "expression": v}}
                for k, v in want.items() if not _same_expr(have.get(k), v)]
        sets += _link_sets(design, {c["params"]["name"]: c["params"]["expression"] for c in sets})
        got = s.batch(sets + cmds, verbose=True, coalesce_parameters=True) if sets else s.batch(cmds, verbose=True)
        if sets:
            _daemon_state(key, params={k: v for k, v in want.items() if v != defaults.get(k)})
        res = got.get("results") if isinstance(got, dict) else got
        res = list(res or [])
        return res[len(sets):]


def _link_sets(design, values: dict) -> list:
    """the commands that push assembly parameters into the linked parts that declare them (scdesign.assembly's
    links.json: SolidCraft's link overrides take values, not the assembly's expressions), one per part"""
    f = sidecar(Path(design)) / "links.json"
    try:
        links = json.loads(f.read_text()) if f.exists() else {}
    except (OSError, ValueError):
        links = {}
    out = []
    for comp, names in links.items():
        mine = {k: values[k] for k in names if k in values}
        if mine:
            out.append({"command": "component.set_link_parameters",
                        "params": {"component": comp, "parameters": mine, "merge": True}})
    return out


def _same_expr(a, b) -> bool:
    """two parameter expressions with the same value: "0.0 deg" is "0 deg" (set again, the design's revision moved and
    the next build went back to a checkpoint and recomputed: ~4 s of a 5.5 s phone stand edit, Dec 9)"""
    if a == b:
        return True
    import re
    m = [re.fullmatch(r"\s*(-?\d+(?:\.\d*)?(?:[eE]-?\d+)?)\s*([A-Za-z]*)\s*", str(x)) if x is not None else None
         for x in (a, b)]
    return bool(m[0] and m[1]) and float(m[0].group(1)) == float(m[1].group(1)) and m[0].group(2) == m[1].group(2)


def _daemon_export(design: Path, out_dir: Path, params: dict) -> bool:
    """export_bodies on the design's warm server: one batch sets the pose and writes every body's STEP (the
    actuator's 123 bodies in ~0.4 s, no process started, nothing recomputed but the pose). False without one."""
    design = Path(design).resolve()
    try:
        mt = design.stat().st_mtime_ns
    except OSError:
        mt = None
    names = _NAMES.get((str(design), mt))
    if names is None:
        got = _daemon_batch(design, params, [{"command": "inspect_design", "params": {"measure": False, "sketches": False}}])
        if got is None:
            return False
        info = got[-1] if isinstance(got[-1], dict) else {}
        names = [b["name"] for b in (info.get("bodies") or []) if b.get("visible", True) or str(b["name"]).endswith("#probe")]   # (probes are hidden in the design, read here)
        _NAMES[(str(design), mt)] = names
    files, cmds = {}, []
    for i, n in enumerate(names):
        f = out_dir / f"{i:03d}.step"
        files[n] = f
        cmds.append({"command": "file.export", "params": {"path": str(f), "format": "step", "bodies": [n]}})
    try:
        got = _daemon_batch(design, params, cmds)
    except SolidCraftError:
        _NAMES.pop((str(design), mt), None)        # (a body list that changed with the pose: once more, fresh)
        raise
    if got is None:
        return False
    (out_dir / "bodies.json").write_text(json.dumps({n: f.name for n, f in files.items()}))
    return True


def _mk(p: Path) -> Path:
    p.mkdir(parents=True, exist_ok=True)
    return p


def parameters(design) -> dict:
    """The design's parameters {name: {expression, value, unit, ...}} (``parameters.list``)."""
    with Session(design) as s:
        got = s.execute("parameters.list")
    rows = got.get("parameters", got) if isinstance(got, dict) else got
    if isinstance(rows, list):
        return {r.get("name"): r for r in rows if isinstance(r, dict)}
    return rows


def values(design, user_only: bool = True, **params) -> dict:
    """The design's parameter values with ``params`` set: {name: number} in the design's units (mm, deg, or
    unitless). A harness program reads its dimensions from here, so the .sc file is the one place they live and an
    edit in the app reaches the program's OUTPUTS too. Cached like parts()."""
    design = Path(design).resolve()
    LOADED[str(design)] = None
    try:
        import reactive
        reactive.watch_file(design)
    except Exception:
        pass
    f = CACHE / ("values_" + _key(design, params, "values") + ".json")
    if f.exists():
        rows = json.loads(f.read_text())
    else:
        got = _daemon_batch(design, params, [{"command": "parameters.list", "params": {}}]) if DAEMON else None
        if got is not None:
            got = got[-1] if isinstance(got[-1], dict) else {}
        if got is None and SESSION:                # the process's open session (0.05 s a pose, against ~5 s for a
            try:                                   # fresh CLI that reopens and recomputes the design: a motion
                e = _session(design)               # animation's every frame, a program's every MOTION pose)
                _session_set(e, design, params)
                got = e["s"].execute("parameters.list")
            except SolidCraftError:
                _SESS.pop(str(design), None)
        if got is None:
            with Session(design=design) as s:
                for k, v in params.items():
                    s.call("set_parameter", name=k, value=_expr(v))
                for c in _link_sets(design, {k: _expr(v) for k, v in params.items()}):
                    s.execute(c["command"], **c["params"])
                got = s.execute("parameters.list")
        rows = [{k: r.get(k) for k in ("name", "value", "unit", "source", "expression", "error")}
                for r in (got.get("parameters") or [])]
        _mk(CACHE)
        tmp = f.with_suffix(".tmp%d" % os.getpid())
        tmp.write_text(json.dumps(rows))
        tmp.replace(f)
    bad = [r for r in rows if r.get("error")]
    if bad:
        raise SolidCraftError(f"{design.name}: parameter errors: {[(r['name'], r['error']) for r in bad][:5]}")
    return {r["name"]: r["value"] for r in rows if not user_only or r.get("source") == "user"}


def _port_open(port: int) -> bool:
    import socket
    with socket.socket() as s:
        s.settimeout(0.5)
        return s.connect_ex(("127.0.0.1", port)) == 0


def launch(design=None, port: int = int(os.environ.get("SOLIDCRAFT_PORT", 7878)), wait: float = 90) -> str:
    """The SolidCraft app with its control port open, started if it is not (with ``design`` open): "127.0.0.1:PORT",
    what Session(connect=...) takes. Live mode needs no command from the person."""
    addr = f"127.0.0.1:{port}"
    if _port_open(port):
        return addr
    app = Path(cli()).with_name("SolidCraft")
    app = str(app) if app.exists() else (shutil.which("solidcraft") or shutil.which("SolidCraft"))
    if not app:
        raise SolidCraftError("the SolidCraft app was not found next to solidcraft-cli or on PATH")
    args = [app, "--control", str(port), "--new-instance"] + ([str(Path(design).resolve())] if design else [])
    subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                     start_new_session=True)
    t0 = time.time()
    while time.time() - t0 < wait:
        if _port_open(port):
            return addr
        time.sleep(0.5)
    raise SolidCraftError(f"SolidCraft did not open its control port {port} within {wait:.0f} s")


def _glow():
    """The glow round the SolidCraft window (sc_glow.swift, built once with swiftc into the cache): a process that
    lives while its stdin is open. None off macOS, without swiftc, or with SOLIDCRAFT_GLOW=0."""
    if sys.platform != "darwin" or os.environ.get("SOLIDCRAFT_GLOW") == "0":
        return None
    try:
        src = Path(__file__).with_name("sc_glow.swift")
        exe = CACHE / "glow" / ("sc_glow-" + hashlib.sha1(src.read_bytes()).hexdigest()[:12])
        if not exe.exists():
            _mk(exe.parent)
            tmp = exe.with_suffix(".tmp")
            subprocess.run(["swiftc", "-O", str(src), "-o", str(tmp)], check=True, capture_output=True, timeout=300)
            os.replace(tmp, exe)
        return subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL, start_new_session=True)
    except Exception:
        return None


# ---- MCP client -----------------------------------------------------------------------------------------------------

class Session:
    """``solidcraft-cli mcp`` over stdio. ``design``: open it at start (headless); ``connect``: drive the running
    app instead (``True`` finds it; or "127.0.0.1:PORT"), so the person sees every step and the agent sees their edits.

        with Session() as s:
            s.batch([{"command": "solid.box", "params": {"length": 10, "width": 10, "height": 10}}])
            s.save("/tmp/box.sc")
    """

    def __init__(self, design=None, connect=False, allow: Optional[list] = None, timeout: float = 600,
                 param_check: str = "warn", http: Optional[tuple] = None):
        self.timeout = timeout
        self._id = 0
        self._err: list = []
        self.p = None
        self._glow = None
        self.http = http                           # (url, token): a warm server (daemon) over Streamable HTTP
        self._sid = None
        self._conn = None
        if http is not None:
            self._rpc("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                     "clientInfo": {"name": "prometheus-harness", "version": "1"}})
            self._notify({"jsonrpc": "2.0", "method": "notifications/initialized"})
            return
        args = [cli(), "mcp", "--compact", "--param-check", param_check]
        if connect:                                # (the app started for them if it is not open: launch)
            if not isinstance(connect, str):
                was_open = _port_open(int(os.environ.get("SOLIDCRAFT_PORT", 7878)))
                connect = launch(design)
                design = design if was_open else None      # (a launched app opened it already)
            args += ["--connect", connect]
            self._glow = _glow()               # (a glow round the window while the harness edits it)
        else:
            args += ["--headless"]
        to_warm = None
        if design is not None:
            design = Path(design).resolve()
            opened = warm(design) if not connect else design
            if opened == design and not connect:   # (no warm copy yet: a slow open writes one, see warm())
                to_warm = _warm_file(design)
            args += ["--in", str(opened)]
        for a in (allow or []):
            args += ["--allow-path", str(Path(a).resolve())]
        if not allow:
            args += ["--allow-any-path"]           # the harness's own folders (outputs, caches) are chosen by code
        self.timeout = timeout
        t0 = time.time()
        self.p = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                  text=True, bufsize=1)
        threading.Thread(target=self._drain, daemon=True).start()
        self._rpc("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                 "clientInfo": {"name": "prometheus-harness", "version": "1"}})
        self._notify({"jsonrpc": "2.0", "method": "notifications/initialized"})
        self.opened_in = round(time.time() - t0, 2)
        if to_warm is not None and self.opened_in > WARM_AFTER_S and not to_warm.exists():
            try:                                   # (atomic: MOTION's workers open the same design at once)
                _mk(to_warm.parent)
                tmp = to_warm.with_name(f".{to_warm.name}.{os.getpid()}")
                self.save(tmp)
                tmp.replace(to_warm)
                STATS["warmed"] += 1
            except Exception:
                pass

    def _drain(self):
        for line in self.p.stderr:
            self._err.append(line)
            del self._err[:-200]

    def _send(self, msg):
        self.p.stdin.write(json.dumps(msg) + "\n")
        self.p.stdin.flush()

    def _notify(self, msg):
        if self.http is not None:
            self._post(msg)
        else:
            self._send(msg)

    # -- Streamable HTTP (a daemon: ``solidcraft-cli mcp --http``) --
    @contextlib.contextmanager
    def time_limit(self, seconds: float):
        """calls within it wait at most ``seconds`` for the server (then: "not answering")"""
        old = self.timeout
        self.timeout = seconds
        if getattr(self, "_conn", None) is not None and self._conn.sock is not None:
            self._conn.sock.settimeout(seconds)
        try:
            yield
        finally:
            self.timeout = old
            if getattr(self, "_conn", None) is not None and self._conn.sock is not None:
                self._conn.sock.settimeout(old)

    def _post(self, msg):
        """one JSON-RPC message to the server; the reply's JSON (None for a notification)"""
        import http.client
        from urllib.parse import urlsplit
        url, token = self.http
        u = urlsplit(url)
        body = json.dumps(msg).encode()
        hdr = {"Authorization": f"Bearer {token}", "Content-Type": "application/json", "Accept": "application/json",
               "Content-Length": str(len(body))}
        if self._sid:
            hdr["Mcp-Session-Id"] = self._sid
        last = None
        for attempt in range(2):                   # (a keep-alive connection the server closed: once more, fresh)
            try:
                if self._conn is None:
                    self._conn = http.client.HTTPConnection(u.hostname, u.port, timeout=self.timeout)
                self._conn.request("POST", u.path or "/mcp", body=body, headers=hdr)
                r = self._conn.getresponse()
                data = r.read()
                sid = r.getheader("Mcp-Session-Id")
                if sid:
                    self._sid = sid
                if r.status == 202 or not data:
                    return None
                if r.status != 200:
                    raise SolidCraftError(f"the SolidCraft server answered {r.status}: {data[:500]!r}")
                _touch(self.http[0])
                return json.loads(data)
            except (OSError, http.client.HTTPException) as e:
                last = e
                try:
                    self._conn.close()
                except Exception:
                    pass
                self._conn = None
                if attempt or msg.get("id") is None and msg.get("method") != "initialize":
                    break
        raise SolidCraftError(f"the SolidCraft server at {url} is not answering: {last}")

    def _rpc(self, method, params):
        self._id += 1
        mid = self._id
        if self.http is not None:
            msg = self._post({"jsonrpc": "2.0", "id": mid, "method": method, "params": params}) or {}
            if "error" in msg:
                raise SolidCraftError(f"{method}: {msg['error']}")
            return msg.get("result")
        self._send({"jsonrpc": "2.0", "id": mid, "method": method, "params": params})
        while True:
            line = self.p.stdout.readline()
            if not line:
                raise SolidCraftError("the SolidCraft MCP server exited:\n" + "".join(self._err[-30:]))
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                continue
            if msg.get("id") != mid:
                continue
            if "error" in msg:
                raise SolidCraftError(f"{method}: {msg['error']}")
            return msg.get("result")

    def call(self, tool: str, **arguments):
        """A tool call; the reply's JSON text parsed (images kept as {"image": base64} entries)."""
        res = self._rpc("tools/call", {"name": tool, "arguments": arguments})
        texts, images = [], []
        for c in (res or {}).get("content", []):
            if c.get("type") == "text":
                texts.append(c.get("text", ""))
            elif c.get("type") == "image":
                images.append(c.get("data"))
        body: Any = None
        for t in texts:
            try:
                body = json.loads(t)
                break
            except (json.JSONDecodeError, TypeError):
                continue
        if body is None:
            body = "\n".join(texts)
        if res and res.get("isError"):
            raise SolidCraftError(f"{tool}: {body if isinstance(body, str) else json.dumps(body)[:3000]}")
        if images:
            return {"reply": body, "images": images}
        return body

    def execute(self, command: str, verbose: bool = False, **params):
        return self.call("execute", command=command, params=params, verbose=verbose)

    def batch(self, commands: list, verbose: bool = False, rollback: bool = True, **kw):
        got = self.call("batch", commands=commands, verbose=verbose, rollback=rollback, **kw)
        if isinstance(got, dict) and got.get("failed"):
            f = got["failed"]
            raise SolidCraftError(f"step {f.get('index')} {f.get('command')}: {f.get('error')}")
        return got

    def measure(self, **kw):
        return self.call("measure", **kw)

    def topology(self, body: str, faces: str = "all"):
        return self.call("body_topology", body=body, faces=faces)

    def export(self, path, **kw):
        return self.call("export", path=str(path), **kw)

    def save(self, path, overwrite: bool = True, **kw):
        if kw:                                      # (file.save's other options: the save tool takes path, format,
            return self.execute("file.save", path=str(path), overwrite=overwrite, **kw)   # overwrite only)
        return self.call("save", path=str(path), overwrite=overwrite)

    def close(self):
        if self._glow is not None:
            try:
                self._glow.stdin.close()
            except Exception:
                pass
            self._glow = None
        if self.http is not None:                  # (the server lives on: the daemon's design is shared)
            try:
                if self._conn is not None:
                    self._conn.close()
            except Exception:
                pass
            self._conn = None
            return
        try:
            self.p.stdin.close()
            self.p.wait(timeout=10)
        except Exception:
            self.p.kill()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()


# ---- warm servers: one headless SolidCraft per design, shared by every harness process ----------------------------
# ``solidcraft-cli mcp --headless --http`` keeps a design open and warm for as long as anyone uses it (the engine's
# own "many local clients share one warm session"), so a build script's next run, a MOTION pose's export in a
# forked worker and the viewer's next round all find the design computed, instead of each starting a CLI and
# recomputing it (6-30 s on the gallery's designs). Started on demand under a small Python keeper that stops it after
# SCRAFT_DAEMON_IDLE_S without a request (always: the switch to a process per session is gone - Dec 10).

DAEMON = True                                      # (the warm server always: no switch back to a CLI per session)
DAEMON_IDLE_S = float(os.environ.get("SCRAFT_DAEMON_IDLE_S", "600"))   # (~80 MB a server, one per part: an
#   assembly keeps 15; 10 min covers an edit loop (rounds ~30 s apart) and frees them 3x sooner than 30, Dec 10)
_DAEMONS: dict = {}                                # key -> Session of this process (one HTTP client per server)


def daemon_key(design) -> str:
    """the daemon that serves ``design`` (one per file path)"""
    return hashlib.sha1(str(Path(design).resolve()).encode()).hexdigest()[:16]


def _daemon_dir(key: str) -> Path:
    return _mk(CACHE / "daemons" / key)


def _touch(url: str) -> None:
    """a request was made of the server at ``url``: its keeper reads the heartbeat to know it is in use"""
    try:
        d = _URL_DIRS.get(url)
        if d is not None:
            os.utime(d / "heartbeat", None)
    except OSError:
        pass


_URL_DIRS: dict = {}


def _info(d: Path) -> Optional[dict]:
    try:
        info = json.loads((d / "info.json").read_text())
        return info if info.get("url") and info.get("token") else None
    except (OSError, ValueError):
        return None


def _alive(pid: int) -> bool:
    try:
        os.kill(int(pid), 0)
        return True
    except (OSError, ValueError, TypeError):
        return False


def daemon(design=None, key: Optional[str] = None, start: bool = True, timeout: float = 600) -> Optional[Session]:
    """a Session on the warm server for ``design`` (or ``key``), started with the design open if it is not running;
    None when daemons are off or the server cannot be started. Reused within this process; a forked child gets a
    client of its own (the connection is per process)."""
    if not DAEMON:
        return None
    key = key or daemon_key(design)
    e = _DAEMONS.get(key)
    if e is not None and e["pid"] == os.getpid():
        return e["s"]
    d = _daemon_dir(key)
    with _LOCK:
        info = _info(d)
        if info is not None and not _alive(info.get("pid")):
            info = None
        if info is None and start:
            info = _start_daemon(d, design, key)
        if info is None:
            return None
        _URL_DIRS[info["url"]] = d
        try:
            s = Session(http=(info["url"], info["token"]), timeout=timeout)
        except SolidCraftError:
            if not start:
                return None
            _stop_daemon(d)
            info = _start_daemon(d, design, key)
            if info is None:
                return None
            _URL_DIRS[info["url"]] = d
            s = Session(http=(info["url"], info["token"]), timeout=timeout)
    _DAEMONS[key] = {"pid": os.getpid(), "s": s, "dir": d}
    return s


def _start_daemon(d: Path, design, key: str) -> Optional[dict]:
    """start the keeper (which starts the CLI) and wait for its info file"""
    info = d / "info.json"
    try:
        info.unlink()
    except OSError:
        pass
    (d / "heartbeat").touch()
    args = [sys.executable, "-c", "import sys; sys.path.insert(0, sys.argv[1]); import scraft; scraft._daemon_main(*sys.argv[2:])",
            str(Path(__file__).resolve().parent), str(d), str(Path(design).resolve()) if design else ""]
    log = open(d / "keeper.log", "ab")
    try:
        subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True,
                         env={**os.environ, "SOLIDCRAFT_CLI": cli()})
    except OSError:
        return None
    finally:
        log.close()
    t0 = time.time()
    while time.time() - t0 < 120:
        got = _info(d)
        if got is not None:
            return got
        if (d / "failed").exists():
            break
        time.sleep(0.05)
    return None


def stop_session(sess) -> None:
    """stop the server behind a session (one stuck on a call: its next caller starts a fresh one)"""
    for key, v in list(_DAEMONS.items()):
        if v.get("s") is sess:
            _stop_daemon(v["dir"])
            _DAEMONS.pop(key, None)
            return


def _stop_daemon(d: Path) -> None:
    info = _info(d)
    if info is not None and _alive(info.get("pid")):
        try:
            os.kill(int(info["pid"]), 15)
        except OSError:
            pass
    try:
        (d / "info.json").unlink()
    except OSError:
        pass


class _daemon_lock:
    """one harness process at a time on a server (a build holds it from its first step to its save; an export for
    the time of its batch): an advisory lock on a file in the server's folder"""

    def __init__(self, key: str):
        self.key = key
        self.path = _daemon_dir(key) / "lock"
        self.f = None

    def acquire(self):
        import fcntl
        held = _HELD.get(self.key)                 # re-entrant within a process (a build that reads its own
        if held is not None and held[0] == os.getpid():   # design back while it holds the lock)
            held[2] += 1
            return self
        self.f = open(self.path, "a+")
        fcntl.flock(self.f, fcntl.LOCK_EX)
        _HELD[self.key] = [os.getpid(), self.f, 1]
        return self

    def release(self):
        import fcntl
        held = _HELD.get(self.key)
        if held is None or held[0] != os.getpid():
            return
        held[2] -= 1
        if held[2] > 0:
            return
        _HELD.pop(self.key, None)
        try:
            fcntl.flock(held[1], fcntl.LOCK_UN)
            held[1].close()
        except Exception:
            pass
        self.f = None

    def __enter__(self):
        return self.acquire()

    def __exit__(self, *a):
        self.release()


_HELD: dict = {}                                   # key -> [pid, file, count]: the server locks this process holds


def _daemon_state(key: str, **update) -> dict:
    """the server's state file: when it started, the design file it holds (``design``, ``mtime_ns``: written by
    the one who opened or saved it there). With ``update``, merged in and written back."""
    f = _daemon_dir(key) / "state.json"
    try:
        st = json.loads(f.read_text())
    except (OSError, ValueError):
        st = {}
    if update:
        st.update(update)
        tmp = f.with_suffix(".tmp%d" % os.getpid())
        tmp.write_text(json.dumps(st))
        tmp.replace(f)
    return st


def stop_daemons() -> int:
    """stop every warm SolidCraft server this user has (``python -m occ_services.warm_runner stop`` calls it too)"""
    n = 0
    root = CACHE / "daemons"
    if root.exists():
        for d in root.iterdir():
            if _info(d) is not None:
                _stop_daemon(d)
                n += 1
    return n


def _daemon_main(d: str, design: str) -> None:
    """the keeper: runs ``solidcraft-cli mcp --headless --http`` with ``design`` open, writes its info file, and
    stops it after DAEMON_IDLE_S without a request (the clients touch the heartbeat on every request)"""
    import signal
    d_ = Path(d)
    try:
        (d_ / "failed").unlink()
    except OSError:
        pass
    args = [cli(), "mcp", "--headless", "--compact", "--param-check", "warn", "--allow-any-path",
            "--http", "127.0.0.1:0", "--http-info-file", str(d_ / "info.json")]
    if design:
        args += ["--in", design]
    log = open(d_ / "server.log", "ab")
    p = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=log, stderr=log)
    _daemon_state(d_.name, design=design or None, started=time.time(), cli=version(), params={},
                  mtime_ns=(Path(design).stat().st_mtime_ns if design and Path(design).exists() else None))
    #   (params={}: a server starting holds the file at its own values; the last server's pose left in the state made
    #   a later pose at those values export at the file's - the glass bottle's cap 3 mm off, Dec 8)

    def stop(*_):
        try:
            p.terminate()
            p.wait(timeout=10)
        except Exception:
            p.kill()
        try:
            (d_ / "info.json").unlink()
        except OSError:
            pass
        os._exit(0)
    signal.signal(signal.SIGTERM, stop)
    idle = float(os.environ.get("SCRAFT_DAEMON_IDLE_S", str(DAEMON_IDLE_S)))
    while True:
        time.sleep(5.0)
        if p.poll() is not None:
            (d_ / "failed").write_text(str(p.returncode))
            try:
                (d_ / "info.json").unlink()
            except OSError:
                pass
            os._exit(1)
        try:
            last = (d_ / "heartbeat").stat().st_mtime
        except OSError:
            last = time.time()
        if time.time() - last > idle:
            stop()


# ---- what changed between two versions of a design (a person's edit in the app, read by the agent) ---------------

_PLAIN = re.compile(r"^\s*(-?\d+(?:\.\d*)?(?:[eE][-+]?\d+)?)\s*(mm|deg|°)?\s*$")


def program(design, out=None) -> str:
    """A harness program for a bare .sc (``studio_view design.sc OUT``, ``agent_build design.sc OUT``): its parts,
    with each of the design's own parameters that is a plain number (``"12 mm"``, ``"30 deg"``, ``"4"``) as a
    top-level constant passed back in, so the viewer's parameter controls and the statement cache drive the design;
    parameters written as expressions stay in the design (they follow the ones they name). No declarations: the
    checks that need none run (interference, floating parts, print / form, mass) unless the design has a
    ``<design>.harness.py`` beside it (``phone_stand.harness.py``): run after the parts are loaded, it declares what
    the checks read (MOTION, JOINTS, JOINS, ACTUATORS, OUTPUTS ...; ``parts``, the constants and pcad are in
    scope), and an edit to it rebuilds like an edit to the design. Written to ``out`` or the cache, again whenever
    the design's parameters change."""
    design = Path(design).resolve()
    doc = document(design)
    lines = [f"{GENERATED} {design.name} (written by scraft.program; edit the design",
             "# in SolidCraft, or the numbers below: each is the design's parameter of the same name).",
             "from build123d import Compound", "import scraft", "", f"SC = {str(design)!r}"]
    passed = []
    for p in doc.get("params") or []:
        name, expr = p.get("name"), str(p.get("expr", ""))
        m = _PLAIN.match(expr)
        if not name or not m or not name.isidentifier() or name in ("SC", "parts", "result"):
            continue
        unit = m.group(2) or ""
        unit = "deg" if unit == "°" else unit
        note = "  # " + (unit + (": " if p.get("comment") else "") if unit else "") + (p.get("comment") or "") \
            if (unit or p.get("comment")) else ""
        lines.append(f"{name} = {float(m.group(1))!r}{note}")
        passed.append(f"{name}=f\"{{float({name})}} {unit}\"" if unit else f"{name}={name}")
    lines += ["", f"parts = scraft.parts(SC{', ' if passed else ''}{', '.join(passed)})",
              "result = Compound(children=list(parts.values()))",
              "scraft.watch_declarations(SC)", ""]
    h = _declarations_file(design)
    if h.exists():                                     # inlined, not exec'd: INTENT / CHECKS are read from the text
        lines += [f"# ---- declarations: {h.name} (edit that file: this program is rewritten from it) ----",
                  "from build123d import *", "from pcad import *", h.read_text(), ""]
    text = "\n".join(lines)
    path = Path(out) if out else CACHE / "programs" / hashlib.sha1(str(design).encode()).hexdigest()[:10] / f"{design.stem}.py"
    if not path.exists() or path.read_text() != text:
        _mk(path.parent)
        tmp = path.with_suffix(".tmp%d" % os.getpid())
        tmp.write_text(text)
        tmp.replace(path)
    return str(path)


def _declarations_file(design) -> Path:
    return Path(str(Path(design).resolve())[:-3] + ".harness.py")


def watch_declarations(design) -> None:
    """``<design>.harness.py`` as an input of the build (an edit to it, or a new one, rebuilds)"""
    try:
        import reactive
        reactive.watch_file(_declarations_file(design))
    except Exception:
        pass


GENERATED = "# A SolidCraft design opened in the harness:"


def regenerate(prog) -> Optional[str]:
    """a program scraft.program wrote, written again from its design and declarations as they are now: the new
    text (None for any other program)"""
    try:
        text = Path(prog).read_text()
    except OSError:
        return None
    if not text.startswith(GENERATED):
        return None
    m = re.search(r"^SC = (['\"])(.*?)\1$", text, re.M)
    if not m or not Path(m.group(2)).exists():
        return None
    return Path(program(m.group(2), out=prog)).read_text()


def document(design) -> dict:
    """The design's document (``document.json`` of a .sc container; a design JSON file as it is)."""
    import zipfile
    p = Path(design)
    if zipfile.is_zipfile(p):
        with zipfile.ZipFile(p) as z:
            return json.loads(z.read("document.json"))
    d = json.loads(p.read_text())
    return d.get("document", d) if isinstance(d, dict) else d


def _feature_rows(doc: dict) -> dict:
    rows = {}
    for f in doc.get("features") or []:
        if isinstance(f, dict) and "id" in f:
            rows[f["id"]] = f
    return rows


def _kind(f: dict) -> str:
    for k in ("type", "kind"):
        if isinstance(f.get(k), str):
            return f[k]
    keys = [k for k in f if k not in ("id", "name", "suppressed", "rolled_back")]
    return keys[0] if keys else "feature"


def _changed_keys(a, b, path="", out=None, limit=40):
    out = [] if out is None else out
    if len(out) >= limit:
        return out
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b), key=str):
            if a.get(k) != b.get(k):
                _changed_keys(a.get(k), b.get(k), f"{path}.{k}" if path else str(k), out, limit)
    elif isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
        for i, (x, y) in enumerate(zip(a, b)):
            if x != y:
                _changed_keys(x, y, f"{path}[{i}]", out, limit)
    else:
        out.append({"at": path, "was": a, "now": b})
    return out


import re as _re
_SOLVED = _re.compile(r"\.points\[\d+\]\.pos|\.solved|\.dof")
_NUM = _re.compile(r"(?<![\w.])(\d+\.\d*|\d+)(?![\w.])")


def _norm_expr(e) -> str:
    """an expression with its numbers written alike (15.0 mm == 15 mm)"""
    return _NUM.sub(lambda m: repr(float(m.group(1))), " ".join(str(e).split()))


def diff(old, new, measure: bool = True) -> dict:
    """What changed from design ``old`` to design ``new`` (files): parameters (expression changes, added, removed),
    timeline features (added, removed, edited: which fields, from what to what; suppressed / unsuppressed), and,
    with ``measure``, each body's volume and bounding box before and after. The agent's view of a person's edit."""
    da, db = document(old), document(new)
    pa = {p["name"]: p for p in da.get("params") or [] if isinstance(p, dict)}
    pb = {p["name"]: p for p in db.get("params") or [] if isinstance(p, dict)}
    params = {"changed": {n: {"was": pa[n].get("expr"), "now": pb[n].get("expr")} for n in pa
                          if n in pb and _norm_expr(pa[n].get("expr")) != _norm_expr(pb[n].get("expr"))},
              "added": {n: pb[n].get("expr") for n in pb if n not in pa},
              "removed": {n: pa[n].get("expr") for n in pa if n not in pb}}
    fa, fb = _feature_rows(da), _feature_rows(db)
    feats = {"added": [{"id": i, "name": fb[i].get("name"), "kind": _kind(fb[i])} for i in fb if i not in fa],
             "removed": [{"id": i, "name": fa[i].get("name"), "kind": _kind(fa[i])} for i in fa if i not in fb],
             "edited": []}
    for i in fa:
        if i in fb and fa[i] != fb[i]:
            ch = _changed_keys(fa[i], fb[i], limit=400)
            ch = [c for c in ch if not str(c["at"]).startswith(("cache", "result", "ms"))
                  and not _SOLVED.search(str(c["at"]))][:40]           # (a sketch's solved points follow its dimensions)
            if ch:
                feats["edited"].append({"id": i, "name": fb[i].get("name"), "kind": _kind(fb[i]), "changes": ch})
    out = {"params": params, "features": feats}
    if measure:
        try:
            ma = {b["name"]: b for b in evaluate(old).get("bodies", [])}
            mb = {b["name"]: b for b in evaluate(new).get("bodies", [])}
            bodies = {}
            for n in sorted(set(ma) | set(mb)):
                if n not in mb:
                    bodies[n] = "removed"
                elif n not in ma:
                    bodies[n] = {"added": round(mb[n]["volume_mm3"], 3)}
                else:
                    va, vb = ma[n]["volume_mm3"], mb[n]["volume_mm3"]
                    if abs(va - vb) > 1e-6 * max(1.0, abs(va)) or ma[n]["bbox"] != mb[n]["bbox"]:
                        bodies[n] = {"volume": [round(va, 3), round(vb, 3)], "bbox": [ma[n]["bbox"], mb[n]["bbox"]]}
            out["bodies"] = bodies
        except SolidCraftError as e:
            out["bodies_error"] = str(e)[:500]
    return out


def describe_diff(d: dict) -> str:
    """``diff()`` as a few lines of text, for the agent's next turn."""
    L = []
    for n, c in d["params"]["changed"].items():
        L.append(f"parameter {n}: {c['was']} -> {c['now']}")
    for n, e in d["params"]["added"].items():
        L.append(f"parameter {n} added: {e}")
    for n in d["params"]["removed"]:
        L.append(f"parameter {n} removed")
    for f in d["features"]["added"]:
        L.append(f"feature added: {f['name']} ({f['kind']})")
    for f in d["features"]["removed"]:
        L.append(f"feature removed: {f['name']} ({f['kind']})")
    for f in d["features"]["edited"]:
        bits = ", ".join(f"{c['at']}: {json.dumps(c['was'])[:60]} -> {json.dumps(c['now'])[:60]}" for c in f["changes"][:6])
        L.append(f"feature edited: {f['name']} ({f['kind']}): {bits}")
    for n, b in (d.get("bodies") or {}).items():
        if isinstance(b, dict) and "volume" in b:
            L.append(f"body {n}: volume {b['volume'][0]} -> {b['volume'][1]} mm3")
        else:
            L.append(f"body {n}: {b}")
    return "\n".join(L) or "no change"
