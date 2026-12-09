"""
The check engine as an incremental dependency graph (Nov 16).

The runner's checks used to be a fixed list (``occ_runner._CHECK_STEPS``) run in order, all of them, every round.
Here each check is a NODE that declares what it reads (result keys other nodes write, the shared products
``att`` / ``fn_outputs``, the program source) and what it writes; the engine

  1. builds the DAG from those declarations (a read of a key some earlier node writes is an edge; two writers of one
     key keep their old order), shared products as nodes of their own (``attachment``: the fastening graph the
     fastening check reads; MOTION builds its own so as not to wait for it), and some steps split into several nodes
     (``motion_post``; ``stacked_faces`` / ``pass_through`` / ``looks``) by a context switch the old loop leaves unset;
  2. fingerprints every node's inputs by CONTENT: the geometry of the parts it sees (``pcad.geom_key``), the values
     of the declarations it read last time (recorded while it ran, the way a build system records a compiler's
     includes: a node that reads JOINTS and STANCE is keyed by those two, not by the whole program), the job switches
     it read, the result keys it reads, the program's syntax tree (MOTION only, less the literal declarations it does
     not read), the harness's own source and library versions, the program's own repo modules and the STUDIO_ /
     PROMETHEUS_ environment; a node whose fingerprint matches a stored run replays that run's output (and the files
     it wrote) from the persistent store (``~/.cache/prometheus/checkgraph``, ``PROMETHEUS_CHECK_STORE``) instead of
     running. A run that hit a time budget or crashed is never stored, so a replay is always a complete answer;
  3. schedules the rest: the longest node (by the design's measured seconds) and what it waits for first, heavy
     nodes in forked worker processes (copy-on-write: the program's shapes are shared, nothing is pickled on the way
     in; OCC's parallel switches off in them, see _single_threaded_kernel), workers off the critical path at nice 4,
     light ones in this process, the runner's own work that no check reads (the model export) in a free worker
     (``PROMETHEUS_CHECK_JOBS``); a stalled worker is re-run here, a dead one is a NOT CHECKED error;
  4. streams every answer as it lands to ``job["events_path"]`` (format below) and an optional callback, with coarse
     first answers (``prelim``) and a re-running node's last answer (``previous``); the final result is merged in the
     old step order, so the feedback is the same as the old loop's.

Switch: ``PROMETHEUS_CHECK_GRAPH`` = ``1`` (the default since Nov 16: the same feedback as the old loop on every
check-matrix design, cold and replayed) the graph, ``0`` the old loop, ``verify`` both, compared key by key (the
differences go to ``result["check_graph"]["verify"]``). ``PROMETHEUS_CHECK_STORE=0`` turns the store off. Log, numbers,
how to use: docs/overnight/checkgraph.md.

Events (appended to ``job["events_path"]``, the runner's stream that the watch mode and the viewer read; one JSON
object a line, ``v`` = 1, ``t`` = seconds since the checks started):
  {"event": "graph", "run": id, "jobs": n, "nodes": [{"node", "checks", "est_s", "cached"}]}     the plan
  {"event": "prelim", "check": "interference", "pairs": [{"a", "b", "volume", "fraction"}], "seconds",
       "note": "mesh broad phase: may overlap, the exact pass decides"}                         the coarse answer
  {"event": "check", "step": node, "seconds", "result": {key: value: what it added or changed}, "status": "done" |
       "cached" | "error", "checks": [check_plan ids], "errors": [its check_errors]}           as each node lands
  {"event": "previous", "step": node, "checks", "result": {...}, "note"}     a node about to run again: its last
       answer for this design (the same part names), marked; the "check" event that follows replaces it
  {"event": "graph_done", "wall_s", "cpu_s", "ran": [...], "cached": [...]}
A consumer merges the deltas into a partial result and reads it as the final one (studio.check_feedback works on it).
"""

from __future__ import annotations

import hashlib
import json
import os
import pickle
import select
import sys
import time
import traceback
from dataclasses import dataclass
from typing import Any, Callable, Dict, List, Optional, Tuple

VERSION = 1


# ---------------------------------------------------------------------------------------------------------------------
# The nodes. ``reads`` are result keys (from earlier nodes or the result before the checks: "mass", "parts"), ``ctx_in``
# / ``ctx_out`` the shared products, ``view`` which parts the node sees: "all" or "mirrored" (MIRRORED copies dropped as
# ``parts``, every part as ``parts_all``: what interference and floating saw after _step_mirror_subset). ``est_s`` is a
# first guess at the cost before the store has measured it (the dog's and the arm's check_seconds, Nov 16).
# ``checks``: the check_plan ids whose feedback the node's keys carry (for the event stream).
# ---------------------------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Node:
    name: str
    writes: Tuple[str, ...] = ()
    reads: Tuple[str, ...] = ()
    ctx_in: Tuple[str, ...] = ()
    ctx_out: Tuple[str, ...] = ()
    view: str = "all"
    code: bool = False                  # re-runs the program (MOTION): keyed by the whole source
    cache: bool = True                  # False: never replayed
    files: bool = False                 # writes files into out_dir: they are kept with its answer and written again
    est_s: float = 0.05
    inline: bool = False                # always in this process (cheap, or it warms caches the others use)
    occ: bool = False                   # bound by OCC's own parallel booleans / distances (see Graph.keep_here)
    checks: Tuple[str, ...] = ()
    step: Optional[str] = None          # the occ_runner function, if not _step_<name>
    ctx_set: Tuple[Tuple[str, Any], ...] = ()   # context attributes the step reads to run one part of itself
    seconds_as: Optional[str] = None    # its seconds go to this check_seconds key (the old step's name)


NODES: Tuple[Node, ...] = (
    Node("mesh", writes=("skipped_checks", "nonmanifold_parts", "nonmanifold_where"), inline=True, est_s=0.5,
         checks=("mesh", "size_limit")),
    Node("cnc_bed_fit", writes=("cnc", "bed_fit", "process_missing", "choices_missing", "choices"), est_s=1.0,
         checks=("cnc", "bed_fit", "process", "choices")),
    Node("interference", writes=("interference",), view="mirrored", est_s=2.0, occ=True, checks=("interference",)),
    Node("floating", writes=("floating_parts", "loose_screws", "thin_parts", "join_claims"), view="mirrored", est_s=1.0,
         checks=("floating", "loose_screws", "thin_parts", "join_claims")),
    Node("stance", writes=("stance",), reads=("mass",), est_s=0.2, checks=("stance",)),
    Node("attachment", ctx_out=("att",), est_s=1.0, step="_graph_attachment"),
    Node("motion", writes=("motion", "tendons"), reads=("mass", "stance"),
         ctx_out=("motion_post_due",), code=True, est_s=60.0, checks=("motion", "tendons")),
    Node("motion_post", writes=("motion_load", "actuators", "play", "motion"), reads=("motion", "stance"),
         ctx_in=("motion_post_due",), checks=("motion_load", "actuators", "play")),
    Node("gear_mesh", writes=("motion",), reads=("motion",), est_s=0.2, checks=("motion",)),
    Node("stacked_faces", writes=("stacked_faces",), step="_step_form", ctx_set=(("form_only", "stacked_faces"),),
         seconds_as="form", est_s=0.5, checks=("stacked_faces",)),
    Node("pass_through", writes=("pass_through",), step="_step_form", ctx_set=(("form_only", "pass_through"),), occ=True,
         seconds_as="form", est_s=0.5, checks=("pass_through",)),
    Node("looks", writes=("sharp_share", "edge_breaks", "stand_ins", "ledges", "seams", "radius_families",
                         "near_coaxial", "skin_breaks"), step="_step_form", ctx_set=(("form_only", "looks"),), seconds_as="form", est_s=2.0,
         checks=("edge_breaks", "stand_ins", "ledges", "seams", "radius_families", "near_coaxial", "skin_breaks")),
    Node("connectors", writes=("connectors",), checks=("connectors",)),
    Node("boards", writes=("boards",), est_s=0.5, checks=("boards",)),
    Node("thermal", writes=("thermal",), checks=("thermal",)),
    Node("structure", writes=("structure",), est_s=30.0, checks=("structure",)),
    Node("bolts", writes=("bolts",), checks=("bolts",)),
    Node("function", writes=("function",), reads=("mass",), ctx_in=("att",), ctx_out=("fn_outputs",), est_s=0.5,
         checks=("drive", "wheels", "ball_joints", "fastening")),
    Node("require", writes=("require",), reads=("motion", "mass"), ctx_in=("fn_outputs",), checks=("require",)),
    Node("imported", writes=("imported",), inline=True),
    Node("tendon_control", writes=("tendons",), checks=("tendons",)),
    Node("electrical", writes=("electrical",), est_s=1.0, checks=("electrical",)),
    Node("pcbs", writes=("pcbs",), files=True, checks=("pcbs",)),
    Node("support", writes=("support",), reads=("mass",), est_s=0.5, checks=("support",)),
    Node("declared", writes=("purchased", "colors", "materials", "assembly_order"), inline=True),
    Node("joints", writes=("joints",), reads=("nonmanifold_parts",), est_s=3.0, checks=("joints",)),
    Node("joint_torque", writes=("joint_torque",), reads=("mass", "joints"), checks=("joint_torque",)),
    Node("joint_loads", writes=("joint_loads",), reads=("mass",), checks=("joint_loads",)),
    Node("screw_access", writes=("screw_access",), reads=("joints",), est_s=5.0, occ=True, checks=("screw_access",)),
    Node("feature_audit", writes=("feature_audit",), est_s=10.0, occ=True, checks=("feature_audit",)),
    Node("assembly_seq", writes=("assembly_seq",), est_s=3.0, checks=("assembly_seq", "assembly_stuck")),
)
BY_NAME = {n.name: n for n in NODES}

# the old loop's phase marks (run_job's "timings"): each node's seconds go to the phase it used to be timed in
PHASE = {"mesh": "export_parts", "cnc_bed_fit": "export_parts", "interference": "interference_floating",
         "floating": "interference_floating", "joints": "joints", "declared": "joints", "joint_torque": "screw_access",
         "joint_loads": "screw_access", "screw_access": "screw_access", "feature_audit": "feature_audit",
         "stance": "motion", "motion": "motion", "motion_post": "motion"}   # every other node: "checks" (they all read
#                                                   "motion": a speaker with no MOTION showed 30 s of it, its boards check)

STALL_S = float(os.environ.get("PROMETHEUS_CHECK_STALL_S", "30"))   # a worker with no CPU progress this long is stuck
OFF_SWITCH = {"interference": "interference", "stacked_faces": "form", "pass_through": "form", "looks": "looks", "structure": "structure",
              "screw_access": "screw_access", "feature_audit": "feature_audit", "assembly_seq": "assembly_seq"}     # node -> the job key that skips it
NICE_OFF_PATH = int(os.environ.get("PROMETHEUS_CHECK_NICE", "4"))   # workers off the critical path yield the CPU
IDLE_EST_S = 3.0                        # the runner's own work (the model export) goes before checks shorter than this
JOB_UNKEYED = {"out_dir", "events_path"}   # where the round writes, not what it checks (files nodes are rewritten)
HEAVY_S = 0.4                           # nodes expected to take longer than this go to a worker process


def deps() -> Dict[str, List[str]]:
    """node -> the earlier nodes it waits for: it reads what they write (a result key or a shared product), or it
    writes a key they write too (the old order of the two writers is kept)."""
    out: Dict[str, List[str]] = {}
    for i, n in enumerate(NODES):
        out[n.name] = [m.name for m in NODES[:i]
                       if set(n.reads) & set(m.writes) or set(n.ctx_in) & set(m.ctx_out) or set(n.writes) & set(m.writes)]
    return out


DEPS = deps()


# ---------------------------------------------------------------------------------------------------------------------
# Content hashing
# ---------------------------------------------------------------------------------------------------------------------

class Unhashable(Exception):
    pass


def _geom(shape) -> str:
    from pcad import geom_key
    k = geom_key(shape)
    return f"{k[0]}/{k[1]}/{k[2]}"


def stable_hash(obj, _budget=None) -> str:
    """A content hash of a declaration value that is the same in every process: numbers, strings, containers, numpy
    arrays, build123d shapes (their geometry), vectors / locations / planes, functions (their code and closure) and plain
    objects (their attributes). Raises Unhashable for anything else (the node is then run, never replayed)."""
    h = hashlib.sha1()
    budget = [200000] if _budget is None else _budget
    seen = set()

    def put(s: str) -> None:
        h.update(s.encode("utf-8", "surrogatepass"))
        h.update(b"\x00")

    def walk(o, depth=0):
        budget[0] -= 1
        if budget[0] < 0 or depth > 40:
            raise Unhashable("too large")
        if o is None or isinstance(o, (bool, int, float, complex, str)):
            put(f"{type(o).__name__}:{o!r}")
            return
        if isinstance(o, bytes):
            put("b:" + hashlib.sha1(o).hexdigest())
            return
        if isinstance(o, (list, tuple)):
            put(f"{type(o).__name__}[{len(o)}")
            for x in o:
                walk(x, depth + 1)
            put("]")
            return
        if isinstance(o, dict):
            put(f"d{{{len(o)}")
            try:
                items = sorted(o.items(), key=lambda kv: repr(kv[0]))
            except Exception:
                raise Unhashable("dict keys")
            for k, v in items:
                walk(k, depth + 1)
                walk(v, depth + 1)
            put("}")
            return
        if isinstance(o, (set, frozenset)):
            put(f"s{{{len(o)}")
            for r in sorted(repr(x) for x in o):
                put(r)
            put("}")
            return
        mod = type(o).__module__ or ""
        if mod == "numpy" or mod.startswith("numpy."):
            import numpy as np
            a = np.asarray(o)
            if a.dtype == object:
                walk(a.tolist(), depth + 1)
            else:
                put(f"np:{a.dtype}:{a.shape}:" + hashlib.sha1(np.ascontiguousarray(a).tobytes()).hexdigest())
            return
        oid = id(o)
        if oid in seen:
            put("@cycle")
            return
        seen.add(oid)
        if getattr(o, "wrapped", None) is not None and hasattr(o, "bounding_box"):     # a build123d shape
            try:
                put("shape:" + _geom(o))
            except Exception:
                raise Unhashable("shape")
            return
        tn = type(o).__name__
        if tn == "Vector" and hasattr(o, "X"):
            put(f"vec:{o.X!r},{o.Y!r},{o.Z!r}")
            return
        if tn == "Location" and hasattr(o, "to_tuple"):
            put(f"loc:{o.to_tuple()!r}")
            return
        if tn == "Plane" and hasattr(o, "origin"):
            put(f"plane:{tuple(o.origin)!r}{tuple(o.x_dir)!r}{tuple(o.z_dir)!r}")
            return
        if mod.startswith("OCP"):                                        # raw kernel values: by what they hold
            put(f"ocp:{tn}:" + _ocp_value(o, tn))
            return
        if callable(o) and hasattr(o, "__code__") and not _program_code(o.__code__):
            put(f"fnref:{getattr(o, '__module__', '')}.{getattr(o, '__qualname__', '')}")   # library code: the harness /
            return                                                                         # versions key it
        if callable(o) and hasattr(o, "__code__"):                        # a function / lambda declared in the program
            co = o.__code__
            put(f"fn:{co.co_name}:" + hashlib.sha1(co.co_code).hexdigest())
            walk([c for c in co.co_consts if not hasattr(c, "co_code")], depth + 1)
            walk(list(co.co_names), depth + 1)
            walk(list(o.__defaults__ or ()), depth + 1)
            cells = []
            for c in (o.__closure__ or ()):
                try:
                    cells.append(c.cell_contents)
                except ValueError:
                    cells.append(None)
            walk(cells, depth + 1)
            g = getattr(o, "__globals__", {}) or {}
            walk({n: g[n] for n in _all_names(co) if n in g and not _is_module(g[n])
                  and (not callable(g[n]) or hasattr(g[n], "__code__"))}, depth + 1)     # its helpers too, by code
            return
        if _is_module(o):
            put("mod:" + getattr(o, "__name__", "?"))
            return
        if tn in ("builtin_function_or_method", "method_descriptor", "wrapper_descriptor"):
            put(f"builtin:{getattr(o, '__module__', '')}.{getattr(o, '__qualname__', tn)}")
            return
        if isinstance(o, type):
            put(f"type:{o.__module__}.{o.__qualname__}")
            return
        if hasattr(o, "__dict__") and not callable(o):                      # a plain object: its attributes
            put(f"obj:{mod}.{tn}")
            walk({k: v for k, v in vars(o).items() if not k.startswith("__")}, depth + 1)
            return
        if hasattr(o, "__slots__"):
            put(f"slots:{mod}.{tn}")
            walk([getattr(o, s, None) for s in o.__slots__], depth + 1)
            return
        raise Unhashable(f"{mod}.{tn}")

    walk(obj)
    return h.hexdigest()


# names a MOTION pose's own run is read for (occ_runner._step_motion's _exec_parts, _collect_shapes, _mirror_subset)
POSE_READS = {"parts", "result", "assembly", "MIRRORED", "MIRROR_PLANE", "SPRINGS", "OUTPUTS", "TENDONS"}
_DYNAMIC = {"globals", "vars", "locals", "eval", "exec", "dir", "compile", "__import__", "getattr", "setattr"}


def code_key(code: str, ns_read=()) -> str:
    """What a node that re-runs the program (MOTION) depends on in its source: the program's syntax tree (comments,
    blank lines and formatting do not change what it builds), less the top-level ``NAME = <literal>`` declarations
    the program itself never reads (COLORS, MATERIALS, BOM, a TORQUE_LIMIT table) and a pose's run is not read for:
    their values reach the node only through the namespace, where the ones it read are keyed by value. A program that
    reaches its own namespace dynamically (globals(), eval, exec, getattr ...) is keyed by all of it."""
    import ast
    try:
        tree = ast.parse(code)
    except SyntaxError:
        return hashlib.sha1(code.encode()).hexdigest()
    names_used = set()
    dynamic = False
    for n in ast.walk(tree):
        if isinstance(n, ast.Name) and not isinstance(n.ctx, ast.Store):
            names_used.add(n.id)
            if n.id in _DYNAMIC:
                dynamic = True
        elif isinstance(n, ast.Constant) and isinstance(n.value, str):
            names_used.add(n.value)                        # "NOTCH" in a MOTION dict, globals()["X"] ...
        elif isinstance(n, (ast.Global, ast.Nonlocal)):
            names_used.update(n.names)
        elif isinstance(n, ast.Attribute) and n.attr == "__dict__":
            dynamic = True
    body = []
    for st in tree.body:
        if not dynamic and isinstance(st, ast.Assign) and all(isinstance(t, ast.Name) for t in st.targets):
            tg = [t.id for t in st.targets]
            if not any(t in names_used or t in POSE_READS for t in tg):
                try:
                    ast.literal_eval(st.value)
                    continue                                 # a literal declaration nobody in the program reads
                except Exception:
                    pass
        body.append(st)
    tree.body = body
    return hashlib.sha1(ast.dump(tree, include_attributes=False).encode()).hexdigest()




def _is_user_module(f: str) -> bool:
    """a repo .py file that harness_version does NOT cover: outside occ_services / cad_bench, or in one of their design
    and data folders (cad_bench/projects ...). The harness's own modules are left out here: checks import them lazily,
    so which of them are loaded depends on which checks ran, not on the design."""
    here = os.path.dirname(os.path.abspath(__file__))
    backend = os.path.dirname(here)
    root = os.path.dirname(backend)
    if not f.startswith(root + os.sep) or "site-packages" in f:
        return False
    if f.startswith(backend + os.sep):           # the back end's own code (harness, app: utils, services ...) is not
        rel = os.path.relpath(os.path.dirname(f), backend).split(os.sep)     # the design's; its design folders are
        return any(r in HARNESS_SKIP for r in rel)
    return True


def _user_modules() -> List[str]:
    return sorted({os.path.abspath(m.__file__) for m in list(sys.modules.values())
                   if getattr(m, "__file__", None) and str(m.__file__).endswith(".py")
                   and _is_user_module(os.path.abspath(m.__file__))})


_USER_MODS: Dict[str, str] = {}


def user_modules_hash() -> str:
    """The source of every module the program imported from this repository that is not the harness (a project's own
    helpers: iron_mk/armor.py, pcb_bodies.py): a MOTION re-run imports them again."""
    h = hashlib.sha1()
    for f in _user_modules():
        if f not in _USER_MODS:
            try:
                with open(f, "rb") as fh:
                    _USER_MODS[f] = hashlib.sha1(fh.read()).hexdigest()
            except OSError:
                _USER_MODS[f] = "?"
        h.update(f.encode() + _USER_MODS[f].encode())
    return h.hexdigest()


def _ocp_value(o, tn: str) -> str:
    """the content of an OpenCascade value (a placement, a point, an axis, a shape), or Unhashable"""
    try:
        if tn == "TopLoc_Location":
            o = o.Transformation()
            tn = "gp_Trsf"
        if tn in ("gp_Trsf", "gp_GTrsf"):
            return repr([o.Value(i, j) for i in (1, 2, 3) for j in (1, 2, 3, 4)])
        if tn in ("gp_Pnt", "gp_Vec", "gp_Dir", "gp_XYZ"):
            return repr((o.X(), o.Y(), o.Z()))
        if tn in ("gp_Pnt2d", "gp_Vec2d", "gp_Dir2d", "gp_XY"):
            return repr((o.X(), o.Y()))
        if tn == "gp_Ax1":
            return _ocp_value(o.Location(), "gp_Pnt") + _ocp_value(o.Direction(), "gp_Dir")
        if tn in ("gp_Ax2", "gp_Ax3"):
            return (_ocp_value(o.Location(), "gp_Pnt") + _ocp_value(o.Direction(), "gp_Dir")
                    + _ocp_value(o.XDirection(), "gp_Dir"))
        if tn.startswith("TopoDS_"):
            from pcad import geom_key
            return repr(geom_key(o))
    except Unhashable:
        raise
    except Exception:
        pass
    raise Unhashable(f"OCP.{tn}")


def _program_code(co) -> bool:
    return co.co_filename in ("<generated_model>", "<string>") or co.co_filename.endswith(".py") and _is_user_module(
        os.path.abspath(co.co_filename))


def _all_names(co) -> List[str]:
    """the global names a function and its nested code objects (comprehensions, inner functions) use"""
    out = list(co.co_names)
    for c in co.co_consts:
        if hasattr(c, "co_names"):
            out += _all_names(c)
    return out


def _is_module(o) -> bool:
    return type(o).__name__ == "module"


_HARNESS = None


HARNESS_SKIP = {"projects", "generations", "results", "photo_gt", "photo_tasks", "benchcad2",
                "__pycache__", "briefs", "critic_loop", "clarify_ab"}      # designs and data, not the checks


def harness_version() -> str:
    """The harness's own source (every .py under occ_services and cad_bench, designs and data left out) and the
    versions of the libraries the checks compute with: a change to any of them invalidates every stored answer."""
    global _HARNESS
    if _HARNESS is None:
        h = hashlib.sha1(str(VERSION).encode())
        here = os.path.dirname(os.path.abspath(__file__))
        idx_path = os.path.join(os.path.expanduser("~"), ".cache", "prometheus", "checkgraph_harness_files.json")
        try:                                       # a file's digest is read again only when its mtime or size moved
            with open(idx_path) as fh:
                idx = json.load(fh)
        except Exception:
            idx = {}
        new_idx = {}
        for top in (here, os.path.join(os.path.dirname(here), "cad_bench")):
            for d, dirs, files in os.walk(top):
                dirs[:] = sorted(x for x in dirs if x not in HARNESS_SKIP and not x.startswith("."))
                for f in sorted(files):
                    if not f.endswith((".py", ".kicad_mod", ".json", ".csv")):   # code and the data checks read
                        continue
                    fp = os.path.join(d, f)
                    try:
                        st = os.stat(fp)
                        key = f"{st.st_mtime_ns}:{st.st_size}"
                        got = idx.get(fp)
                        if not got or got[0] != key:
                            with open(fp, "rb") as fh:
                                got = [key, hashlib.sha1(fh.read()).hexdigest()]
                        new_idx[fp] = got
                        h.update(os.path.relpath(fp, top).encode() + b"\x00" + got[1].encode())
                    except OSError:
                        pass
        if new_idx != idx:
            try:
                os.makedirs(os.path.dirname(idx_path), exist_ok=True)
                tmp = f"{idx_path}.{os.getpid()}.tmp"
                with open(tmp, "w") as fh:
                    json.dump(new_idx, fh)
                os.replace(tmp, idx_path)
            except OSError:
                pass
        try:
            from importlib import metadata
            for dist in ("build123d", "cadquery-ocp", "cadquery-ocp-novtk", "manifold3d", "numpy", "scipy", "trimesh",
                         "shapely", "scikit-fem", "python-fcl", "rtree"):
                try:
                    h.update(f"{dist}={metadata.version(dist)}".encode())
                except Exception:
                    pass
        except Exception:
            pass
        _HARNESS = h.hexdigest()
    return _HARNESS


def _env_keyed() -> List[Tuple[str, str]]:
    keys = sorted(k for k in os.environ if k.startswith(("STUDIO_", "PROMETHEUS_", "CAD_", "FREEBLEND_", "MOTION_"))
                  and k not in ("PROMETHEUS_CHECK_GRAPH", "PROMETHEUS_CHECK_JOBS", "PROMETHEUS_CHECK_STORE",
                                "PROMETHEUS_OCC_SANDBOX", "PROMETHEUS_CHECK_DEBUG")
                  and not k.startswith(("STUDIO_WARM_", "PROMETHEUS_INCR_DIR")))   # (process plumbing, not inputs)
    return [(k, os.environ[k]) for k in keys]


def env_hash() -> str:
    return hashlib.sha1(json.dumps(_env_keyed()).encode()).hexdigest()


# ---------------------------------------------------------------------------------------------------------------------
# Recording what a node reads
# ---------------------------------------------------------------------------------------------------------------------

class _Recording(dict):
    """A dict that records the keys read from it (get / [] / in / setdefault); iterating it records "*" (everything)."""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.read: set = set()
        self.wrote: set = set()

    def get(self, k, d=None):
        self.read.add(k)
        return super().get(k, d)

    def __getitem__(self, k):
        self.read.add(k)
        return super().__getitem__(k)

    def __contains__(self, k):
        self.read.add(k)
        return super().__contains__(k)

    def setdefault(self, k, d=None):
        self.read.add(k)
        self.wrote.add(k)
        return super().setdefault(k, d)

    def __setitem__(self, k, v):
        self.wrote.add(k)
        super().__setitem__(k, v)

    def pop(self, k, *d):
        self.wrote.add(k)
        return super().pop(k, *d)

    def update(self, *a, **kw):
        for k in dict(*a, **kw):
            self.wrote.add(k)
        super().update(*a, **kw)

    def items(self):
        self.read.add("*")
        return super().items()

    def keys(self):
        self.read.add("*")
        return super().keys()

    def values(self):
        self.read.add("*")
        return super().values()

    def __iter__(self):
        self.read.add("*")
        return super().__iter__()

    def copy(self):
        self.read.add("*")
        return dict(self)


# ---------------------------------------------------------------------------------------------------------------------
# The persistent store
# ---------------------------------------------------------------------------------------------------------------------

class Store:
    """node runs by fingerprint, on disk: <root>/<node>/keysets.json (the declaration / job key sets the node has read,
    newest first) and <root>/<node>/<fp>.pkl (its output). Pruned to the newest ``max_mb``."""

    def __init__(self, root: Optional[str], max_mb: float = 2000.0):
        self.root = root
        self.max_mb = max_mb

    @staticmethod
    def default(job: dict) -> "Store":
        r = job.get("check_store") or os.environ.get("PROMETHEUS_CHECK_STORE")
        if r in ("0", "off", "none", ""):
            return Store(None)
        if not r:
            r = os.path.join(os.path.expanduser("~"), ".cache", "prometheus", "checkgraph")
        try:
            os.makedirs(r, exist_ok=True)
        except OSError:
            return Store(None)
        return Store(r)

    def keysets(self, node: str) -> List[Tuple[List[str], List[str]]]:
        """the key sets this node has read, newest first: one small file each (ks_<hash>.json), so two builds adding
        theirs at once cannot lose one (a shared list rewritten by both did: the matrix's parallel designs)"""
        if not self.root:
            return []
        d = os.path.join(self.root, node)
        try:
            names = [f for f in os.listdir(d) if f.startswith("ks_") and f.endswith(".json")]
        except OSError:
            return []
        out = []
        for f in sorted(names, key=lambda f: -os.path.getmtime(os.path.join(d, f)) if os.path.exists(os.path.join(d, f)) else 0):
            try:
                with open(os.path.join(d, f)) as fh:
                    a, b = json.load(fh)
                out.append((list(a), list(b)))
            except Exception:
                continue
        return out[:48]

    def add_keyset(self, node: str, ns_keys: List[str], job_keys: List[str]) -> None:
        if not self.root:
            return
        ks = [sorted(ns_keys), sorted(job_keys)]
        data = json.dumps(ks).encode()
        p = os.path.join(self.root, node, "ks_" + hashlib.sha1(data).hexdigest()[:16] + ".json")
        if os.path.exists(p):
            try:
                os.utime(p)
            except OSError:
                pass
            return
        self._write(p, data)

    def get(self, node: str, fp: str):
        if not self.root:
            return None
        p = os.path.join(self.root, node, fp + ".pkl")
        try:
            with open(p, "rb") as f:
                v = pickle.load(f)
            os.utime(p)
            return v
        except Exception:
            return None

    def put(self, node: str, fp: str, value) -> None:
        if not self.root:
            return
        try:
            self._write(os.path.join(self.root, node, fp + ".pkl"), pickle.dumps(value, protocol=4))
        except Exception:
            pass

    def latest(self, node: str, design: str) -> Optional[str]:
        if not self.root:
            return None
        try:
            with open(os.path.join(self.root, node, f"latest_{design}.txt")) as f:
                return f.read().strip() or None
        except OSError:
            return None

    def put_latest(self, node: str, design: str, fp: str) -> None:
        if self.root:
            self._write(os.path.join(self.root, node, f"latest_{design}.txt"), fp.encode())

    def stats(self) -> dict:
        if not self.root:
            return {}
        try:
            with open(os.path.join(self.root, "stats.json")) as f:
                return json.load(f)
        except Exception:
            return {}

    def put_stats(self, st: dict) -> None:
        if self.root:
            self._write(os.path.join(self.root, "stats.json"), json.dumps(st).encode())

    def _write(self, path: str, data: bytes) -> None:
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            tmp = f"{path}.{os.getpid()}.tmp"
            with open(tmp, "wb") as f:
                f.write(data)
            os.replace(tmp, path)
        except OSError:
            pass

    def prune(self, every_s: float = 3600.0) -> None:
        """keep the newest max_mb; walked at most once an hour (a store of many thousand answers takes a while)"""
        if not self.root:
            return
        mark = os.path.join(self.root, ".pruned")
        try:
            if time.time() - os.path.getmtime(mark) < every_s:
                return
        except OSError:
            pass
        self._write(mark, b"")
        try:
            files = []
            for d, _, fs in os.walk(self.root):
                for f in fs:
                    if f.endswith(".pkl"):
                        p = os.path.join(d, f)
                        st = os.stat(p)
                        files.append((st.st_mtime, st.st_size, p))
            total = sum(s for _, s, _ in files)
            for _, s, p in sorted(files):
                if total <= self.max_mb * 1e6:
                    break
                os.remove(p)
                total -= s
        except OSError:
            pass


# ---------------------------------------------------------------------------------------------------------------------
# Running one node
# ---------------------------------------------------------------------------------------------------------------------

def _budget_hit(delta) -> bool:
    """an answer cut short by a time budget, or one that says it could not check: never stored (a re-run may finish)"""
    try:
        s = json.dumps(delta, default=str)
    except Exception:
        return True
    return any(w in s for w in ("budget", "unchecked", "unconfirmed", "NOT CHECKED", "timed out", "time limit",
                                "exhausted", "partial"))


def _listing(d: str) -> Dict[str, tuple]:
    try:
        return {f: (st.st_mtime_ns, st.st_size) for f in os.listdir(d)
                for st in [os.stat(os.path.join(d, f))] if os.path.isfile(os.path.join(d, f))}
    except OSError:
        return {}


def _silent_cut(node: Node, run, g) -> bool:
    """a check that, out of time, returns nothing at all (kinematics.floating_parts: None when its budget ran out)"""
    return node.name == "floating" and "floating_parts" not in run.delta and 1 < len(g.parts) <= 400


class _Run:
    """One node's run: what it wrote, what it read, its errors, its seconds."""

    def __init__(self, node: Node):
        self.node = node
        self.delta: Dict[str, Any] = {}
        self.errors: List[dict] = []
        self.ctx_out: Dict[str, Any] = {}
        self.ns_read: List[str] = []
        self.job_read: List[str] = []
        self.undeclared: List[str] = []
        self.seconds = 0.0
        self.status = "done"
        self.crash: Optional[str] = None
        self.files: Dict[str, bytes] = {}
        self.mesh_stats: Dict[str, int] = {}


def execute(node: Node, g: "Graph") -> _Run:
    """Run node against the graph's current state (in this process or a forked child): it sees the result keys it
    declares reading, the parts of its view, a recording copy of the namespace and job."""
    R = g.R
    run = _Run(node)
    res = _Recording({k: g.result[k] for k in node.reads if k in g.result})
    res.read.clear()
    ns = _Recording(g.ns)
    job = _Recording(g.job)
    att_cache = dict(g.ctx.get("att") or {})
    fn_outputs = dict(g.ctx.get("fn_outputs") or {})

    def check_error(check, e):
        res.setdefault("check_errors", []).append({"check": check, "error": f"{type(e).__name__}: {e}"[:200]})

    parts = g.mirrored if node.view == "mirrored" else g.parts
    c = R._Ctx(ns=ns, job=job, code=g.code, result=res, parts=parts, parts_all=g.parts,
               parts_all_with_films=g.parts_with_films, films=g.films, boards_found=g.boards_found,
               att_cache=att_cache, tensors=g.tensors, fn_outputs=fn_outputs, check_error=check_error,
               mark=lambda phase: None)
    c.motion_post_apart = True                          # (MOTION leaves its load checks to the motion_post node)
    for k in node.ctx_in:                               # flag-like shared products ride on the context
        if k not in ("att", "fn_outputs"):
            setattr(c, k, g.ctx.get(k))
    for k, v in node.ctx_set:
        setattr(c, k, v)
    fn = getattr(R, node.step or f"_step_{node.name}")
    out_dir = g.job.get("out_dir")
    before = _listing(out_dir) if node.files and out_dir else None
    try:
        from kinematics import MESH_STATS as _ms
        ms0 = dict(_ms)
    except Exception:
        _ms, ms0 = None, None
    t = time.time()
    try:
        fn(c)
    except Exception as e:                              # a step's own handlers missed it: never a silent pass
        check_error(node.name, e)
    run.seconds = time.time() - t
    if _ms is not None:                                 # MOTION's placed-mesh counts (a speed statistic)
        run.mesh_stats = {k: v - ms0.get(k, 0) for k, v in _ms.items() if v != ms0.get(k, 0)}
    if before is not None:                              # the files it wrote: kept with its answer
        for f, st in _listing(out_dir).items():
            if before.get(f) != st:
                try:
                    with open(os.path.join(out_dir, f), "rb") as fh:
                        run.files[f] = fh.read()
                except OSError:
                    pass
    run.errors = list(dict.__getitem__(res, "check_errors")) if dict.__contains__(res, "check_errors") else []
    run.delta = {k: dict.__getitem__(res, k) for k in res.wrote if k != "check_errors" and dict.__contains__(res, k)}
    if "att" in node.ctx_out and "att" in att_cache:
        run.ctx_out["att"] = {"att": att_cache["att"]}
    if "fn_outputs" in node.ctx_out:
        run.ctx_out["fn_outputs"] = dict(c.fn_outputs or {})
    for k in node.ctx_out:
        if k not in ("att", "fn_outputs"):
            run.ctx_out[k] = getattr(c, k, None)
    run.ns_read = sorted(str(k) for k in ns.read)
    run.job_read = sorted(str(k) for k in job.read)
    run.undeclared = sorted(str(k) for k in res.read - set(node.reads) - set(node.writes) - {"check_errors"})
    return run


# ---------------------------------------------------------------------------------------------------------------------
# The graph run
# ---------------------------------------------------------------------------------------------------------------------

class IdleTask:
    """The runner's own work beside the checks: ``fn()`` writes result keys (and files) and returns its errors;
    ``done(errors)`` is called in the runner when it is over. It runs in a worker of its own when one is free (its keys
    come back like a node's), so the runner stays free to collect the checks as they land."""

    def __init__(self, fn: Callable[[], list], done: Optional[Callable[[list], None]] = None, name: str = "idle"):
        self.fn, self.done, self.name = fn, done, name


class Graph:
    def __init__(self, c, store: Optional[Store] = None, jobs: Optional[int] = None, on_event: Optional[Callable] = None,
                 events_path: Optional[str] = None, idle: Optional[List[Callable]] = None):
        R = self.R = _runner(c)
        self.c = c
        self.ns, self.job, self.code, self.result = c.ns, c.job, c.code, c.result
        self.parts = c.parts
        self.parts_with_films = c.parts_all_with_films
        self.films, self.boards_found, self.tensors = c.films, c.boards_found, c.tensors
        self.mirrored = R._mirror_subset(self.parts, self.ns)
        self.ctx: Dict[str, Any] = {}
        self.store = store if store is not None else Store.default(c.job)
        self.jobs = jobs if jobs is not None else _default_jobs(c.job)
        self.on_event = on_event
        self.idle = [t if isinstance(t, IdleTask) else IdleTask(lambda t=t: (t(), [])[1], None, getattr(t, "__name__", "idle"))
                     for t in (idle or [])]                     # the runner's own work, done while workers check
        self._idle_nodes: Dict[str, Tuple[Node, IdleTask]] = {}
        self.events_path = events_path
        self._ev = None
        self.t0 = time.time()
        self.runs: Dict[str, _Run] = {}
        self.stalled: List[str] = []
        self.keep_here: Optional[str] = None
        self.critical: Optional[str] = None
        try:
            from OCP.OSD import OSD_ThreadPool
            self.occ_threads = int(OSD_ThreadPool.DefaultPool_s().NbThreads())
        except Exception:
            self.occ_threads = 1
        self._errs_so_far: List[dict] = []
        self._seen: Dict[str, str] = {}
        self._geom: Dict[str, str] = {}
        self.run_id = hashlib.sha1(f"{os.getpid()}{time.time()}".encode()).hexdigest()[:10]

    # -- events -------------------------------------------------------------------------------------------------------
    def emit(self, ev: dict) -> None:
        ev = {"v": 1, **ev, "t": round(time.time() - self.t0, 3)}
        if self.events_path:
            try:
                if self._ev is None:
                    self._ev = open(self.events_path, "a", buffering=1)
                self._ev.write(json.dumps(ev, default=str) + "\n")
                self._ev.flush()
            except Exception:
                self._ev = None
        if self.on_event:
            try:
                self.on_event(ev)
            except Exception:
                pass

    # -- fingerprints -------------------------------------------------------------------------------------------------
    def _parts_key(self, view: str) -> str:
        if view not in self._geom:
            ps = self.mirrored if view == "mirrored" else self.parts
            h = hashlib.sha1()
            for n, s in ps:
                h.update(str(n).encode() + b"\x00" + _geom(s).encode() + b"\x01")
            for n, s in self.parts:                      # parts_all is in every node's reach
                h.update(str(n).encode() + b"\x00" + _geom(s).encode() + b"\x02")
            self._geom[view] = h.hexdigest()
        return self._geom[view]

    def _common(self) -> str:
        if not hasattr(self, "_common_fp"):
            if os.environ.get("PROMETHEUS_CHECK_DEBUG"):
                self.result.setdefault("check_graph", {})["common_parts"] = [harness_version(), env_hash(),
                                                                             user_modules_hash(), _user_modules(),
                                                                             _env_keyed()]
            self._common_fp = stable_hash([harness_version(), env_hash(), user_modules_hash(), sorted(self.films),
                                           sorted(map(str, self.boards_found or {})),
                                           stable_hash(self.boards_found) if self.boards_found else ""])
        return self._common_fp

    def fingerprint(self, node: Node, ns_keys, job_keys) -> Optional[str]:
        """None: something it reads cannot be hashed (it runs)."""
        if "*" in ns_keys or "*" in job_keys:
            return None
        try:
            parts = []
            parts.append(self._common())
            parts.append(node.name)
            parts.append(self._parts_key(node.view))
            parts.append(stable_hash({k: self.ns.get(k, "<absent>") for k in ns_keys}))
            parts.append(stable_hash({k: self.job.get(k, "<absent>") for k in job_keys if k not in JOB_UNKEYED}))
            parts.append(stable_hash({k: self.result.get(k, "<absent>") for k in node.reads}))
            parts.append(stable_hash({k: self.ctx.get(k) for k in node.ctx_in}))
            if node.code:
                parts.append(code_key(self.code, ns_keys))
            if os.environ.get("PROMETHEUS_CHECK_DEBUG"):
                self.result.setdefault("check_graph", {}).setdefault("fp", {}).setdefault(node.name, []).append(parts)
            return hashlib.sha1("|".join(parts).encode()).hexdigest()
        except Unhashable:
            return None
        except Exception:
            return None

    def _unhashable(self, node: Node, ns_keys, job_keys) -> str:
        """which input of a node could not be fingerprinted (for the record)"""
        if "*" in ns_keys or "*" in job_keys:
            return "reads the whole namespace"
        for k in ns_keys:
            try:
                stable_hash(self.ns.get(k))
            except Exception as e:
                return f"{k} ({e})"[:120]
        for k in list(node.reads) + list(node.ctx_in):
            try:
                stable_hash(self.result.get(k) if k in node.reads else self.ctx.get(k))
            except Exception as e:
                return f"{k} ({e})"[:120]
        try:
            self._common()
        except Exception as e:
            return f"the build's boards / films ({e})"[:120]
        return "?"

    def lookup(self, node: Node):
        if not node.cache:
            return None
        for ns_keys, job_keys in self.store.keysets(node.name):
            fp = self.fingerprint(node, ns_keys, job_keys)
            if fp is None:
                continue
            hit = self.store.get(node.name, fp)
            if hit is not None:
                return hit
        return None

    def remember(self, run: _Run) -> None:
        node = run.node
        why = ("not cached" if not node.cache else "crashed" if run.crash else "check errors" if run.errors
               else "budget / unchecked" if _budget_hit(run.delta)
               else "time budget (no answer)" if _silent_cut(node, run, self) else None)
        fp = self.fingerprint(node, run.ns_read, run.job_read) if why is None else None
        if why is None and fp is None:
            why = "unhashable: " + self._unhashable(node, run.ns_read, run.job_read)
        if why is not None:
            if node.cache:
                self.result.setdefault("check_graph", {}).setdefault("not_stored", {})[node.name] = why
            return
        self.store.put(node.name, fp, {"delta": run.delta, "ctx_out": run.ctx_out, "ns_read": run.ns_read,
                                       "job_read": run.job_read, "seconds": run.seconds, "files": run.files})
        self.store.add_keyset(node.name, run.ns_read, run.job_read)
        if getattr(self, "design", None):
            self.store.put_latest(node.name, self.design, fp)

    # -- applying a node's answer ------------------------------------------------------------------------------------
    def apply(self, run: _Run) -> None:
        self.runs[run.node.name] = run
        for k, v in run.delta.items():
            self.result[k] = v
        for k, v in run.ctx_out.items():
            self.ctx[k] = v
        self._errs_so_far += run.errors
        if self.events_path or self.on_event:                  # the runner's "check" event (occ_runner._event_writer):
            d = {}                                             # the result keys this node added or changed
            view = dict(self.result)
            if self._errs_so_far:
                view["check_errors"] = list(self.result.get("check_errors") or []) + self._errs_so_far
            for k, v in view.items():
                if k in ("timings", "check_seconds", "check_graph"):
                    continue
                try:
                    sv = json.dumps(v, default=str, sort_keys=True)
                except Exception:
                    continue
                if self._seen.get(k) != sv:
                    self._seen[k] = sv
                    d[k] = json.loads(sv)
            self.emit({"event": "check", "step": run.node.name, "seconds": round(run.seconds, 3), "result": d,
                       "status": run.status, "checks": list(run.node.checks), "errors": run.errors})

    # -- the schedule -------------------------------------------------------------------------------------------------
    def run(self) -> dict:
        stats = self.store.stats()                              # seconds per node, per design (its part names)
        design = self.design = hashlib.sha1("\x00".join(sorted(str(n) for n, _ in self.parts)).encode()).hexdigest()[:16]
        mine = stats.get(design) if isinstance(stats.get(design), dict) else {}
        est = {n.name: float((mine.get(n.name) or {}).get("s", n.est_s)) for n in NODES}
        for name, flag in OFF_SWITCH.items():                   # switched off for this round: nothing to run
            if self.job.get(flag, True) is False:
                est[name] = 0.0
        self.critical = max((n.name for n in NODES), key=lambda n: est[n])   # the longest node keeps full priority
        crit_anc, todo = set(), list(DEPS[self.critical])                    # and what it waits for goes first
        while todo:
            d = todo.pop()
            if d not in crit_anc:
                crit_anc.add(d)
                todo += DEPS[d]
        crit_started = [False]
        hits = {}                                               # nodes with no inputs from others: look up now
        for n in NODES:                                         # (the rest once their inputs are in)
            if not DEPS[n.name]:
                h = self.lookup(n)
                if h is not None:
                    hits[n.name] = h
        self.emit({"event": "graph", "run": self.run_id, "jobs": self.jobs,
                   "nodes": [{"node": n.name, "checks": list(n.checks), "est_s": round(est[n.name], 2),
                              "cached": (n.name in hits) if not DEPS[n.name] else None} for n in NODES]})
        for n in NODES:                                         # what will run again: its last answer for this
            if n.name in hits or est[n.name] <= 0:              # design, marked as such, while it does
                continue
            fp = self.store.latest(n.name, design)
            prev = self.store.get(n.name, fp) if fp else None
            if prev is not None and prev.get("delta"):
                self.emit({"event": "previous", "step": n.name, "checks": list(n.checks), "result": prev["delta"],
                           "note": "the last round's answer for this design; this round's is being checked"})
        pending = [n.name for n in NODES]
        done: set = set()
        running: Dict[int, Tuple[str, int, float, list]] = {}        # pid -> (node, fd, t0, chunks)
        cpu = 0.0
        prelim_sent = False
        while pending or running:
            progressed = False
            if running:                                          # workers that finished meanwhile: their dependents
                for name, run in self._reap(running, block=False):     # can start now
                    progressed = True
                    if name.startswith("idle:"):
                        self._finish_idle(name, run)
                        continue
                    cpu += run.seconds
                    self.apply(run)
                    self.remember(run)
                    done.add(name)
            for name in list(pending):
                if not all(d in done for d in DEPS[name]):
                    continue
                node = BY_NAME[name]
                hit = hits.get(name) if not DEPS[name] else self.lookup(node)
                if hit is not None:
                    run = _Run(node)
                    run.delta, run.ctx_out = hit["delta"], hit["ctx_out"]
                    run.ns_read, run.job_read = hit["ns_read"], hit["job_read"]
                    run.status = "cached"
                    od = self.job.get("out_dir")
                    for f, data in (hit.get("files") or {}).items():     # the files it wrote, into this round's folder
                        if od and os.sep not in f:
                            try:
                                with open(os.path.join(od, f), "wb") as fh:
                                    fh.write(data)
                            except OSError:
                                pass
                    self.apply(run)
                    pending.remove(name)
                    done.add(name)
                    progressed = True
            ready = [n for n in pending if all(d in done for d in DEPS[n])]
            heavy = sorted((n for n in ready if self.jobs > 1 and not BY_NAME[n].inline and est[n] >= HEAVY_S),
                           key=lambda n: -est[n])
            if self.keep_here is None and self.occ_threads > 1:
                occ = [n for n in heavy if BY_NAME[n].occ]
                if occ:                                          # this process keeps OCC's thread pool (a forked worker
                    self.keep_here = occ[0]                      # cannot: see _single_threaded_kernel), so the heaviest
            heavy = [n for n in heavy if n != self.keep_here]    # boolean-bound node runs here, after the forks
            light = sorted((n for n in ready if n not in heavy and n != self.keep_here),
                           key=lambda n: (n not in crit_anc, NODES.index(BY_NAME[n])))
            if self.keep_here in ready:                      # (the long node kept here goes before the short ones:
                light = [self.keep_here] + light             #  after them it started 6 s late and ended the round)
            waiting = [n for n in heavy if n in pending]
            while (self.idle and self.jobs > 1 and len(running) < self.jobs - 1
                   and (crit_started[0] or self.critical not in pending)
                   and (self.jobs > 3 or not any(est[n] > IDLE_EST_S for n in waiting))):   # (with workers to
                #   spare it starts at once: the model export, 12 s, waited behind the checks and ended the round)
                task = self.idle.pop(0)                          # the runner's own work: in a free worker
                key = f"idle:{len(self._idle_nodes)}"
                node = Node(key)
                self._idle_nodes[key] = (node, task)
                pid, fd = self._fork(node)
                if pid is None:
                    self._finish_idle(key, self._run_idle(task))
                    continue
                running[pid] = (key, fd, time.time(), [])
                progressed = True
            if self.critical in heavy:                           # the longest node first, whatever else is ready
                heavy = [self.critical] + [n for n in heavy if n != self.critical]
            for name in heavy:
                limit = self.jobs - 1
                if not crit_started[0] and name != self.critical and self.critical in pending and limit > 1:
                    limit -= 1                                   # (a worker kept for it until it starts)
                if len(running) >= limit:                        # this process runs the light ones meanwhile
                    break
                if name == self.critical:
                    crit_started[0] = True
                pid, fd = self._fork(BY_NAME[name])
                if pid is None:                                  # cannot fork: run it here
                    light.append(name)
                    continue
                running[pid] = (name, fd, time.time(), [])
                pending.remove(name)
                progressed = True
            if light:
                name = light[0]
                run = execute(BY_NAME[name], self)
                cpu += run.seconds
                self.apply(run)
                self.remember(run)
                pending.remove(name)
                done.add(name)
                progressed = True
                if name == "mesh" and not prelim_sent:
                    prelim_sent = True
                    self._prelim()
                continue
            if running:
                for name, run in self._reap(running, block=not progressed):
                    if name.startswith("idle:"):
                        self._finish_idle(name, run)
                        continue
                    cpu += run.seconds
                    self.apply(run)
                    self.remember(run)
                    done.add(name)
            elif not progressed and pending:
                raise RuntimeError(f"check graph stuck: {pending}")
        while self.idle:                                         # what is left of the runner's other work
            task = self.idle.pop(0)
            self._finish_idle(None, self._run_idle(task), task)
        # the final result in the old step order: errors concatenated as the loop appended them
        errs = list(self.result.get("check_errors") or [])
        for n in NODES:
            r = self.runs.get(n.name)
            if r is not None:
                errs += r.errors
                if r.undeclared:
                    self.result.setdefault("check_graph", {}).setdefault("undeclared", {})[n.name] = r.undeclared
        if errs:
            self.result["check_errors"] = errs
        for n in NODES:                                          # dict order as the loop wrote it
            for k in n.writes:
                if k in self.result:
                    self.result[k] = self.result.pop(k)
        cs = self.result.setdefault("check_seconds", {})
        for n in NODES:
            r = self.runs.get(n.name)
            if r is not None and n.name != "attachment":
                k = n.seconds_as or n.name
                cs[k] = round(cs.get(k, 0.0) + r.seconds, 2)
        tm = self.result.setdefault("timings", {})
        for n in NODES:
            r = self.runs.get(n.name)
            if r is not None and r.status != "cached":
                ph = PHASE.get(n.name, "checks")
                tm[ph] = round(tm.get(ph, 0.0) + r.seconds, 2)
        wall = time.time() - self.t0
        ran = [n for n, r in self.runs.items() if r.status != "cached"]
        cached = [n for n, r in self.runs.items() if r.status == "cached"]
        self.result.setdefault("check_graph", {}).update({"wall_s": round(wall, 2), "cpu_s": round(cpu, 2),
                                                         "jobs": self.jobs, "ran": ran, "cached": cached})
        self.result["check_graph"]["node_s"] = {n: round(r.seconds, 2) for n, r in self.runs.items()
                                                if r.status != "cached" and r.seconds >= 0.05}
        if self.stalled:
            self.result["check_graph"]["stalled"] = self.stalled
        if self.keep_here:
            self.result["check_graph"]["kept_here"] = self.keep_here
        for n, r in self.runs.items():                          # what each node costs, for the next schedule
            if r.status != "cached":
                mine[n] = {"s": round(r.seconds, 3)}
        stats = {k: v for k, v in stats.items() if isinstance(v, dict) and "s" not in v}     # (the old flat form)
        stats.pop(design, None)
        stats[design] = mine                                     # newest last; the 200 newest designs kept
        self.store.put_stats(dict(list(stats.items())[-200:]))
        self.emit({"event": "graph_done", "wall_s": round(wall, 2), "cpu_s": round(cpu, 2), "ran": ran, "cached": cached})
        if self._ev is not None:
            self._ev.close()
        if getattr(self, "_tmp", None):
            import shutil
            shutil.rmtree(self._tmp, ignore_errors=True)
        self.store.prune()
        return self.result

    # -- the coarse first answer --------------------------------------------------------------------------------------
    def _prelim(self) -> None:
        """The coarse first answers, as events only (the result holds the exact ones): parts whose boxes, padded by the
        floating check's contact distance, touch no other part's (certainly floating: the exact check culls with the
        same boxes), then a mesh broad phase over every pair (the meshes the mass and mesh steps made): pairs that may
        overlap."""
        if 1 < len(self.parts) <= 400:
            try:
                import numpy as np
                t = time.time()
                bx = []
                for n, sh in self.parts:
                    b = sh.bounding_box(optimal=False)
                    bx.append((n, np.array([b.min.X, b.min.Y, b.min.Z]) - 0.5, np.array([b.max.X, b.max.Y, b.max.Z]) + 0.5))
                lo = np.array([b[1] for b in bx])
                hi = np.array([b[2] for b in bx])
                ov = np.all((lo[:, None, :] <= hi[None, :, :]) & (lo[None, :, :] <= hi[:, None, :]), axis=2)
                np.fill_diagonal(ov, False)
                alone = [bx[i][0] for i in range(len(bx)) if not ov[i].any()]
                if alone and len(alone) < len(bx):
                    self.emit({"event": "prelim", "check": "floating", "parts": alone, "certain": True,
                               "seconds": round(time.time() - t, 3),
                               "note": "no other part within 0.5 mm of their boxes: they touch nothing"})
            except Exception:
                pass
        ps = self.mirrored
        if not (1 < len(ps) <= 400) or not self.job.get("interference", True):
            return
        try:
            from kinematics import mesh_interference
            t = time.time()
            found = mesh_interference(ps, unchecked=[])
            self.emit({"event": "prelim", "check": "interference", "seconds": round(time.time() - t, 3),
                       "pairs": [{k: r.get(k) for k in ("a", "b", "volume", "fraction")} for r in found][:50],
                       "note": "mesh broad phase: may overlap, the exact pass decides"})
        except Exception:
            pass

    # -- the runner's own work ---------------------------------------------------------------------------------------
    def _run_idle(self, task: IdleTask) -> "_Run":
        run = _Run(Node(task.name))
        before = {k: json.dumps(v, sort_keys=True, default=str) for k, v in self.result.items()}
        t = time.time()
        run.errors = list(task.fn() or [])
        run.seconds = time.time() - t
        run.delta = {k: v for k, v in self.result.items()
                     if before.get(k) != json.dumps(v, sort_keys=True, default=str)}
        return run

    def _finish_idle(self, key: Optional[str], run: "_Run", task: Optional[IdleTask] = None) -> None:
        if task is None:
            task = self._idle_nodes[key][1]
        for k, v in run.delta.items():                       # (no check reads these: merged as they come)
            self.result[k] = v
        if task.done is not None:
            task.done(list(run.errors))
        self.emit({"event": "idle_work", "task": task.name, "seconds": round(run.seconds, 3),
                   "status": run.status})

    # -- worker processes ---------------------------------------------------------------------------------------------
    def _fork(self, node: Node):
        if not hasattr(os, "fork"):                             # (Windows: every node runs in this process)
            return None, None
        # (macOS: a child that uses manifold3d after the parent started its TBB pool dies with SIGTRAP. Such a child
        #   gets a manifold3d that raises _ManifoldHere and the node runs again here; the rest still run in parallel -
        #   refusing every fork once any round had loaded it made a warm worker check one node at a time, 26 s, Dec 8)
        stub = sys.platform == "darwin" and "manifold3d" in sys.modules
        if sys.platform == "darwin":                            # (macOS: Objective-C refuses forked children otherwise)
            os.environ.setdefault("OBJC_DISABLE_INITIALIZE_FORK_SAFETY", "YES")
        self._payload_path(node.name)                           # (the folder exists before the child needs it)
        try:
            import warnings
            r, w = os.pipe()
            parent = os.getpid()
            with warnings.catch_warnings():                      # (the kernel's pool is made safe in the child)
                warnings.simplefilter("ignore", DeprecationWarning)
                pid = os.fork()
        except OSError:
            return None, None
        if pid == 0:                                             # the child: run, send the answer, leave
            try:
                os.close(r)
                devnull = os.open(os.devnull, os.O_WRONLY)
                os.dup2(devnull, 1)                              # the runner's stdout carries only the result
                _die_with_parent(parent)
                _single_threaded_kernel()
                if node.name != self.critical:                   # off the critical path: the cycles it leaves
                    try:                                         # (MOTION forks its poses over every core)
                        os.nice(NICE_OFF_PATH)
                    except OSError:
                        pass
                if stub:
                    sys.modules["manifold3d"] = _NoManifold("manifold3d")
                try:
                    run = (self._run_idle(self._idle_nodes[node.name][1]) if node.name.startswith("idle:")
                           else execute(node, self))
                    payload = pickle.dumps(("ok", run.delta, run.errors, run.ctx_out, run.ns_read, run.job_read,
                                            run.undeclared, run.seconds, run.files, run.mesh_stats), protocol=4)
                except _ManifoldHere:
                    payload = pickle.dumps(("here",), protocol=4)
                except BaseException:
                    payload = pickle.dumps(("crash", traceback.format_exc()[-1500:]), protocol=4)
                with open(self._payload_path(node.name), "wb") as f:      # (a pipe would block on a big answer)
                    f.write(payload)
                os.write(w, b"1")
                os.close(w)
            finally:
                os._exit(0)
        os.close(w)
        return pid, r

    def _payload_path(self, name: str) -> str:
        if not getattr(self, "_tmp", None):
            import tempfile
            self._tmp = tempfile.mkdtemp(prefix="checkgraph_")
        return os.path.join(self._tmp, name + ".pkl")

    def _reap(self, running: dict, block: bool):
        """finished workers' answers; a worker that has used no CPU for STALL_S (waiting on a lock no thread will
        release) is killed and its node runs again here, so a hang is never a lost check."""
        out = []
        fds = {v[1]: pid for pid, v in running.items()}
        rl, _, _ = select.select(list(fds), [], [], 0.5 if block else 0.0)
        now = time.time()
        for pid, v in list(running.items()):
            if v[1] in rl:
                continue
            ticks = _cpu_ticks(pid)
            last = v[3]
            if ticks is not None and (not last or ticks != last[0]):
                v[3][:] = [ticks, now]
            elif last and now - last[1] > STALL_S:
                import signal
                try:
                    os.kill(pid, signal.SIGKILL)
                except OSError:
                    pass
                os.close(v[1])
                os.waitpid(pid, 0)
                del running[pid]
                self.stalled.append(v[0])
                run = (self._run_idle(self._idle_nodes[v[0]][1]) if v[0].startswith("idle:")
                       else execute(BY_NAME[v[0]], self))       # the same node, here (single answer, same as the loop)
                out.append((v[0], run))
        for fd in rl:
            pid = fds[fd]
            name, _, t0, _ = running[pid]
            os.read(fd, 16)
            os.close(fd)
            _, status = os.waitpid(pid, 0)
            del running[pid]
            run = _Run(self._idle_nodes[name][0] if name.startswith("idle:") else BY_NAME[name])
            try:
                with open(self._payload_path(name), "rb") as f:
                    msg = pickle.load(f)
                os.remove(self._payload_path(name))
            except Exception:
                msg = None
            if (msg and msg[0] == "here") or (msg is None and sys.platform == "darwin" and "manifold3d" in sys.modules
                                               and os.WIFSIGNALED(status)
                                               and os.WTERMSIG(status) in (4, 5, 6, 10, 11)):   # (macOS: a native
                #   library unsafe after fork - manifold3d's TBB, a kernel's pool - killed the child: run it here, as
                #   every node ran here before forks were allowed with manifold3d loaded)
                run = (self._run_idle(self._idle_nodes[name][1]) if name.startswith("idle:")
                       else execute(BY_NAME[name], self))
                out.append((name, run))
                continue
            if msg and msg[0] == "ok":
                (_, run.delta, run.errors, run.ctx_out, run.ns_read, run.job_read, run.undeclared, run.seconds,
                 run.files, run.mesh_stats) = msg
                try:                                     # (counted in the worker: added to this process's)
                    from kinematics import MESH_STATS as _ms
                    for k, v in run.mesh_stats.items():
                        _ms[k] = _ms.get(k, 0) + v
                except Exception:
                    pass
            else:
                why = msg[1] if msg else (f"the worker process died (signal {os.WTERMSIG(status)}: out of memory or a "
                                          f"kernel fault)" if os.WIFSIGNALED(status) else "the worker sent nothing")
                run.crash = why
                run.status = "error"
                run.seconds = time.time() - t0
                run.errors = [{"check": name, "error": f"check worker failed: {why}"[-200:]}]
            out.append((name, run))
        return out


class _ManifoldHere(BaseException):
    """a forked check needed manifold3d (macOS: unsafe there): the node runs again in the parent. A BaseException,
    so a check's own ``except Exception`` cannot turn it into a wrong answer"""


class _NoManifold(type(sys)):
    def __getattr__(self, name):
        if name.startswith("__"):
            raise AttributeError(name)
        raise _ManifoldHere(name)


def _runner(c):
    """the runner module that made this context: run as a script it is __main__, and ``import occ_runner`` would load
    a second copy whose module state (the boolean memo's switch, its caches) the build never set"""
    m = sys.modules.get(type(c).__module__)
    if m is not None and hasattr(m, "_CHECK_STEPS"):
        return m
    import occ_runner
    return occ_runner


def _single_threaded_kernel() -> None:
    """In a forked worker: OCC's thread pool still lists the parent's worker threads, which do not exist here, so the
    first parallel boolean or mesh would wait on them for ever. Every parallel switch the harness and build123d set
    (booleans, sections, meshing, validity, glTF, distance) is forced off here (the workers are the parallelism
    now); anything else that still waits on the pool is caught by the parent's stall watchdog."""
    def force_off(cls, meth, idx=0):
        o = cls.__dict__.get(meth)
        if o is not None:
            setattr(cls, meth, lambda self, *a, _o=o: _o(self, *a[:idx], False, *a[idx + 1:]))
    try:
        from OCP.BOPAlgo import BOPAlgo_Options
        from OCP.BRepAlgoAPI import BRepAlgoAPI_Algo
        force_off(BOPAlgo_Options, "SetRunParallel")
        force_off(BRepAlgoAPI_Algo, "SetRunParallel")
        BOPAlgo_Options.SetParallelMode_s(False)
    except Exception:
        pass
    for mod, cls_name, meth in (("OCP.BRepCheck", "BRepCheck_Analyzer", "SetParallel"),
                                ("OCP.RWGltf", "RWGltf_CafWriter", "SetParallel"),
                                ("OCP.RWGltf", "RWGltf_CafReader", "SetParallel"),
                                ("OCP.BRepExtrema", "BRepExtrema_DistShapeShape", "SetMultiThread")):
        try:
            force_off(getattr(__import__(mod, fromlist=[cls_name]), cls_name), meth)
        except Exception:
            pass
    try:
        from OCP.BRepMesh import BRepMesh_IncrementalMesh
        from OCP.IMeshTools import IMeshTools_Parameters
        init = BRepMesh_IncrementalMesh.__init__

        def mesh_init(self, *a, **kw):
            if len(a) >= 2 and isinstance(a[1], IMeshTools_Parameters):
                a[1].InParallel = False
            elif len(a) >= 5:
                a = a[:4] + (False,) + a[5:]
            if "isInParallel" in kw:
                kw["isInParallel"] = False
            init(self, *a, **kw)
        BRepMesh_IncrementalMesh.__init__ = mesh_init
    except Exception:
        pass
    try:
        from OCP.BRepCheck import BRepCheck_Analyzer
        cinit = BRepCheck_Analyzer.__init__

        def check_init(self, *a, **kw):
            if len(a) >= 3:
                a = a[:2] + (False,) + a[3:]
            if "theIsParallel" in kw:
                kw["theIsParallel"] = False
            cinit(self, *a, **kw)
        BRepCheck_Analyzer.__init__ = check_init
    except Exception:
        pass
    try:
        from OCP.OSD import OSD_ThreadPool
        OSD_ThreadPool.DefaultPool_s().SetNbDefaultThreadsToLaunch(1)
    except Exception:
        pass


def _die_with_parent(parent: int) -> None:
    """A worker must not outlive its build: the viewer and the watch mode kill a superseded build's runner, and an
    orphaned worker would keep a core busy for minutes (Linux: the kernel sends SIGKILL when the parent dies)."""
    try:
        import ctypes
        import signal
        if ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, int(signal.SIGKILL)) == 0:   # PR_SET_PDEATHSIG
            if os.getppid() != parent:                   # the parent died before the call
                os._exit(1)
            return
    except Exception:
        pass
    import threading                                     # (macOS, no prctl: watch the parent instead)

    def watch():
        while True:
            if os.getppid() != parent:
                os._exit(1)
            time.sleep(0.5)
    threading.Thread(target=watch, daemon=True).start()


def _cpu_ticks(pid: int) -> Optional[int]:
    """CPU ticks of a worker and everything under it (MOTION's own pose workers): its time, its reaped children's
    (cutime / cstime) and every live descendant's. A worker waiting on its own children is busy, not stuck."""
    def stat(p):
        try:
            with open(f"/proc/{p}/stat") as f:
                st = f.read().rsplit(")", 1)[1].split()
            return int(st[1]), int(st[11]) + int(st[12]) + int(st[13]) + int(st[14])    # ppid, u+s+cu+cs
        except Exception:
            return None
    own = stat(pid)
    if own is None:
        return None
    total = own[1]
    try:
        kids: Dict[int, List[int]] = {}
        for e in os.listdir("/proc"):
            if e.isdigit():
                st = stat(int(e))
                if st is not None:
                    kids.setdefault(st[0], []).append(int(e))
        todo, seen = list(kids.get(pid, [])), set()
        while todo:
            q = todo.pop()
            if q in seen:
                continue
            seen.add(q)
            st = stat(q)
            if st is not None:
                total += st[1]
            todo += kids.get(q, [])
    except Exception:
        pass
    return total


# ---------------------------------------------------------------------------------------------------------------------
# Shared products in this process
# ---------------------------------------------------------------------------------------------------------------------

BBOX_STATS = {"hits": 0, "misses": 0}
_BBOX: Dict[int, list] = {}


def install_bbox_memo(max_entries: int = 50000) -> bool:
    """Every part's bounding box, computed once and shared by every check that asks (the dog's fastening check asked
    1068 times for its 70 parts: 22 of its 24 s; the form check 1126 times). build123d's ``bounding_box`` is a pure
    function of the OCC shape (TShape, location; the box is taken after stripping any mesh), so a box handed back for
    an equal shape is the box it would compute. The mesh stripping is a side effect later meshing depends on (a part
    meshed again at another tolerance): it is kept, call for call, so every mesh is the one the old code made."""
    try:
        from build123d.geometry import BoundBox, Vector
        from build123d.topology import shape_core
        from OCP.BRepTools import BRepTools
    except Exception:
        return False
    Shape = shape_core.Shape
    if getattr(Shape, "_prometheus_bbox_memo", False) or getattr(Shape, "_prometheus_bbox", False):
        return True                                     # (or the incremental cache's own memo is in: it reaches further)
    orig = Shape.bounding_box

    def bounding_box(self, tolerance=None, optimal: bool = True):
        topo = getattr(self, "_wrapped", None)
        if topo is None:
            return orig(self, tolerance, optimal)
        try:
            h = hash(topo)
        except Exception:
            return orig(self, tolerance, optimal)
        key = (tolerance, bool(optimal))
        for t, k, bb in _BBOX.get(h, ()):
            if k == key and t.IsEqual(topo):
                BRepTools.Clean_s(topo)                 # (what the computation would have done to the shape)
                BBOX_STATS["hits"] += 1
                new = object.__new__(BoundBox)
                new.wrapped, new.min, new.max, new.size = bb.wrapped, Vector(bb.min), Vector(bb.max), Vector(bb.size)
                return new
        bb = orig(self, tolerance, optimal)
        BBOX_STATS["misses"] += 1
        if len(_BBOX) > max_entries:
            _BBOX.clear()
        _BBOX.setdefault(h, []).append((topo, key, bb))
        new = object.__new__(BoundBox)
        new.wrapped, new.min, new.max, new.size = bb.wrapped, Vector(bb.min), Vector(bb.max), Vector(bb.size)
        return new
    Shape.bounding_box = bounding_box
    Shape._prometheus_bbox_memo = True
    return True


VOLUME_STATS = {"hits": 0, "misses": 0}
_VOL: Dict[int, list] = {}


def install_volume_memo(max_entries: int = 50000) -> bool:
    """Each shape's exact volume once, for every check that asks (the research session counted the same parts' volumes
    taken again by the mesh check, the geometry report and the fastening check: ~2.7 s a round on the leader arm).
    build123d's compute_volume is BRepGProp's exact integral of the OCC shape (no mesh), so a volume handed back for an
    equal shape (same TShape, placement and orientation) is the one it would compute."""
    try:
        from build123d.topology import shape_core
    except Exception:
        return False
    Shape = shape_core.Shape
    if getattr(Shape, "_prometheus_volume_memo", False):
        return True
    orig = Shape.compute_volume

    def compute_volume(self):
        topo = getattr(self, "_wrapped", None)
        if topo is None:
            return orig(self)
        try:
            h = hash(topo)
        except Exception:
            return orig(self)
        for t, v in _VOL.get(h, ()):
            if t.IsEqual(topo):
                VOLUME_STATS["hits"] += 1
                return v
        v = orig(self)
        VOLUME_STATS["misses"] += 1
        if len(_VOL) > max_entries:
            _VOL.clear()
        _VOL.setdefault(h, []).append((topo, v))
        return v
    Shape.compute_volume = compute_volume
    Shape._prometheus_volume_memo = True
    return True


def _default_jobs(job: dict) -> int:
    if not hasattr(os, "fork"):                          # no fork (Windows): one process, the old loop's order
        return 1
    v = job.get("check_jobs") or os.environ.get("PROMETHEUS_CHECK_JOBS")
    if v:
        try:
            return max(1, int(v))
        except ValueError:
            pass
    from machine import workers
    return workers(1.5)                                  # (was at most 4: the cloud's containers)


def run_stored(job: dict, name: str, key, out_dir: str, result: dict, fn: Callable[[], list]) -> bool:
    """The runner's own work, replayed like a node: ``fn()`` writes result keys and files into ``out_dir`` and returns
    its errors; keyed by ``key`` (any value stable_hash takes) with the harness and env. A hit writes the stored files
    and keys instead. Returns True on a hit. (The whole model's export: 5 s a round on the dog.)"""
    store = Store.default(job) if mode(job) != "legacy" else Store(None)
    fp = None
    if store.root:
        try:
            fp = stable_hash([harness_version(), env_hash(), user_modules_hash(), name, key])
        except Exception:
            fp = None
    if fp is not None:
        hit = store.get(name, fp)
        if hit is not None:
            for f, data in (hit.get("files") or {}).items():
                if os.sep not in f:
                    try:
                        with open(os.path.join(out_dir, f), "wb") as fh:
                            fh.write(data)
                    except OSError:
                        return _run_and_keep(store, None, name, out_dir, result, fn)
            result.update(hit["keys"])
            return True
    _run_and_keep(store, fp, name, out_dir, result, fn)
    return False


def _run_and_keep(store, fp, name, out_dir, result, fn) -> bool:
    before = {k: json.dumps(v, sort_keys=True, default=str) for k, v in result.items()}
    files0 = _listing(out_dir)
    errs = fn() or []
    if fp is None or errs:
        return False
    keys = {k: v for k, v in result.items() if before.get(k) != json.dumps(v, sort_keys=True, default=str)
            and k not in ("timings", "check_seconds", "check_graph", "check_errors")}
    files = {}
    for f, st in _listing(out_dir).items():
        if files0.get(f) != st:
            try:
                with open(os.path.join(out_dir, f), "rb") as fh:
                    files[f] = fh.read()
            except OSError:
                return False
    store.put(name, fp, {"keys": keys, "files": files})
    return False


def legacy_copy(c):
    """a second context for the old loop (PROMETHEUS_CHECK_GRAPH=verify): its own result, caches and error list"""
    import copy
    R = _runner(c)
    res = copy.deepcopy(c.result)

    def check_error(check, e):
        res.setdefault("check_errors", []).append({"check": check, "error": f"{type(e).__name__}: {e}"[:200]})
    return R._Ctx(ns=c.ns, job=c.job, code=c.code, result=res, parts=c.parts, parts_all=c.parts_all,
                  parts_all_with_films=c.parts_all_with_films, films=c.films, boards_found=c.boards_found, att_cache={},
                  tensors=c.tensors, fn_outputs={}, check_error=check_error, mark=lambda phase: None)


TIMING_FIELDS = {"solve_s", "seconds", "wall_s", "cpu_s"}


def compare(a: dict, b: dict) -> List[dict]:
    """the check keys on which two results differ (the old loop's a, the graph's b)"""
    keys = sorted({k for n in NODES for k in n.writes} | {"check_errors"})
    out = []

    def untimed(v):                                   # (a check's own timing fields, e.g. the FEA's solve_s)
        if isinstance(v, dict):
            return {k: untimed(x) for k, x in v.items() if k not in TIMING_FIELDS}
        if isinstance(v, list):
            return [untimed(x) for x in v]
        return v
    for k in keys:
        x = json.dumps(untimed(a.get(k)), sort_keys=True, default=str)
        y = json.dumps(untimed(b.get(k)), sort_keys=True, default=str)
        if x != y:
            out.append({"key": k, "legacy": x[:300], "graph": y[:300]})
    return out


def mode(job: dict) -> str:
    """"graph" (the default), "legacy" (PROMETHEUS_CHECK_GRAPH=0: the old loop) or "verify" (both, compared)."""
    v = str(job.get("check_graph", os.environ.get("PROMETHEUS_CHECK_GRAPH", "1"))).lower()
    return {"0": "legacy", "off": "legacy", "legacy": "legacy", "false": "legacy", "verify": "verify"}.get(v, "graph")


def run_checks(c, on_event: Optional[Callable] = None, idle: Optional[List[Callable]] = None) -> dict:
    """The runner's entry point (occ_runner.run_job): every check on the context, as a graph. ``idle``: the runner's
    other work that no check reads (the whole model's export), done in this process while it waits on workers."""
    g = Graph(c, on_event=on_event, events_path=c.job.get("events_path") or None, idle=idle)
    return g.run()


def timeline(events_path: str, width: int = 60) -> str:
    """A round's checks as a text Gantt chart from its events (each node's span ends where its answer landed): which
    node ended the round, what waited. ``python occ_services/check_graph.py timeline out/events.jsonl``"""
    rows, end = [], 0.0
    with open(events_path) as f:
        for ln in f:
            try:
                e = json.loads(ln)
            except ValueError:
                continue
            if e.get("event") in ("check", "idle_work"):
                t1 = float(e.get("t") or 0.0)
                s = float(e.get("seconds") or 0.0)
                rows.append((max(0.0, t1 - s), t1, e.get("step") or e.get("task") or "?", e.get("status") or ""))
                end = max(end, t1)
            elif e.get("event") == "graph_done":
                end = max(end, float(e.get("t") or 0.0))
    if not rows or end <= 0:
        return "(no check events)"
    out = []
    for t0, t1, name, st in sorted(rows, key=lambda r: r[1]):
        if t1 - t0 < 0.05 and st != "cached":
            continue
        a, b = int(t0 / end * width), max(int(t0 / end * width) + 1, int(t1 / end * width))
        out.append(f"{name[:16]:16s} {' ' * a}{('=' if st != 'cached' else '.') * (b - a)}{' ' * (width - b)} "
                   f"{t0:6.1f} -> {t1:6.1f} s {st}")
    out.append(f"{'':16s} {'-' * width} {end:.1f} s")
    return "\n".join(out)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "timeline":
        print(timeline(sys.argv[2]))
    else:
        print("python occ_services/check_graph.py timeline events.jsonl")
