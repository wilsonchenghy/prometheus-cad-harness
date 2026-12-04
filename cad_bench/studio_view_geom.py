"""
Geometry first, for the browser UI (``cad_bench.studio_view``): run a design program and write one GLB per part plus a
manifest, in seconds, before the checks start.

    python -m cad_bench.studio_view_geom            # a warm worker: one JSON job per stdin line, one JSON reply per line

A job is ``{"code": str, "out_dir": str, "deflection": 0.05, "mem_gb": 4, "cpu_s": 240}``. The worker has build123d,
OCP and the harness helpers imported already; each job runs in a forked child (fresh state, the parent stays clean
and warm), the same way the sandboxed runner (``occ_services/occ_runner.py``) runs a program: the code exec'd in a
namespace named ``__prometheus_occ__``, cwd the repository root, ``occ_services`` on the path, the same CPU / memory caps,
the same per-part GLB export (``occ_runner._export_glb``, deflection 0.05) and the same part file names, so the
runner's GLBs written later by the checks replace these byte-for-byte equivalent previews.

The reply is ``{"ok": bool, "manifest": {...}}`` or ``{"ok": false, "error": str, "traceback": str}``; the manifest
(also written to ``out_dir/geom.json``) is ``{"parts": [{"name", "glb", "bbox": [min, max], "color", "purchased"}],
"colors": {...}, "explode": {...}, "seconds": {...}}``. Where fork is not available (Windows) each job is run in a
fresh process instead (slower: the imports are paid every time).
"""
from __future__ import annotations

import json
import os
import sys
import time
import traceback
from pathlib import Path
from typing import Any, Dict, List, Optional

BACKEND = Path(__file__).resolve().parents[1]
OCC = BACKEND / "occ_services"


def _prepare():
    for p in (str(BACKEND), str(OCC)):
        if p not in sys.path:
            sys.path.insert(0, p)
    os.chdir(BACKEND)
    os.environ.setdefault("PROMETHEUS_OCC_SANDBOX", "1")
    import build123d  # noqa: F401  (the slow imports, paid once in the warm parent)
    import occ_runner  # noqa: F401
    try:
        import pcad  # noqa: F401
    except Exception:
        pass
    try:
        import render_mesh  # noqa: F401
    except Exception:
        pass


def glb_points(path):
    """every mesh vertex of a GLB, placed by its nodes and turned to model millimetres, Z up (the exporter writes Y-up
    metres): read straight from the binary chunk with numpy, ~50x quicker than trimesh.load"""
    import struct
    import numpy as np
    data = Path(path).read_bytes()
    if data[:4] != b"glTF":
        raise ValueError("not a GLB")
    jl = struct.unpack_from("<I", data, 12)[0]
    gj = json.loads(data[20:20 + jl])
    bin_off = 20 + jl + 8
    views, accs = gj.get("bufferViews", []), gj.get("accessors", [])

    def local(n):
        if "matrix" in n:
            return np.array(n["matrix"], dtype=float).reshape(4, 4).T
        m = np.eye(4)
        if "scale" in n:
            m = np.diag([*n["scale"], 1.0]) @ m
        if "rotation" in n:
            x, y, z, w = n["rotation"]
            r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                          [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                          [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            rm = np.eye(4)
            rm[:3, :3] = r
            m = rm @ m
        if "translation" in n:
            t = np.eye(4)
            t[:3, 3] = n["translation"]
            m = t @ m
        return m

    nodes = gj.get("nodes", [])
    out = []

    def walk(i, parent):
        n = nodes[i]
        w = parent @ local(n)
        if "mesh" in n:
            for prim in gj["meshes"][n["mesh"]]["primitives"]:
                a = accs[prim["attributes"]["POSITION"]]
                v = views[a["bufferView"]]
                off = bin_off + v.get("byteOffset", 0) + a.get("byteOffset", 0)
                stride = v.get("byteStride") or 12
                arr = np.frombuffer(data, dtype=np.float32, count=a["count"] * stride // 4, offset=off)
                pts = arr.reshape(-1, stride // 4)[:, :3].astype(float) if stride != 12 else arr.reshape(-1, 3).astype(float)
                out.append(pts @ w[:3, :3].T + w[:3, 3])
        for c in n.get("children", []):
            walk(c, w)

    roots = gj.get("scenes", [{}])[gj.get("scene", 0)].get("nodes") or range(len(nodes))
    for r in roots:
        walk(r, np.eye(4))
    if not out:
        return np.zeros((0, 3))
    p = np.concatenate(out) * 1000.0
    return np.column_stack([p[:, 0], -p[:, 2], p[:, 1]])          # (Y up -> Z up, as printability.load_glb_part)


def mesh_info(path):
    """(signature, bbox) of a part's GLB. The signature is order-free: the same geometry exported twice gives the same
    one (the GLB bytes differ: the exporter's face order is not stable), so the viewer can mark the parts a build changed"""
    import hashlib
    try:
        import numpy as np
        v = glb_points(path)
        if not len(v):
            return "empty", None
        key = [len(v), *np.round(v.min(0), 2), *np.round(v.max(0), 2), *np.round(v.mean(0), 3),
               *np.round((v ** 2).mean(0), 1)]
        return hashlib.sha1(repr(key).encode()).hexdigest()[:12], [v.min(0).tolist(), v.max(0).tolist()]
    except Exception:
        return hashlib.sha1(Path(path).read_bytes()).hexdigest()[:12], None


def mesh_sig(path) -> str:
    return mesh_info(path)[0]


def joints_of(decl, parts) -> list:
    """the program's JOINTS, resolved as the joint sweep resolves them (kinematics._resolve_axis: an explicit axis,
    or the cylinder axis shared with an "about" part), for the viewer to pose the parts without a rebuild: per joint
    the parts that move (part + carry), revolute (a point and a direction) or slide (a direction), the range, and the
    coupled parts with their own motion per unit"""
    import numpy as np
    out = []
    if not isinstance(decl, (list, tuple)):
        return out
    try:
        from kinematics import _resolve_axis
    except Exception:
        _resolve_axis = None
    by_name = {n: s_ for n, s_ in parts}
    vec = lambda v: [round(float(x), 6) for x in np.asarray(v, dtype=float).ravel()[:3]]
    for j in decl:
        if not isinstance(j, dict):
            continue
        try:
            names = j.get("part")
            names = [names] if isinstance(names, str) else [str(x) for x in (names or [])]
            kind = j.get("type", "revolute")
            row = {"label": str(j.get("name") or (names[0] if names else "?")), "parts": names,
                   "carry": [str(x) for x in (j.get("carry") or [])], "type": kind,
                   "range": [float(x) for x in (j.get("range") or [0, 0])][:2]}
            if kind == "slide":
                d = np.asarray(j.get("direction", [1, 0, 0]), dtype=float)
                row["direction"] = vec(d / (np.linalg.norm(d) or 1.0))
            else:
                if _resolve_axis is None:
                    continue
                p_, d_ = _resolve_axis(j, by_name, names)
                row["point"], row["direction"] = vec(p_), vec(np.asarray(d_) / (np.linalg.norm(d_) or 1.0))
            cps = []
            for c in j.get("coupled") or []:
                cn = c.get("part")
                cn = ([cn] if isinstance(cn, str) else [str(x) for x in (cn or [])]) + [str(x) for x in (c.get("carry") or [])]
                if "slide" in c:
                    cps.append({"parts": cn, "slide": vec(c["slide"])})
                elif _resolve_axis is not None:
                    cp_, cd_ = _resolve_axis(c, by_name, sorted(cn))
                    cps.append({"parts": cn, "point": vec(cp_), "direction": vec(np.asarray(cd_) / (np.linalg.norm(cd_) or 1.0)),
                                "rotate": float(c.get("rotate", 1.0))})
            row["coupled"] = cps
            out.append(row)
        except Exception as e:
            out.append({"label": str(j.get("part")), "error": f"{type(e).__name__}: {e}"[:160]})
    return out


def scheme(names, colors, bought) -> dict:
    """each part's colour as the harness's colour render picks it (render_mesh.color_render): COLORS first, bought
    parts (and servo / motor / bearing / screw / nut by name) dark grey, the rest the palette in turn"""
    try:
        from render_mesh import PALETTE, PURCHASED_RGB
    except Exception:
        try:
            from occ_services.render_mesh import PALETTE, PURCHASED_RGB
        except Exception:
            PALETTE, PURCHASED_RGB = [(232, 120, 40), (236, 238, 242), (60, 130, 200)], (48, 48, 56)
    out, k = {}, 0
    for n in names:
        if n in colors:
            c = colors[n]
        elif n in bought or any(s in n.lower() for s in ("servo", "motor", "bearing", "screw", "nut")):
            c = PURCHASED_RGB
        else:
            c = PALETTE[k % len(PALETTE)]
            k += 1
        out[n] = c if isinstance(c, str) else _rgb(c)
    return out


# a finish's look in the viewer: (metalness, roughness); foil and carbon also get a pattern of their own
FINISH_LOOK = {"paint": (0.05, 0.45), "gloss": (0.05, 0.18), "matte": (0.0, 0.85), "foil": (0.3, 0.24), "metal": (0.6, 0.35),
               "carbon": (0.2, 0.3), "raw": (0.04, 0.62)}
PATTERNS = ("rings", "spiral", "checker", "stripes", "band", "seams", "carbon", "crinkle")


def _hex(c):
    return c if isinstance(c, str) else _rgb(c)


def _layer(t) -> Optional[dict]:
    kind = str(t.get("kind") or ("spiral" if t.get("spiral") else "rings"))
    if kind not in PATTERNS:
        return None
    rng = [float(t[k]) if t.get(k) is not None else None for k in ("from", "to")]
    return {"kind": kind, "color": _hex(t.get("color") or "#111111"), "pitch": float(t.get("pitch", 40)),
            "width": float(t.get("width", 6)), "count": int(t.get("count", 4)), "axis": "xyz".index(str(t.get("axis", "z"))),
            "from": rng[0], "to": rng[1], "mix": max(0.0, min(1.0, float(t.get("mix", 1.0)))),
            "twist": float(t.get("twist", 0.0))}


def _finish(o) -> dict:
    """one finish: its colour, (metalness, roughness) and its pattern layers, drawn in order. pattern (or tape): one
    layer or a list: {"kind": rings | spiral | checker | stripes | band | seams | carbon | crinkle, "color", "pitch" (mm
    along the axis), "width" (mm), "count" (checker / stripes round the part), "from" / "to" (mm along the axis, in the
    model's coordinates: a roll band at mid-body, stripes on the aft end only, a black nose tip), "mix" (0-1), "axis"}.
    A foil finish gets the foil's crinkle and its tape seams unless it lists its own."""
    look = str(o.get("look") or ("foil" if "foil" in str(o.get("name", "")).lower() else "paint")).lower()
    col = o.get("color") or {"foil": "#f3f5f7", "metal": "#cfd4da", "carbon": "#2a2d31"}.get(look)
    ts = o.get("pattern") or o.get("tape") or []
    ts = [ts] if isinstance(ts, dict) else list(ts)
    if look == "foil" and not any(t.get("kind") in ("crinkle", "seams") for t in ts):
        ts = [{"kind": "crinkle"}, {"kind": "seams", "color": "#8d949c", "pitch": 48, "width": 0.8, "mix": 0.5,
                                    "twist": 0.15}] + ts
    if look == "carbon" and not any(t.get("kind") == "carbon" for t in ts):
        ts = [{"kind": "carbon"}] + ts
    pats = [x for x in (_layer(t) for t in ts if isinstance(t, dict)) if x]
    return {"color": _hex(col) if col else None, "pbr": FINISH_LOOK.get(look, FINISH_LOOK["paint"]), "pattern": pats}


def finishes_of(decl, names) -> list:
    """FINISHES = {group: {"parts": [...], "pick": 0, "options": [{"name", "how", "color", "look", "pattern": {...},
    "parts": {part: {"color", "look", "pattern"}}}]}}: the surface finishes a builder could give those parts (spray paint, a
    foil wrap, a vinyl wrap, tape), for the viewer's picker; an option's "parts" finishes some of them differently (a red
    nose on a white body). Unknown parts and malformed options are dropped."""
    out = []
    for g, v in (decl.items() if isinstance(decl, dict) else ()):
        try:
            ps = [str(n) for n in v.get("parts") or [] if str(n) in names]
            opts = []
            for o in v.get("options") or []:
                try:
                    per = {str(k): _finish(x) for k, x in (o.get("parts") or {}).items() if str(k) in ps}
                    opts.append({"name": str(o["name"])[:80], "how": str(o.get("how", ""))[:300], **_finish(o),
                                 **({"parts": per} if per else {})})
                except Exception:                       # (one malformed option: dropped, the rest kept)
                    pass
            if ps and opts:
                out.append({"group": str(g), "parts": ps, "options": opts,
                            "pick": max(0, min(len(opts) - 1, int(v.get("pick", 0))))})
        except Exception:
            pass
    return out


def _rgb(c):
    return "#%02x%02x%02x" % tuple(max(0, min(255, int(v))) for v in c[:3])


class _PartStream:
    """parts sent to the page WHILE the program runs: after each top-level statement, a part it finished (an entry of
    the ``parts`` dict, or a variable the program's ``parts = {...}`` names) is meshed and announced in
    parts_stream.jsonl, so the design assembles on screen as it is built (the legs, then the body...) instead of all
    at once at the end. The final export reuses each part still the same object; one changed after is sent again."""

    def __init__(self, R, code: str, out: Path, defl: float):
        import ast
        self.R, self.out, self.defl = R, out, defl
        self.f = open(out / "parts_stream.jsonl", "w")
        self.sent: Dict[str, int] = {}                  # part -> id() of the shape meshed
        self.keep: List[Any] = []                       # (those shapes, alive: an id is never reused meanwhile)
        self.var: Dict[str, str] = {}                   # variable -> the part it is ('*': a dict of parts)
        self.order: List[str] = []                      # (parts in the order shown: the palette's turn order)
        self.decl: Dict[str, list] = {"COLORS": [], "PURCHASED": [], "MATERIALS": []}   # their statements, in program order
        self.plain: List[Any] = []                      # (plain top-level assignments the declarations may name)
        try:
            for node in ast.parse(code).body:
                self._note_decl(node)
                if isinstance(node, ast.Assign) and all(isinstance(t, (ast.Name, ast.Tuple)) for t in node.targets):
                    self.plain.append(node)
                if isinstance(node, ast.Assign) and isinstance(node.value, ast.Dict) \
                        and any(isinstance(t, ast.Name) and t.id == "parts" for t in node.targets):
                    for k, v in zip(node.value.keys, node.value.values):
                        if isinstance(v, ast.Name):
                            if k is None:
                                self.var[v.id] = "*"
                            elif isinstance(k, ast.Constant) and isinstance(k.value, str):
                                self.var[v.id] = k.value
        except SyntaxError:
            pass

    # a part's colour from the start: COLORS is often declared at the END (it names the parts), so its statements are
    # read from the program and evaluated against what exists so far - only plain expressions (literals,
    # comprehensions, str methods): nothing with a side effect runs twice
    SAFE_CALLS = {"dict", "list", "tuple", "set", "str", "int", "float", "round", "min", "max", "len", "range",
                  "enumerate", "zip", "sorted", "reversed", "abs"}
    SAFE_METHODS = {"startswith", "endswith", "lower", "upper", "replace", "format", "items", "keys", "values", "get",
                    "split", "strip"}

    def _note_decl(self, node) -> None:
        import ast
        for name in self.decl:
            if isinstance(node, ast.Assign) and len(node.targets) == 1:
                t = node.targets[0]
                if isinstance(t, ast.Name) and t.id == name:
                    self.decl[name].append(("set", None, node.value))
                elif isinstance(t, ast.Subscript) and isinstance(t.value, ast.Name) and t.value.id == name:
                    self.decl[name].append(("item", t.slice, node.value))
            elif isinstance(node, ast.AugAssign) and isinstance(node.target, ast.Name) and node.target.id == name:
                self.decl[name].append(("update", None, node.value))
            elif isinstance(node, ast.Expr) and isinstance(node.value, ast.Call) and isinstance(node.value.func, ast.Attribute) \
                    and isinstance(node.value.func.value, ast.Name) and node.value.func.value.id == name \
                    and node.value.func.attr in ("update", "extend", "add", "append") and node.value.args:
                self.decl[name].append(("update", None, node.value.args[0]))

    def _pure(self, node) -> bool:
        import ast
        for n in ast.walk(node):
            if isinstance(n, (ast.Lambda, ast.NamedExpr, ast.Await, ast.Yield, ast.YieldFrom)):
                return False
            if isinstance(n, ast.Call):
                f = n.func
                if not ((isinstance(f, ast.Name) and f.id in self.SAFE_CALLS)
                        or (isinstance(f, ast.Attribute) and f.attr in self.SAFE_METHODS)):
                    return False
        return True

    def _ev(self, node, g):
        """an expression's value; a dict literal entry by entry (one naming what does not exist yet is left out)"""
        import ast
        ev = lambda n: eval(compile(ast.Expression(n), "<declared>", "eval"), g)
        if not isinstance(node, ast.Dict):
            if not self._pure(node):
                raise ValueError("not a plain expression")
            return ev(node)
        out = {}
        for k, v in zip(node.keys, node.values):
            try:
                if not self._pure(v) or (k is not None and not self._pure(k)):
                    continue
                if k is None:
                    out.update(ev(v))
                else:
                    out[ev(k)] = ev(v)
            except Exception:
                continue
        return out

    def _eval(self, ns, name):
        import ast
        val = None
        for kind, key, expr in self.decl[name]:
            try:
                if key is not None and not self._pure(key):
                    continue
                v = self._ev(expr, ns)
                if kind == "set":
                    val = dict(v) if isinstance(v, dict) else list(v)
                elif kind == "item" and isinstance(val, dict):
                    val[eval(compile(ast.Expression(key), "<declared>", "eval"), ns)] = v
                elif kind == "update" and val is not None:
                    val.update(v) if isinstance(val, dict) else val.extend(v if isinstance(v, (list, tuple, set)) else [v])
            except Exception:
                continue
        return val

    def _ahead(self, ns) -> dict:
        """ns plus the plain assignments the program makes LATER (GREY = "#9ea3a8", BOARD_PARTS = [...] after the parts
        are built), so a declaration naming them reads now; names already set keep their value"""
        import ast
        g = dict(ns)
        for node in self.plain:
            if not self._pure(node.value):
                continue
            names = {n.id for t in node.targets for n in ast.walk(t) if isinstance(n, ast.Name)}
            if names & (set(ns) | set(self.decl)):    # (COLORS / PURCHASED: read statement by statement, _eval)
                continue
            try:
                exec(compile(ast.Module([node], []), "<declared>", "exec"), g)
            except Exception:
                continue
        return g

    def colour(self, ns, name: str, shape=None) -> dict:
        """the colour (and bought / material: shine, see-through glass) the finished build will give the part, as far
        as the program says so far"""
        ns = self._ahead(ns)
        try:                                            # (a catalogue board: its catalogue colour, bought - apply_catalogue)
            from boards import find_boards, info
            f = find_boards([(name, shape)]).get(name) if shape is not None else None
        except Exception:
            f = None
        if f:
            ns = {**ns, "PURCHASED": list(ns.get("PURCHASED") or self._eval(ns, "PURCHASED") or []) + [name]}
        bought = ns.get("PURCHASED")
        if bought is None:
            bought = self._eval(ns, "PURCHASED")
        try:                                            # (COLORS may name PURCHASED: give it the list as it stands)
            from render_mesh import parse_colors
            g = ns if "PURCHASED" in ns or bought is None else {**ns, "PURCHASED": bought}
            declared = ns.get("COLORS") if isinstance(ns.get("COLORS"), dict) else self._eval(g, "COLORS")
            declared = dict(declared or {})
            if f:
                declared.setdefault(name, info(f["model"])["color"])
            colors = parse_colors(declared)
        except Exception:
            colors = {}
        out = {"purchased": name in {str(x) for x in (bought or [])}}
        try:
            mats = ns.get("MATERIALS") if isinstance(ns.get("MATERIALS"), dict) else self._eval(ns, "MATERIALS")
            if isinstance(mats, dict) and mats.get(name):
                out["material"] = str(mats[name])[:60]
        except Exception:
            pass
        try:
            out["color"] = scheme(self.order + ([] if name in self.order else [name]), colors, {str(x) for x in (bought or [])})[name]
        except Exception:
            pass
        return out

    def found(self, ns) -> Dict[str, Any]:
        got: Dict[str, Any] = {}
        p = ns.get("parts")
        if isinstance(p, dict):
            got.update({str(k): v for k, v in p.items()})
        for var, name in self.var.items():
            v = ns.get(var)
            if name == "*" and isinstance(v, dict):
                got.update({str(k): x for k, x in v.items()})
            elif name != "*" and v is not None:
                got.setdefault(name, v)
        return {k: v for k, v in got.items() if hasattr(v, "wrapped")}

    def send(self, name: str, shape, **extra) -> bool:
        f = f"{self.R._safe_name(name)}.glb"
        if not _export_glb(self.R, shape, str(self.out / f), self.defl):
            return False
        replace = name in self.sent
        self.sent[name] = id(shape)
        self.keep.append(shape)
        self.f.write(json.dumps({"name": name, "glb": f, **({"replace": True} if replace else {}), **extra}) + "\n")
        self.f.flush()
        return True

    def __call__(self, ns) -> None:
        for name, shape in [(n, sh) for n, sh in self.found(ns).items() if self.sent.get(n) != id(sh)]:
            c = self.colour(ns, name, shape)
            if name not in self.order:
                self.order.append(name)
            self.send(name, shape, k=len(self.sent) + 1, **c)

    def same(self, name: str, shape) -> bool:
        return self.sent.get(name) == id(shape)


def _exec_by_statement(code: str, ns: dict, filename: str, after) -> None:
    """exec, one top-level statement at a time (the same run: a module's statements in order), ``after(ns)`` between"""
    import ast
    import __future__
    tree = ast.parse(code, filename)
    flags = 0
    for st in tree.body:
        if isinstance(st, ast.ImportFrom) and st.module == "__future__":
            for a in st.names:
                flags |= getattr(__future__, a.name).compiler_flag
    for st in tree.body:
        exec(compile(ast.Module([st], []), filename, "exec", flags=flags, dont_inherit=True), ns, ns)
        after(ns)


def _exec_program(R, code: str, buf, program_file: Optional[str] = None, after=None):
    """the program run as the runner's run_job runs it: where the harness has the incremental cache (the warm-runner
    session's occ_runner: _incr_on, _memo_booleans, _SELECT_GUARD) through the boolean memo + the disk cache, so an
    edit recomputes only the booleans whose operands changed, and run again without them when the program reads how a
    cached shape was made (Select.LAST / NEW); otherwise a plain exec"""
    import contextlib
    compiled = compile(code, "<generated_model>", "exec")
    Rx = None                                           # in a warm session (run_session): only what an edit touched
    try:                                                # re-runs (occ_services/reactive.py)
        import reactive
        Rx = reactive.session()
        if Rx is not None:
            from kinematics import make_fork_safe
            Rx = Rx if make_fork_safe() else None
    except Exception:
        Rx = None
    memo = bool((os.getenv("STUDIO_VIEW_INCR") == "1" or Rx is not None) and getattr(R, "_incr_on", None)
                and getattr(R, "_SELECT_GUARD", None) is not None and R._incr_on())   # (opt-in: see docs/overnight/ui.md)

    def run_code(ns):
        from kinematics import occ_threads
        with occ_threads():                             # (OCC's threads for the program; stopped before the handoff forks)
            _run_code(ns)

    def _run_code(ns):
        if Rx is not None:
            Rx.on_hit = lambda: R._MEMO.__setitem__("hits", R._MEMO["hits"] + 1)
            _REACTIVE_LAST.clear()
            import reactive
            reactive.AFTER_STATEMENT = after
            try:
                _REACTIVE_LAST.update(Rx.run(code, ns))
            finally:
                reactive.AFTER_STATEMENT = None
        elif after is not None:
            _exec_by_statement(code, ns, "<generated_model>", after)
        else:
            exec(compiled, ns, ns)
    base = {"__name__": R.RUNNER_NAMESPACE, **({"__file__": program_file} if program_file else {})}   # (a program that finds
    ns = Rx.namespace(base) if Rx is not None else dict(base)                                         #  files beside it)
    if not memo:
        with contextlib.redirect_stdout(buf):
            run_code(ns)
        _handoff(Rx)
        return ns
    if hasattr(R, "_memo_bboxes"):
        R._memo_bboxes()
    R._memo_booleans()
    R._SELECT_GUARD.update(armed=True, tripped=False)
    unsafe = getattr(R, "_MemoUnsafe", None)
    if Rx is not None:
        R._MEMO["strong"] = True                        # (as run_job's main run: the disk tier, a fresh shape per hit)
    try:
        try:
            with contextlib.redirect_stdout(buf), R._memo_active():
                run_code(ns)
            redo = bool(R._SELECT_GUARD.get("tripped"))
        except Exception as e:
            if unsafe is None or not isinstance(e, unsafe):
                raise
            redo = True
        if redo:
            R._SELECT_GUARD.update(armed=False)
            if hasattr(R, "_MEMO"):
                R._MEMO["on"] = False
            if Rx is not None:
                Rx.reset()
                Rx = None
            ns = {"__name__": R.RUNNER_NAMESPACE}
            with contextlib.redirect_stdout(buf):
                from kinematics import occ_threads
                with occ_threads():
                    exec(compiled, ns, ns)
    finally:
        R._SELECT_GUARD.update(armed=False)
        R._MEMO["strong"] = False
    _handoff(Rx)
    return ns


_REACTIVE_LAST: dict = {}                               # the last run's reactive stats (geom.json "reactive")


def _forget_modules(before: set) -> list:
    """the .py modules the program imported for the first time (its own helpers: a project's parts.py, a sibling
    file), outside the standard library and site-packages: their files (the viewer watches them and rebuilds when one
    changes), and, outside a warm reactive session, the modules dropped from sys.modules so the next run imports them
    afresh (a worker that runs jobs in its own process, STUDIO_VIEW_FORK=0, would otherwise keep the old helper). In a
    warm session (session 1's occ_services/reactive.py) the session keeps them and drops them itself when one's
    content changes: one mechanism for the invalidation, this list only says what to watch."""
    import sysconfig
    try:
        import reactive
        drop = reactive.session() is None
    except Exception:
        drop = True
    skip = tuple(str(Path(x).resolve()) for x in {sysconfig.get_paths().get(k) for k in ("stdlib", "platstdlib", "purelib", "platlib")} if x)
    files = []
    watched = []                                        # designs read through a geometry backend (a SolidCraft .sc
    for mn in ("reactive", "occ_services.reactive", "scraft", "occ_services.scraft"):   # saved from the app rebuilds
        m = sys.modules.get(mn)                         # the version), read before the modules are dropped below
        watched += [str(f) for f in (getattr(m, "WATCHED", None) or getattr(m, "LOADED", None) or {})]
    for name in [m for m in list(sys.modules) if m not in before]:
        f = getattr(sys.modules.get(name), "__file__", None) or ""
        if not f.endswith(".py"):
            continue
        rf = str(Path(f).resolve())
        if rf.startswith(skip) or "site-packages" in rf:
            continue
        files.append(rf)
        if drop:
            sys.modules.pop(name, None)
    return sorted(set(files + watched))[:200]


def _handoff(Rx) -> None:
    """a warm session's job, its program run: fork the session's next holder (warm_runner.handoff)"""
    if Rx is None:
        return
    try:
        import warm_runner
        warm_runner.handoff()
    except Exception:
        pass


def part_deflection(shape, defl: float) -> float:
    """the mesh tolerance for one part: the job's (0.05 mm) up to 0.5 m of size, then 1/10000 of the part's
    diagonal: a 5 m car body meshed at 0.05 mm is 2 million triangles and 90 s of export for a difference
    nobody can see on screen"""
    try:
        b = shape.bounding_box()
        d = (b.size.X ** 2 + b.size.Y ** 2 + b.size.Z ** 2) ** 0.5
        return max(defl, round(d * 1e-4, 3))
    except Exception:
        return defl


def _export_glb(R, shape, path: str, defl: float) -> bool:
    """occ_runner._export_glb; in a warm session through the incremental cache (a part an edit did not touch is the
    same object, and its GLB the same bytes: copied, not meshed again)"""
    defl = part_deflection(shape, defl)
    key = None
    try:
        import reactive
        if reactive.session() is not None:
            import incr_cache as ic
            if ic.enabled():
                col = getattr(shape, "color", None)
                key = ic.digest("viewglb2", ic.strong_key(shape), str(getattr(shape, "label", "") or ""),
                                repr(tuple(col) if col is not None and hasattr(col, "__iter__") else col), float(defl))
                src = ic._path("viewglb", key, ".glb")
                if src.exists():
                    import shutil
                    shutil.copyfile(src, path)
                    return True
    except Exception:
        key = None
    ok = R._export_glb(shape, path, defl)
    if ok and key is not None:
        try:
            import shutil
            import incr_cache as ic
            dst = ic._path("viewglb", key, ".glb")
            dst.parent.mkdir(parents=True, exist_ok=True)
            tmp = f"{dst}.{os.getpid()}.tmp"
            shutil.copyfile(path, tmp)
            os.replace(tmp, dst)
        except Exception:
            pass
    return ok


def run(job: dict) -> dict:
    """the program once, its parts to GLB; called in the child"""
    import occ_runner as R
    out = Path(job["out_dir"])
    out.mkdir(parents=True, exist_ok=True)
    defl = float(job.get("deflection", 0.05))
    t0 = time.time()
    secs = {}
    ns = {"__name__": R.RUNNER_NAMESPACE}
    R._fix_compound_volume()
    import io
    import contextlib
    buf = io.StringIO()
    before = set(sys.modules)
    try:
        streamer = _PartStream(R, job["code"], out, defl) if job.get("stream", True) else None
        ns = _exec_program(R, job["code"], buf, job.get("program_file"), streamer)
    except BaseException:
        _forget_modules(before)
        tb = traceback.format_exc()
        i = tb.find('File "<generated_model>"')                # (from the program's own frames: the harness's are noise)
        if i > 0:
            tb = "Traceback (most recent call last):\n  " + tb[i:]
        return {"ok": False, "error": "Execution failed while building the model.",
                "traceback": tb[-4000:], "stdout": buf.getvalue()[-2000:]}
    secs["program"] = round(time.time() - t0, 2)
    whole, parts = R._collect_shapes(ns)
    try:
        from boards import apply_catalogue
        apply_catalogue(ns, parts)
    except Exception:
        pass
    if not parts and whole is not None:
        parts = [("model", whole)]
    if not parts:
        return {"ok": False, "error": "The program defined neither 'parts' nor 'result'."}
    colors = {}
    try:
        from render_mesh import parse_colors
        colors = parse_colors(ns.get("COLORS") or {})
    except Exception:
        pass
    bought = {str(x) for x in (ns.get("PURCHASED") or [])}
    cols = scheme([n for n, _ in parts], colors, bought)
    try:                                                 # stand-ins: striped in the viewer
        from boards import placeholders, references
        ph, refs = placeholders(ns, parts), references(ns, parts)
    except Exception:
        ph, refs = {}, {}
    t1 = time.time()
    rows = [None] * len(parts)

    def _vol(sh):
        try:
            b = sh.bounding_box()
            return b.size.X * b.size.Y * b.size.Z
        except Exception:
            return 0.0
    # the biggest parts first, each announced as it is written (parts_stream.jsonl, tailed by the viewer): the page
    # shows the design piece by piece on a first open instead of all at once at the end
    order = sorted(range(len(parts)), key=lambda k_: -_vol(parts[k_][1]))
    if streamer is None:
        streamer = _PartStream(R, "", out, defl)
    for done, k in enumerate(order, 1):
        name, shape = parts[k]
        f = f"{R._safe_name(name)}.glb"
        early = streamer.same(name, shape) and (out / f).exists()     # (meshed while the program ran, unchanged)
        mat = (ns.get("MATERIALS") or {}).get(name) if isinstance(ns.get("MATERIALS"), dict) else None
        ok = True if early else streamer.send(name, shape, k=done, total=len(parts), color=cols[name], purchased=name in bought,
                                              **({"material": str(mat)[:60]} if mat else {}))
        sha, bb = mesh_info(out / f) if ok else (None, None)
        if bb is None:
            try:
                b = shape.bounding_box()
                bb = [[b.min.X, b.min.Y, b.min.Z], [b.max.X, b.max.Y, b.max.Z]]
            except Exception:
                pass
        mat = (ns.get("MATERIALS") or {}).get(name) if isinstance(ns.get("MATERIALS"), dict) else None
        proc = (ns.get("PROCESS") or {}).get(name) if isinstance(ns.get("PROCESS"), dict) else None
        rows[k] = {"name": name, "glb": f if ok else None, "sha": sha, "bbox": bb, "color": cols[name],
                   "color_declared": name in colors, "purchased": name in bought,
                   **({"material": str(mat)[:60]} if mat else {}),
                   **({"placeholder": ph[name]} if name in ph else {}),
                   **({"reference": refs[name]} if name in refs else {}),
                   **({} if name in bought else {"process": str(proc or "print")[:30]}),   # (fab_pack's default)
                   **({"early": True} if early else {})}
    streamer.f.close()
    secs["export"] = round(time.time() - t1, 2)
    explode = {}
    ex = ns.get("EXPLODE")
    if isinstance(ex, dict):
        for k_, v in ex.items():
            try:
                explode[str(k_)] = [float(x) for x in v][:3]
            except Exception:
                pass
    motion = []
    mo = ns.get("MOTION")
    for m in (mo if isinstance(mo, list) else [mo] if isinstance(mo, dict) else []):
        try:
            r_ = [float(x) for x in m.get("range")][:2]
            motion.append({"param": str(m["param"]), "range": r_, "steps": int(m.get("steps") or 4),
                           "value": float(ns.get(str(m["param"]))) if isinstance(ns.get(str(m["param"])), (int, float)) else None})
        except Exception:
            pass
    joints = joints_of(ns.get("JOINTS"), parts)
    deps = _forget_modules(before)
    man = {"deps": deps, "parts": rows, "colors": {k_: _rgb(v) for k_, v in colors.items()}, "explode": explode, "motion": motion,
           "joints": joints, "finishes": finishes_of(ns.get("FINISHES"), {n for n, _ in parts}),
           "seconds": secs, "stdout": buf.getvalue()[-2000:],
           **({"reactive": dict(_REACTIVE_LAST)} if _REACTIVE_LAST else {})}
    (out / "geom.json").write_text(json.dumps(man, indent=1))
    return {"ok": True, "manifest": man}


def run_frames(job: dict) -> dict:
    """a MOTION sweep's poses, one program run each, in one process with the runner's boolean memo on (the poses
    repeat most booleans on unchanged operands, as the runner's own MOTION re-runs do); each frame's geom.json is
    written as it is done, so the viewer shows the frames as they come"""
    import occ_runner as R
    try:
        R._memo_booleans()
    except Exception:
        pass
    reps = []
    for f in job["frames"]:
        r = run({**job, **f})
        reps.append({"ok": r.get("ok"), "error": r.get("error"), "out_dir": f["out_dir"]})
        if not r.get("ok"):
            Path(f["out_dir"]).mkdir(parents=True, exist_ok=True)
            (Path(f["out_dir"]) / "geom.json").write_text(json.dumps({"error": r.get("error"),
                                                                       "traceback": (r.get("traceback") or "")[-2000:]}))
    return {"ok": all(r["ok"] for r in reps), "frames": reps}


def _shape_sig(shape) -> tuple:
    """a part's geometry in a few numbers (box corners, volume): enough to see that a parameter moved it"""
    try:
        b = shape.bounding_box()
        v = float(getattr(shape, "volume", 0.0) or 0.0)
        return tuple(round(x, 3) for x in (b.min.X, b.min.Y, b.min.Z, b.max.X, b.max.Y, b.max.Z)) + (round(v, 2),)
    except Exception:
        return ("?",)


_JOB_WFD: dict = {"fd": None}                           # (the job child's reply pipe: probe forks close it)


def _probe_workers() -> int:
    """forks for the parameter probe: the cores but one (STUDIO_VIEW_PROBE_WORKERS), at most 3, and no more than the
    memory available holds at ~2.5 GB a fork (each fork has the job's whole memory limit)"""
    try:
        k = max(1, int(os.getenv("STUDIO_VIEW_PROBE_WORKERS", "0")) or min(3, (os.cpu_count() or 2) - 1))
    except ValueError:
        return 1
    try:
        with open("/proc/meminfo") as f:
            avail = next(int(x.split()[1]) for x in f if x.startswith("MemAvailable:")) / 1024 ** 2   # GB
        k = min(k, max(1, int(avail // 2.5)))
    except (OSError, StopIteration, ValueError):
        pass
    return k


def _die_with_parent() -> None:
    """a probe fork dies with the job's child (the server cancels a job by killing that child): Linux's
    PR_SET_PDEATHSIG; elsewhere the fork checks its parent between runs"""
    try:
        import ctypes
        import signal
        ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, signal.SIGKILL)   # (PR_SET_PDEATHSIG)
    except Exception:
        pass


def _probe_parallel(probes: list, k: int, run_share) -> dict:
    """the probes split over ``k`` forks of this child (warm: the imports shared, no geometry run yet); each runs its
    share (``run_share``) and sends the report back on a pipe; merged in the probes' order"""
    import select
    parent, kids = os.getpid(), {}
    for i in range(k):
        r, w = os.pipe()
        pid = os.fork()
        if pid == 0:                                    # (the fork: whatever happens, it ends in os._exit here)
            try:
                os.close(r)
                if _JOB_WFD.get("fd") is not None:      # (the job's reply pipe is the job child's alone)
                    try:
                        os.close(_JOB_WFD["fd"])
                    except OSError:
                        pass
                _die_with_parent()
                if os.getppid() != parent:              # (the job was cancelled before the death signal was set)
                    os._exit(0)
                try:
                    data = json.dumps(run_share(probes[i::k], lambda: os.getppid() == parent), default=str).encode()
                except BaseException as e:
                    data = json.dumps({"error": repr(e)[:300]}).encode()
                with os.fdopen(w, "wb") as f:
                    f.write(data)
            except BaseException:
                pass
            finally:
                os._exit(0)
        os.close(w)
        kids[r] = (pid, bytearray(), i)
    out = {"base": None, "moves": {}, "skipped": [], "boxes": {}}
    errors, open_fds = [], set(kids)
    while open_fds:
        ready, _, _ = select.select(list(open_fds), [], [])
        for fd in ready:
            b = os.read(fd, 1 << 16)
            if b:
                kids[fd][1].extend(b)
                continue
            open_fds.discard(fd)
            os.close(fd)
            pid, buf, i = kids[fd]
            os.waitpid(pid, 0)
            try:
                rep = json.loads(bytes(buf).decode())
            except ValueError:                          # (the fork died: its share has no answer)
                rep = {"error": "a probe fork died"}
            if rep.get("error"):
                errors.append(rep["error"])
                out["skipped"] += [p["name"] for p in probes[i::k]]
                continue
            out["base"] = out["base"] or rep["base"]
            out["moves"].update(rep["moves"])
            out["boxes"].update(rep.get("boxes") or {})
            out["skipped"] += rep["skipped"]
    if out["base"] is None:
        return {"error": errors[0] if errors else "no probe answered"}
    order = {p["name"]: j for j, p in enumerate(probes)}
    out["moves"] = dict(sorted(out["moves"].items(), key=lambda kv: order.get(kv[0], 0)))
    out["skipped"].sort(key=lambda n: order.get(n, 0))
    return out


def run_probe(job: dict) -> dict:
    """which parts each parameter moves: the program run as it is, then once per parameter nudged (``job["probes"]``:
    [{name, code}]), each part's box and volume compared. One process, the runner's boolean memo on (the runs repeat
    most booleans); stops at ``budget_s``. {"ok", "moves": {name: [parts]}, "skipped": [names], "seconds"}"""
    import contextlib
    import io
    import occ_runner as R
    t0 = time.time()
    try:
        R._memo_booleans()
    except Exception:
        pass

    # (session 1's statement-level re-run, opt-in: a probe differs from the run before in a line or two, so only the
    # statements those touch run again, in one process. Measured on the leader arm, 42 parameters: 21 mapped in 300 s
    # this way against 41 in 211 s over 3 plain forks, the maps equal; so the forks stay the default)
    Rx = None
    if job.get("reactive", False) or os.getenv("STUDIO_VIEW_PROBE_REACTIVE") == "1":   # (off by default: measured slower, below)
        try:
            import reactive
            Rx = reactive.Reactive() if reactive.enabled() else None
        except Exception:
            Rx = None

    def sigs(code):
        buf = io.StringIO()
        if Rx is not None:
            ns = Rx.namespace({"__name__": R.RUNNER_NAMESPACE})
            with contextlib.redirect_stdout(buf):
                Rx.run(code, ns)
        else:
            ns = _exec_program(R, code, buf, job.get("program_file"))
        _, parts = R._collect_shapes(ns)
        return {n: _shape_sig(sh) for n, sh in parts}
    probes = list(job.get("probes") or [])
    budget = float(job.get("budget_s", 60))

    def run_share(prs, alive=lambda: True):
        """the program as it is, then each probe of the share: {base, moves, skipped, boxes} (or {error})"""
        try:
            base = sigs(job["code"])
        except BaseException as e:
            return {"error": f"{type(e).__name__}: {e}"[:300]}
        mv, sk, bx = {}, [], {}
        for pr in prs:
            if time.time() - t0 > budget or not alive():
                sk.append(pr["name"])
                continue
            try:
                got = sigs(pr["code"])
            except BaseException:
                sk.append(pr["name"])                   # (the nudged value does not build: no answer)
                continue
            mv[pr["name"]] = sorted(n for n in set(base) | set(got) if base.get(n) != got.get(n))
            bx[pr["name"]] = {n: list(got[n][:6]) for n in mv[pr["name"]] if len(got.get(n) or ()) >= 6}
        return {"base": {n: list(v[:6]) for n, v in base.items() if len(v) >= 6}, "moves": mv, "skipped": sk, "boxes": bx}
    # (in parallel: forks made BEFORE any geometry runs, each running the program itself. A fork after a run hangs:
    # OCCT's thread pool leaves its locks held in the copy.)
    k = 1 if Rx is not None else max(1, min(int(job.get("workers") or _probe_workers()), len(probes) // 2 or 1))
    rep = run_share(probes) if k == 1 or not hasattr(os, "fork") else _probe_parallel(probes, k, run_share)
    if rep.get("error"):
        return {"ok": False, "error": rep["error"]}
    return {"ok": True, "moves": rep["moves"], "skipped": rep["skipped"], "boxes": rep["boxes"],
            "seconds": round(time.time() - t0, 2), "base": rep["base"]}


def run_look(job: dict) -> dict:
    """a studio-look image of the version from one direction (session 3's ``cad_bench.preview.Previewer``: the final
    render's materials and lights at a preview's size and samples), the program run here first. ``job["look"]``:
    {"dir": [x, y, z] from the target to the camera, model frame; "out": png; "size", "aspect", "fov", "hide"};
    meshes kept on disk between runs (``PBR_MESH_DIR``, the viewer's own folder unless set)."""
    import contextlib
    import io
    import occ_runner as R
    lk = job["look"]
    os.environ.setdefault("PBR_MESH_DIR", str(Path.home() / ".cache" / "prometheus" / "pbr_mesh_view"))
    Path(os.environ["PBR_MESH_DIR"]).mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    buf = io.StringIO()
    try:
        ns = _exec_program(R, job["code"], buf, job.get("program_file"))
        _, parts = R._collect_shapes(ns)
    except BaseException as e:
        return {"ok": False, "error": f"{type(e).__name__}: {e}"[:300]}
    t_prog = time.time() - t0
    try:
        from cad_bench.preview import Previewer
    except Exception as e:                               # (a harness without session 3's previewer)
        return {"ok": False, "error": f"no previewer in this harness: {e}"[:300]}
    d = lk.get("dir") or [1.0, -1.25, 0.75]
    pv = Previewer(size=int(lk.get("size") or 768), spp=int(lk.get("spp") or 16), look=lk.get("style", "clean"),
                   aspect=float(lk.get("aspect") or 1.0), fov=float(lk.get("fov") or 26.0))
    try:
        with contextlib.redirect_stdout(sys.stderr):
            pv.render(dict(parts), ns, lk["out"], ",".join(f"{float(x):.5f}" for x in d), hide=tuple(lk.get("hide") or ()))
    except BaseException as e:
        return {"ok": False, "error": f"{type(e).__name__}: {e}"[:300]}
    return {"ok": True, "out": lk["out"], "seconds": {"program": round(t_prog, 2), **pv.timings,
                                                      "total": round(time.time() - t0, 2)}}


def _child(job: dict, wfd: int) -> None:
    _JOB_WFD["fd"] = wfd
    try:
        import occ_runner as R
        R._apply_resource_limits(int(float(job.get("mem_gb", 4)) * 1024 ** 3), int(job.get("cpu_s", 240)))
        rep = (run_probe(job) if job.get("probes") is not None else run_look(job) if job.get("look") else run_frames(job) if job.get("frames") else run(job))
    except BaseException:
        rep = {"ok": False, "error": "Geometry worker crashed.", "traceback": traceback.format_exc()[-4000:]}
    data = json.dumps(rep, default=str).encode()
    with os.fdopen(wfd, "wb") as w:
        w.write(data)
    os._exit(0)


_STDIN = {"buf": b"", "eof": False}


def _stdin_lines():
    """the job lines on fd 0, read with os.read (no Python buffering, so run_forked can watch fd 0 for the viewer
    going away while a child runs)"""
    while True:
        while b"\n" in _STDIN["buf"]:
            line, _STDIN["buf"] = _STDIN["buf"].split(b"\n", 1)
            yield line.decode(errors="replace")
        if _STDIN["eof"]:
            return
        b = os.read(0, 1 << 16)
        if not b:
            _STDIN["eof"] = True
        _STDIN["buf"] += b


def run_forked(job: dict) -> dict:
    """one job in a forked child of this (warm) process; the parent waits and reads its reply. If the viewer goes
    away meanwhile (fd 0 at its end) the child is killed and the worker exits: no orphan builds."""
    import select
    import signal
    r, w = os.pipe()
    pid = os.fork()
    if pid == 0:
        os.close(r)
        os.dup2(2, 1)                                   # (the child's prints, C++ ones too, never reach the protocol)
        _child(job, w)
    os.close(w)
    print(json.dumps({"child": pid}), flush=True)       # (the server can kill the child to cancel the job)
    chunks = []
    while True:
        watch = [r] + ([] if _STDIN["eof"] else [0])
        ready, _, _ = select.select(watch, [], [], 1.0)
        if 0 in ready:
            b = os.read(0, 1 << 16)
            if b:
                _STDIN["buf"] += b
            else:                                       # (the viewer is gone)
                _STDIN["eof"] = True
                try:
                    os.kill(pid, signal.SIGKILL)
                except OSError:
                    pass
                os.waitpid(pid, 0)
                os._exit(0)
        if r in ready:
            b = os.read(r, 1 << 16)
            if not b:
                break
            chunks.append(b)
    os.close(r)
    _, status = os.waitpid(pid, 0)
    data = b"".join(chunks)
    if data:
        try:
            return json.loads(data)
        except ValueError:
            pass
    sig = os.WTERMSIG(status) if os.WIFSIGNALED(status) else None
    why = {9: "it was stopped (a newer build replaced it, or it hit the memory / CPU cap)",
           11: "OpenCascade crashed (segfault; often memory: raise STUDIO_QUICK_MEM_GB)",
           24: "it hit the CPU limit (STUDIO_BUILD_TIMEOUT; OpenCascade's threads all count)"}.get(sig, f"exit status {status}")
    return {"ok": False, "error": f"Geometry worker died: {why}.", "signal": sig}


def run_session(job: dict) -> Optional[dict]:
    """a build job in a warm session of the harness's fork server (occ_services/warm_runner.py, STUDIO_WARM_SESSION,
    one per viewer out dir): the session keeps the last version's program state, so an edit re-runs only the
    statements it touched (occ_services/reactive.py), with the same sandbox (its own process, the job's CPU / memory
    caps). None where there is no session to use (no fork server, STUDIO_VIEW_SESSION=0, PROMETHEUS_REACTIVE=0, a
    probe or frames job): the local fork then. A cancel kills the job's process (its pid is the "child" line)."""
    if job.get("probes") is not None or job.get("frames") or job.get("no_session") or os.getenv("STUDIO_VIEW_SESSION", "1") == "0" \
            or os.getenv("PROMETHEUS_REACTIVE", "1") == "0":
        return None
    try:
        import warm_runner
        if not warm_runner.enabled():
            return None
        sid = "view:" + str(Path(job["out_dir"]).resolve().parent)
        env = {**os.environ, "STUDIO_WARM_SESSION": sid, "PROMETHEUS_OCC_SANDBOX": "1"}
        p = warm_runner.WarmProcess([sys.executable, "-m", "cad_bench.studio_view_geom", "--one"], cwd=str(BACKEND),
                                    env=env)
    except Exception:
        return None
    import select
    import threading
    print(json.dumps({"child": p.pid}), flush=True)
    got = {}
    th = threading.Thread(target=lambda: got.update(out=p.communicate(json.dumps(job).encode())), daemon=True)
    th.start()
    while th.is_alive():
        if _STDIN["eof"]:
            th.join(0.05)
            continue
        ready, _, _ = select.select([0], [], [], 0.02)  # (short: the reply is noticed at once, not up to 1 s late)
        if 0 in ready:
            b = os.read(0, 1 << 16)
            if b:
                _STDIN["buf"] += b
            else:                                       # (the viewer is gone)
                _STDIN["eof"] = True
                p.kill()
                th.join(5.0)
                os._exit(0)
    so = (got.get("out") or (b"", b""))[0]
    for ln in reversed(so.decode(errors="replace").splitlines()):
        if ln.startswith("{"):
            try:
                return json.loads(ln)
            except ValueError:
                break
    sig = -p.returncode if (p.returncode or 0) < 0 else None
    why = {9: "it was stopped (a newer build replaced it, or it hit the memory / CPU cap)",
           11: "OpenCascade crashed (segfault; often memory: raise STUDIO_QUICK_MEM_GB)",
           24: "it hit the CPU limit (STUDIO_BUILD_TIMEOUT; OpenCascade's threads all count)"}.get(
        sig, f"exit status {p.returncode}")
    return {"ok": False, "error": f"Geometry worker died: {why}.", "signal": sig}


def _one() -> None:
    """--one: a single job from stdin, its reply as the last line of stdout (a warm session's worker: run_session)"""
    _prepare()
    job = json.loads(sys.stdin.read())
    out_fd = os.dup(1)
    os.dup2(2, 1)                                       # (the program's prints, C++ ones too, never reach the reply)
    try:
        import occ_runner as R
        R._apply_resource_limits(int(float(job.get("mem_gb", 4)) * 1024 ** 3), int(job.get("cpu_s", 240)))
        rep = run(job)
    except BaseException:
        rep = {"ok": False, "error": "Geometry worker crashed.", "traceback": traceback.format_exc()[-4000:]}
    os.write(out_fd, ("\n" + json.dumps(rep, default=str) + "\n").encode())


def main() -> None:
    if "--one" in sys.argv[1:]:
        _one()
        return
    _prepare()
    print(json.dumps({"ready": True, "pid": os.getpid()}), flush=True)
    for line in _stdin_lines():
        line = line.strip()
        if not line:
            continue
        try:
            job = json.loads(line)
        except ValueError:
            continue
        t = time.time()
        rep = run_session(job) if hasattr(os, "fork") else None
        if rep is not None:
            pass
        elif hasattr(os, "fork") and os.getenv("STUDIO_VIEW_FORK", "1") != "0":
            rep = run_forked(job)
        else:                                           # (no fork: in this process; a cancel kills the worker itself)
            print(json.dumps({"child": os.getpid()}), flush=True)
            rep = (run_probe(job) if job.get("probes") is not None else run_look(job) if job.get("look") else run_frames(job) if job.get("frames") else run(job))
        rep["wall_s"] = round(time.time() - t, 2)
        print(json.dumps({"reply": rep}, default=str), flush=True)


if __name__ == "__main__":
    main()
