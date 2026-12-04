"""
Statement-level reactive re-execution of a design program, for a session that builds the same program round after
round (watch mode, the viewer, an agent's design loop): after an edit, only the top-level statements whose source or
inputs changed run again; every other statement's results are the objects the last round made.

The idea is a notebook's (marimo, Observable) with Salsa-style keys, after the research session's prototype
(docs/overnight/research/02c_incremental_exec.md on the research branch). What keeps it exact:

- **Keys.** A statement's key = its source, the keys of the statements that last bound each name it reads (and each
  name it may mutate), and the environment. Reads include, transitively, the globals read inside the program's own
  functions and lambdas a statement mentions (``y = f()`` depends on every global ``f``'s body reads, as it stands
  when ``f`` is called).
- **Defs.** A statement binds its assignment / for / with / import targets, def and class names, and may mutate the
  base of any subscript or attribute store, the base of any method call (``x.move()``), every name it passes to a
  call (``place(s)``), and the globals the program's own functions it calls store into (``global``, ``parts[k] =``
  inside a ``def``).
- **The same objects, not copies.** A hit restores the very objects the statement made, so objects shared between
  names stay shared. Each is fingerprinted when its statement ends (identity, the TopoDS shape and placement, attributes,
  container contents, an anytree node's children); a hit whose objects changed since (a later statement moved or
  filled them) is a miss, and runs.
- **One namespace.** The program runs in the same dict every round (cleared first), so a cached function's globals
  are this round's.
- **Side channels.** What a statement prints, and what it adds to ``pcad.FILLET_LOG``, is replayed on a hit.
- **Never cached:** a statement that reads the clock or a random generator, ``input``, ``eval`` / ``exec``,
  ``globals()`` / ``locals()`` / ``vars()``; it runs every round, and so does everything downstream of it.
- **Whole-program fallback** (plain exec, every round): a program that stores into an imported module's attributes
  (``pcad.X = ...``), uses ``importlib`` / ``__import__``, or does not parse.

PROMETHEUS_REACTIVE=0 turns it off. The session itself (the process that keeps this module's state between rounds) is
warm_runner's (``STUDIO_WARM_SESSION``).
"""
from __future__ import annotations

import ast
import contextlib
import hashlib
import io
import os
import sys
import time
import types
from typing import Dict, List, Optional, Set

VOLATILE_NAMES = {"random", "time", "datetime", "uuid", "secrets", "input", "eval", "exec", "globals", "locals",
                  "vars", "perf_counter", "monotonic", "urandom", "getrandbits", "default_rng"}
FALLBACK_NAMES = {"importlib", "__import__"}
SKIP_ENV = ("STUDIO_WARM", "STUDIO_LOOK", "PROMETHEUS_OCC_SANDBOX")     # per-round / per-job switches, not inputs
KEEP_RUNS = 2                                    # entries made or used in the last two rounds (an edit and back)
STATS: Dict[str, float] = {}
_GEN = __import__("itertools").count(1)


def enabled() -> bool:
    return os.environ.get("PROMETHEUS_REACTIVE", "1") != "0"


# ---- the AST walk ------------------------------------------------------------------------------------------------

def _base(n):
    while isinstance(n, (ast.Attribute, ast.Subscript, ast.Starred)):
        n = n.value
    return n.id if isinstance(n, ast.Name) else None


def _loads(node) -> Set[str]:
    return {n.id for n in ast.walk(node) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load)}


_FUNC = (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)
_COMP = (ast.ListComp, ast.SetComp, ast.GeneratorExp, ast.DictComp)


def _targets(t) -> Set[str]:
    return {n.id for n in ast.walk(t) if isinstance(n, ast.Name)}


def _free_loads(node) -> Set[str]:
    """the names ``node`` reads from outside: not a for loop's own target inside its body (assigned before the body
    reads it), a comprehension's variables, a lambda's or nested def's parameters and locals"""
    out: Set[str] = set()

    def visit(n, bound):
        if isinstance(n, ast.Name):
            if isinstance(n.ctx, ast.Load) and n.id not in bound:
                out.add(n.id)
            return
        if isinstance(n, _COMP):
            b = set(bound)
            for g in n.generators:
                visit(g.iter, b)
                b |= _targets(g.target)
                for c in g.ifs:
                    visit(c, b)
            for x in ([n.key, n.value] if isinstance(n, ast.DictComp) else [n.elt]):
                visit(x, b)
            return
        if isinstance(n, ast.Lambda):
            for d in n.args.defaults + [x for x in n.args.kw_defaults if x is not None]:
                visit(d, bound)
            visit(n.body, bound | _func_locals(n))
            return
        if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)):
            for d in n.decorator_list + n.args.defaults + [x for x in n.args.kw_defaults if x is not None]:
                visit(d, bound)
            loc = bound | _func_locals(n)
            for x in n.body:
                visit(x, loc)
            return
        if isinstance(n, (ast.For, ast.AsyncFor)):
            visit(n.iter, bound)
            b = bound | _targets(n.target)
            for x in n.body:
                visit(x, b)
            for x in n.orelse:                           # (an empty loop: the target is the outside one)
                visit(x, bound)
            return
        for c in ast.iter_child_nodes(n):
            visit(c, bound)
    visit(node, frozenset())
    return out


_IMMUTABLE = (type(None), bool, int, float, complex, str, bytes, range, frozenset, type, types.ModuleType,
              types.FunctionType, types.BuiltinFunctionType)


def _immutable(v, depth=0) -> bool:
    """a value no call can change in place (a constant, a tuple of them, a class, a module, a function, an enum)"""
    if isinstance(v, tuple):
        return depth < 4 and all(_immutable(x, depth + 1) for x in v)
    if isinstance(v, _IMMUTABLE):
        return True
    import enum
    return isinstance(v, enum.Enum)


def _binds(stmt) -> Set[str]:
    """names the statement binds at top level (not inside its own functions / classes / comprehensions)"""
    out: Set[str] = set()

    def walk(n, top):
        if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            if top:
                out.add(n.name)
            for d in getattr(n, "decorator_list", []):
                walk(d, False)
            return                                       # its body's names are its own
        if isinstance(n, (ast.Lambda, ast.ListComp, ast.SetComp, ast.DictComp, ast.GeneratorExp)):
            return
        if isinstance(n, ast.Name) and isinstance(n.ctx, (ast.Store, ast.Del)):
            out.add(n.id)
        elif isinstance(n, (ast.Import, ast.ImportFrom)):
            for a in n.names:
                if a.name != "*":
                    out.add((a.asname or a.name).split(".")[0])
        elif isinstance(n, ast.NamedExpr) and isinstance(n.target, ast.Name):
            out.add(n.target.id)
        for c in ast.iter_child_nodes(n):
            walk(c, top)
    walk(stmt, True)
    return out


def _mutated(node, local: Set[str]) -> Set[str]:
    """names whose objects ``node`` may change in place: stores into their items / attributes, method calls on them,
    names passed to a call; names in ``local`` excluded"""
    out: Set[str] = set()
    for n in ast.walk(node):
        if isinstance(n, (ast.Attribute, ast.Subscript)) and isinstance(n.ctx, (ast.Store, ast.Del)):
            b = _base(n)
            if b:
                out.add(b)
        elif isinstance(n, ast.Call):
            if isinstance(n.func, ast.Attribute):
                b = _base(n.func.value)
                if b:
                    out.add(b)
            for a in list(n.args) + [k.value for k in n.keywords]:
                b = _base(a)
                if b:
                    out.add(b)
        elif isinstance(n, ast.Global):
            out.update(n.names)
        elif isinstance(n, (ast.AugAssign,)):
            b = _base(n.target)
            if b:
                out.add(b)
    return out - local


def _func_locals(f) -> Set[str]:
    a = f.args
    names = {x.arg for x in a.args + a.kwonlyargs + a.posonlyargs}
    if a.vararg:
        names.add(a.vararg.arg)
    if a.kwarg:
        names.add(a.kwarg.arg)
    glob: Set[str] = set()
    for n in ast.walk(f):
        if isinstance(n, ast.Global):
            glob.update(n.names)
    body = f.body if isinstance(f.body, list) else [f.body]
    for st in body:
        for n in ast.walk(st):
            if isinstance(n, ast.Name) and isinstance(n.ctx, (ast.Store, ast.Del)):
                names.add(n.id)
            elif isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                names.add(n.name)
            elif isinstance(n, (ast.Import, ast.ImportFrom)):
                for al in n.names:
                    names.add((al.asname or al.name).split(".")[0])
            elif isinstance(n, ast.arg):
                names.add(n.arg)
    return names - glob


# called with the namespace after each top-level statement (set by studio_view_geom while it streams parts)
AFTER_STATEMENT = None

class Plan:
    """the program's statements with what each reads, binds and may mutate (from the AST alone)"""

    def __init__(self, code: str):
        self.tree = ast.parse(code)
        self.code = code
        self.fallback = None
        mods: Set[str] = set()
        for st in self.tree.body:
            for n in ast.walk(st):
                if isinstance(n, ast.Import):
                    mods.update((a.asname or a.name).split(".")[0] for a in n.names)
                elif isinstance(n, ast.ImportFrom) and n.module:
                    mods.update(a.asname or a.name for a in n.names if a.name != "*")
        for n in ast.walk(self.tree):
            if isinstance(n, ast.Name) and n.id in FALLBACK_NAMES:
                self.fallback = f"uses {n.id}"
            elif isinstance(n, (ast.Attribute,)) and isinstance(n.ctx, (ast.Store, ast.Del)) and \
                    isinstance(n.value, ast.Name) and n.value.id in mods:
                self.fallback = f"sets {n.value.id}.{n.attr}"
            elif isinstance(n, ast.Attribute) and n.attr in ("LAST", "NEW") and isinstance(n.value, ast.Name) \
                    and n.value.id == "Select":
                self.fallback = f"uses Select.{n.attr}"  # (a shape's history: a restored one may have none)
        # what each top-level name's functions / lambdas read and store, through the calls between them
        reads: Dict[str, Set[str]] = {}
        stores: Dict[str, Set[str]] = {}
        self.stmts = []
        for st in self.tree.body:
            binds = _binds(st)
            fr, fs = set(), set()
            for n in ast.walk(st):
                if isinstance(n, _FUNC):
                    loc = _func_locals(n)
                    fr |= _loads(n) - loc
                    fs |= _mutated(n, loc)
                elif isinstance(n, ast.ClassDef):
                    fr |= _loads(n)
            for b in binds:
                reads.setdefault(b, set()).update(fr | _loads(st))
                stores.setdefault(b, set()).update(fs)
            self.stmts.append(st)
        callable_names = {b for st in self.tree.body for n in ast.walk(st) if isinstance(n, _FUNC + (ast.ClassDef,))
                          for b in _binds(st)}
        # closure: a name's reads include those of every program callable it reads (fixpoint)
        clo_r = {k: set(v) & set(reads) for k, v in reads.items() if k in callable_names}
        clo_s = {k: set(stores.get(k, ())) for k in clo_r}
        changed = True
        while changed:
            changed = False
            for k in clo_r:
                add_r, add_s = set(), set()
                for m in list(clo_r[k]):
                    if m in clo_r and m != k:
                        add_r |= clo_r[m]
                        add_s |= clo_s[m]
                if not add_r <= clo_r[k] or not add_s <= clo_s[k]:
                    clo_r[k] |= add_r
                    clo_s[k] |= add_s
                    changed = True
        self.info = []
        for st in self.stmts:
            loads = _free_loads(st)
            binds = _binds(st)
            star = any(isinstance(n, ast.ImportFrom) and any(a.name == "*" for a in n.names) for n in ast.walk(st))
            mut = _mutated(st, set()) if not isinstance(st, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) \
                else set()
            extra_r, extra_s = set(), set()
            for m in loads:
                if m in clo_r:
                    extra_r |= clo_r[m] | reads.get(m, set())
                    extra_s |= clo_s[m]
            if isinstance(st, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                extra_r, extra_s = set(), set()      # a def reads its globals when called, not when defined
                loads = _loads_def(st)
            volatile = bool((loads | extra_r) & VOLATILE_NAMES) or _attr_volatile(st)
            self.info.append({"loads": loads | extra_r, "binds": binds, "mut": mut | extra_s,
                              "star": star, "volatile": volatile,
                              "src": ast.get_source_segment(code, st) or ast.dump(st)})


def _loads_def(st) -> Set[str]:
    """what a def / class statement reads when it runs: decorators, defaults, bases (and a class body's names)"""
    if isinstance(st, ast.ClassDef):
        return _loads(st)
    out: Set[str] = set()
    for d in st.decorator_list:
        out |= _loads(d)
    for d in st.args.defaults + [x for x in st.args.kw_defaults if x is not None]:
        out |= _loads(d)
    for a in st.args.args + st.args.kwonlyargs + st.args.posonlyargs:
        if a.annotation is not None:
            out |= _loads(a.annotation)
    if st.returns is not None:
        out |= _loads(st.returns)
    return out


def _attr_volatile(st) -> bool:
    for n in ast.walk(st):
        if isinstance(n, ast.Attribute) and n.attr in ("random", "now", "today", "time", "time_ns", "urandom",
                                                       "perf_counter", "monotonic", "default_rng"):
            return True
    return False


# ---- fingerprints of objects (has anything changed them since their statement?) ------------------------------------

class _Uncacheable(Exception):
    pass


import collections.abc as _abc                         # noqa: E402
_ITER = (types.GeneratorType, _abc.Iterator)


def _sig(v, depth=0, seen=None, strict=True):
    if v is None or isinstance(v, (bool, int, float, str, bytes, complex)):
        return v
    if depth > 4:
        return ("id", id(v))
    if seen is None:
        seen = set()
    if id(v) in seen:
        return ("cyc", id(v))
    seen.add(id(v))
    t = type(v)
    if isinstance(v, _ITER) and not isinstance(v, (list, tuple, dict, set, frozenset, str, bytes)):
        if strict:                                       # the program's own iterator (a name, a list's item): a
            raise _Uncacheable                           # later statement consumes it, never restored
        return ("g", id(v))                              # (an object's internal one: a builder's finished scope)
    if t in (list, tuple):
        return (t.__name__, id(v) if t is list else 0, tuple(_sig(x, depth + 1, seen, strict) for x in v))
    if t is dict:
        return ("d", id(v), tuple((repr(k)[:80], _sig(x, depth + 1, seen, strict)) for k, x in v.items()))
    if t in (set, frozenset):
        return ("s", id(v), len(v), hash(frozenset(map(id, v))))
    if isinstance(v, (types.FunctionType, types.ModuleType, type, types.BuiltinFunctionType, types.MethodType)):
        return ("f", id(v), getattr(v, "__defaults__", None) is not None and len(v.__defaults__ or ()))
    mod = t.__module__ or ""
    if mod.startswith("numpy"):
        try:
            import numpy as np
            if isinstance(v, np.ndarray):
                b = v.tobytes() if v.nbytes <= 1 << 22 else v.ravel()[:: max(1, v.size // 4096)].tobytes()
                return ("a", id(v), v.shape, str(v.dtype), hashlib.sha1(b).hexdigest())
        except Exception:                                # noqa: BLE001
            pass
        return ("n", id(v), repr(v)[:200])
    if mod.startswith("OCP"):
        try:
            return ("o", id(v), hash(v))                 # a TopoDS shape hashes its TShape + Location
        except Exception:                                # noqa: BLE001
            return ("o", id(v))
    d = getattr(v, "__dict__", None)
    if d is None:
        return ("x", id(v), repr(v)[:200] if mod.startswith("build123d") else 0)
    items = []
    for k, x in d.items():
        if "parent" in k or k.startswith("_prom"):
            continue                                     # a part's assembly (set by whoever groups it last), and the
                                                         # harness's own caches on a shape (its fingerprint, ...)
        if "children" in k:
            items.append((k, tuple(id(c) for c in (x or ()))))
            continue
        items.append((k, _sig(x, depth + 1, seen, strict=False)))
    return ("O", id(v), t.__name__, tuple(items))


# ---- the executor ---------------------------------------------------------------------------------------------------

class _Entry:
    __slots__ = ("values", "sigs", "gone", "out", "logs", "run", "frozen", "names", "gen", "line", "end", "tags", "key")

    def __init__(self):
        self.values, self.sigs, self.gone, self.out, self.logs, self.run, self.frozen = {}, {}, (), "", [], 0, ()
        self.names = frozenset()
        self.gen = next(_GEN)
        self.line = self.end = 0
        self.key = ""
        self.tags: Dict[str, str] = {}                   # name -> the generation its dependents see (backdated ones
                                                         # keep the last round's)


def _side_logs():
    """module-level lists a statement may add to that the runner reads after the program (replayed on a hit)"""
    m = sys.modules.get("pcad")
    return [m.FILLET_LOG] if m is not None and hasattr(m, "FILLET_LOG") else []


# files a program reads through a geometry backend rather than imports (a SolidCraft design: scraft.parts): their
# content is an input of every statement, as the environment is (a design saved from the app re-runs the program;
# the viewer watches them too: studio_view_geom's deps)
WATCHED: Dict[str, None] = {}


def watch_file(path) -> None:
    WATCHED[os.path.abspath(str(path))] = None


def _env_fp() -> str:
    h = hashlib.sha1()
    for k in sorted(os.environ):                        # (an empty value reads as unset: pcad sets one to "")
        if not k.startswith(SKIP_ENV) and os.environ[k]:
            h.update(f"{k}={os.environ[k]}\0".encode())
    for f in sorted(WATCHED):
        try:
            st = os.stat(f)
            h.update(f"{f}:{st.st_size}:{st.st_mtime_ns}\0".encode())
        except OSError:
            h.update(f"{f}:missing\0".encode())
    return h.hexdigest()


class Reactive:
    def __init__(self):
        self.cache: Dict[str, _Entry] = {}
        self.ns: dict = {}
        self.runs = 0
        self._plan_src: Optional[str] = None
        self._plan: Optional[Plan] = None
        self.last: dict = {}
        self.on_hit = None                               # (occ_runner: a hit counts as a memo hit for its history guard)
        self._inputs: Dict[str, dict] = {}               # statement (source + occurrence) -> its inputs' tags, last round
        self._by_skey: Dict[str, _Entry] = {}            # statement -> its entry, last round (backdating)

    def namespace(self, init: dict) -> dict:
        """the program's namespace for this round: the same dict every round, emptied (a cached function's globals)"""
        self.ns.clear()
        self.ns.update(init)
        return self.ns

    def reset(self) -> None:
        self.cache.clear()
        self._plan_src = self._plan = None

    def run(self, code: str, ns: dict, filename: str = "<generated_model>", main: bool = True) -> dict:
        """run ``code`` in ``ns`` (from namespace()), re-running only what changed. Returns stats."""
        t0 = time.time()
        if purge_stale_local_modules():                  # a helper file next to the program was edited
            self.cache.clear()
        sa = sys.modules.get("step_assembly")            # its in-memory memo is keyed by what the program passes: a
        if main and sa is not None and isinstance(getattr(sa, "_MEMO", None), dict):   # fresh process starts it empty
        # every round, so does a session's main run (MOTION's poses share the main run's, as they do cold; the disk
        # tier is as before)
            sa._MEMO.clear()
        try:
            return self._run(code, ns, filename, t0)
        finally:
            note_local_modules()

    def _run(self, code: str, ns: dict, filename: str, t0: float) -> dict:
        if self._plan_src != code:
            try:
                self._plan = Plan(code)
            except SyntaxError:
                self._plan = None
            self._plan_src = code
        plan = self._plan
        if plan is None or plan.fallback:
            self.cache.clear()
            exec(compile(code, filename, "exec"), ns, ns)
            self.last = {"fallback": plan.fallback if plan else "syntax", "seconds": round(time.time() - t0, 2)}
            return self.last
        self.runs += 1
        run = self.runs
        last_def: Dict[str, str] = {}
        env = _env_fp() + "|" + filename + "|" + str(ns.get("__name__"))
        hits = misses = 0
        t_saved = 0.0
        logs = _side_logs()
        seen: Dict[str, int] = {}
        why: List[tuple] = []                            # (line, why it ran) for each statement that ran
        by_skey: Dict[str, _Entry] = {}                  # statement -> its entry this round
        inputs_now: Dict[str, dict] = {}
        for st, inf in zip(plan.stmts, plan.info):
            h = hashlib.sha1(inf["src"].encode())
            h.update(env.encode())
            ins = {u: last_def.get(u, "-") for u in sorted(inf["loads"] | inf["mut"])}
            for u, tg in ins.items():
                h.update(f"\0{u}:{tg}".encode())
            key = h.hexdigest()
            base = "s" + hashlib.sha1(inf["src"].encode()).hexdigest()      # the statement, whatever its inputs
            seen[base] = seen.get(base, 0) + 1
            skey = f"{base}.{seen[base]}"
            inputs_now[skey] = ins
            seen[key] = seen.get(key, 0) + 1             # (no line number: a line inserted above moves a statement,
            key = f"{key}.{seen[key]}"                   #  not its key; two identical statements stay apart)
            if inf["volatile"]:
                key = f"v{run}:{key}"                    # never reused: it and what reads it run every round
            e = self.cache.get(key)
            if e is not None and e.line != st.lineno and not _relocate(e, st.lineno):
                e = None                                 # (moved, and something in it quotes a line it cannot shift)
            if e is not None and self._intact(e):
                fresh: dict = {}
                for k, v in e.values.items():
                    if k in e.frozen:                    # a container frozen at its statement's end: a new copy
                        v = fresh.setdefault(id(v), type(v)(v))     # (one per object: two names, one dict)
                    ns[k] = v
                for k in e.gone:
                    ns.pop(k, None)
                if e.out:
                    sys.stdout.write(e.out)
                for lg, items in zip(logs, e.logs):
                    for it in items:
                        list.append(lg, dict(it))
                e.run = run
                hits += 1
                if self.on_hit is not None:
                    self.on_hit()
                t_saved += e.sigs.get("\0t", 0.0)
                names = e.names
                tags = e.tags
                tag = f"{key}#{e.gen}"
            else:
                prev = self._inputs.get(skey)
                if inf["volatile"]:
                    w = "reads the clock / a random generator / ..."
                elif prev is None:
                    w = "new or edited"
                elif e is not None or key in self.cache:
                    w = "changed in place since"
                elif skey not in self._by_skey:
                    w = "not kept (a value it makes cannot be fingerprinted, e.g. a builder or an iterator)"
                else:
                    ch = [u for u, tg in ins.items() if prev.get(u) != tg]
                    w = "inputs: " + ", ".join(ch[:6]) if ch else "environment"
                why.append((st.lineno, w))
                names, tag, e = self._exec(st, inf, ns, key, run, filename, logs, self._by_skey.get(skey))
                tags = e.tags if e is not None else {}
                misses += 1
            for k in names:                              # (a statement that ran made new objects: what holds its
                last_def[k] = tags.get(k, tag)           #  last ones runs again, unless it made the same value)
            if e is not None:
                by_skey[skey] = e
            if AFTER_STATEMENT is not None:              # (the viewer's part stream: a part done is shown at once)
                try:
                    AFTER_STATEMENT(ns)
                except Exception:
                    pass
        for k in [k for k, e in self.cache.items() if e.run <= run - KEEP_RUNS]:
            del self.cache[k]
        self._inputs = inputs_now
        self._by_skey = by_skey
        self.last = {"statements": len(plan.stmts), "hits": hits, "ran": misses,
                     "seconds": round(time.time() - t0, 2), "saved_s": round(t_saved, 2), "why": why[:40]}
        return self.last

    def _exec(self, st, inf, ns, key, run, filename, logs, prev=None):
        before_ids = {k: id(v) for k, v in ns.items()} if inf["star"] else None
        before_logs = [len(lg) for lg in logs]
        buf = io.StringIO()
        t = time.time()
        mod = ast.Module(body=[st], type_ignores=[])
        try:
            with contextlib.redirect_stdout(buf):
                exec(compile(mod, filename, "exec"), ns, ns)
        finally:
            out = buf.getvalue()
            if out:
                sys.stdout.write(out)
        dt = time.time() - t
        names = set(inf["binds"]) | {m for m in inf["mut"] if not (m in ns and _immutable(ns[m]))}
        if before_ids is not None:                       # (a constant passed to a call is not changed by it)
            names |= {k for k, v in ns.items() if before_ids.get(k) != id(v)} - {"__builtins__"}
        e = _Entry()
        e.run = run
        e.key = key
        e.names = frozenset(names)
        e.line, e.end = st.lineno, getattr(st, "end_lineno", None) or st.lineno
        e.out = out
        e.logs = [[dict(x) if isinstance(x, dict) else x for x in lg[n0:]] for lg, n0 in zip(logs, before_logs)]
        frozen: dict = {}
        for k in names:
            if k in ns:
                # a container later statements may fill: kept as it is now (a fresh copy per hit), when nothing else
                # holds it (the namespace's reference is its only one: CPython counts them exactly), so that no copy
                # can part two holders of one object; a shared one is kept live (a later change to it: a miss)
                if type(ns[k]) in (dict, list, set) and sys.getrefcount(ns[k]) <= 2:
                    v = ns[k]
                    v = frozen.setdefault(id(v), type(v)(v))
                    e.frozen = e.frozen + (k,)
                else:
                    v = ns[k]
                e.values[k] = v
            elif k in inf["binds"]:
                e.gone = tuple(e.gone) + (k,)
        try:
            e.sigs = {k: _sig(v) for k, v in e.values.items()}
        except Exception:                                # noqa: BLE001  (an object that cannot be fingerprinted)
            return names, f"{key}#{e.gen}", None
        if prev is not None:                             # backdating: the same value as the last round's (a loop
            self._backdate(e, prev, ns)                  # that re-ran for its legs remade an unchanged chassis)
        e.sigs["\0t"] = dt
        self.cache[key] = e
        return names, f"{key}#{e.gen}", e

    def _backdate(self, e: "_Entry", prev: "_Entry", ns: dict) -> None:
        """each name whose new value equals what this statement made last round: the last round's object goes back
        in its place (so everything that was built from it, and is reused, holds the object the namespace holds) and
        keeps its generation (so what reads it is reused). Equal: a constant by ==; a container frozen with the very
        same elements; a shape of the same type, attributes and geometry fingerprint that nothing else holds yet."""
        for k in list(e.values):
            if k not in prev.values:
                continue
            nv = e.values[k]
            alone = ns.get(k) is nv and (sys.getrefcount(nv) <= 4      # (the namespace, the entry, here, the call)
                                         or not _reachable_elsewhere(nv, ns, k))
            ov = prev.values[k]
            try:
                if prev.sigs.get(k) != _sig(ov):         # (changed since: not the value it was)
                    continue
                if not _same_value(ov, nv, k in e.frozen, alone):
                    continue
            except Exception:                            # noqa: BLE001
                continue
            if k not in e.frozen:
                ns[k] = ov
                e.values[k] = ov
                e.sigs[k] = prev.sigs[k]
            e.tags[k] = prev.tags.get(k, f"{prev.key}#{prev.gen}")
        STATS["backdated"] = STATS.get("backdated", 0) + len(e.tags)

    def _intact(self, e: _Entry) -> bool:
        try:
            for k, v in e.values.items():
                if _sig(v) != e.sigs.get(k):
                    return False
        except Exception:                                # noqa: BLE001
            return False
        return True


# ---- the project's own modules (a helper file next to the program) ---------------------------------------------------
# A session keeps what a round imported: the libraries and the harness (whose files key the warm server: an edit to
# one starts a new server), but also the project's own helper modules, which nothing else re-reads. Each round records
# those by content hash; if one changed, or is gone, they are all dropped from sys.modules (the program imports them
# afresh) and the statement cache is emptied (any statement may have used them).
_LOCAL_MODS: Dict[str, tuple] = {}
_KIND: Dict[str, bool] = {}
_HARNESS = None


def _is_local(name: str, mod) -> bool:
    global _HARNESS
    k = _KIND.get(name)
    if k is not None:
        return k
    f = getattr(mod, "__file__", None)
    k = False
    if isinstance(f, str) and f.endswith(".py"):
        rp = os.path.realpath(f)
        if _HARNESS is None:
            here = os.path.dirname(os.path.realpath(__file__))
            back = os.path.dirname(here)
            _HARNESS = {here, back, os.path.join(back, "cad_bench")}
        libs = tuple(os.path.realpath(x) + os.sep for x in {sys.prefix, sys.base_prefix, sys.exec_prefix})
        k = not rp.startswith(libs) and "site-packages" not in rp and "dist-packages" not in rp \
            and os.path.dirname(rp) not in _HARNESS
    _KIND[name] = k
    return k


def _stamp(path: str):
    """the file's content hash, read every round (an edit that keeps its mtime and size still counts; a project's
    helpers are small)"""
    try:
        with open(path, "rb") as f:
            return hashlib.sha1(f.read()).hexdigest()
    except OSError:
        return None


def note_local_modules() -> None:
    """after a round: the project's own modules it has imported, with their files' stamps"""
    for name, mod in list(sys.modules.items()):
        if name not in _LOCAL_MODS and mod is not None and _is_local(name, mod):
            _LOCAL_MODS[name] = (mod.__file__, _stamp(mod.__file__))


def purge_stale_local_modules() -> bool:
    """before a round: if a recorded project module's file changed (or went), drop them all from sys.modules and say
    so (True: the caller empties what it derived from them)"""
    if not any(_stamp(f) != st for f, st in _LOCAL_MODS.values()):
        return False
    import importlib
    import importlib.util
    for name, (f, _st) in list(_LOCAL_MODS.items()):
        sys.modules.pop(name, None)
        _KIND.pop(name, None)
        try:                                             # its bytecode too: Python checks a .pyc by the source's
            os.unlink(importlib.util.cache_from_source(f))   # mtime in whole seconds and its size, so an edit of the
        except (OSError, ValueError, NotImplementedError):   # same size in the same second would load the old code
            pass
    _LOCAL_MODS.clear()
    importlib.invalidate_caches()
    return True


def _shift_code(co, d: int):
    consts = tuple(_shift_code(c, d) if isinstance(c, types.CodeType) else c for c in co.co_consts)
    return co.replace(co_firstlineno=co.co_firstlineno + d, co_consts=consts)


def _code_holders(v, depth=0):
    """the functions in a statement's value whose code quotes line numbers: a function, a class's methods (and
    properties), a container's functions; None if there may be others it cannot reach (then the statement runs)"""
    if isinstance(v, types.FunctionType):
        return [v]
    if isinstance(v, type):
        out = []
        for x in vars(v).values():
            if isinstance(x, (staticmethod, classmethod)):
                x = x.__func__
            if isinstance(x, property):
                out += [f for f in (x.fget, x.fset, x.fdel) if isinstance(f, types.FunctionType)]
            elif isinstance(x, types.FunctionType):
                out.append(x)
            elif isinstance(x, type) and depth < 2:
                sub = _code_holders(x, depth + 1)
                if sub is None:
                    return None
                out += sub
        return out
    if isinstance(v, (list, tuple, set, frozenset, dict)) and depth < 3:
        out = []
        for x in (v.values() if isinstance(v, dict) else v):
            sub = _code_holders(x, depth + 1)
            if sub is None:
                return None
            out += sub
        return out
    if isinstance(v, (types.MethodType, types.CodeType, types.GeneratorType)) or callable(v) and \
            type(v).__module__ not in ("builtins",) and hasattr(v, "__code__"):
        return None
    return []


def _relocate(e: "_Entry", line: int) -> bool:
    """an entry made at another line (lines inserted or deleted above it): shift what quotes its lines - its functions'
    code, its fillet report entries - by the move. False if it cannot (a log entry from code elsewhere)."""
    d = line - e.line
    fns = []
    for v in e.values.values():
        h = _code_holders(v)
        if h is None:
            return False
        fns += h
    for items in e.logs:
        for it in items:
            ln = it.get("line") if isinstance(it, dict) else None
            if ln is not None and not (e.line <= ln <= e.end):
                return False
    seen = set()
    for f in fns:
        if id(f) in seen:
            continue
        seen.add(id(f))
        if e.line <= f.__code__.co_firstlineno <= e.end:     # (a function this statement defined, not one it holds
            f.__code__ = _shift_code(f.__code__, d)            #  from elsewhere)
    for items in e.logs:
        for it in items:
            if isinstance(it, dict) and it.get("line") is not None:
                it["line"] += d
    e.line += d
    e.end += d
    return True


def _reachable_elsewhere(obj, ns: dict, name: str, depth: int = 4) -> bool:
    """does anything the program can reach, other than ``ns[name]`` itself, hold ``obj``: another name, a container,
    an object's attribute, a function's defaults or closure (to ``depth``)? build123d keeps references of its own to a
    boolean's result (so the reference count cannot tell), and those are not the program's: swapping the object for an
    equal one parts no holder the program could see."""
    target = id(obj)
    seen = {target}
    todo = [(v, 1) for k, v in ns.items() if k != name and k != "__builtins__"]
    while todo:
        v, d = todo.pop()
        if id(v) == target:
            return True
        if id(v) in seen or d > depth or v is None or isinstance(v, (bool, int, float, str, bytes, types.ModuleType)):
            continue
        seen.add(id(v))
        if isinstance(v, dict):
            todo += [(x, d + 1) for x in v.values()]
        elif isinstance(v, (list, tuple, set, frozenset)):
            todo += [(x, d + 1) for x in v]
        elif isinstance(v, types.FunctionType):
            todo += [(x, d + 1) for x in (v.__defaults__ or ())]
            todo += [(c.cell_contents, d + 1) for c in (v.__closure__ or ()) if _cell_ok(c)]
        elif isinstance(v, type):
            continue
        else:
            dd = getattr(v, "__dict__", None)
            if isinstance(dd, dict):
                todo += [(x, d + 1) for x in dd.values()]
    return False


def _cell_ok(c) -> bool:
    try:
        c.cell_contents
        return True
    except ValueError:
        return False


def _same_value(ov, nv, frozen: bool, alone: bool) -> bool:
    if ov is nv:
        return True
    if type(ov) is not type(nv):
        return False
    if _immutable(nv):
        return ov == nv
    if frozen:                                           # a frozen container: the same elements, by identity (or
        if len(ov) != len(nv):                           # equal constants)
            return False
        if isinstance(nv, dict):
            return list(ov) == list(nv) and all(a is b or _immutable(b) and a == b
                                                for a, b in zip(ov.values(), nv.values()))
        if isinstance(nv, set):
            return ov == nv
        return all(a is b or _immutable(b) and a == b for a, b in zip(ov, nv))
    try:
        import build123d as bd
    except Exception:                                    # noqa: BLE001
        return False
    if not isinstance(nv, bd.Shape) or not alone:
        return False                                     # (held elsewhere too: swapping it would part the holders)
    skip = lambda k: k.startswith("_prom") or "parent" in k or k in ("_wrapped", "_history")   # (_history: what
    dn = {k: v for k, v in nv.__dict__.items() if not skip(k)}                 # Select.LAST / NEW read; programs that
    do = {k: v for k, v in ov.__dict__.items() if not skip(k)}                 # use them run plainly)
    if set(dn) != set(do) or not all(_attr_equal(do[k], dn[k]) for k in dn):
        return False
    import incr_cache
    return incr_cache.strong_key(ov) == incr_cache.strong_key(nv)


def _attr_equal(a, b) -> bool:
    """a shape's attribute, by value: a constant by ==, a container by its elements (the very same objects), an
    empty one equal to an empty one, anything else only itself"""
    if a is b:
        return True
    if _immutable(a) and _immutable(b):
        return type(a) is type(b) and a == b
    if type(a) is not type(b):
        return False
    if isinstance(a, (list, tuple)):
        return len(a) == len(b) and all(x is y or _attr_equal(x, y) for x, y in zip(a, b))
    if isinstance(a, dict):
        return list(a) == list(b) and all(_attr_equal(a[k], b[k]) for k in a)
    try:                                                 # (a Color, a Location: their own ==)
        mod = type(a).__module__ or ""
        return mod.startswith("build123d") and bool(a == b)
    except Exception:                                    # noqa: BLE001
        return False


_R: Optional[Reactive] = None


def session() -> Optional[Reactive]:
    """this process's reactive executor when it runs in a warm session (warm_runner, STUDIO_WARM_SESSION), else None"""
    global _R
    if not enabled() or not os.environ.get("STUDIO_WARM_SESSION") or os.environ.get("STUDIO_WARM_WORKER") != "1":
        return None
    if _R is None:
        _R = Reactive()
    return _R
