"""
Boolean chains in loops, batched: a design program's

    for h in holes:
        body -= Pos(*h) * Cylinder(2, 10)          # (or body = body - ..., body += ..., body = body + ...)

re-cuts the whole growing part once per hole (220 holes: 9.0 s); one cut with every tool at once is 0.33 s with the
same volume, faces and edges. ``rewrite(code)`` turns such loops into one boolean after the loop, without changing
what the program means:

  - only a loop whose body updates the name X solely through ``X += E`` / ``X -= E`` (or ``X = X + E`` /
    ``X = X - E``), all with the same operator, and reads X nowhere else (so nothing in the loop can see a stale X);
  - at run time each step is deferred only when X is a build123d Part / Sketch (a Compound: every step on one
    returns that type) and E a shape of the same dimension; anything else (numbers, lists, a Solid, a 2D shape added
    to a 3D one) is applied at once, as written, after any deferred shapes;
  - a deferred tool is recorded as it is at that step (its placement snapshotted: a tool moved in place later in the
    loop is cut where it was);
  - the batch is checked: if it raises or the result is not a valid shape, the deferred steps are applied one by one
    exactly as written (the same result, or the same error, as the original program);
  - nothing is rewritten in a program that mentions ``Select.`` (build123d's LAST / NEW selections read the history
    of the last operation, which a batch changes).

Statements, control flow (``continue``), line numbers and the loop variable are all kept; only the update statement
becomes a deferral call. ``PROMETHEUS_BATCH_BOOLEANS=0`` turns the rewrite off.
"""
from __future__ import annotations

import ast
import os

_HELPERS = "__prom_batch__"


def enabled() -> bool:
    return os.environ.get("PROMETHEUS_BATCH_BOOLEANS", "1") != "0"


# ---------------------------------------------------------------------------------------------------------- run time
def _is_shape(v):
    try:
        from build123d import Shape
    except Exception:                                    # noqa: BLE001
        return False
    return isinstance(v, Shape) and getattr(v, "_wrapped", None) is not None     # (.wrapped asserts on an empty one)


def _is_compound(x):
    """a Part / Sketch / Curve: every + or - on one returns the same composite type, so one boolean for many steps
    gives the type the chain gives. A Solid is not deferred: a chain on it turns into a Part when an intermediate
    result is in pieces (a cradle fused on before the bridge that joins it, ARM7, Nov 16), which one boolean of
    every step never sees; it is updated as written until it is a Part."""
    try:
        from build123d import Compound
    except Exception:                                    # noqa: BLE001
        return False
    return isinstance(x, Compound)


def _snap(v):
    """``v`` as it is now: a new wrapper on the same geometry with its current placement (a later in-place move of
    ``v`` does not move it); None when it cannot be made (the step is then applied at once)"""
    try:
        from build123d.topology.shape_core import downcast
        w = v.wrapped
        snap = downcast(w.Located(w.Location()))
    except Exception:                                    # noqa: BLE001
        return None
    for cls in type(v).__mro__:                          # (Cylinder(...) takes dimensions: wrap in its topology class)
        if cls.__module__.startswith("build123d.topology"):
            try:
                return cls(snap)
            except Exception:                            # noqa: BLE001
                continue
    return None                                          # (not deferred: applied at once)


def _apply(x, op, v):
    if op == "+":
        x += v
    else:
        x -= v
    return x


def _apply_plain(x, op, v):
    return x + v if op == "+" else x - v


class Acc:
    """the deferred steps of one loop"""

    __slots__ = ("op", "aug", "items")

    def __init__(self, op: str, aug: bool):
        self.op, self.aug, self.items = op, aug, []

    def step(self, x, v):
        """one loop step: returns the value X takes (unchanged while shapes are deferred)"""
        if _is_shape(x) and _is_compound(x) and _is_shape(v) and getattr(x, "_dim", None) is not None and \
                getattr(v, "_dim", None) == getattr(x, "_dim", None):
            snap = _snap(v)
            if snap is not None:
                self.items.append(snap)
                return x
        x = self.flush(x)
        return _apply(x, self.op, v) if self.aug else _apply_plain(x, self.op, v)

    def flush(self, x):
        """X with every deferred step applied: one boolean when it is valid, else step by step as written"""
        items, self.items = self.items, []
        if not items:
            return x
        if len(items) > 1:
            try:
                out = x + items if self.op == "+" else x - items
                if _is_shape(out) and out.is_valid:
                    return out
            except Exception:                            # noqa: BLE001  (replayed below: the program's own error)
                pass
        for v in items:
            x = _apply(x, self.op, v) if self.aug else _apply_plain(x, self.op, v)
        return x


# --------------------------------------------------------------------------------------------------------- rewriting
class _Names(ast.NodeVisitor):
    """every use of a name in a subtree: (loads, stores) as lists of nodes"""

    def __init__(self, name):
        self.name, self.loads, self.stores, self.declared = name, [], [], False

    def visit_Name(self, node):
        if node.id == self.name:
            (self.loads if isinstance(node.ctx, ast.Load) else self.stores).append(node)

    def visit_Global(self, node):
        self.declared |= self.name in node.names

    visit_Nonlocal = visit_Global


def _update(stmt):
    """(name, op, expr, aug) when ``stmt`` is X += E, X -= E, X = X + E or X = X - E, else None"""
    if isinstance(stmt, ast.AugAssign) and isinstance(stmt.target, ast.Name) and isinstance(stmt.op, (ast.Add, ast.Sub)):
        return stmt.target.id, "+" if isinstance(stmt.op, ast.Add) else "-", stmt.value, True
    if isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and isinstance(stmt.targets[0], ast.Name) and \
            isinstance(stmt.value, ast.BinOp) and isinstance(stmt.value.op, (ast.Add, ast.Sub)) and \
            isinstance(stmt.value.left, ast.Name) and stmt.value.left.id == stmt.targets[0].id:
        return stmt.targets[0].id, "+" if isinstance(stmt.value.op, ast.Add) else "-", stmt.value.right, False
    return None


def _statements(body):
    """every statement in a loop body, nested blocks included (not nested functions or classes)"""
    for s in body:
        yield s
        if isinstance(s, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef, ast.Lambda)):
            continue
        for field in ("body", "orelse", "finalbody", "handlers"):
            sub = getattr(s, field, None)
            if isinstance(sub, list):
                yield from _statements([x for x in sub if isinstance(x, ast.stmt)] +
                                       [y for h in sub if isinstance(h, ast.ExceptHandler) for y in h.body])
        if isinstance(s, ast.Match):
            for c in s.cases:
                yield from _statements(c.body)


def _candidate(loop: ast.For):
    """(name, op, aug, [update statements]) for a loop that can be batched, else None"""
    if loop.orelse or any(isinstance(s, (ast.Break, ast.Return, ast.Raise)) for s in _statements(loop.body)):
        return None                                      # (a way out of the loop before the batch is applied)
    if any(isinstance(n, (ast.Yield, ast.YieldFrom, ast.Await)) for s in loop.body for n in ast.walk(s)):
        return None
    if any(isinstance(s, (ast.Try, ast.With)) for s in _statements(loop.body)):
        return None                                      # (an error caught inside the loop must stay where it was)
    ups = [(s, _update(s)) for s in _statements(loop.body)]
    ups = [(s, u) for s, u in ups if u is not None]
    for name in dict.fromkeys(u[0] for _, u in ups):
        mine = [(s, u) for s, u in ups if u[0] == name]
        if len({(u[1], u[3]) for _, u in mine}) != 1:
            continue                                     # mixed + / - or mixed forms: leave it
        seen = _Names(name)
        for s in loop.body:
            seen.visit(s)
        tgt = _Names(name)
        tgt.visit(loop.target)
        n_up = len(mine)
        # every load of X is the left operand of its own X = X op E, every store is an update's target
        loads_ok = len(seen.loads) == sum(0 if u[3] else 1 for _, u in mine)
        if seen.declared or tgt.stores or tgt.loads or len(seen.stores) != n_up or not loads_ok:
            continue
        if any(_uses(u[2], name) for _, u in mine):
            continue
        return name, mine[0][1][1], mine[0][1][3], [s for s, _ in mine]
    return None


def _uses(expr, name):
    v = _Names(name)
    v.visit(expr)
    return bool(v.loads or v.stores)


def _called(node):
    """names called anywhere in ``node``: f(...) and obj.f(...) both give f"""
    out = set()
    for n in ast.walk(node):
        if isinstance(n, ast.Call):
            f = n.func
            if isinstance(f, ast.Name):
                out.add(f.id)
            elif isinstance(f, ast.Attribute):
                out.add(f.attr)
    return out


def _readers(tree):
    """{function or method name defined in the program: every name it reads, directly or through the program's
    other functions it calls}: a call in a batched region to one that reads X would see X before the batch"""
    defs = {}
    for n in ast.walk(tree):
        if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            name = getattr(n, "name", "<lambda>")
            loads = {m.id for m in ast.walk(n) if isinstance(m, ast.Name) and isinstance(m.ctx, ast.Load)}
            d = defs.setdefault(name, [set(), set()])
            d[0] |= loads
            d[1] |= _called(n)
    reads = {k: set(v[0]) for k, v in defs.items()}
    changed = True
    while changed:                                       # (the closure over calls between the program's functions)
        changed = False
        for k, (_, calls) in defs.items():
            for c in calls:
                if c in reads and c != k and not reads[c] <= reads[k]:
                    reads[k] |= reads[c]
                    changed = True
    return reads


class _Rewrite(ast.NodeTransformer):
    def __init__(self, tree):
        self.n = 0
        self.guarded = 0                                 # inside try / with: an error caught there sees X as it was
        self.scopes = [set()]                            # names declared global / nonlocal in each enclosing function
        self.readers = _readers(tree)

    def _stale(self, region, name):
        """does anything ``region`` calls read ``name`` (directly or through the program's own functions)?"""
        return any(name in self.readers.get(c, ()) for c in _called(region))

    def _block(self, stmts):
        out = []
        for s in stmts:
            s = self.visit(s)
            if isinstance(s, list):
                out.extend(s)
            elif s is not None:
                out.append(s)
        return self._runs(out) if not self.guarded else out

    def _runs(self, stmts):
        """consecutive X op= E statements (two or more, one name, one operator and form) as one deferred batch"""
        out, k = [], 0
        while k < len(stmts):
            u = _update(stmts[k])
            j = k + 1
            if u is not None and u[0] not in self.scopes[-1] and not _uses(u[2], u[0]):
                while j < len(stmts):
                    v = _update(stmts[j])
                    if v is None or (v[0], v[1], v[3]) != (u[0], u[1], u[3]) or _uses(v[2], u[0]):
                        break
                    j += 1
            run = stmts[k:j]
            if len(run) >= 2 and not any(self._stale(_update(x)[2], u[0]) for x in run):
                out += self._defer(run, u[0], u[1], u[3], run)
            else:
                out += run
                j = k + 1 if len(run) < 2 else j
            k = j
        return out

    def _defer(self, body_stmts, name, op, aug, ups, wrap=None):
        """[acc = Acc(op, aug), <body with each update X = acc.step(X, E)>, if acc.items: X = acc.flush(X), del acc]"""
        acc = f"__prom_acc_{self.n}"
        self.n += 1
        ids = {id(u) for u in ups}

        def swap(stmts):
            res = []
            for s in stmts:
                if id(s) in ids:
                    u = _update(s)
                    call = ast.Call(func=ast.Attribute(value=ast.Name(acc, ast.Load()), attr="step", ctx=ast.Load()),
                                    args=[ast.Name(name, ast.Load()), u[2]], keywords=[])
                    res.append(ast.copy_location(ast.Assign(targets=[ast.Name(name, ast.Store())], value=call), s))
                    continue
                for field in ("body", "orelse", "finalbody"):
                    sub = getattr(s, field, None)
                    if isinstance(sub, list) and sub and all(isinstance(x, ast.stmt) for x in sub) and \
                            not isinstance(s, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                        setattr(s, field, swap(sub))
                if isinstance(s, ast.Match):
                    for c in s.cases:
                        c.body = swap(c.body)
                res.append(s)
            return res
        body = swap(body_stmts)
        h = lambda attr: ast.Attribute(value=ast.Name(_HELPERS, ast.Load()), attr=attr, ctx=ast.Load())
        pre = ast.Assign(targets=[ast.Name(acc, ast.Store())],
                         value=ast.Call(func=h("Acc"), args=[ast.Constant(op), ast.Constant(aug)], keywords=[]))
        post = ast.Assign(targets=[ast.Name(name, ast.Store())],
                          value=ast.Call(func=ast.Attribute(value=ast.Name(acc, ast.Load()), attr="flush",
                                                            ctx=ast.Load()),
                                         args=[ast.Name(name, ast.Load())], keywords=[]))
        guard = ast.If(test=ast.Attribute(value=ast.Name(acc, ast.Load()), attr="items", ctx=ast.Load()),
                       body=[post], orelse=[])
        drop = ast.Delete(targets=[ast.Name(acc, ast.Del())])          # (the program's namespace stays as it was)
        last = ups[-1]
        ast.copy_location(pre, ups[0])
        for n_ in (post, guard, drop):
            ast.copy_location(n_, last)
        for n_ in (pre, guard, drop):
            ast.fix_missing_locations(n_)
        return [pre] + body + [guard, drop]

    def generic_visit(self, node):
        for field in ("body", "orelse", "finalbody"):
            if isinstance(getattr(node, field, None), list) and all(isinstance(x, ast.stmt) for x in getattr(node, field)):
                setattr(node, field, self._block(getattr(node, field)))
        if isinstance(node, ast.Try):
            for h in node.handlers:
                h.body = self._block(h.body)
        if isinstance(node, ast.Match):
            for c in node.cases:
                c.body = self._block(c.body)
        return node

    def _guarded(self, node):
        self.guarded += 1
        try:
            return self.generic_visit(node)
        finally:
            self.guarded -= 1
    visit_Try = visit_With = visit_AsyncWith = _guarded
    if hasattr(ast, "TryStar"):
        visit_TryStar = _guarded

    def _function(self, node):
        declared = {n for st in ast.walk(node) if isinstance(st, (ast.Global, ast.Nonlocal)) for n in st.names}
        self.scopes.append(declared)
        g, self.guarded = self.guarded, 0                # (a function body runs when it is called, not here)
        try:
            return self.generic_visit(node)
        finally:
            self.scopes.pop()
            self.guarded = g
    visit_FunctionDef = visit_AsyncFunctionDef = _function

    def visit_For(self, node):
        cand = None if self.guarded else _candidate(node)          # the whole loop first: it batches every iteration
        if cand is not None:
            name, op, aug, ups = cand
            if name not in self.scopes[-1] and not self._stale(node, name):
                wrapped = self._defer([node], name, op, aug, ups)
                self.generic_visit(node)                 # (other names' loops and runs inside it)
                return wrapped
        return self.generic_visit(node)


def rewrite(code: str) -> tuple:
    """(code, n): the program with its batchable loops rewritten, and how many; (code, 0) unchanged when there is
    nothing to do, the rewrite is off, the program uses Select. history, or it does not parse"""
    if not enabled() or "Select." in code:
        return code, 0
    try:
        tree = ast.parse(code)
    except SyntaxError:
        return code, 0
    rw = _Rewrite(tree)
    tree = rw.visit(tree)
    if not rw.n:
        return code, 0
    ast.fix_missing_locations(tree)
    return tree, rw.n


def compile_program(code: str, filename: str = "<generated_model>"):
    """compile() of a design program with its boolean loops batched (see the module docstring); the namespace it runs
    in needs ``install(ns)`` first"""
    try:
        tree, n = rewrite(code)
        if n:
            return compile(tree, filename, "exec")
    except Exception:                                    # noqa: BLE001  (a rewriter bug never breaks a build)
        pass
    return compile(code, filename, "exec")


def install(ns: dict) -> dict:
    """put the run-time helpers in a program's namespace"""
    import sys
    ns[_HELPERS] = sys.modules[__name__]
    return ns


def exec_program(code: str, ns: dict, filename: str = "<generated_model>") -> dict:
    """exec() a design program in ``ns`` with its boolean loops batched (helpers installed); returns ns"""
    install(ns)
    exec(compile_program(code, filename), ns, ns)
    return ns


def run_path(path: str, run_name: str = "__main__") -> dict:
    """runpy.run_path(path, run_name) for a design program file, its boolean loops batched"""
    import sys
    from pathlib import Path
    code = Path(path).read_text()
    import os                                        # (STUDIO_PROGRAM_FILE: the viewer runs a copy; __file__ is the original)
    ns = {"__name__": run_name, "__file__": os.environ.get("STUDIO_PROGRAM_FILE") or str(path), "__builtins__": __builtins__, "__package__": None,
          "__spec__": None, "__cached__": None, "__doc__": None, "__loader__": None}
    argv0 = sys.argv[0] if sys.argv else None
    try:
        if sys.argv:
            sys.argv[0] = str(path)                  # (as runpy sets it)
        return exec_program(code, ns, str(path))
    finally:
        if argv0 is not None:
            sys.argv[0] = argv0
