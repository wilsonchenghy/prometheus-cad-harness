"""
Run the right tests, not all of them.

    python -m cad_bench.selftest                 # SMOKE: a few fast tests (install, a build, the checks, the viewer); ~1 min
    python -m cad_bench.selftest --changed       # the tests that can be affected by what you changed (vs origin/main),
                                                 #   plus the smoke set
    python -m cad_bench.selftest --changed HEAD~3     # ... against another base (a commit, branch or tag)
    python -m cad_bench.selftest --all           # the whole suite (~13 min on 4 cores): before merging to main
    python -m cad_bench.selftest --changed --list     # only print which test files would run, and why

Setting up or trying the harness needs none of this: `python -m cad_bench.doctor` checks the install. The full suite
is for someone changing the harness, before a merge.

How --changed picks tests: it reads every Python file in the repository and links a file to the files it imports (both
`occ_services.x` and the bare `x` the runner path allows) and to the files it names by path or module string
(`occ_runner.py`, `-m cad_bench.agent_build`, `projects/phone_stand.py`), so tests that reach code through a
subprocess are linked too. A test file is selected when any file it reaches, directly or through others, changed.
Changes it cannot attribute safely (requirements, conftest, pytest config, or more than half the harness) run the
whole suite.
"""

from __future__ import annotations

import argparse
import ast
import re
import subprocess
import sys
from collections import defaultdict, deque
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[1]
REPO = BACKEND                                          # (the repository root: tests/, cad_bench/, occ_services/)
TESTS = BACKEND / "tests"

# Fast tests that cover the path a user takes: the check plan, a look-tier build, booleans, the warm cache and the
# viewer's server. Keep the whole set near a minute (measured per test with --durations).
SMOKE = [
    "tests/test_check_plan.py",                 # which checks a design gets (0.6 s)
    "tests/test_agent_build_look.py",           # a real build, shaded (8 s)
    "tests/test_batchops.py",                   # booleans (1.4 s)
    "tests/test_pcad_booleans.py",              # the part library (0.1 s)
    "tests/test_cable_determinism.py",          # cables come out the same every run (2 s)
    "tests/test_check_graph.py",                # the check engine and its store (12 s)
    "tests/test_svg_raster.py",                 # drawings (0.1 s)
    "tests/test_prompt_cheatsheet.py",          # the app's prompt (0.3 s)
    "tests/test_studio_view.py::test_feedback_bundle_and_agent_pickup",   # the viewer: draw -> bundle -> agent (1.2 s)
    "tests/test_studio_view.py::test_start_page_lists_the_repository_designs",
]

# Changes to these run everything: they affect how every test runs.
RUN_ALL_IF = re.compile(r"(^|/)(requirements[^/]*\.txt|conftest\.py|pytest\.ini|setup\.cfg|pyproject\.toml)$")

_SKIP_DIRS = {"__pycache__", "node_modules", ".venv", "venv", "generations", "occ_artifacts", "results"}


def _py_files():
    for p in BACKEND.rglob("*.py"):
        if not _SKIP_DIRS.intersection(p.relative_to(BACKEND).parts):
            yield p


def _index(files):
    """module-name / file-name keys -> files, for resolving imports and string references."""
    by_mod, by_name = {}, defaultdict(set)
    for f in files:
        rel = f.relative_to(BACKEND).with_suffix("")
        parts = rel.parts
        by_mod[".".join(parts)] = f                         # occ_services.studio, cad_bench.agent_build
        if parts[0] in ("occ_services", "cad_bench", "utils") and len(parts) == 2:
            by_mod.setdefault(parts[1], f)                  # bare `import studio` (occ_services on sys.path)
        by_name[f.name].add(f)                              # 'occ_runner.py', 'phone_stand.py'
    return by_mod, by_name


_STR_PY = re.compile(r"([A-Za-z0-9_./-]+\.py)\b")
_STR_MOD = re.compile(r"-m\s+([A-Za-z_][\w.]*)|['\"]((?:occ_services|cad_bench)\.[\w.]+)['\"]")


def _deps(f: Path, by_mod, by_name):
    """the files one file reaches: its imports and the files / modules it names in strings."""
    out = set()
    try:
        src = f.read_text(encoding="utf-8", errors="replace")
        tree = ast.parse(src)
    except (SyntaxError, ValueError):
        return out
    for node in ast.walk(tree):
        names = []
        if isinstance(node, ast.Import):
            names = [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module and not node.level:
            names = [node.module] + [f"{node.module}.{a.name}" for a in node.names]
        elif isinstance(node, ast.ImportFrom) and node.level and node.module:
            names = [node.module]
        for n in names:
            while n:
                if n in by_mod:
                    out.add(by_mod[n])
                    break
                n = n.rpartition(".")[0]
    # Names in string literals (not comments or docstrings) are links only from the tests: a test runs a program by
    # path or a module by `-m` in a subprocess. In library code such strings are mostly prose and would link everything.
    if f.parent == TESTS:
        docs = {id(n.body[0].value) for n in ast.walk(tree)
                if isinstance(n, (ast.Module, ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)) and n.body
                and isinstance(n.body[0], ast.Expr) and isinstance(n.body[0].value, ast.Constant)}
        strings = [n.value for n in ast.walk(tree)
                   if isinstance(n, ast.Constant) and isinstance(n.value, str) and id(n) not in docs]
        for s in strings:
            for m in _STR_PY.finditer(s):                    # 'occ_runner.py', 'projects/phone_stand.py'
                path = m.group(1)
                cands = by_name.get(Path(path).name, ())
                hit = [c for c in cands if str(c).endswith(path.lstrip("./"))] or list(cands)
                if len(hit) <= 3:                            # an ambiguous common name (e.g. 'main.py') is not a link
                    out.update(hit)
            for m in _STR_MOD.finditer(s):                   # -m cad_bench.agent_build, "occ_services.x"
                n = m.group(1) or m.group(2)
                if n in by_mod:
                    out.add(by_mod[n])
    out.discard(f)
    return {d for d in out if d.parent != TESTS}             # nothing depends on a test file


def changed_files(base: str):
    """repo-relative paths changed against base, plus uncommitted and untracked changes."""
    def git(*a):
        r = subprocess.run(["git", *a], cwd=REPO, capture_output=True, text=True)
        return [l for l in r.stdout.splitlines() if l.strip()] if r.returncode == 0 else None
    mb = git("merge-base", base, "HEAD")
    if mb is None:
        raise SystemExit(f"selftest: cannot find base {base!r} (git fetch it, or pass another one)")
    files = set(git("diff", "--name-only", mb[0]) or [])                       # committed + working tree vs base
    files |= set(git("ls-files", "--others", "--exclude-standard") or [])      # new files
    return sorted(files)


def select(changed, verbose=False):
    """(test files to run, reason) for a list of repo-relative changed paths."""
    if any(RUN_ALL_IF.search(c) for c in changed):
        return None, "a requirements / pytest config file changed: the whole suite"
    files = list(_py_files())
    by_mod, by_name = _index(files)
    deps = {f: _deps(f, by_mod, by_name) for f in files}
    rev = defaultdict(set)
    for f, ds in deps.items():
        for d in ds:
            rev[d].add(f)
    changed_py = {REPO / c for c in changed if c.endswith(".py") and (REPO / c).is_file()
                  and (REPO / c).is_relative_to(BACKEND)}
    changed_data = [c for c in changed if not c.endswith(".py")]
    harness = [f for f in files if f.parent.name in ("occ_services", "cad_bench", "utils")]
    if harness and len(changed_py & set(harness)) > len(harness) / 2:
        return None, "more than half the harness changed: the whole suite"
    # everything that reaches a changed file, transitively
    hit, why = set(), {}
    q = deque(changed_py)
    seen = set(changed_py)
    while q:
        f = q.popleft()
        for g in rev.get(f, ()):
            if g not in seen:
                seen.add(g)
                why[g] = f
                q.append(g)
    for f in seen:
        if f.parent == TESTS and f.name.startswith("test_"):
            hit.add(f)
    # data files (JSON tables, footprints, seeds) under a package: the tests that reach that package's code
    for c in changed_data:
        pkg = (REPO / c).parent
        for f in files:
            if f.parent == TESTS and any(d.is_relative_to(pkg) for d in deps[f] | {f}):
                hit.add(f)
    whole = {str(f.relative_to(BACKEND)) for f in hit}
    tests = sorted(whole | {s for s in SMOKE if s.split("::")[0] not in whole})   # a whole file covers its smoke tests
    if verbose:
        for t in tests:
            f = BACKEND / t
            chain, g = [], f
            while g in why:
                g = why[g]
                chain.append(g.relative_to(BACKEND).as_posix())
            print(f"  {t}" + (f"  <- {' <- '.join(chain[::-1][:1] + chain[-1:])}" if chain else
                                  ("  (changed)" if f in changed_py else "  (smoke)")))
    return tests, f"{len(changed)} changed file(s): {len(tests)} test file(s)"


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m cad_bench.selftest", description=__doc__.split("\n\n")[0])
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--changed", nargs="?", const="origin/main", metavar="BASE",
                   help="the tests affected by changes against BASE (default origin/main), plus the smoke set")
    g.add_argument("--all", action="store_true", help="the whole suite")
    ap.add_argument("--list", action="store_true", help="print the selection and why; run nothing")
    ap.add_argument("pytest_args", nargs="*", help="passed on to pytest (after --)")
    a = ap.parse_args(argv)

    if a.all:
        tests, why = ["tests/"], "the whole suite"
    elif a.changed:
        ch = changed_files(a.changed)
        if not ch:
            tests, why = list(SMOKE), f"nothing changed against {a.changed}: the smoke set"
        else:
            tests, why = select(ch, verbose=a.list)
            if tests is None:
                tests = ["tests/"]
    else:
        tests, why = list(SMOKE), "the smoke set"
    print(f"selftest: {why}", file=sys.stderr)
    if a.list:
        if tests == ["tests/"] or not a.changed:
            print("\n".join(tests))
        return 0
    return subprocess.call([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", *tests, *a.pytest_args],
                           cwd=BACKEND)


if __name__ == "__main__":
    sys.exit(main())
