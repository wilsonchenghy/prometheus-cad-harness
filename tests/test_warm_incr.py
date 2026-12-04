"""Warm runner (fork server), incremental cache and watch mode: same results as the cold path, isolation kept."""
import asyncio
import json
import os
import sys
import threading
import time
from pathlib import Path

import pytest

BACKEND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BACKEND / "occ_services"))
sys.path.insert(0, str(BACKEND))

pytest.importorskip("build123d")
pytest.importorskip("manifold3d")
# macOS: the harness does not fork once manifold3d is loaded (kinematics.fork_safe: a forked child that touches its
# TBB pool is killed), so forked workers, their watchdogs and warm sessions run in-process there
needs_fork = pytest.mark.skipif(sys.platform == "darwin", reason="macOS: no fork once manifold3d is loaded (kinematics.fork_safe); forked workers, watchdogs and warm sessions run in-process")

PROG = '''
from build123d import Box, Cylinder, Pos
W = 40.0
base = Box(W, 30, 6) - Pos(0, 0, 0) * Cylinder(4, 10)
post = Pos(0, 10, 13) * (Box(8, 8, 20) - Cylinder(2, 30))
parts = {"base": base, "post": post}
'''


@pytest.fixture(scope="module", autouse=True)
def _no_servers_left(tmp_path_factory):
    """after this module: no warm server or session holder of its tests is left (pytest keeps the last few temporary
    directories, so a server's 'my directory went' exit does not fire for them)"""
    yield
    try:
        import psutil
        base = str(tmp_path_factory.getbasetemp())
        for p in psutil.process_iter(["cmdline"]):
            cl = " ".join(p.info["cmdline"] or [])
            if "warm_runner.py" in cl and " serve " in cl and base in cl:
                p.kill()
    except Exception:
        pass


@pytest.fixture()
def env(tmp_path, monkeypatch):
    monkeypatch.setenv("STUDIO_WARM_DIR", str(tmp_path / "warm"))
    monkeypatch.setenv("PROMETHEUS_INCR_DIR", str(tmp_path / "incr"))
    monkeypatch.setenv("STUDIO_WARM_IDLE_S", "120")
    monkeypatch.setenv("STUDIO_WARM_START_WAIT_S", "60")     # (these tests are about the warm path: wait for it)
    monkeypatch.setenv("STUDIO_WARM_SESSION_IDLE_S", "60")    # (and a test's session holders go soon after it)
    import importlib
    import warm_runner
    import incr_cache
    importlib.reload(warm_runner)
    importlib.reload(incr_cache)
    yield tmp_path
    warm_runner.stop_all()


def _strip(x):
    if isinstance(x, dict):
        return {k: _strip(v) for k, v in x.items() if k not in ("timings", "check_seconds", "build_s", "incr_cache", "memo_redo", "check_graph", "motion_seconds", "reactive", "motion_memo", "mesh_cache", "part_jobs")}
    if isinstance(x, list):
        return [_strip(v) for v in x]
    return x


def _build(code, out, warm, incr):
    os.environ["STUDIO_WARM"] = "1" if warm else "0"
    os.environ["PROMETHEUS_INCR"] = "1" if incr else "0"
    from occ_services import studio
    return asyncio.run(studio.build(code, Path(out), quick=True))


def test_warm_and_incremental_builds_match_the_cold_build(env):
    cold = _build(PROG, env / "c", warm=False, incr=False)
    w1 = _build(PROG, env / "w1", warm=True, incr=True)          # fills the cache
    w2 = _build(PROG, env / "w2", warm=True, incr=True)          # reads it
    assert cold["ok"] and w1["ok"] and w2["ok"]
    assert _strip(cold) == _strip(w1) == _strip(w2)
    assert (w2.get("incr_cache") or {}).get("mesh_hits", 0) > 0


def test_warm_worker_keeps_limits_and_isolation(env):
    import warm_runner
    # a job's environment and cwd are its own; a crash (segfault) is reported as the signal, like a subprocess
    rc, so, se = warm_runner.run([sys.executable, "-c", "import os; print(os.environ['XX'], os.getcwd())"],
                                 cwd=str(env), env={**os.environ, "XX": "hello"})
    assert rc == 0 and so.decode().split() == ["hello", str(env)]
    rc, so, se = warm_runner.run([sys.executable, "-c", "import os, signal; os.kill(os.getpid(), signal.SIGSEGV)"])
    assert rc == -11
    t = time.time()
    with pytest.raises(TimeoutError):
        warm_runner.run([sys.executable, "-c", "while True: pass"], timeout=1.0)
    assert time.time() - t < 10
    # each worker's random generators are seeded afresh, as a new process's are
    draws = {warm_runner.run([sys.executable, "-c", "import random, numpy; print(random.random(), numpy.random.rand())"])[1]
             for _ in range(3)}
    assert len(draws) == 3
    # nothing a job does reaches the next one
    warm_runner.run([sys.executable, "-c", "import build123d; build123d.Box.__init__ = None"])
    rc, so, _ = warm_runner.run([sys.executable, "-c", "import build123d; print(build123d.Box(1, 1, 1).volume)"])
    assert rc == 0 and abs(float(so) - 1.0) < 1e-9


def test_watch_round_streams_geometry_before_checks(env):
    prog = env / "prog.py"
    prog.write_text(PROG)
    from cad_bench.watch import Watcher
    got = []
    w = Watcher(str(prog), str(env / "out"), tier="quick", render=False, on_event=got.append)
    th = threading.Thread(target=w.run, daemon=True)
    th.start()
    t0 = time.time()
    while not any(e["event"] == "done" for e in got) and time.time() - t0 < 300:
        time.sleep(0.1)
    prog.write_text(PROG.replace("W = 40.0", "W = 44.0"))         # an edit: a second round
    while sum(e["event"] == "done" for e in got) < 2 and time.time() - t0 < 600:
        time.sleep(0.1)
    w.cancel()
    evs = [e["event"] for e in got if e["round"] == 2]
    assert evs[0] == "round_start" and evs[-1] == "done"
    assert evs.index("geometry") < evs.index("check") < evs.index("checked") < evs.index("done")
    geo = next(e for e in got if e["round"] == 2 and e["event"] == "geometry")
    assert {p["name"] for p in geo["parts"]} == {"base", "post"} and all(Path(p["glb"]).exists() for p in geo["parts"])
    assert geo["changed"] == ["base"] and geo["removed"] == []      # the post did not change: no reload for it
    out = env / "out"
    assert os.readlink(out / "latest") == os.path.join("rounds", "2")
    s = json.loads((out / "summary.json").read_text())
    assert s["ok"] and abs(s["parts"][0]["bbox"][0] - 44.0) < 1e-6
    lines = [json.loads(ln) for ln in (out / "events.jsonl").read_text().splitlines()]
    assert [ln["event"] for ln in lines if ln["round"] == 2] == evs


def test_strong_key_tells_apart_moves_and_freeform_faces():
    import build123d as bd
    import incr_cache as ic
    a = bd.Box(10, 20, 30) - bd.Cylinder(3, 40)
    b = bd.Box(10, 20, 30) - bd.Cylinder(3, 40)
    assert ic.strong_key(a) == ic.strong_key(b)
    assert ic.strong_key(a) != ic.strong_key(b.moved(bd.Location((0, 0, 0.001))))
    assert ic.strong_key(a) != ic.strong_key(bd.Box(10, 20, 30) - bd.Cylinder(3.01, 40))


SELECT_PROG = '''
from build123d import *
with BuildPart() as p:
    Box(30, 20, 10)
    Cylinder(4, 30, mode=Mode.SUBTRACT)
    fillet(p.edges(Select.LAST), 1.0)
a = Box(10, 10, 10) - Cylinder(2, 20)
b = a.fillet(0.5, a.edges(Select.LAST))
parts = {"p": p.part, "b": Pos(40, 0, 0) * b}
'''


def test_a_program_that_reads_operation_history_gets_the_same_parts(env, monkeypatch):
    """a cached boolean has no record of how it was made: Select.LAST after a cache hit re-runs the program without
    the memo (memo_redo), and the parts come out as the cold build's"""
    monkeypatch.setenv("PROMETHEUS_INCR_MIN_S", "0")              # cache even these quick booleans
    import importlib
    import incr_cache
    importlib.reload(incr_cache)
    cold = _build(SELECT_PROG, env / "c", warm=False, incr=False)
    _build(SELECT_PROG, env / "w1", warm=True, incr=True)
    w2 = _build(SELECT_PROG, env / "w2", warm=True, incr=True)
    assert cold["ok"] and w2["ok"] and w2.get("memo_redo")
    assert _strip(cold) == _strip(w2)


CRASH_IN_WORKER = '''
import os, signal
from build123d import Box
if os.environ.get("STUDIO_WARM_WORKER"):
    os.kill(os.getpid(), signal.SIGSEGV)        # a kernel fault only the warm path would hit
parts = {"a": Box(10, 10, 10)}
'''


def test_a_warm_build_that_crashes_is_run_again_cold(env):
    r = _build(CRASH_IN_WORKER, env / "x", warm=True, incr=True)
    assert r["ok"] and r.get("warm_fallback")


SLOW_PROG = '''
import time
from build123d import Box
W = 10.0
time.sleep(8.0 if W == 10.0 else 0.0)            # a long round, so a save lands in the middle of it
parts = {"a": Box(W, 10, 10)}
'''


def test_watch_a_save_during_a_round_cancels_it_and_a_broken_program_reports(env):
    prog = env / "prog.py"
    prog.write_text(SLOW_PROG)
    from cad_bench.watch import Watcher
    got = []
    w = Watcher(str(prog), str(env / "out"), tier="quick", render=False, on_event=got.append)
    th = threading.Thread(target=w.run, daemon=True)
    th.start()
    t0 = time.time()
    while not any(e["event"] == "round_start" for e in got) and time.time() - t0 < 60:
        time.sleep(0.05)
    time.sleep(3.0)                                               # round 1 is in its program (sleeping)
    prog.write_text(SLOW_PROG.replace("W = 10.0", "W = 12.0"))    # the save: round 1 is cancelled, round 2 runs
    while not any(e["event"] == "done" for e in got) and time.time() - t0 < 300:
        time.sleep(0.1)
    prog.write_text("raise ValueError('a broken edit')\n")       # round 3: the program fails
    while not any(e["event"] == "done" and e["round"] == 3 for e in got) and time.time() - t0 < 420:
        time.sleep(0.1)
    w.cancel()
    ev = [(e["round"], e["event"]) for e in got]
    assert (1, "cancelled") in ev and (1, "done") not in ev
    done2 = next(e for e in got if e["round"] == 2 and e["event"] == "done")
    assert done2["ok"] and done2["seconds"] < 60
    done3 = next(e for e in got if e["round"] == 3 and e["event"] == "done")
    assert not done3["ok"] and done3["exit"] == 1
    assert os.readlink(env / "out" / "latest") == os.path.join("rounds", "3")


REACTIVE_PROG = """
from build123d import Box, Pos, Cylinder
import pcad
W = 40.0
H = 10.0
def body():
    return Box(W, 30, H)
a = body()
L = [a]
a2 = a
a.move(Pos(1, 0, 0))
parts = {}
parts["a"] = a
X = 5
def f():
    return X
X = 7
y = f()
cnt = []
def add(n):
    cnt.append(n)
add(1)
add(2)
z = len(cnt)
pcad.FILLET_LOG.append({"note": "logged", "w": W})
tmp = 3
del tmp
hole = Pos(0, 0, 0) * Cylinder(3, 40)
parts["b"] = Pos(0, 50, 0) * Box(10, 10, H) - hole
"""


def _observe(ns):
    import pcad
    a = ns["a"]
    return {"vol": round(a.volume, 6), "pos": tuple(round(c, 6) for c in a.location.position),
            "alias": ns["L"][0] is a and ns["a2"] is a and ns["parts"]["a"] is a, "y": ns["y"], "z": ns["z"],
            "cnt": list(ns["cnt"]), "tmp": "tmp" in ns, "bvol": round(ns["parts"]["b"].volume, 6),
            "log": [dict(e) for e in pcad.FILLET_LOG]}


def test_reactive_reruns_only_what_changed_and_matches_a_full_run():
    import reactive
    import pcad
    from cad_bench.reactive_bench import apply
    R = reactive.Reactive()
    edits = [None, None, ("W", "41.0"), None, ("H", "12.0"), ("X", "8"), None]
    for e in edits:
        code = REACTIVE_PROG if e is None else apply(REACTIVE_PROG, *e)
        if e and e[0] == "X":                            # the second assignment (the one f() reads)
            code = REACTIVE_PROG.replace("X = 7", "X = 8")
        pcad.FILLET_LOG.clear()
        ns = R.namespace({"__name__": "__main__"})
        st = R.run(code, ns)
        got = _observe(ns)
        pcad.FILLET_LOG.clear()
        g = {"__name__": "__main__"}
        exec(compile(code, "<generated_model>", "exec"), g, g)
        assert got == _observe(g), (e, got, _observe(g))
        assert st.get("fallback") is None
    st = R.run(REACTIVE_PROG, R.namespace({"__name__": "__main__"}))
    assert st["ran"] < st["statements"] / 3          # unchanged: only what an in-place move touched (a.move())
    R2 = reactive.Reactive()
    for _ in range(2):
        st = R2.run(PROG, R2.namespace({"__name__": "__main__"}))
    assert st["ran"] == 0                                                            # (no such move: nothing)
    st = R.run(REACTIVE_PROG.replace("X = 7", "X = 9"), R.namespace({"__name__": "__main__"}))
    assert 0 < st["ran"] < st["statements"] / 2                                       # an edit: what reads it
    bad = "import pcad\npcad.SOMETHING = 1\nx = 2\n"
    assert R.run(bad, R.namespace({"__name__": "__main__"}))["fallback"]                # module state: plain exec


@needs_fork
def test_session_builds_match_cold_builds_and_reuse_the_last_round(env, monkeypatch):
    edited = PROG.replace("post = Pos(0, 10, 13) * (Box(8, 8, 20)", "post = Pos(0, 10, 13) * (Box(9, 8, 20)")
    cold = _build(edited, env / "c", warm=False, incr=False)
    monkeypatch.setenv("STUDIO_WARM_SESSION", "test:prog")
    r1 = _build(PROG, env / "s1", warm=True, incr=True)
    r2 = _build(edited, env / "s2", warm=True, incr=True)
    assert r1["reactive"]["ran"] == r1["reactive"]["statements"]
    assert 0 < r2["reactive"]["ran"] < r2["reactive"]["statements"], r2["reactive"]
    assert _strip(r2) == _strip(cold)
    import warm_runner                                   # a round killed mid-build leaves the session as it was
    p = warm_runner.WarmProcess([sys.executable, "-c", "import time; time.sleep(30)"],
                                env={**os.environ})
    assert p.session
    p.kill()
    p.communicate(b"", timeout=20)
    r3 = _build(edited, env / "s3", warm=True, incr=True)
    assert r3["reactive"]["ran"] == 0, r3["reactive"]


def _helper_prog(d):
    (d / "helper_box.py").write_text("W = 20.0\n")
    prog = d / "prog_box.py"
    prog.write_text(f"import sys\nsys.path.insert(0, {str(d)!r})\nfrom build123d import Box\n"
                    "from helper_box import W\nH = 10.0\nparts = {'box': Box(W, 10, H)}\n")
    return prog


def test_reactive_sees_an_edit_to_a_helper_module_only(tmp_path):
    import reactive
    prog = _helper_prog(tmp_path)
    R = reactive.Reactive()
    run = lambda: R.run(prog.read_text(), R.namespace({"__name__": "__main__"}))
    run()
    assert R.ns["W"] == 20.0
    (tmp_path / "helper_box.py").write_text("W = 40.0\n")                 # only the helper
    run()
    assert R.ns["W"] == 40.0 and round(R.ns["parts"]["box"].volume) == 4000
    h = tmp_path / "helper_box.py"                                          # the same size and mtime: still seen
    st = os.stat(h)
    h.write_text("W = 30.0\n")
    os.utime(h, ns=(st.st_atime_ns, st.st_mtime_ns))
    run()
    assert R.ns["W"] == 30.0
    sys.modules.pop("helper_box", None)


def test_session_rounds_see_an_edit_to_a_helper_module_only(env, monkeypatch, tmp_path):
    prog = _helper_prog(tmp_path)
    monkeypatch.setenv("STUDIO_WARM_SESSION", f"quick:{prog}")
    _build(prog.read_text(), env / "s1", warm=True, incr=True)
    (tmp_path / "helper_box.py").write_text("W = 40.0\n")
    r2 = _build(prog.read_text(), env / "s2", warm=True, incr=True)
    monkeypatch.delenv("STUDIO_WARM_SESSION")
    cold = _build(prog.read_text(), env / "c", warm=False, incr=False)
    assert _strip(r2) == _strip(cold)
    import trimesh
    from cad_bench.watch import Watcher                                    # the look tier, through watch mode
    (tmp_path / "helper_box.py").write_text("W = 20.0\n")
    w = Watcher(str(prog), str(tmp_path / "wl"), tier="look", render=False)
    widths = []
    for wv in (20.0, 40.0):
        (tmp_path / "helper_box.py").write_text(f"W = {wv}\n")
        w.round()
        glb = tmp_path / "wl" / "latest" / "look.glb"
        widths.append(round(max(trimesh.load(str(glb), force="mesh").extents)))
    assert widths[1] == 2 * widths[0], widths


def test_reactive_after_inserted_lines_matches_a_full_run():
    import reactive
    import pcad
    R = reactive.Reactive()
    for code in (REACTIVE_PROG, "# a comment\n\nQ = 1\n" + REACTIVE_PROG, REACTIVE_PROG):
        pcad.FILLET_LOG.clear()
        st = R.run(code, R.namespace({"__name__": "__main__"}))
        got = _observe(R.ns) | {"f_line": R.ns["f"].__code__.co_firstlineno}
        pcad.FILLET_LOG.clear()
        g = {"__name__": "__main__"}
        exec(compile(code, "<generated_model>", "exec"), g, g)
        assert got == _observe(g) | {"f_line": g["f"].__code__.co_firstlineno}
    assert st["ran"] < st["statements"] / 3                                 # moved back: reused, not re-run


def test_reactive_never_restores_a_consumed_iterator():
    import reactive
    prog = "pts = [1, 2, 3]\nit = iter(pts)\na = next(it)\nb = next(it)\n"
    R = reactive.Reactive()
    for code in (prog, prog.replace("b = next(it)", "b = next(it) + 0"), prog):   # (a re-run after the iterator)
        R.run(code, R.namespace({"__name__": "__main__"}))
        assert (R.ns["a"], R.ns["b"]) == (1, 2)


BACKDATE_PROG = """
from build123d import Box, Pos, Cylinder
A = 10.0
B = 5.0
foot = None
body = None
for k in range(2):
    foot = Pos(k * 30, 0, 0) * Cylinder(B, 4)
    piece = Pos(k * 30, 0, 10) * Box(A, A, A)
    body = piece if body is None else body + piece
held = [body]
shell = body - Pos(0, 0, 10) * Box(A / 2, A / 2, 2 * A)
parts = {"shell": shell, "foot": foot, "held": held[0]}
"""


def test_reactive_backdates_an_unchanged_value_and_matches_a_full_run():
    import reactive
    R = reactive.Reactive()
    obs = lambda ns: (round(ns["shell"].volume, 6), round(ns["foot"].volume, 6), ns["held"][0] is ns["body"])
    for code in (BACKDATE_PROG, BACKDATE_PROG.replace("B = 5.0", "B = 6.0"), BACKDATE_PROG):
        st = R.run(code, R.namespace({"__name__": "__main__"}))
        g = {"__name__": "__main__"}
        exec(compile(code, "<generated_model>", "exec"), g, g)
        assert obs(R.ns) == obs(g)
        if code != BACKDATE_PROG:                        # the loop re-ran for the foot; its body came out the same,
            why = dict(st["why"])                        # so what is built from it was reused
            assert not any("body" in w for w in why.values()), why


def test_rss_guard_kills_over_the_cap_per_process_only():
    import memguard
    killed = []
    g = memguard.Guard(1, 100, lambda: killed.append(1), reader=lambda pid: {1: 60, 2: 60}, interval=0.01)
    time.sleep(0.2)                                      # the sum is over the cap, no process is: a fork's shared
    g.stop()                                             # pages counted twice must not kill a good build
    assert not killed and g.tripped is None and g.message() == b""
    g = memguard.Guard(1, 100, lambda: killed.append(1), reader=lambda pid: {1: 60, 2: 150}, interval=0.01)
    time.sleep(0.2)
    assert killed and g.tripped == 150 and b"MemoryError" in g.message()


def test_a_build_over_its_cap_is_stopped_with_the_memory_message(env, monkeypatch):
    import memguard
    from occ_services import memguard as mg2
    monkeypatch.setenv("STUDIO_RSS_GUARD", "1")
    slow = "import time\ntime.sleep(20)\nfrom build123d import Box\nparts = {'a': Box(1, 1, 1)}\n"
    for m in (memguard, mg2):                            # (the module as the server and the client import it)
        monkeypatch.setattr(m, "tree_rss", lambda pid: {pid: 64 * 1024 ** 3})
    for warm in (True, False):
        r = _build(slow, env / f"g{warm}", warm=warm, incr=warm)
        assert not r.get("ok") and "ran out of memory" in r["error"], r
        assert not r.get("warm_fallback")
    assert not memguard.enabled() or os.environ.get("STUDIO_RSS_GUARD") == "1"


BUILDER_PROG = """
from build123d import BuildPart, Box, Cylinder, fillet, Axis, Mode
R = 2.0
with BuildPart() as bp:
    Box(20, 20, 10)
    Cylinder(4, 10, mode=Mode.SUBTRACT)
    fillet(bp.edges().filter_by(Axis.Z), R)
H = 3.0
with BuildPart() as top:
    Box(5, 5, H)
parts = {"base": bp.part, "top": top.part}
"""


def test_reactive_reuses_builder_mode_blocks():
    import reactive
    R = reactive.Reactive()
    for code in (BUILDER_PROG, BUILDER_PROG.replace("H = 3.0", "H = 4.0")):
        st = R.run(code, R.namespace({"__name__": "__main__"}))
        g = {"__name__": "__main__"}
        exec(compile(code, "<generated_model>", "exec"), g, g)
        for n in ("base", "top"):
            assert round(R.ns["parts"][n].volume, 6) == round(g["parts"][n].volume, 6)
    assert st["ran"] <= 3, st                            # the H edit: its line, the top block, parts


MOTION_PROG = """
from build123d import Box, Cylinder, Pos, Rot
ANGLE = 0.0
base = Box(60, 40, 6) - Pos(20, 0, 0) * Cylinder(3, 10)
post = Pos(-20, 0, 13) * Box(8, 8, 20)
arm = Pos(0, 0, 30) * Rot(0, 0, ANGLE) * Box(40, 6, 4)
parts = {"base": base, "post": post, "arm": arm}
JOINTS = {"swing": {"parent": "post", "child": "arm", "type": "revolute", "axis": (0, 0, 1), "origin": (0, 0, 30),
                    "range": [-40, 40]}}
MOTION = {"param": "ANGLE", "range": [-30.0, 30.0], "steps": 4}
"""


def test_reactive_motion_poses_give_the_same_result(env, monkeypatch):
    got = []
    for flag in ("0", "1"):
        monkeypatch.setenv("PROMETHEUS_REACTIVE_MOTION", flag)
        monkeypatch.setenv("PROMETHEUS_CHECK_STORE", "0")
        got.append(_build(MOTION_PROG, env / f"m{flag}", warm=True, incr=True))
    assert got[0].get("motion_seconds") and got[1].get("motion_seconds")         # (the poses ran)
    assert _strip(got[0]) == _strip(got[1])


def test_a_fresh_home_never_waits_for_the_warm_server(tmp_path):
    """a new user (empty ~/.cache/prometheus): the first round runs cold at once while the server starts in the
    background, and is never held by the server's start (nor by one that does not come up)"""
    import subprocess
    home = tmp_path / "home"
    home.mkdir()
    env = {k: v for k, v in os.environ.items() if not k.startswith(("STUDIO_", "PROMETHEUS_"))}
    env["HOME"] = str(home)
    prog = BACKEND / "cad_bench" / "projects" / "glass_bottle.py"
    for broken in (False, True):
        if broken:                                       # a server that cannot start: its python dies at once
            env["STUDIO_WARM_DIR"] = str(tmp_path / "nowarm")
            (tmp_path / "nowarm").write_text("not a directory")
        t = time.time()
        p = subprocess.run([sys.executable, "-m", "cad_bench.agent_build", str(prog), str(tmp_path / f"o{broken}"),
                            "--no-render"], cwd=str(BACKEND), env=env, capture_output=True, timeout=600)
        wall = time.time() - t
        out = json.loads(p.stdout.decode())
        work = sum(v for v in (out.get("timings") or {}).values() if isinstance(v, (int, float)))
        assert out.get("ok"), p.stderr.decode()[-2000:]
        assert wall < work + 15, (wall, out.get("timings"))
    subprocess.run([sys.executable, str(BACKEND / "occ_services" / "warm_runner.py"), "stop"],
                   env={**env, "STUDIO_WARM_DIR": str(home / ".cache" / "prometheus" / "warm")}, timeout=60)


@needs_fork
def test_a_long_home_still_gets_a_warm_server(tmp_path, monkeypatch):
    """the sockets live at a short path whatever HOME is (AF_UNIX paths: ~104-108 bytes)"""
    home = tmp_path / ("h" * 60) / ("o" * 60) / "me"
    home.mkdir(parents=True)
    assert len(str(home)) > 120
    monkeypatch.setenv("HOME", str(home))
    monkeypatch.delenv("STUDIO_WARM_DIR", raising=False)
    monkeypatch.setenv("STUDIO_WARM_START_WAIT_S", "60")
    import importlib
    import warm_runner
    importlib.reload(warm_runner)
    try:
        sp = warm_runner.ensure_server()
        assert sp is not None and len(str(sp)) > 120 and len(warm_runner._addr(sp)) <= 100
        rc, so, se = warm_runner.run([sys.executable, "-c", "print('warm')"], b"", env={**os.environ})
        assert rc == 0 and so.strip() == b"warm", se
        monkeypatch.setenv("STUDIO_WARM_SESSION", "test:long-home")
        r = _build(PROG, tmp_path / "o1", warm=True, incr=True)
        r2 = _build(PROG, tmp_path / "o2", warm=True, incr=True)
        assert r.get("reactive") and r2["reactive"]["ran"] == 0         # (a session holder there too)
    finally:
        warm_runner.stop_all()


def test_step_assembly_disk_memo_returns_the_same_shape_when_it_fills(tmp_path, monkeypatch):
    import importlib
    import step_assembly
    import incr_cache
    from build123d import Box, Cylinder, Pos
    monkeypatch.setattr(step_assembly, "CACHE", tmp_path)
    made = []

    def build():
        made.append(Box(20, 20, 20) - Pos(3.1, 1.7, 0) * Cylinder(4.3, 30))
        return made[-1]
    keys = []
    for i in range(3):
        step_assembly._MEMO.clear()                      # (each run a fresh process: the disk tier only)
        sh = step_assembly.memo(("memo-test", 1), build, disk=True)
        if i == 0:                                       # the filling run hands back the shape as read from disk
            assert sh is not made[0] and not sh.wrapped.IsSame(made[0].wrapped)
        keys.append(incr_cache.strong_key(sh))
    assert len(made) == 1 and keys[0] == keys[1] == keys[2]


def test_cancelling_a_build_stops_its_process(env):
    """a caller that gives up on studio.build (a newer edit, a client gone) stops the job at once, warm and cold"""
    from occ_services import studio
    for warm in (True, False):
        os.environ["STUDIO_WARM"] = "1" if warm else "0"
        out = env / f"cancel{warm}"
        out.mkdir()
        mark = out / "finished"
        slow = f"import time\ntime.sleep(8)\nopen({str(mark)!r}, 'w').write('1')\n"

        async def go():
            t = asyncio.ensure_future(studio.build(slow, out, quick=True))
            await asyncio.sleep(3)
            t.cancel()
            try:
                await t
            except asyncio.CancelledError:
                pass
        t0 = time.time()
        asyncio.run(go())
        assert time.time() - t0 < 8
        time.sleep(8)                                    # past when the program would have finished
        assert not mark.exists(), "the cancelled build ran on"


def test_a_shipped_blend_seed_is_used_on_a_miss_and_reads_as_the_users_own(tmp_path, monkeypatch):
    import gzip
    import json as _json
    import shutil
    import build123d
    import OCP
    import pcad
    import incr_cache
    from build123d import Box, Cylinder, Pos
    a, b = Box(30, 30, 10), Pos(0, 0, 10) * Cylinder(6, 12)
    monkeypatch.setenv("PROMETHEUS_CAD_CACHE", str(tmp_path / "first"))
    monkeypatch.setenv("PROMETHEUS_CAD_SEED", str(tmp_path / "none"))
    pcad._BLEND_CACHE.clear()
    pcad.blend_union(a, b, 2.0)                          # computed: fills the first user's cache
    seed = tmp_path / "seed"
    seed.mkdir()
    for f in (tmp_path / "first").glob("*/*.brep"):
        with open(f, "rb") as fi, gzip.open(seed / (f.stem + ".brep.gz"), "wb") as fo:
            shutil.copyfileobj(fi, fo)
    (seed / "manifest.json").write_text(_json.dumps({"versions": [build123d.__version__, OCP.__version__]}))
    keys = {}
    for who, src in (("own", "first"), ("seeded", "second")):
        monkeypatch.setenv("PROMETHEUS_CAD_CACHE", str(tmp_path / src))
        monkeypatch.setenv("PROMETHEUS_CAD_SEED", str(seed))
        pcad._BLEND_CACHE.clear()
        calls = []
        real = pcad._blend_union
        monkeypatch.setattr(pcad, "_blend_union", lambda *x, **k: calls.append(1) or real(*x, **k))
        keys[who] = incr_cache.strong_key(pcad.blend_union(a, b, 2.0))
        assert not calls, who                            # (a hit: nothing computed)
        monkeypatch.setattr(pcad, "_blend_union", real)
    assert keys["own"] == keys["seeded"]
    assert list((tmp_path / "second").glob("*/*.brep"))   # (copied into the new user's cache)


def test_a_job_that_leaves_a_child_holding_its_pipes_does_not_hold_the_caller(env):
    """the job has exited (its server reaped it): a process it left behind that still holds its stdout / stderr (a
    spawned pool worker) must not keep the caller waiting"""
    import warm_runner
    t = time.time()
    rc, so, se = warm_runner.run([sys.executable, "-c", "import subprocess; subprocess.Popen(['sleep', '25']); "
                                  "print('done', flush=True)"], b"", env={**os.environ})
    assert rc == 0 and b"done" in so
    assert time.time() - t < 12


def test_a_stale_holder_record_never_signals_another_process(env):
    """a session record whose holder died names a pid that may be someone else's now: stop_all must not signal it"""
    import subprocess
    import warm_runner
    bystander = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
    try:
        d = warm_runner._sock_dir()
        d.mkdir(parents=True, exist_ok=True)
        (d / "sdeadbeef_000000000000.json").write_text(json.dumps({"pid": bystander.pid, "sid": "x"}))
        assert not warm_runner._ours(bystander.pid)
        warm_runner.stop_all()
        time.sleep(0.5)
        assert bystander.poll() is None                  # (still running: not signalled)
    finally:
        bystander.kill()


def test_a_session_round_starts_the_programs_own_memo_empty_as_a_fresh_process_would():
    import reactive
    prog = ("import step_assembly\nfrom build123d import Box\nW = 10.0\n"
            "body = step_assembly.memo(('body',), lambda: Box(W, 5, 5))\nV = body.volume\n")
    R = reactive.Reactive()
    R.run(prog, R.namespace({"__name__": "__main__"}))
    R.run(prog.replace("W = 10.0", "W = 20.0"), R.namespace({"__name__": "__main__"}))
    assert round(R.ns["V"]) == 500                       # (as a cold build of the edited program: 20 x 5 x 5)


def _has_triangulation(shape) -> bool:
    from OCP.BRep import BRep_Tool
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    w = shape.wrapped if hasattr(shape, "wrapped") else shape
    e = TopExp_Explorer(w, TopAbs_FACE)
    while e.More():
        if BRep_Tool.Triangulation_s(TopoDS.Face(e.Current()), TopLoc_Location()) is not None:
            return True
        e.Next()
    return False


def test_cached_shapes_carry_no_triangulation(env, monkeypatch):
    """OCC keeps the mesh a face was last given and later meshing reuses it: a shape stored with one (a check's coarse
    mesh) and replayed into another build changed that build's meshes (the dog's cam mount failed its collision mesh).
    Every shape cache writes the geometry alone: the incremental cache, the blend cache, step_assembly.memo."""
    import importlib
    import build123d as bd
    import incr_cache
    import pcad
    import step_assembly
    monkeypatch.setenv("PROMETHEUS_CAD_CACHE", str(env / "blend"))
    monkeypatch.setenv("PROMETHEUS_CAD_SEED", str(env / "no_seed"))
    monkeypatch.setenv("PROMETHEUS_STEP_CACHE", str(env / "step"))
    importlib.reload(step_assembly)
    meshed = bd.Box(10, 20, 30) - bd.Cylinder(4, 40)
    meshed.tessellate(2.0, 1.0)                              # coarse, as a check would leave it
    assert _has_triangulation(meshed)

    incr_cache.put_shape("bool", "k1", meshed.wrapped, "Solid")
    back = incr_cache.get_shape("bool", "k1")
    assert back is not None and not _has_triangulation(back)

    pcad._blend_disk_put(("test", 1), meshed, [])
    got = pcad._blend_disk_get(("test", 1))
    assert got is not None and not _has_triangulation(got[0])

    step_assembly._MEMO.clear()
    first = step_assembly.memo(("test", 1), lambda: meshed, disk=True)
    step_assembly._MEMO.clear()
    second = step_assembly.memo(("test", 1), lambda: meshed, disk=True)
    assert not _has_triangulation(first) and not _has_triangulation(second)
    assert _has_triangulation(meshed)                        # (writing leaves the program's own shape as it was)


def test_a_stuck_warm_job_is_stopped_and_the_build_runs_cold(env, monkeypatch):
    """a warm job whose processes use no CPU for STALL_S (a deadlock: a hexa racer's quick round waited 20 min with
    the CPUs idle) is killed with Stalled, and studio.build runs it again cold instead of hanging"""
    import warm_runner
    monkeypatch.setattr(warm_runner, "STALL_S", 3.0)
    t0 = time.time()
    with pytest.raises(warm_runner.Stalled):
        warm_runner.run([sys.executable, "-c", "import time; time.sleep(60)"])
    assert time.time() - t0 < 20
    rc, so, _ = warm_runner.run([sys.executable, "-c", "x = sum(i * i for i in range(30_000_000)); print('busy')"])
    assert rc == 0 and b"busy" in so                    # (a job that computes is never stopped)

    from occ_services import studio
    from occ_services import warm_runner as wr
    monkeypatch.setattr(wr, "STALL_S", 3.0)
    monkeypatch.setenv("STUDIO_WARM", "1")
    out = env / "stall"
    out.mkdir()
    prog = "import time\nfrom build123d import Box\ntime.sleep(6)\nresult = Box(10, 10, 10)\n"
    res = asyncio.run(studio.build(prog, out, quick=True))
    assert res.get("ok"), res.get("error")


def test_a_stuck_part_export_worker_is_redone_serially(monkeypatch):
    """the runner's forked part export: a worker that hangs (no CPU) is killed after PROMETHEUS_PART_STALL_S and its
    parts are done in the runner, so the results are complete and as the serial loop gives them"""
    import occ_runner
    monkeypatch.setenv("PROMETHEUS_PART_STALL_S", "2")
    parent = os.getpid()

    def fn(i):
        if i == 0 and os.getpid() != parent:
            time.sleep(600)
        return i * 2
    t0 = time.time()
    assert occ_runner._par_map(list(range(8)), fn, 4) == [i * 2 for i in range(8)]
    assert time.time() - t0 < 30


def test_the_pcb_board_cache_carries_no_triangulation(tmp_path, monkeypatch):
    """pcb.Board.parts' disk cache (pcb_solids) writes the geometry alone, as the other shape caches do"""
    pytest.importorskip("shapely")
    import build123d
    import pcb
    import vendor_parts
    monkeypatch.setattr(vendor_parts, "CACHE", tmp_path)

    class Meshed(build123d.Compound):                    # the board's shapes meshed before they are stored, as a
        def __init__(self, *a, **kw):                    # shared component model would be
            super().__init__(*a, **kw)
            try:
                self.tessellate(1.0, 1.0)
            except Exception:                            # (an empty compound)
                pass
    monkeypatch.setattr(build123d, "Compound", Meshed)
    try:
        pcb.footprint("Resistor_SMD:R_0603_1608Metric")
    except Exception as e:                               # (KiCad's footprint library, online)
        pytest.skip(f"KiCad footprints unavailable: {e}")
    b = pcb.Board("tri", [(0, 0), (40, 0), (40, 30), (0, 30)], copper_oz=1.0, clearance=0.2)
    b.place("R1", "Resistor_SMD:R_0603_1608Metric", (8, 8))
    b.place("R2", "Resistor_SMD:R_0603_1608Metric", (30, 20), side="B")
    b.net("A", [("R1", "1"), ("R1", "2")])
    b.track("A", "F", [(2, 2), (12, 2)], 0.5)             # (copper on both sides)
    b.track("A", "B", [(2, 28), (12, 28)], 0.5)
    b._route_key = "test"
    first = b.parts(0.0, models=False)
    assert any(_has_triangulation(s) for s in first.values())
    files = list((tmp_path / "pcb_solids").rglob("*.brep"))
    assert files and not any(_has_triangulation(build123d.import_brep(str(f))) for f in files)
    again = b.parts(0.0, models=False)                   # (read back from the cache)
    assert set(again) == set(first) and not any(_has_triangulation(s) for s in again.values())


def test_a_compound_built_from_another_s_children_leaves_it_whole():
    """build123d's Compound(children=...) took each child out of the Compound it was in. Under the statement cache a
    MOTION pose got the modelled pose's child objects back and emptied its part (the dog's 4-header hdr_bus became
    one header: 9 false 0 mm near misses). incr_cache.keep_compounds_whole gives such a child as a copy."""
    bd = pytest.importorskip("build123d")
    import incr_cache
    incr_cache.keep_compounds_whole()
    a, b, c = bd.Box(1, 1, 1), bd.Pos(3, 0, 0) * bd.Box(1, 1, 1), bd.Pos(6, 0, 0) * bd.Box(1, 1, 1)
    a.label = "hdr"
    first = bd.Compound(children=[a, b, c], label="hdr_bus")
    again = bd.Compound(children=[a, b, c], label="hdr_bus")          # a pose's program, the same child objects
    assert len(first.solids()) == 3 and len(again.solids()) == 3
    assert abs(first.volume - 3.0) < 1e-9 and a.parent is first
    assert [ch.label for ch in again.children][0] == "hdr" and again.children[1].location.position.X == 3.0
    nested = bd.Compound(children=[first])                            # an assembly of it keeps all of it
    assert len(nested.solids()) == 3 and len(first.solids()) == 3
