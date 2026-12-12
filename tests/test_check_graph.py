"""The check engine as a dependency graph (occ_services/check_graph.py): the same answers as the old loop, replayed
from the store when nothing a check reads has changed, re-run when anything it reads has."""
import json
import os
import sys

import pytest

# macOS: the harness does not fork once manifold3d is loaded (kinematics.fork_safe: a forked child that touches its
# TBB pool is killed), so forked workers, their watchdogs and warm sessions run in-process there
needs_fork = pytest.mark.skipif(sys.platform == "darwin", reason="macOS: no fork once manifold3d is loaded (kinematics.fork_safe); forked workers, watchdogs and warm sessions run in-process")

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "occ_services"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import check_graph  # noqa: E402
import occ_runner  # noqa: E402

PROG = '''
from build123d import *
LIFT = 0.0
base = Box(60, 40, 6, align=(Align.CENTER, Align.CENTER, Align.MIN))
post = Pos(20, 0, 6) * Box(8, 8, 30, align=(Align.CENTER, Align.CENTER, Align.MIN))
arm = Pos(-10, 0, 20 + LIFT) * Box(30, 6, 4)
lid = Pos(0, 0, 50) * Box(10, 10, 2)
parts = {"base": base, "post": post, "arm": arm, "lid": lid}
JOINS = [("base", "post"), ("post", "arm")]
JOINTS = [{"name": "swing", "moving": "arm", "axis": ((20, 0, 20), (0, 0, 1)), "range": (-20, 20), "steps": 4}]
MOTION = {"param": "LIFT", "range": [0, 4], "steps": 2, "unit": "mm"}
TORQUE_LIMIT = {"LIFT": 5.0}
COLORS = {"lid": "#d04010"}
'''


def _job(tmp_path, code, **kw):
    return {"code": code, "out_dir": str(tmp_path / "out"), "deflection": 0.1, "feature_audit": False,
            "screw_access": False, "structure": False, "joint_budget_s": 15, "check_store": str(tmp_path / "store"),
            "check_jobs": 3, **kw}


def test_every_read_has_a_writer():
    base = {"mass", "parts"}                                    # what run_job has written before the checks
    for i, n in enumerate(check_graph.NODES):
        earlier = {k for m in check_graph.NODES[:i] for k in m.writes} | base
        assert set(n.reads) <= earlier, (n.name, set(n.reads) - earlier)
        assert n.step is not None or hasattr(occ_runner, f"_step_{n.name}"), n.name
    steps = {f.__name__[len("_step_"):] for f in occ_runner._CHECK_STEPS}
    covered = set(check_graph.BY_NAME) | {(n.step or "")[len("_step_"):] for n in check_graph.NODES}
    assert steps - {"mirror_subset", "mirror_restore"} <= covered, "a step with no node"


def test_stable_hash():
    from build123d import Box, Pos
    h = check_graph.stable_hash
    assert h({"a": [1, 2.5, "x"], "b": None}) == h({"b": None, "a": [1, 2.5, "x"]})
    assert h({"a": [1, 2.5]}) != h({"a": [1, 2.50001]})
    assert h(Box(10, 10, 10)) == h(Box(10, 10, 10))              # geometry, not identity
    assert h(Box(10, 10, 10)) != h(Pos(0.01, 0, 0) * Box(10, 10, 10))
    prog = {}                                                   # functions as a program declares them
    exec(compile("f1 = lambda x: x + 1\nf2 = lambda x: x + 2\n", "<generated_model>", "exec"), prog, prog)
    assert h(prog["f1"]) != h(prog["f2"])


def test_code_key():
    k = check_graph.code_key
    a = "X = 1\nCOLORS = {'a': '#fff'}\nparts = {'a': X}\n"
    assert k(a) == k(a.replace("#fff", "#000") + "# comment\n")     # an unread literal declaration, a comment
    assert k(a) != k(a.replace("X = 1", "X = 2"))                       # a value the program reads
    s = "SPRINGS = {'k': 1}\nparts = {}\n"
    assert k(s) != k(s.replace("1}", "2}"))                             # a pose's run reads SPRINGS
    d = "Y = 1\nparts = {'a': globals()['Y']}\n"
    assert k(d) != k(d.replace("Y = 1", "Y = 2"))                       # dynamic access: keyed by everything


def test_graph_matches_loop_then_replays_then_reruns_only_what_changed(tmp_path):
    os.makedirs(tmp_path / "out", exist_ok=True)
    r1 = occ_runner.run_job(_job(tmp_path, PROG, check_graph="verify", events_path=str(tmp_path / "ev.jsonl")))
    assert r1["ok"], r1.get("traceback")
    assert r1["check_graph"]["verify"] == [], r1["check_graph"]["verify"]       # the graph = the old loop, key by key
    assert not r1["check_graph"].get("undeclared"), r1["check_graph"]["undeclared"]
    assert r1.get("motion") and r1.get("joints") and r1.get("interference") is not None
    ev = [json.loads(ln) for ln in open(tmp_path / "ev.jsonl")]
    ev = [e for e in ev if e.get("event") in ("graph", "prelim", "check", "graph_done")]
    assert ev[0]["event"] == "graph" and ev[-1]["event"] == "graph_done"
    assert {e["step"] for e in ev if e["event"] == "check"} == set(check_graph.BY_NAME)
    pre = [e for e in ev if e["event"] == "prelim" and e["check"] == "floating"]
    assert pre and "lid" in pre[0]["parts"] and "lid" in (r1.get("floating_parts") or [])   # the coarse answer first
    assert ev.index(pre[0]) < next(i for i, e in enumerate(ev) if e.get("step") == "floating")
    partial = {}                                                # the deltas add up to the final result
    for e in ev:
        if e["event"] == "check":
            partial.update(e["result"])
    for k in ("motion", "joints", "interference", "function"):
        assert json.dumps(partial.get(k), sort_keys=True) == json.dumps(r1.get(k), sort_keys=True, default=str), k

    r2 = occ_runner.run_job(_job(tmp_path, PROG, check_graph="1"))           # nothing changed: every answer stored
    assert set(r2["check_graph"]["ran"]) <= {"pcbs"}, r2["check_graph"]["ran"]
    for k in ("motion", "joints", "interference", "floating_parts", "function", "motion_load"):
        assert json.dumps(r2.get(k), sort_keys=True, default=str) == json.dumps(r1.get(k), sort_keys=True, default=str), k

    # a declaration only MOTION's load check reads: only that check runs again, not the poses, not the geometry checks
    r3 = occ_runner.run_job(_job(tmp_path, PROG.replace('{"LIFT": 5.0}', '{"LIFT": 6.0}'), check_graph="1"))
    ran = set(r3["check_graph"]["ran"])
    assert "motion_post" in ran and not ran & {"motion", "interference", "floating", "joints", "mesh"}, ran
    assert [r.get("limit") for r in r3["motion_load"]] == [6.0] * len(r3["motion_load"]) and r3["motion_load"]
    assert r3["motion"] == r1["motion"]

    # a colour and a comment: only the node that reports COLORS runs again (MOTION is keyed by the program's syntax
    # tree less the literal declarations it never reads)
    r5 = occ_runner.run_job(_job(tmp_path, PROG.replace("#d04010", "#2060c0") + "# a note\n", check_graph="1"))
    assert set(r5["check_graph"]["ran"]) <= {"pcbs", "declared"}, r5["check_graph"]["ran"]
    assert r5["colors"] != r2["colors"]

    # one part moved: every check that sees that part runs again, and the answers are the old loop's
    moved = PROG.replace("Pos(0, 0, 50) * Box(10, 10, 2)", "Pos(0, 0, 51) * Box(10, 10, 2)")
    r4 = occ_runner.run_job(_job(tmp_path, moved, check_graph="verify"))
    assert r4["check_graph"]["verify"] == []
    assert {"interference", "floating", "joints"} <= set(r4["check_graph"]["ran"])


def test_a_node_that_writes_files_is_replayed_with_its_files(tmp_path, monkeypatch):
    calls = []

    def fake_pcbs(c):                                           # a board check that plots into the round's folder
        calls.append(1)
        c.result["pcbs"] = {"main": {"problems": [], "nets": 3}}
        with open(os.path.join(c.job["out_dir"], "pcb_main.png"), "wb") as f:
            f.write(b"plot-bytes")
    monkeypatch.setattr(occ_runner, "_step_pcbs", fake_pcbs)
    code = "from build123d import *\nparts = {'a': Box(10, 10, 10), 'b': Pos(10, 0, 0) * Box(10, 10, 10)}\n"
    outs = []
    for i in range(2):
        out = tmp_path / f"out{i}"                              # each round in its own folder, as the viewer does
        os.makedirs(out)
        r = occ_runner.run_job({**_job(tmp_path, code, check_graph="1", check_jobs=1), "out_dir": str(out)})
        outs.append(r)
        assert (out / "pcb_main.png").read_bytes() == b"plot-bytes"
    assert calls == [1] and "pcbs" in outs[1]["check_graph"]["cached"]
    assert outs[1]["pcbs"] == outs[0]["pcbs"]


@needs_fork
def test_a_stuck_worker_is_killed_and_its_node_runs_here(tmp_path, monkeypatch):
    main = os.getpid()

    def joints_that_hang_in_a_worker(c):                       # waits on a lock no thread will release
        if os.getpid() != main:
            import time
            time.sleep(3600)
        c.result["joints"] = [{"joint": "x", "ok": True}]
    monkeypatch.setattr(occ_runner, "_step_joints", joints_that_hang_in_a_worker)
    monkeypatch.setattr(check_graph, "STALL_S", 1.5)
    monkeypatch.setattr(check_graph, "HEAVY_S", 0.0)          # (every node to a worker)
    code = "from build123d import *\nparts = {'a': Box(10, 10, 10), 'b': Pos(10, 0, 0) * Box(10, 10, 10)}\n"
    r = occ_runner.run_job(_job(tmp_path, code, check_graph="1", check_store="0"))
    assert r["joints"] == [{"joint": "x", "ok": True}]
    assert "joints" in r["check_graph"]["stalled"]


def test_harness_modules_imported_lazily_do_not_move_fingerprints():
    """a check that imports a harness module only when it runs (cad_bench/reference/match.py) must not change the
    next round's fingerprints: which checks ran (or were replayed) is not part of the design"""
    before = check_graph.user_modules_hash()
    import importlib
    importlib.import_module("cad_bench.reference.match")
    importlib.import_module("fastmesh") if os.path.exists(os.path.join(os.path.dirname(check_graph.__file__),
                                                                         "fastmesh.py")) else None
    assert check_graph.user_modules_hash() == before
    assert not any("/occ_services/" in f or "/cad_bench/reference/" in f for f in check_graph._user_modules())


def test_raw_occ_values_hash_by_content():
    from build123d import Location
    h = check_graph.stable_hash
    assert h(Location((1, 2, 3)).wrapped) == h(Location((1, 2, 3)).wrapped)
    assert h(Location((1, 2, 3)).wrapped) != h(Location((1, 2, 4)).wrapped)


@needs_fork
def test_a_worker_that_dies_is_reported_not_checked(tmp_path, monkeypatch):
    main = os.getpid()

    def joints_that_crash_the_kernel(c):                       # a segfault in OCC, out of memory ...
        if os.getpid() != main:
            import signal
            os.kill(os.getpid(), signal.SIGSEGV)
        c.result["joints"] = []
    monkeypatch.setattr(occ_runner, "_step_joints", joints_that_crash_the_kernel)
    monkeypatch.setattr(check_graph, "HEAVY_S", 0.0)
    monkeypatch.delitem(sys.modules, "manifold3d", raising=False)   # (with it loaded, macOS runs a crashed node here)
    code = "from build123d import *\nparts = {'a': Box(10, 10, 10), 'b': Pos(10, 0, 0) * Box(10, 10, 10)}\n"
    r = occ_runner.run_job(_job(tmp_path, code, check_graph="1", check_store="0"))
    assert r["ok"]                                              # the build survives
    errs = [e for e in r.get("check_errors") or [] if e["check"] == "joints"]
    assert errs and "signal" in errs[0]["error"]                # and says the joint check was not done


@needs_fork
def test_a_node_that_runs_again_streams_its_previous_answer_first(tmp_path):
    ev = tmp_path / "ev.jsonl"
    occ_runner.run_job(_job(tmp_path, PROG, check_graph="1"))
    moved = PROG.replace("Pos(0, 0, 50) * Box(10, 10, 2)", "Pos(0, 0, 51) * Box(10, 10, 2)")
    occ_runner.run_job(_job(tmp_path, moved, check_graph="1", events_path=str(ev)))
    evs = [json.loads(ln) for ln in open(ev)]
    prev = [e for e in evs if e.get("event") == "previous"]
    assert any(e["step"] == "floating" for e in prev)
    i_prev = next(i for i, e in enumerate(evs) if e.get("event") == "previous" and e["step"] == "floating")
    i_new = next(i for i, e in enumerate(evs) if e.get("event") == "check" and e["step"] == "floating")
    assert i_prev < i_new


def test_without_fork_everything_runs_in_the_runner(tmp_path, monkeypatch):
    """Windows has no os.fork: the graph runs every node in this process, same answers"""
    monkeypatch.delattr(os, "fork")
    r = occ_runner.run_job(_job(tmp_path, PROG, check_graph="verify", check_store="0", check_jobs=None))
    assert r["ok"] and r["check_graph"]["verify"] == [] and r["check_graph"]["jobs"] == 1


def test_a_declared_function_is_keyed_by_the_program_helpers_it_calls():
    def run(src):
        ns = {"__name__": "x"}
        exec(compile(src, "<generated_model>", "exec"), ns, ns)
        return check_graph.stable_hash(ns["TENDONS"])
    a = "import math\ndef _path(p):\n    return [p, math.sqrt(2)]\ndef routes(pose):\n    return _path(pose)\nTENDONS = {'routes': routes, 'f': math.sqrt}\n"
    assert run(a) == run(a)
    assert run(a) != run(a.replace("math.sqrt(2)", "math.sqrt(3)"))     # only the helper changed


def test_process_plumbing_does_not_move_fingerprints(monkeypatch):
    before = check_graph.env_hash()
    monkeypatch.setenv("STUDIO_WARM_WORKER", "1")                     # (set by the warm runner in its workers)
    monkeypatch.setenv("STUDIO_WARM_INHERITED_MB", "62")
    assert check_graph.env_hash() == before
    monkeypatch.setenv("STUDIO_MOTION_BUDGET_S", "123")               # a real input still counts
    assert check_graph.env_hash() != before
    assert not check_graph._is_user_module(os.path.abspath(os.path.join(os.path.dirname(check_graph.__file__), "..",
                                                                        "utils", "clients.py")))


def test_a_second_identical_build_through_studio_replays_every_check(tmp_path):
    """the whole path agent_build, the viewer and the watch mode use (studio.build: the warm runner, its workers, the
    sandboxed runner): nothing in it may leak into the fingerprints (its env, the modules a worker has loaded)"""
    import asyncio
    from pathlib import Path
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
    from occ_services import studio
    flags = {"check_store": str(tmp_path / "store")}
    r1 = asyncio.run(studio.build(PROG, Path(tmp_path / "b1"), quick=True, flags=flags))
    r2 = asyncio.run(studio.build(PROG, Path(tmp_path / "b2"), quick=True, flags=flags))
    assert r1.get("ok") and r2.get("ok"), (r1.get("error"), r2.get("error"))
    assert set(r2["check_graph"]["ran"]) <= {"pcbs"}, (r2["check_graph"]["ran"], r2["check_graph"].get("not_stored"))
    for k in ("motion", "joints", "interference", "floating_parts"):
        assert json.dumps(r2.get(k), sort_keys=True, default=str) == json.dumps(r1.get(k), sort_keys=True, default=str)


def test_the_program_gets_its_file_in_every_run(tmp_path):
    """a job that names the program's file ("program_file", as agent_build and the viewer send it) runs the program
    with that ``__file__`` in the main run and in each MOTION pose: a SolidCraft program finds its design beside it
    (os.path.dirname(__file__)); without the key, as the benches send it, the name stays undefined"""
    prog = tmp_path / "pt.py"
    code = PROG.replace("parts = {", "import os\nHERE = os.path.dirname(__file__)\nOUTPUTS = {'here_len': float(len(HERE))}\n"
                        "REQUIRE = [{'output': 'here_len', 'min': 1, 'why': 'the program knows its folder'}]\nparts = {")
    prog.write_text(code)
    r = occ_runner.run_job(_job(tmp_path, code, program_file=str(prog)))
    assert r.get("ok"), r.get("traceback")
    rows = [row for row in r["require"] if row["output"] == "here_len"]
    assert rows and not rows[0].get("problems")
    assert len(rows[0]["values"]) >= 3                            # the modelled pose and MOTION's poses
    assert all(v == float(len(str(tmp_path))) for _, v in rows[0]["values"]), rows[0]["values"]
    r2 = occ_runner.run_job(_job(tmp_path, code))
    assert not r2.get("ok") and "__file__" in (r2.get("traceback") or r2.get("error") or "")


def test_a_forked_check_cannot_swallow_the_manifold_guard():
    """macOS: a forked check that reaches manifold3d is sent back to the runner, never answered wrongly by its own
    ``except Exception``"""
    import check_graph as G
    m = G._NoManifold("manifold3d")
    caught = None
    try:
        try:
            m.Manifold
        except Exception:                        # (what a check's own guard would do)
            caught = "swallowed"
    except G._ManifoldHere:
        caught = "sent back"
    assert caught == "sent back"
