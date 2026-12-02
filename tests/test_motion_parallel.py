"""MOTION's poses in forked processes (kinematics.sweep_motions with jobs > 1) give what one process gives: the same
entries in the same order, the same budget cut, side data back in pose order, a crashed pose reported, not a hung or
killed build. Each case runs in a fresh interpreter: the fork needs OpenCascade's thread pool unstarted
(kinematics.make_fork_safe), and the pytest process has used it already."""

import json
import subprocess
import sys
from pathlib import Path

import pytest

BACKEND = Path(__file__).resolve().parents[1]
# macOS: the harness does not fork once manifold3d is loaded (kinematics.fork_safe: a forked child that touches its
# TBB pool is killed), so forked workers, their watchdogs and warm sessions run in-process there
needs_fork = pytest.mark.skipif(sys.platform == "darwin", reason="macOS: no fork once manifold3d is loaded (kinematics.fork_safe); forked workers, watchdogs and warm sessions run in-process")

SCRIPT = r'''
import json, os, sys, time
sys.path.insert(0, "occ_services")
import kinematics as K
assert K.make_fork_safe()
import build123d as bd
code = ("import build123d as bd\nH = 0.0\nA = 0.0\n"
        "parts = {'lid': bd.Pos(0, 0, 20 + H) * bd.Rot(0, 0, A) * bd.Box(100, 100, 10), "
        "'base': bd.Box(100, 100, 10) + bd.Pos(0, 0, 11) * bd.Box(2, 5, 6), "
        "'peg': bd.Pos(30, 0, 30 + H) * bd.Cylinder(3, 20)}\n"
        "if H < -5.5 and os.environ.get('CRASH_POSE'):\n    os.kill(os.getpid(), 11)\n"
        "if H < -3.5 and os.environ.get('SLOW_POSE'):\n    t = time.thread_time()\n    while time.thread_time() - t < 1.5: pass\n")
side = []
def run(src):
    ns = {"os": os, "time": time}
    exec(src, ns)
    side.append(round(ns["H"], 3))
    return list(ns["parts"].items())
base_ns = {"os": os, "time": time}
exec(code, base_ns)
base = list(base_ns["parts"].items())
ms = [{"param": "H", "range": [-6, 0], "steps": 6}, {"param": "A", "range": [0, 40], "steps": 4}]
def take():
    out = list(side); side.clear(); return out
if os.environ.get("FAIL_FORK"):                      # a machine out of processes: every fork fails
    def _no_fork():
        raise OSError(11, "Resource temporarily unavailable")
    os.fork = _no_fork
got = {}
for jobs in [int(j) for j in os.environ.get('JOBS', '1,3').split(',')]:
    seen = []
    r = K.sweep_motions(code, ms, run, bases=[(0.0, base), (0.0, base)], jobs=jobs,
                        budget_s=float(os.environ.get("BUDGET", 90)), side=(take, seen.extend))
    got[jobs] = {"entries": r, "side": seen}
print(json.dumps(got))
'''


def _run(env_extra=None):
    import os
    env = {**os.environ, **(env_extra or {})}
    p = subprocess.run([sys.executable, "-c", SCRIPT], cwd=BACKEND, capture_output=True, text=True, env=env,
                       timeout=300)
    assert p.returncode == 0, p.stderr[-2000:]
    return json.loads(p.stdout.strip().splitlines()[-1])


def test_forked_poses_match_one_process():
    got = _run()
    one, three = got["1"], got["3"]
    assert one["entries"] == three["entries"]
    assert [e["value"] for e in one["entries"]] == [-6, -5, -4, -3, -2, -1, 0, 0, 10, 20, 30, 40]
    assert not one["entries"][0]["ok"]                     # the lip is in the lid at H = -6
    assert one["side"] == three["side"] and one["side"]   # side data back in pose order


def test_forked_budget_cut_is_the_same():
    got = _run({"SLOW_POSE": "1", "BUDGET": "2"})          # H = -6, -5, -4 cost 1.5 CPU s each: cut after two
    one, three = got["1"], got["3"]
    assert [e.get("error", "")[:21] for e in one["entries"]] == [e.get("error", "")[:21] for e in three["entries"]]
    h = [e for e in three["entries"] if e["param"] == "H"]
    assert len(h) == 3 and "time budget exhausted" in h[-1]["error"]
    assert len([e for e in three["entries"] if e["param"] == "A"]) == 5     # the other motion has its own budget


@needs_fork
def test_forked_crash_is_reported():
    got = _run({"CRASH_POSE": "1", "JOBS": "3"})                      # H = -6 segfaults: one process would die with it
    three = got["3"]["entries"]
    assert "crashed" in three[0]["error"] and three[1]["value"] == -5 and "error" not in three[1]


RUNNER_PROG = """
import build123d as bd
LIFT = 0.0
base = bd.Box(80, 60, 6)
lid = bd.Pos(0, 0, 3 + 1.0 + 2 + LIFT) * bd.Box(70, 50, 4)
arm = bd.Pos(30, 0, 20 + LIFT) * bd.Box(6, 6, 30)
post = bd.Pos(30, 12, 18) * bd.Cylinder(3, 24)
parts = {"base": base, "lid": lid, "arm": arm, "post": post}
result = bd.Compound(children=list(parts.values()))
MOTION = [{"param": "LIFT", "range": [-4, 8], "steps": 4}]
"""


def _runner(out_dir, jobs, graph):
    import os
    job = {"code": RUNNER_PROG, "out_dir": str(out_dir), "deflection": 0.1, "cpu_seconds": 300, "motion_jobs": jobs,
           "mem_bytes": 0}
    env = {**os.environ, "PROMETHEUS_OCC_SANDBOX": "1", "PROMETHEUS_CHECK_GRAPH": graph, "PROMETHEUS_CHECK_STORE": "0"}
    p = subprocess.run([sys.executable, "occ_services/occ_runner.py"], cwd=BACKEND, input=json.dumps(job),
                       capture_output=True, text=True, timeout=300, env=env)
    res = json.loads(p.stdout[p.stdout.rfind("__OCC_RESULT__") + len("__OCC_RESULT__"):])
    assert res["ok"], res.get("traceback")
    for k in ("timings", "check_seconds", "motion_seconds", "motion_jobs", "mesh_cache", "model_step", "model_glb",
              "model_stl", "check_graph", "incr_cache"):
        res.pop(k, None)
    return res


def test_runner_same_result_with_forked_motion(tmp_path):
    """The whole build result (every check's findings, their order, the MOTION entries) is the same with the poses in
    forked processes as in one process, under the check graph and under the old step loop."""
    outs = {name: _runner(tmp_path / name, jobs, graph)
            for name, jobs, graph in (("one", 1, "1"), ("forked", 3, "1"), ("forked_loop", 3, "0"))}
    assert outs["one"] == outs["forked"] == outs["forked_loop"]
    # (key order: the old loop's is the step order; the graph merges two keys of the looks checks, edge_breaks and
    #  sharp_share, in either order from run to run, forked poses or not: so the order is compared under the loop)
    one_loop = _runner(tmp_path / "one_loop", 1, "0")
    assert list(one_loop) == list(outs["forked_loop"]) and one_loop == outs["forked_loop"]
    assert any(not e.get("ok", True) for e in outs["one"]["motion"])


@needs_fork
def test_stall_watchdog_counts_a_workers_children():
    """check_graph's stall watchdog reads a worker's CPU: a MOTION worker waiting on its forked poses is busy through
    them, not stalled (it counted only the worker's own CPU, and killed a sweep whose poses ran over 30 s)."""
    import os
    import time
    sys.path.insert(0, str(BACKEND / "occ_services"))
    from check_graph import _cpu_ticks
    r, w = os.pipe()
    pid = os.fork()
    if pid == 0:                                         # the worker: one busy child, waited for
        os.close(r)
        kid = os.fork()
        if kid == 0:
            t = time.process_time()
            while time.process_time() - t < 1.0:
                pass
            os._exit(0)
        time.sleep(0.6)
        os.write(w, b"1")
        os.waitpid(kid, 0)
        time.sleep(1.0)
        os._exit(0)
    os.close(w)
    os.read(r, 1)
    mid = _cpu_ticks(pid)                                # the child is running: its ticks are the worker's
    time.sleep(1.2)
    end = _cpu_ticks(pid)                                # reaped: its ticks stay counted
    os.waitpid(pid, 0)
    tck = os.sysconf("SC_CLK_TCK")
    assert mid is not None and mid >= 0.3 * tck and end is not None and end >= 0.8 * tck


def test_forked_sweep_survives_no_fork():
    got = _run({"FAIL_FORK": "1"})                       # each pose then runs in the sweep's own process
    assert got["1"]["entries"] == got["3"]["entries"] and got["1"]["side"] == got["3"]["side"]


MEMO_PROG = """
import build123d as bd
LIFT = 0.0
base = bd.Box(80, 60, 6)
for i in range(6):
    base = base - bd.Pos(-30 + 12 * i, 0, 0) * bd.Cylinder(2, 10)          # booleans no pose changes
lid = bd.Box(70, 50, 4)
for i in range(4):
    lid = lid - bd.Pos(-20 + 12 * i, 10, 0) * bd.Cylinder(1.5, 10)
lid = bd.Pos(0, 0, 30 + LIFT) * lid                                       # the pose only places it
parts = {"base": base, "lid": lid}
result = bd.Compound(children=list(parts.values()))
MOTION = [{"param": "LIFT", "range": [0, 12], "steps": 4}]
"""


def test_motion_poses_reuse_the_memo_wherever_they_run(tmp_path):
    """A pose re-run answers the booleans no pose changes from the memo the modelled pose filled, in one process, in
    forked poses and in a check-graph worker (filled only when poses forked, a graph worker's poses ran them all)."""
    import os
    for name, jobs, graph in (("one_loop", 1, "0"), ("one_graph", 1, "1"), ("forked_graph", 3, "1"),
                              ("forked_loop", 3, "0")):
        job = {"code": MEMO_PROG, "out_dir": str(tmp_path / name), "deflection": 0.1, "cpu_seconds": 300,
               "motion_jobs": jobs, "mem_bytes": 0}
        env = {**os.environ, "PROMETHEUS_OCC_SANDBOX": "1", "PROMETHEUS_CHECK_GRAPH": graph, "PROMETHEUS_CHECK_STORE": "0",
               "PROMETHEUS_REACTIVE_MOTION": "0"}    # (the boolean memo itself: reactive poses skip the booleans)
        p = subprocess.run([sys.executable, "occ_services/occ_runner.py"], cwd=BACKEND, input=json.dumps(job),
                           capture_output=True, text=True, timeout=300, env=env)
        res = json.loads(p.stdout[p.stdout.rfind("__OCC_RESULT__") + len("__OCC_RESULT__"):])
        assert res["ok"], res.get("traceback")
        mm = res.get("motion_memo") or {}
        # 4 re-run poses x 10 booleans: at most the first pose's 10 run (one process without forks keeps the modelled
        # pose's booleans on the disk tier only, merge 5), never every pose's (40: the memo off in a graph worker)
        assert mm.get("hits", 0) >= 3 * 10 and mm.get("misses", 0) <= 12, (name, mm)
