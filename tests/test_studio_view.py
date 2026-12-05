"""The browser viewer (cad_bench.studio_view): the feedback bundle the agent reads, the server's guards, the warm
geometry worker and a build streamed through it, parameters, agent_build --view's publish."""
import base64
import json
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

import pytest

BACKEND = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(BACKEND), str(BACKEND / "occ_services")]

from cad_bench import studio_view as sv  # noqa: E402

PNG = "data:image/png;base64," + base64.b64encode(
    bytes.fromhex("89504e470d0a1a0a0000000d4948445200000001000000010806000000"
                  "1f15c4890000000d4944415478da63f8cfc0f01f0005000201a1e0e3ed0000000049454e44ae426082")).decode()

PROG = '''from build123d import *
W = 30  # base width, mm
H = 8   # base height
base = Box(W, 20, H)
peg = Pos(0, 0, H / 2 + 5) * Cylinder(3, 10)
parts = {"base": base, "peg": peg}
COLORS = {"base": "#336699"}
PURCHASED = ["peg"]
result = Compound(children=list(parts.values()))
'''


def _bundle_body(**kw):
    b = {"text": "Make the peg thicker", "version": 1, "apply": "agent",
         "camera": {"position": [100, -100, 80], "target": [0, 0, 0], "up": [0, 0, 1], "fov": 35},
         "marks": [{"kind": "circle", "color": "#ff3b30", "points2d": [[0.4, 0.4], [0.6, 0.6]],
                    "parts": [{"name": "peg", "share": 0.8}, {"name": "base", "share": 0.2}],
                    "points3d": [[0, 0, 10], [1, 0, 12]], "center3d": [0.5, 0, 11]}],
         "pins": [{"part": "base", "point": [10, 0, 4], "normal": [0, 0, 1], "note": "chamfer this edge"}],
         "image_marked": PNG, "image_clean": PNG}
    b.update(kw)
    return b


def test_feedback_bundle_and_agent_pickup(tmp_path):
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    st = sv.Store(str(tmp_path / "out"), str(prog))
    b = st.save_feedback(_bundle_body())
    d = st.fb_dir / b["id"]
    assert b["id"] == "fb_0001" and (d / "marked.png").stat().st_size > 50 and (d / "clean.png").exists()
    saved = json.loads((d / "bundle.json").read_text())
    assert saved["status"] == "pending" and [p["name"] for p in saved["parts"]] == ["base", "peg"]  # pinned + marked first
    ins = saved["instruction"]
    assert "Make the peg thicker" in ins and "'peg' (80 %)" in ins and "Pin 1 on 'base' at (10, 0, 4)" in ins
    assert "chamfer this edge" in ins and str(d / "marked.png") in ins
    ev = [json.loads(x) for x in st.events.read_text().splitlines()]
    assert ev[-1]["kind"] == "feedback" and ev[-1]["id"] == "fb_0001"
    # the agent's side: next takes it once, done resolves it
    assert sv.next_feedback(str(st.out), peek=True)["status"] == "pending"
    got = sv.next_feedback(str(st.out))
    assert got["id"] == "fb_0001" and got["status"] == "taken"
    assert sv.next_feedback(str(st.out)) is None
    t = time.time()
    assert sv.next_feedback(str(st.out), wait=0.6) is None and time.time() - t >= 0.5
    r = subprocess.run([sys.executable, "-m", "cad_bench.studio_view", "done", str(st.out), "fb_0001", "peg is 8 mm"],
                       cwd=BACKEND, capture_output=True, text=True)
    assert r.returncode == 0
    assert st.feedback("fb_0001")["status"] == "applied" and st.feedback("fb_0001")["note"] == "peg is 8 mm"
    r = subprocess.run([sys.executable, "-m", "cad_bench.studio_view", "next", str(st.out)], cwd=BACKEND,
                       capture_output=True, text=True)
    assert r.returncode == 1 and json.loads(r.stdout)["none"]
    # junk in the body is cleaned, not trusted
    b2 = st.save_feedback(_bundle_body(marks=[{"kind": "x" * 50, "parts": [{"name": "a", "share": "nan"}],
                                              "points2d": [["a", 1]]}], pins=[{}], image_marked="not a png"))
    assert b2["id"] == "fb_0002" and len(b2["marks"][0]["kind"]) <= 12 and "marked" not in b2["images"]
    # marks on a review image (the drawing), not the 3D view: said in image terms
    b3 = st.save_feedback(_bundle_body(view={"image": "versions/v0001/drawing.png"}, pins=[], marks=[
        {"kind": "circle", "points2d": [[0.2, 0.3], [0.4, 0.5]], "parts": []}]))
    assert "review image versions/v0001/drawing.png" in b3["instruction"]
    assert "circled a spot at (30 %, 40 %) of the image (spanning 20 x 20 %)" in b3["instruction"]


def test_params_roundtrip():
    ps = {p["name"]: p for p in sv.params_of(PROG)}
    assert ps["W"]["value"] == 30 and ps["W"]["int"] and ps["W"]["comment"] == "base width, mm"
    assert ps["W"]["min"] <= 30 <= ps["W"]["max"]
    r = {p["name"]: p for p in sv.params_of("N = 2  # notch (0..3)\nA = 30.0  # deg, 20 to 45\nM = 1.5\n", {"M": [0, 4]})}
    assert (r["N"]["min"], r["N"]["max"], r["A"]["min"], r["A"]["max"]) == (0, 3, 20, 45)
    assert r["M"]["motion"] and (r["M"]["min"], r["M"]["max"]) == (0, 4)
    new = sv.apply_param_values(PROG, {"W": 42, "H": 9.5})
    assert "W = 42  # base width, mm" in new and "H = 9.5" in new


def _get(url, headers=None):
    req = urllib.request.Request(url, headers=headers or {})
    with urllib.request.urlopen(req, timeout=10) as r:
        return r.status, r.read()


def _post(url, body, token):
    req = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",
                                 headers={"Content-Type": "application/json", **({"X-Studio-Token": token} if token else {})})
    try:
        with urllib.request.urlopen(req, timeout=20) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, None


def _wait_event(store, kind, v, timeout=120):
    t = time.time()
    while time.time() - t < timeout:
        for ln in store.events.read_text().splitlines() if store.events.exists() else []:
            e = json.loads(ln)
            if e["kind"] == kind and e.get("v") == v:
                return e
        time.sleep(0.2)
    raise AssertionError(f"no {kind} for v{v}")


def test_reopen_rebuilds_after_a_harness_change(tmp_path):
    """A viewer opened on an unchanged program reuses its last build, unless the harness changed since (a catalogue part
    got its real model): then it builds again, so the design never shows the old box."""
    pytest.importorskip("build123d")
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    out = str(tmp_path / "out")
    kw = dict(port=0, open_browser=False, block=False, watch=False, checks=False, renders=False, build_first=True)
    srv, url, v = sv.serve(str(prog), out, **kw)
    try:
        assert _wait_event(v.store, "build_done", 1)["status"] == "done"
        v.store.update_meta(1, harness=0.0)                 # (built by an older harness)
    finally:
        v.close()
        srv.shutdown()
    srv, url, v = sv.serve(str(prog), out, **kw)
    try:
        assert _wait_event(v.store, "build_done", 2)["status"] == "done"
    finally:
        v.close()
        srv.shutdown()


def test_server_builds_streams_and_guards(tmp_path):
    pytest.importorskip("build123d")
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    srv, url, v = sv.serve(str(prog), str(tmp_path / "out"), port=0, open_browser=False, block=False,
                           watch=True, checks=False, renders=False, build_first=True)
    try:
        st = v.store
        done = _wait_event(st, "build_done", 1)
        assert done["status"] == "done", done
        geo = json.loads((st.vdir(1) / "geom.json").read_text())
        names = {p["name"]: p for p in geo["parts"]}
        assert set(names) == {"base", "peg"} and names["base"]["color"] == "#336699" and names["peg"]["purchased"]
        assert (st.vdir(1) / "base.glb").stat().st_size > 400 and names["base"]["sha"]
        bb = names["base"]["bbox"]
        assert abs(bb[1][0] - bb[0][0] - 30) < 1e-6
        # the page, its token, the guards
        code, html = _get(url)
        token = html.decode().split('name="studio-token" content="')[1].split('"')[0]
        assert code == 200 and len(token) > 10 and token != "__STUDIO_TOKEN__"
        assert _post(url + "api/build", {}, None)[0] == 403
        assert _post(url + "api/build", {}, "wrong")[0] == 403
        with pytest.raises(urllib.error.HTTPError):
            _get(url + "files/../../etc/passwd")
        with pytest.raises(urllib.error.HTTPError):
            _get(url, {"Host": "evil.example:80"})
        s = json.loads(_get(url + "api/state")[1])
        assert s["current"] == 1 and {p["name"] for p in s["params"]} >= {"W", "H"}
        info = json.loads(_get(url + "api/version/1")[1])
        assert info["geom"]["parts"] and info["dir"] == "versions/v0001"
        assert _get(url + "files/versions/v0001/base.glb")[0] == 200
        assert _get(url + "assets/vendor/three.module.min.js")[0] == 200
        # a slider: the file is rewritten and rebuilt as v2
        code, r = _post(url + "api/params", {"values": {"W": 44}}, token)
        assert code == 200 and r["v"] == 2 and "W = 44" in prog.read_text()
        assert _wait_event(st, "build_done", 2)["status"] == "done"
        bb = {p["name"]: p for p in json.loads((st.vdir(2) / "geom.json").read_text())["parts"]}["base"]["bbox"]
        assert abs(bb[1][0] - bb[0][0] - 44) < 1e-6
        # the watcher: an edit to the file is built; a broken one fails cleanly and keeps the last good current
        prog.write_text(PROG.replace("W = 30", "W = 36"))
        assert _wait_event(st, "build_done", 3)["status"] == "done"
        prog.write_text(PROG + "\nraise ValueError('broken on purpose')\n")
        e = _wait_event(st, "build_done", 4)
        assert e["status"] == "error" and "broken on purpose" in (e.get("traceback") or "")
        assert st.state["current"] == 3
        # restore v1: its code back in the file, built as v5
        code, r = _post(url + "api/restore", {"v": 1}, token)
        restored = r["v"]
        assert code == 200 and prog.read_text() == PROG and _wait_event(st, "build_done", restored)["status"] == "done"
        # feedback through the page's endpoint
        code, r = _post(url + "api/feedback", _bundle_body(version=5), token)
        assert code == 200 and r["id"] == "fb_0001" and "peg" in r["instruction"]
        # wait: the verdict of the program as it is
        w = sv.wait_verdict(str(st.out), timeout=5)
        assert w["status"] == "done" and w["version"] == restored
    finally:
        v.close()
        srv.shutdown()


def test_newer_build_supersedes(tmp_path):
    pytest.importorskip("build123d")
    slow = PROG.replace("result =", "import time as _t\n_t.sleep(6)\nresult =")
    st = sv.Store(str(tmp_path / "out"), None)
    b = sv.Builder(st, checks=False, renders=False)
    try:
        n1 = b.request(slow, "test")
        time.sleep(1.5)
        n2 = b.request(PROG, "test")
        assert _wait_event(st, "build_done", n1, 30)["status"] == "superseded"
        assert _wait_event(st, "build_done", n2, 60)["status"] == "done"
        assert st.meta(n1)["status"] == "superseded"
    finally:
        b.close()


def test_publish_agent_build_round(tmp_path):
    out = tmp_path / "out"
    out.mkdir()
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    (out / "base.glb").write_bytes(b"glb" * 200)
    (out / "render.png").write_bytes(base64.b64decode(PNG.split(",")[1]))
    st = sv.Store(str(out), str(prog))
    st.save_feedback(_bundle_body())
    sv.next_feedback(str(out))                          # the agent took fb_0001 before its round
    design = tmp_path / "d.sc"                           # (a round that read a SolidCraft design: kept as it was)
    design.write_bytes(b"sc bytes")
    summ = {"ok": True, "tier": "quick", "feedback": ["Interference: 'base' hits 'peg'"], "parts": [{"name": "base"}, {"name": "peg"}],
            "purchased": ["peg"], "solidcraft": [{"design": "d.sc", "file": "solidcraft/d.sc", "source": str(design)}]}
    n = sv.publish(str(out), str(prog), summ, colors={"base": (10, 20, 30)})
    info = st.version_info(n)
    assert info["designs"] == {"d.sc": str(design)} and st.design_snapshots(n)[str(design)].read_bytes() == b"sc bytes"
    parts = {p["name"]: p for p in info["geom"]["parts"]}
    assert parts["base"]["glb"] == "base.glb" and parts["base"]["color"] == "#0a141e" and parts["peg"]["glb"] is None
    assert info["summary"]["feedback"] and info["images"] == [f"versions/v{n:04d}/render.png"]
    assert st.state["current"] == n
    assert st.feedback("fb_0001")["status"] == "applied" and st.feedback("fb_0001")["applied_in"] == n


def test_ai_edit_builds_and_repairs(tmp_path, monkeypatch):
    """Apply with AI, the model stubbed: its first edit breaks the build, the repair turn fixes it; the bundle ends
    applied in the repaired version and the program file holds the repaired code"""
    pytest.importorskip("build123d")
    from occ_services import studio
    calls = []

    async def fake_edit(code, bundle, prompt="", measured=None, **kw):
        calls.append(("edit", bundle["id"]))
        return {"ok": True, "code": code.replace("W = 30", "W = 31") + "\nraise RuntimeError('typo')\n",
                "summary": "W to 31", "mode": "blocks", "state": {"code": code, "messages": []}}

    async def fake_continue(state, feedback, **kw):
        calls.append(("repair", feedback.splitlines()[0]))
        return {"ok": True, "code": state["code"].replace("W = 30", "W = 32"), "summary": "W to 32, fixed", "state": state}

    monkeypatch.setenv("ANTHROPIC_API_KEY", "test-not-used")
    monkeypatch.setattr(sv, "AI_REVIEW_S", 0.2)
    monkeypatch.setattr(studio, "edit_from_annotation", fake_edit, raising=False)
    monkeypatch.setattr(studio, "continue_edit", fake_continue, raising=False)
    monkeypatch.setattr(studio, "new_findings", lambda a, b: [], raising=False)
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    st = sv.Store(str(tmp_path / "out"), str(prog))
    bld = sv.Builder(st, checks=False, renders=False)
    try:
        fid = st.save_feedback(_bundle_body(apply="ai"))["id"]
        sv.ai_edit(st, bld, fid)
        b = st.feedback(fid)
        assert [c[0] for c in calls] == ["edit", "repair"] and calls[1][1] == "BUILD FAILED"
        assert b["status"] == "applied" and "W = 32" in prog.read_text() and "typo" not in prog.read_text()
        n = b["applied_in"]
        assert _wait_event(st, "build_done", n)["status"] == "done" and st.meta(n)["source"] == "llm"
        assert st.take_next() is None                     # (an AI bundle is not handed to the agent too)
    finally:
        bld.close()


def test_ai_edit_scope_check(tmp_path, monkeypatch):
    """session 6's scope check: the edit built clean but changed a part the person did not mark, so the repair turn
    gets scope_feedback's message (built from the two versions' part boxes); the model's answer is built"""
    pytest.importorskip("build123d")
    from occ_services import studio
    seen, calls = {}, []

    async def fake_edit(code, bundle, prompt="", measured=None, **kw):
        return {"ok": True, "code": code.replace("W = 30", "W = 40"), "summary": "W to 40", "mode": "blocks",
                "state": {"code": code, "messages": []}}

    async def fake_continue(state, feedback, **kw):
        calls.append(feedback)
        return {"ok": True, "code": state["code"].replace("W = 30", "W = 36"), "summary": "W to 36 only", "state": state}

    def fake_scope(bundle, before, after):
        seen.update(before=before, after=after)
        changed = [n for n in after if before.get(n) != after.get(n)]
        return f"SCOPE: you changed {changed}" if changed else None

    monkeypatch.setenv("ANTHROPIC_API_KEY", "test-not-used")
    monkeypatch.setattr(sv, "AI_REVIEW_S", 0.1)
    monkeypatch.setattr(studio, "edit_from_annotation", fake_edit, raising=False)
    monkeypatch.setattr(studio, "continue_edit", fake_continue, raising=False)
    monkeypatch.setattr(studio, "new_findings", lambda a, b: [], raising=False)
    monkeypatch.setattr(studio, "scope_feedback", fake_scope, raising=False)
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    st = sv.Store(str(tmp_path / "out"), str(prog))
    bld = sv.Builder(st, checks=False, renders=False)
    try:
        n0 = bld.request(PROG, "start")
        assert _wait_event(st, "build_done", n0)["status"] == "done"
        fid = st.save_feedback(_bundle_body(apply="ai"))["id"]
        sv.ai_edit(st, bld, fid)
        b = st.feedback(fid)
        assert set(seen["before"]) == {"base", "peg"} and seen["before"]["base"]["bbox"][0] == pytest.approx(30, abs=0.01)
        assert seen["after"]["base"]["bbox"][0] == pytest.approx(40, abs=0.01)
        assert len(calls) == 1 and calls[0].startswith("SCOPE: you changed") and "base" in calls[0]
        assert b["status"] == "applied" and "W = 36" in prog.read_text()
    finally:
        bld.close()


def test_ai_edit_real_scope_check(tmp_path, monkeypatch):
    """session 6's real scope check (merged): the person marked the peg, the model's edit also widened the base, so
    the repair turn is asked about the unmarked part; its answer (the base put back, the peg changed) is built"""
    pytest.importorskip("build123d")
    from occ_services import studio
    if not hasattr(studio, "scope_feedback"):
        pytest.skip("no scope check in this harness")
    calls = []
    code_peg = PROG.replace("Cylinder(3, 10)", "Cylinder(4, 10)")

    async def fake_edit(code, bundle, prompt="", measured=None, **kw):
        return {"ok": True, "code": code_peg.replace("W = 30", "W = 40"), "summary": "peg R4 (and the base)",
                "mode": "blocks", "state": {"code": code, "messages": []}}

    async def fake_continue(state, feedback, **kw):
        calls.append(feedback)
        return {"ok": True, "code": code_peg, "summary": "peg R4 only", "state": state}

    monkeypatch.setenv("ANTHROPIC_API_KEY", "test-not-used")
    monkeypatch.setattr(sv, "AI_REVIEW_S", 0.1)
    monkeypatch.setattr(studio, "edit_from_annotation", fake_edit, raising=False)
    monkeypatch.setattr(studio, "continue_edit", fake_continue, raising=False)
    monkeypatch.setattr(studio, "new_findings", lambda a, b: [], raising=False)
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    st = sv.Store(str(tmp_path / "out"), str(prog))
    bld = sv.Builder(st, checks=False, renders=False)
    try:
        n0 = bld.request(PROG, "start")
        assert _wait_event(st, "build_done", n0)["status"] == "done"
        body = _bundle_body(apply="ai")
        body["marks"][0]["parts"] = [{"name": "peg", "share": 1.0}]
        body["pins"] = []
        fid = st.save_feedback(body)["id"]
        sv.ai_edit(st, bld, fid)
        assert len(calls) == 1 and "base" in calls[0], calls
        assert st.feedback(fid)["status"] == "applied" and "W = 30" in prog.read_text() and "Cylinder(4, 10)" in prog.read_text()
    finally:
        bld.close()


def test_motion_sweep_frames(tmp_path):
    """the motion player's sweep: the version's MOTION parameter at each value in the worker, one frame per value,
    the moving part's bbox following the value, unchanged parts with the same signature; a second request is
    served from disk"""
    pytest.importorskip("build123d")
    code = PROG.replace("peg = Pos(0, 0, H / 2 + 5)", "LIFT = 0.0  # mm\npeg = Pos(0, 0, H / 2 + 5 + LIFT)") \
        + 'MOTION = {"param": "LIFT", "range": [0, 10], "steps": 2}\n' \
        + 'JOINTS = [{"part": "peg", "axis": [[0, 0, 0], [0, 0, 2]], "range": [0, 90]}, {"part": "peg", "type": "slide", "direction": [0, 0, 5], "range": [0, 4]}]\n'
    st = sv.Store(str(tmp_path / "out"), None)
    b = sv.Builder(st, checks=False, renders=False)
    ms = sv.MotionSweeper(st)
    try:
        n = b.request(code, "test")
        assert _wait_event(st, "build_done", n)["status"] == "done"
        man = json.loads((st.vdir(n) / "geom.json").read_text())
        assert man["motion"] == [{"param": "LIFT", "range": [0.0, 10.0], "steps": 2, "value": 0.0}]
        rot, sl = man["joints"]                         # (the page's pose sliders: resolved axes, unit directions)
        assert rot["type"] == "revolute" and rot["point"] == [0, 0, 0] and rot["direction"] == [0, 0, 1.0] and rot["range"] == [0, 90]
        assert sl["type"] == "slide" and sl["direction"] == [0, 0, 1.0] and sl["parts"] == ["peg"]
        assert ms.request(n, "LIFT", frames=3)["frames"] == 3
        t = time.time()
        while not any(json.loads(x)["kind"] == "motion_done" for x in st.events.read_text().splitlines()):
            assert time.time() - t < 120
            time.sleep(0.3)
        frames = [json.loads(x) for x in st.events.read_text().splitlines() if json.loads(x)["kind"] == "motion_frame"]
        assert [f["value"] for f in frames] == [0.0, 5.0, 10.0]
        gs = [{p["name"]: p for p in json.loads((st.out / f["dir"] / "geom.json").read_text())["parts"]} for f in frames]
        assert [round(g["peg"]["bbox"][0][2], 3) for g in gs] == [4.0, 9.0, 14.0]
        assert len({g["base"]["sha"] for g in gs}) == 1 and len({g["peg"]["sha"] for g in gs}) == 3
        assert ms.request(n, "LIFT", frames=3).get("cached")
        with pytest.raises(ValueError):
            ms.request(n, "NOPE")
    finally:
        b.close()
        ms.close()


def test_checks_stage_gives_agent_builds_verdict(tmp_path):
    """the checks stage is agent_build's own round (the same JSON it prints): an overlap is found and named"""
    pytest.importorskip("build123d")
    code = PROG.replace("peg = Pos(0, 0, H / 2 + 5)", "peg = Pos(0, 0, H / 2 + 3)")      # sinks 2 mm into the base
    st = sv.Store(str(tmp_path / "out"), None)
    b = sv.Builder(st, checks=True, renders=False)
    try:
        n = b.request(code, "test")
        assert _wait_event(st, "build_done", n, 240)["status"] == "done"
        summ = json.loads((st.vdir(n) / "summary.json").read_text())
        assert summ["ok"] and summ["exit_code"] == 2 and "plan" in summ
        assert any("'base'" in f and "'peg'" in f and "intersect" in f for f in summ["feedback"])
        ck = _wait_event(st, "checks", n)
        assert ck["n_feedback"] == len(summ["feedback"]) and ck["exit_code"] == 2
    finally:
        b.close()


def test_agent_loop_end_to_end(tmp_path):
    """the documented loop: the person sends feedback from the page; the agent takes it (next --wait), edits the
    program, the watcher rebuilds it, the agent reads the verdict (wait) and answers (done); the page's event stream
    carries every step"""
    pytest.importorskip("build123d")
    import threading as th
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    srv, url, v = sv.serve(str(prog), str(tmp_path / "out"), port=0, open_browser=False, block=False,
                           watch=True, checks=False, renders=False, build_first=True)
    out = str(tmp_path / "out")
    got = {}

    def agent():
        b = sv.next_feedback(out, wait=60)
        got["bundle"] = b
        prog.write_text(prog.read_text().replace("W = 30", "W = 40"))
        got["verdict"] = sv.wait_verdict(out, timeout=60)
        subprocess.run([sys.executable, "-m", "cad_bench.studio_view", "done", out, b["id"], "W 30 -> 40"], cwd=BACKEND,
                       check=True)
    try:
        st = v.store
        assert _wait_event(st, "build_done", 1)["status"] == "done"
        a = th.Thread(target=agent)
        a.start()
        token = _get(url)[1].decode().split('name="studio-token" content="')[1].split('"')[0]
        code, r = _post(url + "api/feedback", _bundle_body(text="make it 40 wide"), token)
        assert code == 200
        a.join(120)
        assert got["bundle"]["id"] == r["id"] and "make it 40 wide" in got["bundle"]["instruction"]
        assert got["verdict"]["status"] == "done" and got["verdict"]["version"] == 2 and got["verdict"]["ok"]
        bb = {p["name"]: p for p in json.loads((st.vdir(2) / "geom.json").read_text())["parts"]}["base"]["bbox"]
        assert abs(bb[1][0] - bb[0][0] - 40) < 1e-6
        kinds = [json.loads(x)["kind"] for x in st.events.read_text().splitlines()]
        assert kinds.index("feedback") < kinds.index("feedback_taken") < kinds.index("feedback_done")
        f = json.loads(_get(url + "api/feedback/" + r["id"])[1])
        assert f["status"] == "applied" and f["note"] == "W 30 -> 40" and f["applied_in"] == 2
    finally:
        v.close()
        srv.shutdown()


def test_reverted_edit_builds_the_code_it_reverts_to(tmp_path):
    """A runs, B replaces it, the slider goes back to A before B starts: A is built again (not B), and is current"""
    pytest.importorskip("build123d")
    slow = PROG.replace("result =", "import time as _t\n_t.sleep(4)\nresult =")
    other = slow.replace("W = 30", "W = 31")
    st = sv.Store(str(tmp_path / "out"), None)
    b = sv.Builder(st, checks=False, renders=False)
    try:
        n1 = b.request(slow, "test")
        time.sleep(1.0)
        n2 = b.request(other, "test")
        n3 = b.request(slow, "test")                    # (back to A while A is still unwinding)
        assert n3 not in (n1, n2)
        assert _wait_event(st, "build_done", n3, 60)["status"] == "done"
        assert st.meta(n3)["hash"] == sv.code_hash(slow) and st.state["current"] == n3
        assert st.meta(n2)["status"] == "superseded"
    finally:
        b.close()


def test_failed_round_is_kept_but_not_current(tmp_path):
    out = tmp_path / "out"
    out.mkdir()
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    good = {"ok": True, "tier": "quick", "feedback": [], "parts": [{"name": "base"}], "purchased": []}
    (out / "base.glb").write_bytes(b"glb" * 200)
    (out / "render.png").write_bytes(base64.b64decode(PNG.split(",")[1]))
    n1 = sv.publish(str(out), str(prog), good)
    t = time.time() + 2                                  # (the next round starts later: older files are not its own)
    n2 = sv.publish(str(out), str(prog), {"ok": False, "error": "Execution failed", "traceback": "boom"}, since=t)
    st = sv.Store(str(out))
    assert st.state["current"] == n1 and st.meta(n2)["status"] == "error" and st.meta(n2)["traceback"] == "boom"
    assert st.version_info(n2)["images"] == [] and not (st.vdir(n2) / "base.glb").exists()


def test_ai_edit_can_be_held_and_discarded(tmp_path, monkeypatch):
    """the model's edit is shown as a diff first; held, then discarded: nothing is built, the file is untouched"""
    pytest.importorskip("build123d")
    import threading as th
    from occ_services import studio

    async def fake_edit(code, bundle, **kw):
        return {"ok": True, "code": code.replace("W = 30", "W = 33"), "summary": "W to 33", "mode": "blocks", "state": None}

    monkeypatch.setenv("ANTHROPIC_API_KEY", "test-not-used")
    monkeypatch.setattr(studio, "edit_from_annotation", fake_edit, raising=False)
    monkeypatch.setattr(sv, "AI_REVIEW_S", 1.5)
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    st = sv.Store(str(tmp_path / "out"), str(prog))
    bld = sv.Builder(st, checks=False, renders=False)
    try:
        fid = st.save_feedback(_bundle_body(apply="ai"))["id"]
        t = th.Thread(target=sv.ai_edit, args=(st, bld, fid))
        t.start()
        e = None
        for _ in range(100):
            evs = [json.loads(x) for x in st.events.read_text().splitlines()]
            e = next((x for x in evs if x["kind"] == "ai_diff"), None)
            if e:
                break
            time.sleep(0.05)
        assert e and "+W = 33" in e["diff"] and e["added"] == 1
        assert sv.ai_gate(fid, "hold")
        time.sleep(2.0)                                  # (past the countdown: held, so still not built)
        assert "W = 30" in prog.read_text() and len(st.version_numbers()) == 0
        assert sv.ai_gate(fid, "discard")
        t.join(10)
        assert st.feedback(fid)["status"] == "cancelled" and "W = 30" in prog.read_text() and not st.version_numbers()
    finally:
        bld.close()


def test_param_parts_measured(tmp_path):
    """which parts each parameter moves, measured by nudging it: W moves the base only, H the base and the peg (it
    sits on the base), a number the geometry never reads moves nothing ("checks only")"""
    pytest.importorskip("build123d")
    code = PROG.replace("H = 8   # base height", "H = 8   # base height\nLOAD_N = 20.0  # a load for the checks only")
    st = sv.Store(str(tmp_path / "out"), None)
    b = sv.Builder(st, checks=False, renders=False)
    ms = sv.MotionSweeper(st)
    pr = sv.ParamProber(st, ms, b)
    b.on_done = pr.maybe
    try:
        n = b.request(code, "test")
        e = _wait_event(st, "param_parts", n, 120)
        assert e["moves"]["W"] == ["base"] and e["moves"]["H"] == ["base", "peg"] and e["moves"]["LOAD_N"] == []
        assert st.version_info(n)["param_parts"]["moves"]["W"] == ["base"]
        # (the slider preview's data: each moved part's box at the nudged value, the nudge, the base boxes)
        assert e["d"]["W"] == 1 and e["base"]["base"][0] == pytest.approx(-15, abs=0.01)
        assert e["boxes"]["W"]["base"][3] - e["boxes"]["W"]["base"][0] == pytest.approx(31, abs=0.01)
        assert st.version_info(n)["param_values"]["W"] == 30
    finally:
        b.close()
        ms.close()


def _geom_procs() -> int:
    """this test process's geometry workers and their children (Linux /proc; elsewhere 0)"""
    import os
    kids, me = {}, os.getpid()
    for d in os.listdir("/proc") if os.path.isdir("/proc") else []:
        if d.isdigit():
            try:
                st = open(f"/proc/{d}/stat").read().rsplit(")", 1)[1].split()
                if st[0] != "Z":
                    kids[int(d)] = (int(st[1]), open(f"/proc/{d}/cmdline", "rb").read())
            except OSError:
                pass

    def mine(pid):
        while pid in kids:
            pid = kids[pid][0]
            if pid == me:
                return True
        return False
    return sum(1 for pid, (pp, cmd) in kids.items() if b"studio_view_geom" in cmd and mine(pid))


def test_param_probe_cancelled_at_once(tmp_path, monkeypatch):
    """a build requested right after a version built stops its parameter probe even before the probe's worker is up
    (the race the bench found: the probe then ran in full beside the next build)"""
    pytest.importorskip("build123d")
    st = sv.Store(str(tmp_path / "out"), None)
    b = sv.Builder(st, checks=False, renders=False)
    ms = sv.MotionSweeper(st)
    pr = sv.ParamProber(st, ms, b)
    try:
        n = b.request("import time\ntime.sleep(2)\n" + PROG, "test")    # (each run 2 s: a probe would run ~8 s)
        assert _wait_event(st, "build_done", n, 60)["status"] == "done"
        before = _geom_procs()
        pr.maybe(n)
        pr.cancel()                                     # (at once: the worker is not started yet)
        busy = []
        for _ in range(12):
            time.sleep(1)
            busy.append(_geom_procs() - before)
        assert max(busy[3:]) == 0, busy                 # (no probe worker ran on beside the next build)
        assert not (st.vdir(n) / "param_parts.json").exists()
        assert not any(json.loads(x)["kind"] == "param_parts" for x in st.events.read_text().splitlines())
    finally:
        b.close()
        ms.close()


def test_helper_module_edit_rebuilds(tmp_path):
    """a program importing a helper module of its own: an edit to the helper alone (the program's text unchanged)
    rebuilds it, and the new geometry arrives (the helper imported afresh, not a stale copy)"""
    pytest.importorskip("build123d")
    helper = tmp_path / "helper_dims.py"
    helper.write_text("W = 30.0\n")
    prog = tmp_path / "p.py"
    prog.write_text(f"import sys\nsys.path.insert(0, {str(tmp_path)!r})\nfrom helper_dims import W\n"
                    "from build123d import *\nbase = Box(W, 20, 8)\nparts = {'base': base}\n"
                    "result = Compound(children=list(parts.values()))\n")
    v = sv.Viewer(str(prog), str(tmp_path / "out"), renders=False, checks=False)
    st = v.store
    try:
        assert _wait_event(st, "build_done", 1, 120)["status"] == "done"
        man = json.loads((st.vdir(1) / "geom.json").read_text())
        assert str(helper.resolve()) in man["deps"]
        w1 = man["parts"][0]["bbox"][1][0] - man["parts"][0]["bbox"][0][0]
        time.sleep(1.1)                                  # (a new mtime on coarse file systems)
        helper.write_text("W = 44.0\n")
        e = _wait_event(st, "build_done", 2, 120)
        assert e["status"] == "done" and st.meta(2)["source"] == "saved" and "helper_dims.py" in st.meta(2)["label"]
        man2 = json.loads((st.vdir(2) / "geom.json").read_text())
        w2 = man2["parts"][0]["bbox"][1][0] - man2["parts"][0]["bbox"][0][0]
        assert w1 == pytest.approx(30, abs=0.01) and w2 == pytest.approx(44, abs=0.01)
    finally:
        v.close()


def test_studio_render_of_a_view(tmp_path):
    """Render this view: a version rendered in the studio look from a given direction in a worker of its own (session
    3's previewer); the image is written in the version, listed in its info, and announced by a look event"""
    pytest.importorskip("build123d")
    try:
        import cad_bench.preview  # noqa: F401
    except Exception:
        pytest.skip("no previewer in this harness")
    st = sv.Store(str(tmp_path / "out"), None)
    b = sv.Builder(st, checks=False, renders=False)
    lr = sv.LookRenderer(st)
    try:
        n = b.request(PROG, "test")
        assert _wait_event(st, "build_done", n)["status"] == "done"
        with pytest.raises(ValueError):
            lr.request(n, [0, 0, 0])
        assert lr.request(n, [1, -1, 0.6], aspect=1.5, fov=30)["k"] == 1
        e = _wait_event(st, "look", n, 180)
        png = tmp_path / "out" / e["img"]
        assert png.exists() and png.read_bytes()[:4] == b"\x89PNG" and e["seconds"]["total"] > 0
        assert st.version_info(n)["looks"] == [e["img"]]
    finally:
        lr.cancel()
        b.close()


def test_full_disk_stops_the_checks_with_a_message(tmp_path, monkeypatch):
    """a disk that fills while the checks run (they can hang rather than fail): the watchdog stops them and the
    checks event says the disk is full and what to do, instead of "Checking..." for ever; a low disk is announced"""
    pytest.importorskip("build123d")
    monkeypatch.setenv("STUDIO_VIEW_MIN_FREE_MB", "1e12")      # (every disk is "full")
    monkeypatch.setenv("STUDIO_VIEW_WARN_FREE_MB", "1e12")
    st = sv.Store(str(tmp_path / "out"), None)
    b = sv.Builder(st, checks=True, renders=False)
    try:
        n = b.request(PROG, "test")
        e = _wait_event(st, "checks", n, 120)
        assert e["ok"] is False and "disk is full" in e["error"] and "Rebuild" in e["error"]
        assert any(json.loads(x).get("kind") == "say" and "Low disk" in json.loads(x).get("text", "")
                   for x in st.events.read_text().splitlines())
    finally:
        b.close()


def test_param_probe_forks(monkeypatch):
    """the probe split over forks: the same map as one process, and a nudged value that does not build is skipped
    (not a crash)"""
    pytest.importorskip("build123d")
    from cad_bench import studio_view_geom as g
    code = PROG.replace("H = 8   # base height", "H = 8   # base height\nR = 3.0  # peg radius\nLOAD_N = 20.0")
    code = code.replace("Cylinder(3, 10)", "Cylinder(R, 10)")
    probes = [{"name": k, "code": sv.apply_param_values(code, {k: v}), "d": 1} for k, v in
              (("W", 31.0), ("H", 9.0), ("R", 4.0), ("LOAD_N", 21.0))]
    probes.append({"name": "BAD", "code": code + "\nraise RuntimeError('no')\n", "d": 1})
    one = g.run_probe({"code": code, "probes": probes, "workers": 1})
    two = g.run_probe({"code": code, "probes": probes, "workers": 2})
    assert one["ok"] and two["ok"] and one["moves"] == two["moves"] and one["boxes"] == two["boxes"]
    assert two["moves"] == {"W": ["base"], "H": ["base", "peg"], "R": ["peg"], "LOAD_N": []} and two["skipped"] == ["BAD"]
    assert two["base"]["peg"][3] == pytest.approx(3, abs=0.01) and two["boxes"]["R"]["peg"][3] == pytest.approx(4, abs=0.01)


def test_ai_edit_through_the_real_annotation_path(tmp_path, monkeypatch):
    """Apply with AI on the integrated code: studio.edit_from_annotation (session 6: the prompt, the reply parser,
    the SEARCH/REPLACE apply) with a stand-in API client replaying one reply; the edit is built and applied"""
    pytest.importorskip("build123d")
    from occ_services import studio, genloop
    if not hasattr(studio, "edit_from_annotation"):
        pytest.skip("no annotation edit path in this harness")
    reply = ("Base widened to 44 mm.\n<<<<<<< SEARCH\nW = 30  # base width, mm\n=======\nW = 44  # base width, mm\n"
             ">>>>>>> REPLACE\n")
    fake = genloop.LatencyModelClient([reply], ttft_s=0.0, otps=1e9, thinking_tokens=0)
    monkeypatch.setenv("ANTHROPIC_API_KEY", "test-not-used")
    monkeypatch.setattr(studio, "_client", lambda: fake)
    monkeypatch.setattr(sv, "AI_REVIEW_S", 0.1)
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    st = sv.Store(str(tmp_path / "out"), str(prog))
    bld = sv.Builder(st, checks=False, renders=False)
    try:
        fid = st.save_feedback(_bundle_body(apply="ai", text="make the base 44 wide"))["id"]
        sv.ai_edit(st, bld, fid)
        b = st.feedback(fid)
        assert b["status"] == "applied", b
        assert "W = 44  # base width, mm" in prog.read_text() and "H = 8" in prog.read_text()
        n = b["applied_in"]
        assert _wait_event(st, "build_done", n)["status"] == "done"
        bb = {p["name"]: p for p in json.loads((st.vdir(n) / "geom.json").read_text())["parts"]}["base"]["bbox"]
        assert abs(bb[1][0] - bb[0][0] - 44) < 1e-6
        sent = fake.calls[0]
        assert "make the base 44 wide" in json.dumps(sent["messages"], default=str)
    finally:
        bld.close()


def test_start_page_lists_the_repository_designs():
    """python -m cad_bench.studio_view with no program: the designs of cad_bench/projects (a file setting parts /
    result), each with a name, a folder, a key for its own studio folder; the phone stand among them"""
    rows = sv.gallery_designs()
    assert len(rows) >= 25
    ps = next(r for r in rows if r["rel"] == "phone_stand.py")
    assert ps["key"] == "phone_stand" and ps["folder"] == "" and not ps["archived"]
    assert any(r["folder"] == "teapot" for r in rows)
    assert len({r["key"] for r in rows}) == len(rows)


def test_finishes_keep_good_options_and_drop_unknown_parts():
    from cad_bench.studio_view_geom import finishes_of
    f = finishes_of({"skin": {"parts": ["tube", "ghost"], "pick": 9, "options": [
        {"name": "Foil wrap"}, {"name": "Rings", "color": "#fff", "tape": {"color": "#111", "pitch": 60, "width": 12}},
        {"bad": 1}]}, "none": {"parts": ["ghost"], "options": [{"name": "x"}]}}, {"tube"})
    assert len(f) == 1 and f[0]["parts"] == ["tube"]
    assert [o["name"] for o in f[0]["options"]] == ["Foil wrap", "Rings"]
    foil, rings = f[0]["options"][:2]
    assert foil["pbr"][0] > 0.2 and [p["kind"] for p in foil["pattern"]] == ["crinkle", "seams"] and foil["pattern"][0]["kind"] == "crinkle" and f[0]["pick"] == 1
    assert rings["pattern"][0]["kind"] == "rings" and rings["pattern"][0]["axis"] == 2
    two = finishes_of({"s": {"parts": ["tube", "nose"], "options": [{"name": "V-2", "pattern": {"kind": "checker"},
                                                                       "parts": {"nose": {"color": "#d32f2f"}}}]}},
                      {"tube", "nose"})[0]["options"][0]
    assert two["pattern"][0]["kind"] == "checker" and two["parts"]["nose"]["color"] == "#d32f2f"


def _design_json(**params):
    """a SolidCraft design as scraft.document reads one (a design JSON file stands for a .sc container)"""
    return json.dumps({"document": {"params": [{"name": k, "expr": v} for k, v in params.items()],
                                    "features": [{"id": "f1", "name": "base", "type": "extrude"}]}}).encode()


def test_versions_of_a_solidcraft_design_restore_diff_and_wait_by_the_design(tmp_path):
    """Versions built from a .sc design share the program's hash: each keeps the design as it was (its snapshot and
    design_hash), Restore puts the design back where the program reads it (one build), Diff says what changed in it
    in words, and ``wait`` does not return the verdict of a version built from an earlier design."""
    pytest.importorskip("build123d")
    prog = tmp_path / "p.py"
    prog.write_text(PROG)
    design = tmp_path / "stand.sc"
    design.write_bytes(_design_json(BASE_T="12 mm"))
    srv, url, v = sv.serve(str(prog), str(tmp_path / "out"), port=0, open_browser=False, block=False,
                           watch=True, checks=False, renders=False, build_first=True)
    try:
        st = v.store
        assert _wait_event(st, "build_done", 1)["status"] == "done"
        h1 = st.snapshot_designs(1, sv.read_designs([design]))     # (as the build does from the program's deps)
        assert h1 and st.meta(1)["designs"] == {"stand.sc": str(design)} and st.design_snapshots(1)[str(design)].exists()
        # the design saved thicker: the verdict of v1 is not the verdict of this design
        design.write_bytes(_design_json(BASE_T="14 mm"))
        w = sv.wait_verdict(str(st.out), timeout=1.5)
        assert not w["ok"] and "no finished build" in w["error"]
        n2 = v.builder.request(PROG, "saved", "stand.sc (SolidCraft): parameter BASE_T: 12 mm -> 14 mm", force=True,
                               designs=v._designs_now())
        assert _wait_event(st, "build_done", n2)["status"] == "done"
        assert st.meta(n2)["design_hash"] != h1 and sv.wait_verdict(str(st.out), timeout=5)["version"] == n2
        s = json.loads(_get(url + "api/state")[1])
        assert s["design_hash"] == st.meta(n2)["design_hash"] and s["hash"] == st.meta(1)["hash"]
        vs = {x["n"]: x for x in s["versions"]}
        assert vs[1]["design_hash"] == h1 and vs[n2]["design_hash"] == s["design_hash"]
        # Diff: the code is the same, the design is not
        d = json.loads(_get(url + f"api/diff?v={n2}")[1])
        assert d["added"] == 0 and "parameter BASE_T: 12 mm -> 14 mm" in d["design_diff"]
        # Restore v1: the design file is put back as it was, and the build is one version with that design
        token = _get(url)[1].decode().split('name="studio-token" content="')[1].split('"')[0]
        code, r = _post(url + "api/restore", {"v": 1}, token)
        assert code == 200 and r["designs"] == ["stand.sc"] and design.read_bytes() == _design_json(BASE_T="12 mm")
        assert _wait_event(st, "build_done", r["v"])["status"] == "done"
        assert st.meta(r["v"])["design_hash"] == h1 and "as it was" in st.meta(r["v"])["label"]
        time.sleep(1.0)                                  # (the watcher: no second build for the restore's write)
        assert st.version_numbers()[-1] == r["v"]
        assert sv.wait_verdict(str(st.out), timeout=5)["version"] == r["v"]
    finally:
        v.close()
        srv.shutdown()


def test_design_snapshots_are_stored_once_and_dropped_with_their_versions(tmp_path):
    """a design saved as bytes once is one blob (out/designs), hard-linked into every version built from it; a blob
    no version links any more goes with tidy"""
    st = sv.Store(str(tmp_path / "out"), None)
    design = tmp_path / "d.sc"
    design.write_bytes(_design_json(T="1 mm"))
    n1, n2 = st.new_version("x = 1", "test"), st.new_version("x = 2", "test")
    h1 = st.snapshot_designs(n1, sv.read_designs([design]))
    assert st.snapshot_designs(n2, sv.read_designs([design])) == h1
    design.write_bytes(_design_json(T="2 mm"))
    n3 = st.new_version("x = 1", "test")
    assert st.snapshot_designs(n3, sv.read_designs([design])) != h1
    blobs = sorted((st.out / "designs").glob("*"))
    assert len(blobs) == 2 and all(b.name.endswith("-d.sc") for b in blobs)
    s1, s2 = st.design_snapshots(n1)[str(design)], st.design_snapshots(n2)[str(design)]
    assert s1.read_bytes() == s2.read_bytes() == _design_json(T="1 mm")
    linked = s1.stat().st_ino == s2.stat().st_ino        # (hard links where the file system has them)
    assert sv._du(st.out) < 3 * len(_design_json(T="1 mm")) + 4000 if linked else True
    import shutil
    shutil.rmtree(st.vdir(n1))
    shutil.rmtree(st.vdir(n2))
    freed = sv._drop_unlinked_designs(st.out)
    left = sorted((st.out / "designs").glob("*"))
    if linked:
        assert freed > 0 and len(left) == 1 and left[0].read_bytes() == _design_json(T="2 mm")
    assert st.design_snapshots(n3)[str(design)].read_bytes() == _design_json(T="2 mm")
