"""The viewer's loop end to end, timed: ``python -m cad_bench.studio_view_bench DESIGN.py [DESIGN.py ...]``

For each design, on a copy in a scratch folder: the real viewer (``studio_view``, watch mode, checks on, renders on)
is started, and from its event log (``out/view/events.jsonl``) this times

1. the first build: geometry on screen, the check graph's first streamed result, the checks' verdict, the renders;
2. a one-parameter edit saved to the file (the first float parameter, +8 %): the same stages from the save;
3. Apply with AI: a feedback bundle (a circle on a part, a sentence) posted the way the page posts it, applied through
   session 6's annotation edit path (``studio.edit_from_annotation`` through the real Anthropic SDK client) against
   a local stand-in of the Messages API that streams a scripted SEARCH/REPLACE reply with a set latency (first token
   after ``--ttft`` s, then ``--tps`` tokens a second). Only the model is replaced: the prompt, the stream, the reply
   parser, the edit, the diff gate, the build and the checks are the real ones. Times from the post: the reply in,
   the edit applied, its geometry, its checks.

It prints a table and writes ``bench.json`` in the scratch folder. No API key is used or needed.

    python -m cad_bench.studio_view_bench cad_bench/projects/phone_stand.py cad_bench/projects/rc_basher.py \\
        cad_bench/projects/humanoid_arm_7dof.py --ttft 1.5 --tps 90
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional

BACKEND = Path(__file__).resolve().parent.parent


# ------------------------------------------------------------------------------------------ the Messages API stand-in
class MockMessages:
    """``POST /v1/messages`` (streamed or not) answering with the queued replies in order (the last one repeats),
    after ``ttft`` s, ``tps`` tokens a second (a token ~ 4 characters). Records each request's size."""

    def __init__(self, ttft: float = 1.5, tps: float = 90.0):
        self.ttft, self.tps, self.replies, self.requests = ttft, tps, [], []
        srv = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_POST(self):
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n) or b"{}")
                srv.requests.append({"t": time.time(), "bytes": n, "stream": bool(body.get("stream"))})
                text = srv.replies.pop(0) if len(srv.replies) > 1 else (srv.replies[0] if srv.replies else "No change.")
                usage = {"input_tokens": n // 4, "output_tokens": max(1, len(text) // 4)}
                time.sleep(srv.ttft)
                if not body.get("stream"):
                    time.sleep(len(text) / 4 / srv.tps)
                    out = json.dumps({"id": "msg_bench", "type": "message", "role": "assistant", "model": body.get("model"),
                                      "content": [{"type": "text", "text": text}], "stop_reason": "end_turn",
                                      "stop_sequence": None, "usage": usage}).encode()
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Content-Length", str(len(out)))
                    self.end_headers()
                    self.wfile.write(out)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()

                def ev(name, data):
                    self.wfile.write(f"event: {name}\ndata: {json.dumps(data)}\n\n".encode())
                    self.wfile.flush()
                ev("message_start", {"type": "message_start", "message": {
                    "id": "msg_bench", "type": "message", "role": "assistant", "model": body.get("model"), "content": [],
                    "stop_reason": None, "stop_sequence": None, "usage": {**usage, "output_tokens": 1}}})
                ev("content_block_start", {"type": "content_block_start", "index": 0, "content_block": {"type": "text", "text": ""}})
                step = 32                                  # (characters a chunk: ~8 tokens)
                for i in range(0, len(text), step):
                    ev("content_block_delta", {"type": "content_block_delta", "index": 0,
                                               "delta": {"type": "text_delta", "text": text[i:i + step]}})
                    time.sleep(step / 4 / srv.tps)
                ev("content_block_stop", {"type": "content_block_stop", "index": 0})
                ev("message_delta", {"type": "message_delta", "delta": {"stop_reason": "end_turn", "stop_sequence": None},
                                     "usage": {"output_tokens": usage["output_tokens"]}})
                ev("message_stop", {"type": "message_stop"})

        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.url = f"http://127.0.0.1:{self.httpd.server_address[1]}"
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def close(self):
        self.httpd.shutdown()


# ---------------------------------------------------------------------------------------------------------- the bench
def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Events:
    """the viewer's event log, read as it grows"""

    def __init__(self, path: Path):
        self.path, self.pos, self.all = path, 0, []

    def poll(self):
        if not self.path.exists():
            return
        with open(self.path, "rb") as f:
            f.seek(self.pos)
            data = f.read()
        cut = data.rfind(b"\n") + 1
        self.pos += cut
        for ln in data[:cut].splitlines():
            try:
                self.all.append(json.loads(ln))
            except ValueError:
                pass

    def wait(self, pred, timeout: float = 900.0) -> Optional[dict]:
        t = time.time()
        while time.time() - t < timeout:
            self.poll()
            for e in self.all:
                if pred(e):
                    return e
            time.sleep(0.05)
        return None


def _stages(ev: Events, v: int, t0: float, timeout: float) -> dict:
    """the times of version v's stages after t0: geometry, the first streamed check result, checks, renders, done"""
    out = {}
    done = ev.wait(lambda e: e.get("kind") == "build_done" and e.get("v") == v, timeout)
    for e in ev.all:
        if e.get("v") != v:
            continue
        k, t = e.get("kind"), e.get("t", 0) - t0
        if k == "geometry" and "geometry" not in out:
            out["geometry"] = round(t, 2)
            out["program_s"] = e.get("program_s")
        elif k in ("check_step", "check_graph", "check_prelim") and "first_check" not in out:
            out["first_check"] = round(t, 2)
        elif k == "check_step" and (e.get("feedback") or e.get("advisory")) and "first_finding" not in out:
            out["first_finding"] = round(t, 2)
        elif k == "checks":
            out["checks"], out["n_feedback"] = round(t, 2), e.get("n_feedback")
        elif k == "renders":
            out["renders"] = round(t, 2)
    out["done"] = round(done["t"] - t0, 2) if done else None
    out["status"] = done.get("status") if done else "timeout"
    out["streamed_steps"] = sum(1 for e in ev.all if e.get("v") == v and e.get("kind") == "check_step")
    return out


def _post(url: str, token: str, path: str, body: dict) -> dict:
    req = urllib.request.Request(url + path, data=json.dumps(body).encode(), method="POST",
                                 headers={"Content-Type": "application/json", "X-Studio-Token": token})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.loads(r.read())


def _edit_param(code: str, factor: float):
    """the first float parameter, scaled: (name, old, new, new code); None if the program has none"""
    from cad_bench import studio_view as sv
    for p in sv.params_of(code):
        if not p["int"] and abs(p["value"]) > 1e-6 and not p.get("motion"):
            nv = round(p["value"] * factor, 3)
            c = sv.apply_param_values(code, {p["name"]: nv})
            if c != code:
                return p["name"], p["value"], nv, c
    return None


def _reply_for(code: str, name: str, new: float) -> str:
    """a SEARCH/REPLACE reply that changes one parameter's line, as the model writes it"""
    line = next(ln for ln in code.splitlines() if re.match(rf"\s*{re.escape(name)}\s*=", ln) or
                re.match(rf"\s*[A-Z_0-9, ]*\b{re.escape(name)}\b[A-Z_0-9, ]*=", ln))
    from cad_bench import studio_view as sv
    new_line = sv.apply_param_values(line + "\n", {name: new}).rstrip("\n")
    return (f"Changed {name} to {new:g} as marked.\n<<<<<<< SEARCH\n{line}\n=======\n{new_line}\n>>>>>>> REPLACE\n")


PNG = ("iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mP8z8BQDwAEhQGAhKmMIQAAAABJRU5ErkJggg==")


def bench(design: Path, work: Path, mock: MockMessages, timeout: float = 900.0) -> dict:
    name = design.stem
    d = work / name
    shutil.rmtree(d, ignore_errors=True)
    d.mkdir(parents=True)
    prog = d / design.name
    prog.write_text(design.read_text())
    out = d / "out"
    port = _free_port()
    env = {**os.environ, "ANTHROPIC_API_KEY": "bench-not-a-key", "ANTHROPIC_BASE_URL": mock.url,
           "STUDIO_AI_REVIEW_S": os.getenv("STUDIO_AI_REVIEW_S", "0.5")}
    t0 = time.time()
    proc = subprocess.Popen([sys.executable, "-m", "cad_bench.studio_view", str(prog), str(out), "--port", str(port), "--no-open"],
                            cwd=str(BACKEND), env=env, stdout=subprocess.DEVNULL, stderr=open(d / "viewer.log", "wb"))
    res = {"design": name}
    ev = Events(out / "view" / "events.jsonl")
    try:
        url = f"http://127.0.0.1:{port}"
        res["first_build"] = _stages(ev, 1, t0, timeout)
        page = urllib.request.urlopen(url + "/", timeout=30).read().decode()
        token = re.search(r'name="studio-token" content="([^"]+)"', page).group(1)
        state = json.loads(urllib.request.urlopen(url + "/api/state", timeout=30).read())
        geom = json.loads((out / "versions" / "v0001" / "geom.json").read_text())
        parts = [p["name"] for p in geom["parts"] if not p.get("purchased")] or [p["name"] for p in geom["parts"]]
        res["parts"], res["params"] = len(geom["parts"]), len(state.get("params") or [])
        code = prog.read_text()
        # 2. a one-parameter edit, saved to the file (the watcher picks it up)
        e = _edit_param(code, 1.08)
        if e:
            pname, old, new, c2 = e
            ev.poll()
            t1 = time.time()
            prog.write_text(c2)
            b = ev.wait(lambda x: x.get("kind") == "build" and x.get("t", 0) >= t1 - 0.01, 60)
            res["param_edit"] = {"param": f"{pname} {old:g} -> {new:g}", **(_stages(ev, b["v"], t1, timeout) if b else {"status": "no build"})}
            code = c2
        # 3. Apply with AI through session 6's annotation path, the model a stand-in
        e = _edit_param(code, 1.1)
        if e:
            pname, old, new, _ = e
            mock.replies = [_reply_for(code, pname, new)]
            ev.poll()
            nreq = len(mock.requests)
            body = {"text": f"Make this a little bigger ({pname})", "version": state.get("current") or 1, "apply": "ai",
                    "camera": {"position": [300, -300, 250], "target": [0, 0, 0], "up": [0, 0, 1], "fov": 35},
                    "marks": [{"kind": "circle", "color": "#ff3b30", "points2d": [[0.4, 0.4], [0.6, 0.6]],
                               "parts": [{"name": parts[0], "share": 0.9}], "points3d": [], "center3d": None}],
                    "pins": [], "image_marked": PNG, "image_clean": PNG}
            t2 = time.time()
            r = _post(url, token, "/api/feedback", body)
            fid = r.get("id")
            fd = ev.wait(lambda x: x.get("kind") == "feedback_done" and x.get("id") == fid, timeout)
            ai = {"param": f"{pname} {old:g} -> {new:g}", "model_ttft_s": mock.ttft, "model_tps": mock.tps}
            asked = mock.requests[nreq] if len(mock.requests) > nreq else None
            ai["request_sent"] = round(asked["t"] - t2, 2) if asked else None
            ai["prompt_kb"] = round(asked["bytes"] / 1024, 1) if asked else None
            gate = next((x for x in ev.all if x.get("kind") == "ai_diff" and x.get("id") == fid), None)
            ai["reply_in"] = round(gate["t"] - t2, 2) if gate else None
            if fd and fd.get("ok"):
                ai["applied_v"] = fd.get("v")
                bv = next((x for x in ev.all if x.get("kind") == "build" and x.get("source") == "llm"
                           and x.get("t", 0) >= t2), None)
                ai.update(_stages(ev, bv["v"] if bv else fd.get("v"), t2, timeout))
                ai["edited_ok"] = f"{pname}" in prog.read_text() and abs(
                    next(p["value"] for p in __import__("cad_bench.studio_view", fromlist=["x"]).params_of(prog.read_text())
                         if p["name"] == pname) - new) < 1e-6
            else:
                ai["status"] = "failed: " + str((fd or {}).get("note"))
            res["ai_edit"] = ai
    finally:
        proc.terminate()
        try:
            proc.wait(15)
        except subprocess.TimeoutExpired:
            proc.kill()
    return res


def _table(rows: list) -> str:
    def f(x):
        return "-" if x is None else (f"{x:.1f}" if isinstance(x, float) else str(x))
    hdr = "| design | round | change | geometry s | first check s | checks s | done s | findings |"
    out = [hdr, "|" + "---|" * 8]
    for r in rows:
        for k, lab in (("first_build", "first build"), ("param_edit", "parameter saved"), ("ai_edit", "Apply with AI")):
            s = r.get(k)
            if not s:
                continue
            ch = s.get("param", "") + (f" (reply in {f(s.get('reply_in'))} s)" if k == "ai_edit" else "")
            out.append(f"| {r['design']} ({r.get('parts')} parts) | {lab} | {ch} | {f(s.get('geometry'))} | "
                       f"{f(s.get('first_check'))} | {f(s.get('checks'))} | {f(s.get('done'))} | {f(s.get('n_feedback'))} |")
    return "\n".join(out)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("designs", nargs="+")
    ap.add_argument("--work", default=None, help="scratch folder (default: a new temp folder)")
    ap.add_argument("--ttft", type=float, default=1.5, help="the stand-in model's time to the first token, s")
    ap.add_argument("--tps", type=float, default=90.0, help="the stand-in model's output tokens a second")
    ap.add_argument("--timeout", type=float, default=900.0)
    a = ap.parse_args(argv)
    work = Path(a.work or tempfile.mkdtemp(prefix="studio_view_bench_"))
    mock = MockMessages(a.ttft, a.tps)
    rows = []
    try:
        for d in a.designs:
            r = bench(Path(d).resolve(), work, mock, a.timeout)
            rows.append(r)
            print(json.dumps(r), flush=True)
    finally:
        mock.close()
    (work / "bench.json").write_text(json.dumps(rows, indent=1))
    print(_table(rows))
    print(f"(details: {work / 'bench.json'})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
