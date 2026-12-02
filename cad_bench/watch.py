"""
Watch mode: rebuild a program every time it (or a .py file next to it) is saved, write each round's results
atomically, and stream what happens as JSON lines, geometry first, then each check as it finishes. The browser UI
(and anything else) reads ``out/events.jsonl`` or passes ``on_event``.

    python -m cad_bench.agent_build prog.py out/ --watch [--look|--quick|--full] [--no-render] [--once]
           [--views=iso,front] [--ref=photo.png] [--keep=5]
    (--quick is the default tier, as agent_build's; --once: one round, then exit - for scripts and tests)

    from cad_bench.watch import Watcher
    Watcher("prog.py", "out/", tier="quick", on_event=print).run()          # or .round() for one round
    (w.kick() from another thread starts a round now; w.cancel() stops the one in flight)

Every build runs in a warm worker (occ_services/warm_runner.py) with the incremental cache (occ_services/
incr_cache.py), so a round pays no imports, and an edit to one part recomputes that part's booleans and meshes only.
A save during a round cancels it (its worker is killed) and starts the next one at once.

OUTPUT LAYOUT (stable):
  out/events.jsonl            one JSON object per line, appended (see EVENTS)
  out/rounds/<n>/             round n's files: per-part <name>.glb / .step, model.glb / .step / .stl, render.png ...,
                              summary.json (the same JSON agent_build prints), look.png + look.glb (look tier)
  out/latest -> rounds/<n>    the last FINISHED round (a symlink, replaced atomically)
  out/summary.json            a copy of the last finished round's summary.json (replaced atomically)
  Rounds older than the last --keep (default 5) are deleted.

EVENTS (each line: {"v": 1, "round": n, "event": ..., "time": unix seconds, "t": seconds since the round started, ...}):
  round_start  tier, files (what changed), dir (the round's directory)
  program      seconds (the program ran: parts exist)                                     [quick / full]
  geometry     dir, parts [{name, glb (absolute path), step (null until written, unless from the cache: the summary
               has them all), hash}], colors, purchased, changed (parts whose
               hash differs from the last geometry event: reload only these GLBs), removed:
               THE MODEL CAN BE SHOWN NOW; checks continue                               [quick / full]
  check        step (occ_runner's check step), seconds, feedback (blocking items that appeared with this step),
               advisory (the same, advisory), by_check (so far). Provisional: the "done" event is authoritative.
  geometry     (look) dir, glb (look.glb: every part's look mesh, a node each), parts (names), n_parts: sent when
               the meshes exist, before the views are shaded                             [look]
  look         png, glb (the look tier's sheet and its meshes)                           [look]
  checked      ok, feedback, advisory, by_check, timings, exit: every check is done (the same verdict "done" will
               carry); the renders follow                                                [quick / full]
  render       files (render.png, views ...)                                              [quick / full, unless --no-render]
  done         ok, exit (agent_build's exit code: 0 clean, 2 feedback, 3 quick clean, 4 look, 1 failed), feedback,
               advisory, by_check, timings, summary (path of summary.json), seconds
  cancelled    a newer save superseded the round (no done event for it)
  error        message (the watcher itself failed; the next save tries again)
"""
from __future__ import annotations

import json
import os
import shutil
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional

HERE = Path(__file__).resolve().parent
BACKEND = HERE.parent
sys.path.insert(0, str(BACKEND))
sys.path.insert(0, str(BACKEND / "occ_services"))

EVENTS_VERSION = 1


def _atomic_write(path: Path, text: str) -> None:
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    tmp.write_text(text)
    os.replace(tmp, path)


class Cancelled(Exception):
    pass


class Watcher:
    def __init__(self, prog: str, out: str, tier: str = "quick", render: bool = True, drawings: bool = False,
                 views: str = "iso,front,right,back,left", ref: Optional[str] = None, size: int = 420,
                 keep: int = 5, on_event: Optional[Callable[[dict], None]] = None, poll_s: float = 0.2):
        self.prog = str(Path(prog).resolve())
        self.out = Path(out).resolve()
        self.out.mkdir(parents=True, exist_ok=True)
        self.tier, self.render, self.drawings = tier, render, drawings
        self.views, self.ref, self.size, self.keep = views, ref, size, keep
        self.on_event, self.poll_s = on_event, poll_s
        self.events = self.out / "events.jsonl"
        rounds = self.out / "rounds"
        rounds.mkdir(exist_ok=True)
        done = [int(p.name) for p in rounds.iterdir() if p.name.isdigit()]
        self.n = max(done, default=0)
        self._pid: Optional[int] = None                # the running round's worker (to cancel it)
        threading.Thread(target=self._prestart, daemon=True).start()   # the warm server up before the first save
        self._cancel = threading.Event()
        self._lock = threading.Lock()
        self.round_t0 = time.time()
        self._hashes: Dict[str, Optional[str]] = {}      # part -> content hash in the last geometry event
        if os.environ.get("PROMETHEUS_REACTIVE", "1") != "0":     # rounds of this program share a warm session: the
            os.environ.setdefault("STUDIO_WARM_SESSION", f"{self.tier}:{self.prog}")   # next round re-runs only the
                                                                                 # statements an edit touched

    @staticmethod
    def _prestart() -> None:
        try:
            import warm_runner
            if warm_runner.enabled():
                warm_runner.ensure_server({**os.environ, "PROMETHEUS_OCC_SANDBOX": "1"})
        except Exception:                                # noqa: BLE001 - the first round starts it then
            pass

    # -- events ------------------------------------------------------------------------------------------------------
    def emit(self, event: str, **kw) -> dict:
        rec = {"v": EVENTS_VERSION, "round": self.n, "event": event, "time": round(time.time(), 3),
               "t": round(time.time() - self.round_t0, 3), **kw}
        line = json.dumps(rec, default=str)
        with self._lock:
            with open(self.events, "a") as f:            # one write per line: readers never see half a line
                f.write(line + "\n")
        if self.on_event is not None:
            try:
                self.on_event(rec)
            except Exception:                            # noqa: BLE001 - a callback's bug must not stop the watch
                pass
        return rec

    # -- what to watch -----------------------------------------------------------------------------------------------
    def files(self) -> List[Path]:
        d = Path(self.prog).parent
        fs = {Path(self.prog)} | set(d.glob("*.py"))
        if self.ref:
            fs.add(Path(self.ref))
        return sorted(fs)

    def stamp(self) -> Dict[str, tuple]:
        out = {}
        for f in self.files():
            try:
                st = f.stat()
                out[str(f)] = (st.st_mtime_ns, st.st_size)
            except OSError:
                pass
        return out

    # -- one round ---------------------------------------------------------------------------------------------------
    def round(self, changed: Optional[List[str]] = None) -> Optional[dict]:
        self.n += 1
        self.round_t0 = time.time()
        self._cancel.clear()
        rdir = self.out / "rounds" / str(self.n)
        if rdir.exists():
            shutil.rmtree(rdir, ignore_errors=True)
        rdir.mkdir(parents=True)
        self.emit("round_start", tier=self.tier, files=changed or [self.prog], dir=str(rdir))
        try:
            if self.tier == "look":
                summary, rc = self._look_round(rdir)
            else:
                summary, rc = self._build_round(rdir)
        except Cancelled:
            self.emit("cancelled")
            return None
        except Exception as e:                           # noqa: BLE001
            import traceback
            self.emit("error", message=f"{type(e).__name__}: {e}", traceback=traceback.format_exc()[-2000:])
            return None
        if self._cancel.is_set():
            self.emit("cancelled")
            return None
        _atomic_write(rdir / "summary.json", json.dumps(summary, indent=1, default=str))
        _atomic_write(self.out / "summary.json", json.dumps(summary, indent=1, default=str))
        link = self.out / "latest"
        tmp = self.out / f".latest.{os.getpid()}"
        try:
            if tmp.is_symlink() or tmp.exists():
                tmp.unlink()
            os.symlink(os.path.join("rounds", str(self.n)), tmp)
            os.replace(tmp, link)
        except OSError:
            pass
        self.emit("done", ok=bool(summary.get("ok")), exit=rc, feedback=summary.get("feedback") or [],
                  advisory=summary.get("advisory") or [], by_check=summary.get("by_check") or {},
                  timings=summary.get("timings") or {}, summary=str(rdir / "summary.json"),
                  error=summary.get("error"), seconds=round(time.time() - self.round_t0, 2))
        self._prune()
        return summary

    def _prune(self) -> None:
        rounds = sorted((int(p.name) for p in (self.out / "rounds").iterdir() if p.name.isdigit()))
        for k in rounds[:-self.keep] if self.keep > 0 else []:
            shutil.rmtree(self.out / "rounds" / str(k), ignore_errors=True)

    def _look_round(self, rdir: Path):
        import warm_runner
        argv = [sys.executable, "-m", "cad_bench.agent_build", self.prog, str(rdir), "--look", f"--views={self.views}",
                f"--size={self.size}"] + ([f"--ref={self.ref}"] if self.ref else [])
        ev_path = rdir / ".look_events.jsonl"
        env = {**os.environ, "STUDIO_WARM_INNER": "1", "STUDIO_LOOK_EVENTS": str(ev_path)}
        if env.get("STUDIO_WARM_SESSION"):
            env["STUDIO_WARM_SESSION"] = f"look:{self.prog}"
        stop = threading.Event()

        def tail():                                      # look.glb written: the model can be shown already
            pos = 0
            while True:
                try:
                    with open(ev_path) as f:
                        f.seek(pos)
                        data = f.read()
                except FileNotFoundError:
                    data = ""
                data = data[:data.rfind("\n") + 1]
                pos += len(data)
                for ln in data.splitlines():
                    try:
                        r = json.loads(ln)
                    except Exception:                    # noqa: BLE001
                        continue
                    if r.get("event") == "geometry":
                        self.emit("geometry", dir=str(rdir), glb=r.get("glb"), parts=r.get("parts"),
                                  n_parts=r.get("n_parts"))
                if stop.is_set():
                    return
                stop.wait(0.1)
        th = threading.Thread(target=tail, daemon=True)
        th.start()
        if warm_runner.enabled():
            try:
                p = warm_runner.WarmProcess(argv, cwd=str(BACKEND), env=env)
            except Exception:                            # noqa: BLE001
                p = None
        else:
            p = None
        if p is not None:
            self._pid = p.pid
            so, se = p.communicate(b"")
            rc = p.returncode
        else:
            import subprocess
            q = subprocess.Popen(argv, cwd=str(BACKEND), env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self._pid = q.pid
            so, se = q.communicate()
            rc = q.returncode
        self._pid = None
        stop.set()
        th.join()
        if self._cancel.is_set():
            raise Cancelled
        try:
            summary = json.loads(so.decode(errors="replace"))
        except Exception:                                # noqa: BLE001
            summary = {"ok": False, "tier": "look", "error": f"look failed (exit {rc})",
                       "traceback": se.decode(errors="replace")[-2500:]}
        if summary.get("ok"):
            self.emit("look", png=str(rdir / "look.png"), glb=summary.get("glb"), timings=summary.get("timings"))
        return summary, rc

    def _build_round(self, rdir: Path):
        from cad_bench import agent_build
        agent_build._quiet_package()                    # (its import-time prints stay off stdout)
        from occ_services import check_plan, studio
        ev_path = rdir / ".runner_events.jsonl"
        plan = check_plan.plan_for(Path(self.prog).read_text())
        stop = threading.Event()
        partial: dict = {}
        state = {"fb": set(), "adv": set(), "pos": 0}

        def pump(final=False):                           # the runner's stage lines -> this stream's events
            try:
                with open(ev_path) as f:
                    f.seek(state["pos"])
                    data = f.read()
            except FileNotFoundError:
                return
            if not final:                                # a line still being written waits for the next pass
                data = data[:data.rfind("\n") + 1]
            state["pos"] += len(data)                    # (ASCII: json.dumps escapes the rest)
            lines = data.split("\n")
            for ln in lines:
                if not ln.strip():
                    continue
                try:
                    r = json.loads(ln)
                except Exception:                        # noqa: BLE001
                    continue
                ev = r.get("event")
                if ev == "start":
                    self._pid = r.get("pid")
                elif ev == "program":
                    self.emit("program", seconds=r.get("seconds"))
                elif ev == "geometry":
                    d = Path(r.get("out_dir") or rdir)
                    parts = [{**p, "glb": str(d / p["glb"]) if p.get("glb") else None,
                              "step": str(d / p["step"]) if p.get("step") else None} for p in r.get("parts") or []]
                    prev = self._hashes
                    self._hashes = {p["name"]: p.get("hash") for p in parts}
                    changed = sorted(n for n, h in self._hashes.items() if h is None or prev.get(n) != h)
                    removed = sorted(set(prev) - set(self._hashes))
                    self.emit("geometry", dir=str(d), parts=parts, colors=r.get("colors"), purchased=r.get("purchased"),
                              changed=changed, removed=removed)
                elif ev == "check":
                    partial.update(r.get("result") or {})
                    try:
                        sp = check_plan.split(partial, plan, studio.check_feedback)
                    except Exception:                    # noqa: BLE001 - a partial result a formatter cannot read yet
                        continue
                    new_fb = [x for x in sp["feedback"] if x not in state["fb"]]
                    new_adv = [x for x in sp["advisory"] if x not in state["adv"]]
                    state["fb"] |= set(new_fb)
                    state["adv"] |= set(new_adv)
                    self.emit("check", step=r.get("step"), seconds=r.get("seconds"), feedback=new_fb,
                              advisory=new_adv, by_check=sp["by_check"])

        def tail():
            while not stop.is_set():
                pump()
                stop.wait(0.1)
        th = threading.Thread(target=tail, daemon=True)
        th.start()

        def built(res, summary):                         # the checks are done: flush their events before the render
            stop.set()
            th.join()
            pump(final=True)
            fb = summary.get("feedback") or []
            self.emit("checked", ok=bool(summary.get("ok")), feedback=fb, advisory=summary.get("advisory") or [],
                      by_check=summary.get("by_check") or {}, timings=summary.get("timings") or {},
                      exit=2 if fb else (3 if self.tier != "full" else 0))
        try:
            summary, rc = agent_build.run_round(self.prog, str(rdir), drawings=self.drawings, render=self.render,
                                                quick=self.tier != "full", job_extra={"events_path": str(ev_path)},
                                                on_built=built)
        finally:
            stop.set()
            th.join()
            self._pid = None
        pump(final=True)
        if self._cancel.is_set():
            raise Cancelled
        if self.render and summary.get("review_views"):
            self.emit("render", files=summary["review_views"])
        return summary, rc

    # -- the loop ----------------------------------------------------------------------------------------------------
    def cancel(self) -> None:
        self._cancel.set()
        pid = self._pid
        if pid:
            for fn in (os.killpg, os.kill):
                try:
                    fn(pid, signal.SIGKILL)
                    break
                except OSError:
                    continue

    def kick(self, reason: str = "requested") -> None:
        """start a round now (a UI's "rebuild" button), as if the program had been saved"""
        self._kicked = reason

    def run(self, once: bool = False) -> int:
        last = self.stamp()
        if once:
            self.round(None)
            return 0
        pending: Optional[List[str]] = [self.prog]
        worker: Optional[threading.Thread] = None
        try:
            while True:
                time.sleep(self.poll_s)
                now = self.stamp()
                kicked, self._kicked = getattr(self, "_kicked", None), None
                if kicked and now == last:
                    pending = [kicked]
                    if worker is not None and worker.is_alive():
                        self.cancel()
                        worker.join()
                if now != last:
                    changed = sorted(k for k in set(now) | set(last) if now.get(k) != last.get(k))
                    time.sleep(0.15)                     # an editor's save can be several writes: let it settle
                    now2 = self.stamp()
                    if now2 != now:
                        continue
                    last = now2
                    pending = changed
                    if worker is not None and worker.is_alive():
                        self.cancel()                    # a newer save wins: stop the round in flight
                        worker.join()
                if pending is not None and (worker is None or not worker.is_alive()):
                    ch, pending = pending, None
                    worker = threading.Thread(target=self.round, args=(ch,), daemon=True)
                    worker.start()
        except KeyboardInterrupt:
            self.cancel()
            return 0


def cli(argv: List[str]) -> int:
    args = [a for a in argv if not a.startswith("--")]
    opt = lambda k, d=None: next((a.split("=", 1)[1] for a in argv if a.startswith(f"--{k}=")), d)
    tier = "look" if "--look" in argv else ("full" if "--full" in argv else "quick")
    w = Watcher(args[0], args[1], tier=tier, render="--no-render" not in argv, drawings="--drawings" in argv,
                views=opt("views", "iso,front,right,back,left"), ref=opt("ref"), size=int(opt("size", 420)),
                keep=int(opt("keep", 5)),
                on_event=(lambda r: print(json.dumps(r, default=str), flush=True)) if "--print" in argv else None)
    print(f"watching {w.prog} ({tier}); events: {w.events}", file=sys.stderr)
    return w.run(once="--once" in argv)


if __name__ == "__main__":
    sys.exit(cli(sys.argv[1:]))
